//! Typed configuration at the application and firmware boundaries.
#![cfg(feature = "config-derive")]
#![forbid(unsafe_code)]

use vescpkg_rs::{ConfigError, Settings, VescConfig};

#[derive(Debug, PartialEq, VescConfig)]
struct Tuning {
    #[vesc(default = true, label = "Enabled")]
    enabled: bool,
    #[vesc(default = 2, min = 1, max = 3)]
    mode: u8,
    #[vesc(
        default = 256,
        min = 0,
        max = 60_000,
        unit = "ERPM",
        label = "Speed & limit"
    )]
    limit: u16,
    #[vesc(default = -42, min = -500, max = 500)]
    offset: i32,
    #[vesc(default = 1.5, min = -2.0, max = 2.0)]
    gain: f32,
}

#[test]
fn defaults_and_each_u16_match_the_big_endian_wire_format() {
    let mut settings = Settings::<Tuning>::default();
    assert_eq!(&settings.as_bytes()[..4], Tuning::SIGNATURE.to_be_bytes());
    assert_eq!(
        &settings.as_bytes()[4..],
        &[1, 2, 1, 0, 255, 255, 255, 214, 63, 192, 0, 0]
    );
    for limit in 0..=u16::MAX {
        let candidate = Tuning {
            limit,
            ..Tuning::default()
        };
        if limit <= 60_000 {
            let encoded = candidate.encode().unwrap();
            assert_eq!(encoded[6..8], limit.to_be_bytes());
            settings.apply_bytes(&encoded).unwrap();
            assert_eq!(*settings, candidate);
            assert_eq!(settings.as_bytes(), encoded);
        } else {
            assert_eq!(
                settings.replace(candidate),
                Err(ConfigError::InvalidValue("limit"))
            );
            assert_eq!(settings.limit, 60_000);
        }
    }
}

#[test]
fn invalid_packets_leave_both_representations_unchanged() {
    let mut settings = Settings::<Tuning>::default();
    let original = Tuning::DEFAULT_BYTES;
    for n in 0..Tuning::LEN {
        assert_eq!(
            settings.apply_bytes(&original[..n]),
            Err(ConfigError::Length)
        );
    }
    assert_eq!(settings.apply_bytes(&[0; 17]), Err(ConfigError::Length));
    for (index, error) in [
        (0, ConfigError::Signature),
        (4, ConfigError::InvalidValue("enabled")),
        (5, ConfigError::InvalidValue("mode")),
        (6, ConfigError::InvalidValue("limit")),
        (9, ConfigError::InvalidValue("offset")),
    ] {
        let mut bytes = original;
        bytes[index] ^= 0xff;
        assert_eq!(settings.apply_bytes(&bytes), Err(error));
    }
    for gain in [f32::NAN, f32::INFINITY, -3.0, f32::from_bits(1)] {
        let mut bytes = original;
        bytes[12..].copy_from_slice(&gain.to_be_bytes());
        assert_eq!(
            settings.apply_bytes(&bytes),
            Err(ConfigError::InvalidValue("gain"))
        );
    }
    assert_eq!(settings.as_bytes(), original);
    assert_eq!(*settings, Tuning::default());
}

#[cfg(feature = "test-support")]
mod callbacks {
    use super::*;
    use vescpkg_rs::{
        AppSimulator, StatefulCustomConfigCallback, VescApp, test_support::FirmwareTest,
    };

    struct Gauge {
        settings: Settings<Tuning>,
    }

    impl VescApp for Gauge {
        fn start() -> Self {
            Self {
                settings: Settings::default(),
            }
        }

        fn on_message(&mut self, _: &[u8], reply: &mut vescpkg_rs::AppDataReply<'_>) {
            let _ = reply.write(&self.settings.limit.to_be_bytes());
        }
    }

    vescpkg_rs::vesc_app!(Package, state = Gauge, config = (settings, Tuning), library);

    #[test]
    fn callbacks_and_simulator_observe_the_same_validated_settings() {
        let firmware = FirmwareTest::new();
        let pkg = firmware.start_package::<Package>().unwrap();
        let mut sim = AppSimulator::<Gauge>::new();
        assert_eq!(Package::config_xml().as_bytes(), Tuning::XML);
        assert!(!Tuning::XML.is_empty());
        assert_eq!(Package::default_config().as_bytes(), &Tuning::DEFAULT_BYTES);
        for limit in [100, 60_001, 0, 65_535, 60_000] {
            let mut image = Tuning::DEFAULT_BYTES;
            image[6..8].copy_from_slice(&u16::to_be_bytes(limit));
            assert_eq!(
                pkg.set_custom_config::<Package, 16>(&image),
                Some(sim.configure(Tuning {
                    limit,
                    ..Tuning::default()
                }))
            );
            assert_eq!(
                pkg.current_custom_config::<Package, 16>().unwrap(),
                sim.settings().as_bytes()
            );
            assert_eq!(
                pkg.app_data::<Package>(b"limit").unwrap().reply(),
                sim.message(b"limit")
            );
        }
        assert_eq!(Package::default_config().as_bytes(), &Tuning::DEFAULT_BYTES);
        let mut record = [0; Settings::<Tuning>::STORAGE_LEN];
        sim.settings().save_into(&mut record).unwrap();
        let mut rebooted = AppSimulator::<Gauge>::new();
        rebooted.settings_mut().load_from(&record).unwrap();
        assert_eq!(rebooted.message(b"limit"), sim.message(b"limit"));
        assert!(pkg.stop());
    }
}
