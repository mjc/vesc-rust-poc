//! Typed configuration at the application and firmware boundaries.
#![cfg(feature = "config-derive")]
#![forbid(unsafe_code)]

use vescpkg_rs::{
    ConfigError, ConfigKind, Current, Settings, Speed, Temperature, VescChoice, VescConfig,
    VescMessage, Voltage,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescChoice)]
#[repr(u8)]
enum DriveMode {
    #[vesc_choice(label = "Coast", default)]
    Coast = 0,
    #[vesc_choice(label = "Brake")]
    Brake = 1,
}

#[derive(Debug, PartialEq, VescConfig)]
#[vesc(validate = Self::valid, migrate = Self::migrate)]
struct Tuning {
    #[vesc(default = true, label = "Enabled")]
    enabled: bool,
    #[vesc(
        default = 2,
        min = 0,
        max = 2,
        group = "Drive",
        subgroup = "Modes",
        description = "Select a motor response",
        tooltip = "Changes apply after restart",
        scale = "2",
        visible_if = "enabled",
        choices = "Eco:0,Trail:1,Boost:2"
    )]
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

#[derive(Debug, PartialEq, VescConfig)]
struct ScaledGain {
    #[vesc(default = 1.25, min = -10.0, max = 10.0, scale = "100", unit = "A")]
    gain: f32,
}

#[derive(Debug, PartialEq, VescConfig)]
struct TypedTuning {
    #[vesc(default = 0, choices = "Coast:0,Brake:1", choice)]
    mode: DriveMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescChoice)]
#[repr(u8)]
enum MessageMode {
    #[vesc_choice(label = "Off", default)]
    Off = 0,
    #[vesc_choice(label = "On")]
    On = 1,
}

#[derive(Debug, PartialEq, VescMessage)]
#[vesc_message(id = 0x3412)]
struct TypedMessage {
    #[vesc_message(choice)]
    mode: MessageMode,
    #[vesc_message(min = 0.0, max = 100.0)]
    speed: vescpkg_rs::Speed,
}

#[derive(Debug, PartialEq, VescConfig)]
#[vesc(validate = Self::valid)]
struct SteppedSettings {
    #[vesc(default = 2, min = 0, max = 10, step = 2)]
    count: u8,
    #[vesc(default = 1.5, min = 0.0, max = 10.0, step = 0.25, decimals = 2)]
    gain: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
struct PhysicalSettings {
    #[vesc(default = 48.0, min = 30.0, max = 60.0)]
    voltage: Voltage,
    #[vesc(default = 20.0, min = 0.0, max = 80.0)]
    current: vescpkg_rs_units::Current,
    #[vesc(default = 25.0, min = -20.0, max = 100.0)]
    temperature: Temperature,
    #[vesc(default = 8.0, min = 0.0, max = 30.0)]
    speed: Speed,
    #[vesc(
        default = 48.0,
        min = 30.0,
        max = 60.0,
        scale = "100",
        unit = "volts custom"
    )]
    scaled_voltage: Voltage,
}

#[derive(Debug, PartialEq, VescConfig)]
#[vesc(check = Self::check_invariants)]
struct CheckedSettings {
    #[vesc(default = 50.0, min = 0.0, max = 100.0)]
    cutoff_voltage: f32,
    #[vesc(default = 60.0, min = 0.0, max = 100.0)]
    warn_voltage: f32,
}

impl CheckedSettings {
    fn check_invariants(&self) -> Result<(), ConfigError> {
        if self.cutoff_voltage < self.warn_voltage {
            Ok(())
        } else {
            Err(ConfigError::InvalidValue("cutoff_voltage"))
        }
    }
}

impl SteppedSettings {
    fn valid(&self) -> bool {
        self.count != 8
    }
}

impl Tuning {
    fn valid(&self) -> bool {
        self.mode != 1 || self.limit >= 2000
    }

    fn migrate(bytes: &[u8]) -> Option<[u8; 16]> {
        (bytes.first() == Some(&0xAA)).then_some(Self::DEFAULT_BYTES)
    }
}

#[test]
fn derives_structured_host_metadata_without_changing_the_field_byte_layout() {
    assert_eq!(Tuning::FIELDS.len(), 5);
    let mode = Tuning::FIELDS
        .iter()
        .find(|field| field.name == "mode")
        .expect("mode metadata");
    assert_eq!(mode.group, "Drive");
    assert_eq!(mode.subgroup, "Modes");
    assert_eq!(mode.description, "Select a motor response");
    assert_eq!(mode.tooltip, "Changes apply after restart");
    assert_eq!(mode.scale.to_bits(), 2.0_f32.to_bits());
    assert_eq!(mode.visible_if, Some("enabled"));
    assert_eq!(mode.kind, ConfigKind::Enum);
    assert_eq!(mode.choices.len(), 3);
    assert_eq!(mode.choices[1].label, "Trail");
    assert_eq!(Tuning::LEN, 16);
    assert_eq!(
        &Tuning::DEFAULT_BYTES[4..],
        &[1, 2, 1, 0, 255, 255, 255, 214, 63, 192, 0, 0]
    );
    let xml = std::str::from_utf8(Tuning::XML_UNCOMPRESSED).unwrap();
    assert!(xml.contains("<enumNames>Trail</enumNames>"));
    assert!(xml.contains("<editorScale>2</editorScale>"));
    assert!(!xml.contains("<showCondition>"));
    assert!(xml.contains("<groupName>Drive</groupName>"));
    assert!(xml.contains("<subgroupName>Modes</subgroupName>"));
}

#[test]
fn cross_field_validation_and_opt_in_migration_are_atomic() {
    let mut settings = Settings::<Tuning>::default();
    let invalid = Tuning {
        mode: 1,
        ..Tuning::default()
    };
    assert_eq!(
        settings.replace(invalid),
        Err(ConfigError::InvalidValue("Tuning"))
    );
    assert_eq!(*settings, Tuning::default());
    settings.apply_bytes(&[0xAA; 16]).unwrap();
    assert_eq!(*settings, Tuning::default());
    assert_eq!(settings.as_bytes(), Tuning::DEFAULT_BYTES);
    settings.apply_bytes(&[0xAA; 7]).unwrap();
    assert_eq!(settings.as_bytes(), Tuning::DEFAULT_BYTES);
    let before = settings.as_bytes().to_vec();
    assert_eq!(settings.apply_bytes(&[0xBB; 7]), Err(ConfigError::Length));
    assert_eq!(settings.as_bytes(), before);
    assert_eq!(*settings, Tuning::default());
}

#[test]
fn scaled_f32_uses_a_signed_fixed_point_wire_image() {
    let value = ScaledGain { gain: 2.5 };
    let bytes = value.encode().unwrap();
    assert_eq!(&bytes[4..], &250_i16.to_be_bytes());
    assert_eq!(ScaledGain::decode(&bytes).unwrap(), value);
    assert_eq!(ScaledGain::LEN, 6);
    let xml = std::str::from_utf8(ScaledGain::XML_UNCOMPRESSED).unwrap();
    assert!(xml.contains("<vTxDoubleScale>100</vTxDoubleScale>"));
    assert!(xml.contains("<vTx>7</vTx>"));
}

#[test]
fn typed_choice_fields_round_trip_with_checked_variant_metadata() {
    assert_eq!(DriveMode::CHOICES.len(), 2);
    assert_eq!(DriveMode::DEFAULT, DriveMode::Coast);
    assert_eq!(DriveMode::Brake.to_u8(), 1);
    assert_eq!(DriveMode::from_u8(0), Some(DriveMode::Coast));
    assert_eq!(DriveMode::from_u8(2), None);
    assert_eq!(TypedTuning::default().mode, DriveMode::Coast);
    assert_eq!(TypedTuning::DEFAULT_BYTES[4], 0);

    let typed = TypedTuning {
        mode: DriveMode::Brake,
    };
    let bytes = typed.encode().unwrap();
    assert_eq!(bytes[4], 1);
    assert_eq!(TypedTuning::decode(&bytes).unwrap(), typed);
    assert_eq!(TypedTuning::FIELDS[0].kind, ConfigKind::Enum);
    assert_eq!(TypedTuning::FIELDS[0].choices[1].label, "Brake");
    let xml = std::str::from_utf8(TypedTuning::XML_UNCOMPRESSED).unwrap();
    assert!(xml.contains("<enumNames>Brake</enumNames>"));

    let mut invalid = bytes;
    invalid[4] = 2;
    assert_eq!(
        TypedTuning::decode(&invalid),
        Err(ConfigError::InvalidValue("mode"))
    );
}

#[test]
fn host_field_overrides_parse_supported_types_and_validate_as_a_group() {
    let mut tuning = Tuning::default();
    tuning.set_field_str("enabled", "false").unwrap();
    tuning.set_field_str("limit", "4096").unwrap();
    tuning.set_field_str("offset", "-17").unwrap();
    tuning.set_field_str("gain", "1.75").unwrap();
    assert!(!tuning.enabled);
    assert_eq!(tuning.limit, 4096);
    assert_eq!(tuning.offset, -17);
    assert_eq!(tuning.gain.to_bits(), 1.75_f32.to_bits());
    assert_eq!(
        tuning.set_field_str("missing", "1"),
        Err(ConfigError::InvalidValue("unknown"))
    );
    assert_eq!(
        tuning.set_field_str("limit", "nope"),
        Err(ConfigError::InvalidValue("limit"))
    );

    let mut typed = TypedTuning::default();
    typed.set_field_str("mode", "1").unwrap();
    assert_eq!(typed.mode, DriveMode::Brake);
    typed.set_field_str("mode", "cOaSt").unwrap();
    assert_eq!(typed.mode, DriveMode::Coast);
    assert_eq!(
        typed.set_field_str("mode", "unknown"),
        Err(ConfigError::InvalidValue("mode"))
    );

    let mut physical = PhysicalSettings::default();
    physical.set_field_str("voltage", "52.5").unwrap();
    physical.set_field_str("current", "31.25").unwrap();
    assert_eq!(physical.voltage.as_volts().to_bits(), 52.5_f32.to_bits());
    assert_eq!(physical.current.as_amps().to_bits(), 31.25_f32.to_bits());
    assert_eq!(
        physical.set_field_str("voltage", "NaN"),
        Err(ConfigError::InvalidValue("voltage"))
    );

    let mut checked = CheckedSettings::default();
    checked.set_field_str("cutoff_voltage", "70").unwrap();
    checked.set_field_str("warn_voltage", "60").unwrap();
    assert_eq!(
        Settings::<CheckedSettings>::default().replace(checked),
        Err(ConfigError::InvalidValue("cutoff_voltage"))
    );
}

#[test]
fn message_choices_and_units_round_trip_with_wire_f32_metadata() {
    let value = TypedMessage {
        mode: MessageMode::On,
        speed: vescpkg_rs::Speed::from_meters_per_second(12.5),
    };
    let mut bytes = [0; TypedMessage::LEN];
    value.encode(&mut bytes).unwrap();
    assert_eq!(bytes, [0x34, 0x12, 1, 0x41, 0x48, 0, 0]);
    assert_eq!(TypedMessage::decode(&bytes).unwrap(), value);
    assert!(TypedMessage::QML_JS.contains("getUint8(2)"));
    assert!(TypedMessage::QML_JS.contains("getFloat32(3, false)"));
    let mut invalid = bytes;
    invalid[2] = 3;
    assert_eq!(
        TypedMessage::decode(&invalid),
        Err(vescpkg_rs::MessageError::InvalidValue("mode"))
    );
}

#[test]
fn config_step_decimals_and_struct_validator_are_emitted() {
    let xml = std::str::from_utf8(SteppedSettings::XML_UNCOMPRESSED).unwrap();
    assert!(xml.contains("<stepInt>2</stepInt>"));
    assert!(xml.contains("<stepDouble>0.25</stepDouble>"));
    assert!(xml.contains("<editorDecimalsDouble>2</editorDecimalsDouble>"));
    assert_eq!(
        SteppedSettings {
            count: 8,
            gain: 1.0
        }
        .validate(),
        Err(ConfigError::InvalidValue("SteppedSettings"))
    );
    assert_eq!(SteppedSettings::FIELDS[0].step, Some(2.0));
    assert_eq!(SteppedSettings::FIELDS[0].decimals, None);
    assert_eq!(SteppedSettings::FIELDS[1].step, Some(0.25));
    assert_eq!(SteppedSettings::FIELDS[1].decimals, Some(2));
}

#[test]
fn physical_unit_config_fields_use_float_wire_values_and_inferred_units() {
    let default = PhysicalSettings::default();
    assert_eq!(default.voltage, Voltage::from_volts(48.0));
    let encoded = default.encode().unwrap();
    assert_eq!(PhysicalSettings::decode(&encoded).unwrap(), default);
    assert_eq!(PhysicalSettings::LEN, 22);
    let mut settings = Settings::<PhysicalSettings>::default();
    settings.replace(default).unwrap();
    assert_eq!(*settings, default);
    assert_eq!(settings.as_bytes(), encoded);
    let expected = ["V", "A", "C", "m/s", "volts custom"];
    assert_eq!(
        PhysicalSettings::FIELDS
            .iter()
            .map(|field| field.unit)
            .collect::<Vec<_>>(),
        expected
    );
    let xml = std::str::from_utf8(PhysicalSettings::XML_UNCOMPRESSED).unwrap();
    for unit in ["V", "A", "C", "m/s", "volts custom"] {
        assert!(xml.contains(&format!("<suffix>{unit}</suffix>")));
    }

    let invalid = PhysicalSettings {
        voltage: Voltage::from_volts(f32::NAN),
        ..default
    };
    assert_eq!(
        invalid.validate(),
        Err(ConfigError::InvalidValue("voltage"))
    );
    let invalid = PhysicalSettings {
        current: Current::from_amps(81.0),
        ..default
    };
    assert_eq!(invalid.encode(), Err(ConfigError::InvalidValue("current")));
}

#[test]
fn field_check_rejects_cross_field_failure_at_all_settings_boundaries() {
    let invalid = CheckedSettings {
        cutoff_voltage: 65.0,
        warn_voltage: 60.0,
    };
    assert_eq!(
        invalid.validate(),
        Err(ConfigError::InvalidValue("cutoff_voltage"))
    );
    assert_eq!(
        invalid.encode(),
        Err(ConfigError::InvalidValue("cutoff_voltage"))
    );
    let mut bytes = CheckedSettings::DEFAULT_BYTES;
    bytes[4..8].copy_from_slice(&65.0_f32.to_be_bytes());
    bytes[8..12].copy_from_slice(&60.0_f32.to_be_bytes());
    assert_eq!(
        CheckedSettings::decode(&bytes),
        Err(ConfigError::InvalidValue("cutoff_voltage"))
    );
    let mut settings = Settings::<CheckedSettings>::default();
    assert_eq!(
        settings.replace(invalid),
        Err(ConfigError::InvalidValue("cutoff_voltage"))
    );
    assert_eq!(
        settings.apply_bytes(&bytes),
        Err(ConfigError::InvalidValue("cutoff_voltage"))
    );
    bytes[4..8].copy_from_slice(&50.0_f32.to_be_bytes());
    bytes[8..12].copy_from_slice(&60.0_f32.to_be_bytes());
    assert_eq!(settings.apply_bytes(&bytes), Ok(()));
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
