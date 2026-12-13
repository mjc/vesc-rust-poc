//! Package authoring from a downstream crate using only the public SDK.
#![cfg(feature = "test-support")]

use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

struct State {
    bytes: [u8; 2],
}
struct Config;

impl StatefulCustomConfigCallback<2> for Config {
    type State = State;
    type Error = ();

    fn default_config() -> ConfigBytes<'static, 2> {
        ConfigBytes::new(&[0, 1])
    }

    fn current_config(state: &State) -> ConfigBytes<'_, 2> {
        ConfigBytes::new(&state.bytes)
    }

    fn set_config(
        context: &mut StatefulCallbackContext<'_, State>,
        bytes: ConfigBytes<'_, 2>,
    ) -> Result<(), ()> {
        context.with_state_mut(|state| state.bytes = *bytes.as_bytes());
        Ok(())
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(b"<Config/>")
    }
}

vesc_package! {
    struct ConfigOnly {
        state: State = State { bytes: [0, 1] },
        custom_config: (Config, 2),
    }
}

#[test]
fn config_only_package_reloads_after_failed_start_and_stop() {
    let firmware = FirmwareTest::new();
    let failed = firmware.start_package_with::<ConfigOnly>(|start| {
        let mut package = ConfigOnly::start(start)?;
        package.register_custom_config::<Config, 2>()?;
        Ok(package)
    });
    assert_eq!(
        failed.err(),
        Some(PackageStartError::CustomConfigHandlerAlreadyRegistered)
    );
    for value in 2..5 {
        let package = firmware.start_package::<ConfigOnly>().unwrap();
        assert_eq!(package.current_custom_config::<Config, 2>(), Some([0, 1]));
        assert_eq!(
            package.set_custom_config::<Config, 2>(&[0, value]),
            Some(Ok(()))
        );
        assert_eq!(
            package.current_custom_config::<Config, 2>(),
            Some([0, value])
        );
        assert!(package.stop());
    }
}

struct Echo;
impl AppDataHandler for Echo {
    type State = ();
    fn handle(
        _: &mut StatefulCallbackContext<'_, ()>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        if let Ok(value) = packet.be_reader().read_u16() {
            reply.write_le(|writer| writer.write_u16(value)).unwrap();
        }
    }
}
struct Sample;
impl ImuReadHandler for Sample {
    type State = ();
    fn read(_: &mut StatefulCallbackContext<'_, ()>, _: ImuReadSample) {}
}

vesc_package! {
    struct Sensors {
        app_data: Echo,
        imu_read: Sample,
    }
}

#[test]
fn stateless_package_owns_both_callbacks_until_stop() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package_with::<Sensors>(|start| {
            let mut package = Sensors::start(start)?;
            assert_eq!(
                package.register_app_data::<Echo>(),
                Err(PackageStartError::AppDataHandlerAlreadyRegistered)
            );
            assert_eq!(
                package.register_imu_read_callback::<Sample>(),
                Err(PackageStartError::ImuHandlerAlreadyRegistered)
            );
            Ok(package)
        })
        .unwrap();
    for byte in 0..=u8::MAX {
        let outcome = package.app_data::<Echo>(&[byte, !byte]).unwrap();
        assert_eq!(outcome.reply(), Some(&[!byte, byte][..]));
        assert_eq!(package.app_data::<Echo>(&[byte]).unwrap().reply(), None);
    }
    assert!(package.stop());
    assert!(firmware.start_package::<Sensors>().unwrap().stop());
}

struct LeasedSample;
impl vescpkg_rs::ImuReadCallback for LeasedSample {
    fn read(_: ImuReadSample) {}
}

fn lease()
-> Result<vescpkg_rs::ImuReadCallbackLease<LeasedSample>, vescpkg_rs::ImuReadCallbackError> {
    // SAFETY: this static, nonblocking test callback does no work and cannot
    // borrow or outlive any package data.
    unsafe { vescpkg_rs::register_imu_read_callback::<LeasedSample>() }
}

#[test]
fn package_and_lease_cannot_replace_each_others_imu_callback() {
    let firmware = FirmwareTest::new();
    let guard = lease().unwrap();
    assert_eq!(
        firmware.start_package::<Sensors>().err(),
        Some(PackageStartError::ImuHandlerAlreadyRegistered)
    );
    drop(guard);
    let package = firmware.start_package::<Sensors>().unwrap();
    assert_eq!(
        lease().err(),
        Some(vescpkg_rs::ImuReadCallbackError::AlreadyRegistered)
    );
    assert!(package.stop());
    drop(lease().unwrap());
}

vesc_package! {
    struct Logger {
        requires: [nvm, settings],
    }
}

#[test]
fn startup_preserves_the_first_missing_firmware_slot_and_can_retry() {
    use core::error::Error;
    use vescpkg_rs::VescIfPresence;

    let firmware = FirmwareTest::new();
    firmware.set_presence(VescIfPresence::empty());
    let expected = firmware.capabilities().nvm().unwrap_err();
    let error = firmware.start_package::<Logger>().err().unwrap();
    assert_eq!(error, PackageStartError::FirmwareCapability(expected));
    assert_eq!(
        error
            .source()
            .unwrap()
            .downcast_ref::<vescpkg_rs::AbiError>(),
        Some(&expected)
    );
    assert!(error.to_string().contains(expected.slot().name()));
    firmware.set_presence(VescIfPresence::from_bits(
        [u64::MAX; VescIfPresence::WORD_COUNT],
    ));
    assert!(firmware.start_package::<Logger>().unwrap().stop());
}

fn handle_message(input: &[u8]) -> Option<&[u8]> {
    match input {
        b"ping" => Some(b"pong"),
        b"" => None,
        other => Some(other),
    }
}

vesc_app!(PlainRust, handle_message);

#[test]
fn ordinary_rust_handler_runs_unchanged_under_firmware() {
    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<PlainRust>().unwrap();
    for message in [b"ping".as_slice(), b"", &[0, 255, 7], &[23; 511]] {
        let outcome = package.app_data::<PlainRust>(message).unwrap();
        assert_eq!(outcome.reply(), handle_message(message));
    }
    assert_eq!(
        package.app_data::<PlainRust>(&[0; 512]).unwrap().reply(),
        None
    );
}
