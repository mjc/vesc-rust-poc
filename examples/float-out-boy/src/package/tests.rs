use super::threads::{FloatOutBoyAuxWorker, FloatOutBoyMainWorker};
use super::{FloatOutBoyPackageState, start, stop, stop_with};
use crate::{
    package::test_support::default_float_out_boy_config_bytes, protocol::FloatOutBoyAllDataPayloads,
};
use vescpkg_rs::TickDuration;
use vescpkg_rs::prelude::SystemInstant;
use vescpkg_rs::test_support::{FirmwareTest, is_package_state_installed};

#[test]
fn deadline_expires_only_after_the_last_allowed_tick() {
    let then = SystemInstant::from_ticks(10_000);

    assert!(
        SystemInstant::from_ticks(20_000).wrapping_duration_since(then)
            <= TickDuration::saturating_from_secs(1)
    );
    assert!(
        SystemInstant::from_ticks(20_001).wrapping_duration_since(then)
            > TickDuration::saturating_from_secs(1)
    );
}

#[test]
fn deadline_preserves_the_strict_boundary_across_wrap() {
    let then = SystemInstant::from_ticks(u32::MAX - 5_000);

    assert!(
        SystemInstant::from_ticks(4_999).wrapping_duration_since(then)
            <= TickDuration::saturating_from_secs(1)
    );
    assert!(
        SystemInstant::from_ticks(5_000).wrapping_duration_since(then)
            > TickDuration::saturating_from_secs(1)
    );
}

#[test]
fn start_rejects_missing_loader_before_spawning_or_registering() {
    let _firmware = FirmwareTest::new();
    let missing_loader = vescpkg_rs::test_support::package_start_without_loader();

    assert!(start(missing_loader).is_err());
    assert!(!is_package_state_installed::<FloatOutBoyPackageState>());
}

#[test]
fn start_installs_state_and_returns_ok_with_loader() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start float-out-boy");

    assert!(package.is_state_installed());
    assert!(package.stop());
    assert!(!is_package_state_installed::<FloatOutBoyPackageState>());
}

#[test]
fn firmware_test_starts_and_steps_float_out_boy_workers_and_callbacks() {
    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let pkg = fw
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("start FOB");
    let mut main = pkg
        .worker::<FloatOutBoyMainWorker>()
        .expect("FOB main worker");
    let mut aux = pkg
        .worker::<FloatOutBoyAuxWorker>()
        .expect("FOB aux worker");

    fw.advance_us(2_000);
    assert!(
        pkg.dispatch_imu_read(crate::package::test_support::stationary_imu_sample(
            vescpkg_rs::Angle::ZERO
        ))
    );
    assert!(main.step().is_some());
    assert!(aux.step().is_some());

    let reply = pkg
        .dispatch_app_data(&[101, 31])
        .expect("registered app-data callback");
    let bytes = reply.as_bytes().expect("realtime response");
    assert_eq!(&bytes[..2], &[101, 31]);
    assert!(bytes.len() > 2, "realtime response has a payload");
    assert!(pkg.stop());
}

#[test]
fn stop_tears_down_internal_led_runtime() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.apply_pending_internal_led_refresh();
    assert!(state.internal_leds_operational());

    assert_eq!(stop(&mut state), vescpkg_rs::PackageStopDisposition::Drop,);

    assert!(!state.internal_leds_operational());
}

#[test]
fn stop_retains_state_when_internal_led_dma_cannot_quiesce() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.apply_pending_internal_led_refresh();

    let disposition = stop_with(&mut state, |state| {
        state.destroy_internal_leds_with(|_| false)
    });

    assert_eq!(disposition, vescpkg_rs::PackageStopDisposition::Retain,);
    assert!(!state.internal_leds_operational());
}
