use super::{FloatOutBoyPackageState, start, stop};
use crate::{
    package::test_support::default_float_out_boy_config_bytes, protocol::FloatOutBoyAllDataPayloads,
};
use vescpkg_rs::prelude::TimestampTicks;
use vescpkg_rs::test_support::{FirmwareTest, is_package_state_installed};
use vescpkg_rs::timer_older_whole_seconds as float_out_boy_ticks_elapsed;

#[test]
fn float_out_boy_ticks_elapsed_matches_timer_older_strict_boundary() {
    let then = TimestampTicks::from_ticks(10_000);

    assert!(!float_out_boy_ticks_elapsed(
        TimestampTicks::from_ticks(20_000),
        then,
        1,
    ));
    assert!(float_out_boy_ticks_elapsed(
        TimestampTicks::from_ticks(20_001),
        then,
        1,
    ));
}

#[test]
fn float_out_boy_ticks_elapsed_matches_timer_older_across_tick_wrap() {
    let then = TimestampTicks::from_ticks(u32::MAX - 5_000);

    assert!(!float_out_boy_ticks_elapsed(
        TimestampTicks::from_ticks(4_999),
        then,
        1,
    ));
    assert!(float_out_boy_ticks_elapsed(
        TimestampTicks::from_ticks(5_000),
        then,
        1,
    ));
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
fn stop_tears_down_internal_led_runtime() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[151] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.apply_pending_internal_led_refresh();
    assert!(state.internal_leds_operational());

    assert_eq!(stop(&mut state), vescpkg_rs::PackageStopDisposition::Drop,);

    assert!(!state.internal_leds_operational());
}

#[test]
fn stop_retains_state_when_internal_led_dma_cannot_quiesce() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut config = default_float_out_boy_config_bytes();
    config[151] = crate::leds::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.apply_pending_internal_led_refresh();

    firmware.set_ws2812_fail_teardown(true);
    let disposition = stop(&mut state);

    assert_eq!(disposition, vescpkg_rs::PackageStopDisposition::Retain);
    assert!(!state.internal_leds_operational());
    firmware.set_ws2812_fail_teardown(false);
}
