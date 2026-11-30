use super::{FloatOutBoyPackageState, start, stop, stop_with};
use crate::{
    domain::FloatOutBoyAllDataPayloads,
    package::test_support::{default_float_out_boy_config_bytes, lock_float_out_boy_runtime_state},
};
use vescpkg_rs::prelude::TimestampTicks;
use vescpkg_rs::test_support::FirmwareTest;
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
    let _runtime_state = lock_float_out_boy_runtime_state();
    let _firmware = FirmwareTest::new();
    let mut missing_loader = vescpkg_rs::test_support::package_start_without_loader();

    assert!(start(&mut missing_loader).is_err());
    assert!(!crate::__VESCPKG_PACKAGE_STATE.is_installed());
}

#[test]
fn start_installs_state_and_returns_ok_with_loader() {
    let _runtime_state = lock_float_out_boy_runtime_state();
    let _firmware = FirmwareTest::new();
    let mut info = vescpkg_rs::test_support::LoaderInfo::new();
    let mut pkg_start = vescpkg_rs::test_support::package_start(&mut info);

    assert_eq!(start(&mut pkg_start), Ok(()));
    assert!(pkg_start.finish_start(true));
    assert!(info.has_stop_handler());
    assert!(vescpkg_rs::test_support::stop_package(&mut info));
}

#[test]
fn stop_tears_down_internal_led_runtime() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::source_startup());
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::lcm::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.apply_pending_internal_led_refresh();
    assert!(state.internal_leds_operational());

    assert_eq!(stop(&mut state), vescpkg_rs::PackageStopDisposition::Drop,);

    assert!(!state.internal_leds_operational());
}

#[test]
fn stop_retains_state_when_internal_led_dma_cannot_quiesce() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::source_startup());
    let mut config = default_float_out_boy_config_bytes();
    config[232] = crate::lcm::FloatOutBoyLedMode::Internal.id();
    assert!(state.store_serialized_config(&config));
    state.apply_pending_internal_led_refresh();

    let disposition = stop_with(&mut state, |state| {
        state.destroy_internal_leds_with(|_| false)
    });

    assert_eq!(disposition, vescpkg_rs::PackageStopDisposition::Retain,);
    assert!(!state.internal_leds_operational());
}
