use super::FloatOutBoyInternalLedTick;
use crate::{
    leds::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode, FloatOutBoyLedStripOrder,
        FloatOutBoyLedsConfig,
    },
    package::{state::FloatOutBoyPackageState, test_support::strip_of},
    protocol::FloatOutBoyAllDataPayloads,
};
use vescpkg_rs::TimestampTicks;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn detached_led_tick_preserves_live_status_and_applies_concurrent_config_and_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    let config = FloatOutBoyLedsConfig {
        on: true,
        ..Default::default()
    };
    let updated_config = FloatOutBoyLedsConfig {
        on: false,
        ..config
    };
    state.configure_internal_leds(hardware, config);
    assert!(state.internal_leds_operational());

    let mut tick: FloatOutBoyInternalLedTick = state.prepare_internal_led_tick();
    assert!(state.internal_leds.is_none());
    assert!(state.internal_leds_operational());
    state.update_internal_led_config(updated_config);
    state.start_internal_led_confirmation(TimestampTicks::from_ticks(3_000));

    tick.run(firmware.telemetry(), 3.0, |_| {});
    state.finish_internal_led_tick(tick);

    assert!(state.internal_leds_operational());
    assert_eq!(state.internal_led_config_for_test(), Some(updated_config));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.3));
}
