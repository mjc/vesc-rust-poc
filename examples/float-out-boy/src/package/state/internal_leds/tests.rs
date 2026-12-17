use super::FloatOutBoyInternalLedTick;
use crate::{
    config::FloatOutBoyConfigImage,
    leds::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode, FloatOutBoyLedStripOrder,
        FloatOutBoyLedsConfig,
    },
    package::{
        state::FloatOutBoyPackageState,
        test_support::{sample_all_data_payloads_with_ride_state, strip_of},
    },
    protocol::{FloatOutBoyAllDataPayloads, FloatOutBoyMode, FloatOutBoyRunState},
};
use vescpkg_rs::SystemInstant;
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

    let mut tick: FloatOutBoyInternalLedTick =
        state.prepare_internal_led_tick(SystemInstant::from_ticks(3_000));
    assert!(!state.has_internal_led_runtime_for_test());
    assert!(state.internal_leds_operational());
    state.update_internal_led_config(&updated_config);
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    tick.run(&firmware.telemetry(), 3.0, |_| {});
    state.finish_internal_led_tick(tick);

    assert!(state.internal_leds_operational());
    assert_eq!(state.internal_led_config_for_test(), Some(updated_config));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.3));
}

#[test]
fn queued_confirmation_is_applied_before_the_first_frame_after_led_refresh() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(
        hardware,
        FloatOutBoyLedsConfig {
            on: true,
            headlights: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            taillights: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            front: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            rear: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            status: crate::leds::FloatOutBoyStatusBarConfig {
                brightness_headlights_off: vescpkg_rs::Ratio::FULL,
                ..Default::default()
            },
            status_idle: crate::leds::FloatOutBoyLedBarConfig {
                primary_color: crate::leds::FloatOutBoyLedColor::Blue,
                ..Default::default()
            },
            ..Default::default()
        },
    );
    let mut serialized_config = FloatOutBoyConfigImage::defaults();
    let mut serialized_bytes = *serialized_config.as_bytes();
    serialized_bytes[232] = FloatOutBoyLedMode::Internal.id();
    serialized_config.copy_from_bytes(&serialized_bytes);
    state.replace_serialized_config_for_test(&serialized_config);
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let mut tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(3_000));
    let mut painted_confirmation_start = None;
    tick.run(&firmware.telemetry(), 0.3, |renderer| {
        painted_confirmation_start = Some(renderer.confirmation_start_for_test());
    });

    assert_eq!(painted_confirmation_start, Some(0.3));
}

#[test]
fn later_confirmation_during_detached_tick_replaces_an_expired_queued_request() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_400));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    state.finish_internal_led_tick(tick);

    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.96));
}

#[test]
fn refresh_tick_uses_queued_confirmation_as_its_cooldown_reference() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    let mut serialized_config = FloatOutBoyConfigImage::defaults();
    let mut serialized_bytes = *serialized_config.as_bytes();
    serialized_bytes[232] = FloatOutBoyLedMode::Internal.id();
    serialized_config.copy_from_bytes(&serialized_bytes);
    state.replace_serialized_config_for_test(&serialized_config);
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let mut tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_400));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    tick.run_with_teardown(&firmware.telemetry(), 0.96, |_| true, |_| {});
    state.finish_internal_led_tick(tick);

    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.96));
}

#[test]
fn refresh_requested_during_detached_tick_keeps_its_confirmation() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    let mut serialized_config = FloatOutBoyConfigImage::defaults();
    let mut serialized_bytes = *serialized_config.as_bytes();
    serialized_bytes[232] = FloatOutBoyLedMode::Internal.id();
    serialized_config.copy_from_bytes(&serialized_bytes);
    state.replace_serialized_config_for_test(&serialized_config);
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));

    let tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(1_500));
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(1_500));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(9_600));
    state.finish_internal_led_tick(tick);

    let mut tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(9_600));
    tick.run_with_teardown(&firmware.telemetry(), 0.96, |_| true, |_| {});
    state.finish_internal_led_tick(tick);

    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.96));
}

#[test]
fn failed_refresh_teardown_retains_confirmation_for_retry() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let mut tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(3_000));
    tick.run_with_teardown(&firmware.telemetry(), 0.3, |_| false, |_| {});
    state.finish_internal_led_tick(tick);

    assert!(state.internal_led_refresh_pending_for_test());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(11_100));
    assert_eq!(
        state
            .pending_internal_led_confirmation_for_test()
            .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds()),
        Some(1.11)
    );
}

#[test]
fn failed_refresh_keeps_the_newer_confirmation_queued_during_teardown() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    state.request_internal_led_refresh();
    let original = SystemInstant::from_ticks(3_000);
    state.start_internal_led_confirmation(original);
    let mut tick = state.prepare_internal_led_tick(original);
    let newer = SystemInstant::from_ticks(11_001);
    state.start_internal_led_confirmation(newer);
    state.request_internal_led_refresh();
    tick.run_with_teardown(&firmware.telemetry(), 1.100_1, |_| false, |_| {});
    state.finish_internal_led_tick(tick);

    assert!(state.has_internal_led_runtime_for_test());
    assert!(state.internal_led_refresh_pending_for_test());
    assert_eq!(
        state.pending_internal_led_confirmation_for_test(),
        Some(newer)
    );
}

#[test]
fn detached_tick_tears_down_runtime_before_releasing_dma_owner() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    let mut tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(0));
    let dropped = std::rc::Rc::new(core::cell::Cell::new(false));
    tick.drop_probe = Some(std::rc::Rc::clone(&dropped));
    let mut teardown_calls = 0;

    let retained = tick.teardown_or_retain_dma_owner_with(|_| {
        teardown_calls += 1;
        true
    });

    assert!(!retained);
    assert_eq!(teardown_calls, 1);
    assert!(dropped.get());
}

#[test]
fn detached_tick_retains_dma_owner_when_teardown_fails() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    let mut tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(0));
    let dropped = std::rc::Rc::new(core::cell::Cell::new(false));
    tick.drop_probe = Some(std::rc::Rc::clone(&dropped));
    let mut teardown_calls = 0;

    let retained = tick.teardown_or_retain_dma_owner_with(|_| {
        teardown_calls += 1;
        false
    });

    assert!(retained);
    assert_eq!(teardown_calls, 1);
    assert!(!dropped.get());
}

#[test]
fn confirmation_cooldown_uses_single_wrapping_tick_gate_across_boundaries_and_rollover() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());

    // Exact 0.8 s boundary (8_000 ticks) stays blocked; 8_001 ticks triggers.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(4_000));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(12_000));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.4));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(12_001));
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(1.200_1)
    );

    // Stale timestamps behind the active epoch are rejected without rewinding confirmation start.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(11_999));
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(1.200_1)
    );

    // High uptime where f32 subtraction rounds <= 0.8 s still triggers via unified gate.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(100_000_000));
    let expected_high_uptime = SystemInstant::from_ticks(100_008_001)
        .since_wrap()
        .as_vesc_seconds()
        .as_seconds();
    let tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(100_000_000));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(100_008_001));
    state.finish_internal_led_tick(tick);
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(expected_high_uptime)
    );

    // Rollover across u32::MAX honors the 8_000-tick cooldown cleanly and rejects pre-wrap stale ticks.
    state.start_internal_led_confirmation(SystemInstant::from_ticks(2_150_000_000));
    let pre_wrap = SystemInstant::from_ticks(u32::MAX - 2_000);
    state.start_internal_led_confirmation(pre_wrap);
    let mut tick = state.prepare_internal_led_tick(pre_wrap);
    state.start_internal_led_confirmation(SystemInstant::from_ticks(5_999));
    assert!(state.pending_internal_led_confirmation_for_test().is_none());
    state.start_internal_led_confirmation(SystemInstant::from_ticks(6_000));
    assert_eq!(
        state.pending_internal_led_confirmation_for_test(),
        Some(SystemInstant::from_ticks(6_000))
    );
    tick.run(&firmware.telemetry(), 0.6, |_| {});
    state.finish_internal_led_tick(tick);
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.6));
    state.start_internal_led_confirmation(SystemInstant::from_ticks(u32::MAX - 10));
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.6));

    // Periodic ticks expire the active cooldown so a 60 h gap without confirmations still triggers.
    let expire_tick = state.prepare_internal_led_tick(SystemInstant::from_ticks(14_001));
    state.finish_internal_led_tick(expire_tick);
    let sixty_hours = SystemInstant::from_ticks(2_160_006_000);
    state.start_internal_led_confirmation(sixty_hours);
    assert_eq!(
        state.internal_led_confirmation_start_for_test(),
        Some(sixty_hours.since_wrap().as_vesc_seconds().as_seconds())
    );
}

#[test]
fn failed_refresh_retry_expires_stale_confirmation_cooldown_across_long_gaps() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        ..Default::default()
    };
    state.configure_internal_leds(hardware, FloatOutBoyLedsConfig::default());
    state.request_internal_led_refresh();
    state.start_internal_led_confirmation(SystemInstant::from_ticks(3_000));

    let mut initial_retry = state.prepare_internal_led_tick(SystemInstant::from_ticks(3_000));
    initial_retry.run_with_teardown(&firmware.telemetry(), 0.3, |_| false, |_| {});
    state.finish_internal_led_tick(initial_retry);

    let mut expired_retry = state.prepare_internal_led_tick(SystemInstant::from_ticks(11_001));
    expired_retry.run_with_teardown(&firmware.telemetry(), 1.100_1, |_| false, |_| {});
    state.finish_internal_led_tick(expired_retry);
    assert!(state.pending_internal_led_confirmation_for_test().is_none());

    let mut late_retry = state.prepare_internal_led_tick(SystemInstant::from_ticks(2_160_002_800));
    late_retry.run_with_teardown(&firmware.telemetry(), 216_000.28, |_| false, |_| {});
    state.finish_internal_led_tick(late_retry);

    let sixty_hours = SystemInstant::from_ticks(2_160_003_000);
    state.start_internal_led_confirmation(sixty_hours);
    assert_eq!(
        state.pending_internal_led_confirmation_for_test(),
        Some(sixty_hours)
    );
}
