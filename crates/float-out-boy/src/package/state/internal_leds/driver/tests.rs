use core::cell::Cell;

use crate::{
    FloatOutBoyRunState,
    leds::{FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode},
    leds::{
        FloatOutBoyLedBarConfig, FloatOutBoyLedColor, FloatOutBoyLedColorOrder, FloatOutBoyLedPin,
        FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, FloatOutBoyLedStripConfig,
        FloatOutBoyLedStripOrder, FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
        FloatOutBoyStatusBarConfig,
    },
};
use vescpkg_rs::Ratio;
use vescpkg_rs::stm32::ws2812::{ONE_PULSE, RESET_PULSE, ZERO_PULSE};

use super::{FloatOutBoyInternalLedDriver, FloatOutBoyLedStripRole, for_each_ordered_strip};

fn solid_bar(color: FloatOutBoyLedColor) -> FloatOutBoyLedBarConfig {
    FloatOutBoyLedBarConfig {
        primary_color: color,
        ..Default::default()
    }
}

fn enabled_config() -> FloatOutBoyLedsConfig {
    let black = solid_bar(FloatOutBoyLedColor::Black);
    FloatOutBoyLedsConfig {
        on: true,
        front: solid_bar(FloatOutBoyLedColor::Red),
        status: FloatOutBoyStatusBarConfig {
            duty_threshold: Ratio::from_ratio_const(0.5),
            red_bar_percentage: Ratio::from_ratio_const(0.2),
            brightness_headlights_on: Ratio::from_ratio_const(0.2),
            brightness_headlights_off: Ratio::from_ratio_const(0.5),
            ..Default::default()
        },
        headlights: black,
        taillights: black,
        rear: black,
        status_idle: black,
        ..Default::default()
    }
}

use crate::package::test_support::strip_of;

fn first_strip_hardware() -> FloatOutBoyHardwareLedsConfig {
    FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: FloatOutBoyLedStripConfig::default(),
        front: strip_of(FloatOutBoyLedStripOrder::First, 1),
        rear: FloatOutBoyLedStripConfig::default(),
        ..Default::default()
    }
}

#[test]
fn ordered_strips_matches_refloat_priority_for_every_order_assignment() {
    let orders = [
        FloatOutBoyLedStripOrder::None,
        FloatOutBoyLedStripOrder::First,
        FloatOutBoyLedStripOrder::Second,
        FloatOutBoyLedStripOrder::Third,
    ];

    for status_order in orders {
        for front_order in orders {
            for rear_order in orders {
                let hardware = FloatOutBoyHardwareLedsConfig {
                    mode: FloatOutBoyLedMode::Internal,
                    status: strip_of(status_order, 2),
                    front: strip_of(front_order, 3),
                    rear: strip_of(rear_order, 5),
                    ..Default::default()
                };
                let candidates = [
                    (FloatOutBoyLedStripRole::Status, status_order, 2),
                    (FloatOutBoyLedStripRole::Front, front_order, 3),
                    (FloatOutBoyLedStripRole::Rear, rear_order, 5),
                ];
                let expected: std::vec::Vec<_> = [
                    FloatOutBoyLedStripOrder::First,
                    FloatOutBoyLedStripOrder::Second,
                    FloatOutBoyLedStripOrder::Third,
                ]
                .into_iter()
                .filter_map(|order| {
                    candidates
                        .into_iter()
                        .find(|(_, candidate, _)| *candidate == order)
                })
                .map(|(role, _, count)| (role, count))
                .collect();
                let mut actual = std::vec::Vec::new();
                assert!(for_each_ordered_strip(hardware, |role, strip| {
                    actual.push((role, strip.count));
                    true
                }));

                assert_eq!(actual, expected);
            }
        }
    }
}

#[test]
fn ordered_strips_ignores_disabled_counts_and_duplicate_orders() {
    let disabled = strip_of(FloatOutBoyLedStripOrder::None, u8::MAX);
    let first = strip_of(FloatOutBoyLedStripOrder::First, 2);
    let duplicate_first = FloatOutBoyLedStripConfig {
        order: FloatOutBoyLedStripOrder::First,
        count: 4,
        color_order: FloatOutBoyLedColorOrder::Grbw,
        reverse: false,
    };
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: first,
        front: duplicate_first,
        rear: disabled,
        ..Default::default()
    };

    assert_eq!(
        {
            let mut ordered = std::vec::Vec::new();
            assert!(for_each_ordered_strip(hardware, |role, strip| {
                ordered.push((role, strip));
                true
            }));
            ordered
        },
        [(FloatOutBoyLedStripRole::Status, first)]
    );
}

#[test]
fn setup_builds_source_sized_zero_pulse_buffer() {
    let hardware = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        pin: FloatOutBoyLedPin::C9,
        pin_config: FloatOutBoyLedPinConfig::NoPullup,
        status: FloatOutBoyLedStripConfig::default(),
        front: FloatOutBoyLedStripConfig {
            order: FloatOutBoyLedStripOrder::First,
            count: 2,
            color_order: FloatOutBoyLedColorOrder::Grbw,
            reverse: false,
        },
        rear: FloatOutBoyLedStripConfig::default(),
    };
    let mut driver = FloatOutBoyInternalLedDriver::new(hardware);
    let mut setup = None;

    assert!(driver.setup(
        |pin, pin_config, pulses| {
            setup = Some((pin, pin_config, pulses.len()));
            true
        },
        |_| panic!("successful setup rolled back"),
    ));

    assert_eq!(
        setup,
        Some((FloatOutBoyLedPin::C9, FloatOutBoyLedPinConfig::NoPullup, 65,))
    );
    assert_eq!(driver.pulses()[..64], [ZERO_PULSE; 64]);
    assert_eq!(driver.pulses()[64], RESET_PULSE);
    assert!(driver.is_operational());
}

#[test]
fn setup_rejects_zero_and_out_of_range_strip_counts_without_touching_hardware() {
    let zero = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: FloatOutBoyLedStripConfig::default(),
        front: FloatOutBoyLedStripConfig::default(),
        rear: FloatOutBoyLedStripConfig::default(),
        ..Default::default()
    };
    let too_many = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Internal,
        status: strip_of(FloatOutBoyLedStripOrder::First, 31),
        ..Default::default()
    };

    for hardware in [zero, too_many] {
        let mut driver = FloatOutBoyInternalLedDriver::new(hardware);
        assert!(!driver.setup(
            |_, _, _| panic!("invalid layout reached hardware"),
            |_| panic!("hardware teardown ran without setup"),
        ));
        assert!(!driver.is_operational());
    }
}

#[test]
fn paint_encodes_gamma_ordered_renderer_pixels_and_restarts_once() {
    let hardware = first_strip_hardware();
    let config = enabled_config();
    let mut renderer = FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    let frame = FloatOutBoyLedUpdate {
        run_state: FloatOutBoyRunState::Ready,
        battery_level: 1.0,
        ..Default::default()
    };
    for _ in 0..10 {
        renderer.update(config, frame, 0.0);
    }
    let mut driver = FloatOutBoyInternalLedDriver::new(hardware);
    assert!(driver.setup(|_, _, _| true, |_| panic!("successful setup rolled back")));
    let mut restarted = 0;

    assert!(driver.paint(
        &renderer,
        |_| true,
        |_, pulses| {
            restarted += 1;
            assert_eq!(pulses[..8], [ZERO_PULSE; 8]);
            assert_eq!(pulses[8..16], [ONE_PULSE; 8]);
            assert_eq!(pulses[16..24], [ZERO_PULSE; 8]);
            assert_eq!(pulses[24], RESET_PULSE);
            true
        }
    ));

    assert_eq!(restarted, 1);
}

#[test]
fn failed_setup_and_successful_destroy_teardown_exactly_once() {
    let hardware = first_strip_hardware();
    let mut failed = FloatOutBoyInternalLedDriver::new(hardware);
    let mut failed_teardowns = 0;

    assert!(!failed.setup(|_, _, _| false, |_| failed_teardowns += 1,));
    assert!(failed.destroy(|_| {
        failed_teardowns += 1;
        true
    }));
    assert_eq!(failed_teardowns, 1);

    let mut active = FloatOutBoyInternalLedDriver::new(hardware);
    assert!(active.setup(|_, _, _| true, |_| {}));
    let mut active_teardowns = 0;
    assert!(active.destroy(|_| {
        active_teardowns += 1;
        true
    }));
    assert!(active.destroy(|_| {
        active_teardowns += 1;
        true
    }));
    assert_eq!(active_teardowns, 1);
    assert!(!active.is_operational());
}

#[test]
fn failed_destroy_retains_dma_storage_and_can_retry() {
    let hardware = first_strip_hardware();
    let mut driver = FloatOutBoyInternalLedDriver::new(hardware);
    assert!(driver.setup(|_, _, _| true, |_| {}));
    let pulse_count = driver.pulses().len();
    let mut teardowns = 0;

    assert!(!driver.destroy(|_| {
        teardowns += 1;
        false
    }));
    assert!(!driver.is_operational());
    assert!(pulse_count > 0);
    assert_eq!(driver.pulses().len(), pulse_count);
    assert!(driver.destroy(|_| {
        teardowns += 1;
        true
    }));
    assert_eq!(teardowns, 2);
    assert!(driver.pulses().is_empty());
}

#[test]
fn paint_quiesces_before_mutating_pulses_and_faults_still_teardown() {
    let hardware = first_strip_hardware();
    let config = enabled_config();
    let renderer = FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    let mut driver = FloatOutBoyInternalLedDriver::new(hardware);
    assert!(driver.setup(|_, _, _| true, |_| {}));
    let quiesced = Cell::new(false);

    assert!(!driver.paint(
        &renderer,
        |_| {
            quiesced.set(true);
            false
        },
        |_, _| panic!("failed quiesce restarted DMA")
    ));
    assert!(quiesced.get());
    assert!(!driver.is_operational());

    let mut teardowns = 0;
    assert!(driver.destroy(|_| {
        teardowns += 1;
        true
    }));
    assert!(driver.destroy(|_| {
        teardowns += 1;
        true
    }));
    assert_eq!(teardowns, 1);
}
