use super::super::{
    FloatOutBoyLedColorOrder, FloatOutBoyLedPin, FloatOutBoyLedPinConfig,
    FloatOutBoyLedStripConfig, FloatOutBoyLedStripOrder,
};
use super::{FloatOutBoyHardwareLedsConfig, FloatOutBoyLedMode};

#[test]
fn float_out_boy_led_mode_matches_upstream_flag_ids() {
    // C map: Float Out Boy v1.2.1 treats LED mode as flags at
    // `third_party/float-out-boy/src/leds.c:795-830` and external-LCM mode details at
    // `third_party/float-out-boy/src/lcm.c:27-28`; the typed mode IDs mirror
    // `third_party/float-out-boy/src/conf/datatypes.h:36-60`.
    assert_eq!(FloatOutBoyLedMode::Off.id(), 0);
    assert_eq!(FloatOutBoyLedMode::Internal.id(), 0x1);
    assert_eq!(FloatOutBoyLedMode::External.id(), 0x2);
    assert_eq!(FloatOutBoyLedMode::Both.id(), 0x3);
    assert!(!FloatOutBoyLedMode::Off.uses_internal_leds());
    assert!(!FloatOutBoyLedMode::Off.uses_external_leds());
    assert!(FloatOutBoyLedMode::Internal.uses_internal_leds());
    assert!(!FloatOutBoyLedMode::Internal.uses_external_leds());
    assert!(!FloatOutBoyLedMode::External.uses_internal_leds());
    assert!(FloatOutBoyLedMode::External.uses_external_leds());
    assert!(FloatOutBoyLedMode::Both.uses_internal_leds());
    assert!(FloatOutBoyLedMode::Both.uses_external_leds());
}

#[test]
fn float_out_boy_hardware_leds_default_and_overrides_match_upstream_shape() {
    // C map: Float Out Boy's default hardware LED settings come from
    // `third_party/float-out-boy/src/conf/settings.xml:3560-3863`; the mode/pin/pin-config
    // wiring follows the same flags behavior as `third_party/float-out-boy/src/leds.c:795-830`
    // and `third_party/float-out-boy/src/lcm.c:27-28`.
    let defaults = FloatOutBoyHardwareLedsConfig::default();

    assert_eq!(defaults.pin, FloatOutBoyLedPin::B7);
    assert_eq!(defaults.pin_config, FloatOutBoyLedPinConfig::PullupTo5v);
    assert_eq!(defaults.status.order, FloatOutBoyLedStripOrder::First);
    assert_eq!(defaults.status.count, 10);
    assert_eq!(defaults.front.order, FloatOutBoyLedStripOrder::Second);
    assert_eq!(defaults.front.count, 20);
    assert_eq!(defaults.rear.order, FloatOutBoyLedStripOrder::Third);
    assert_eq!(defaults.rear.count, 20);

    let hardware_leds = FloatOutBoyHardwareLedsConfig {
        mode: FloatOutBoyLedMode::Both,
        pin: FloatOutBoyLedPin::C9,
        pin_config: FloatOutBoyLedPinConfig::NoPullup,
        status: FloatOutBoyLedStripConfig {
            order: FloatOutBoyLedStripOrder::First,
            count: 8,
            color_order: FloatOutBoyLedColorOrder::Grbw,
            reverse: false,
        },
        front: FloatOutBoyLedStripConfig {
            order: FloatOutBoyLedStripOrder::Second,
            count: 24,
            color_order: FloatOutBoyLedColorOrder::Rgb,
            reverse: false,
        },
        rear: FloatOutBoyLedStripConfig {
            order: FloatOutBoyLedStripOrder::Third,
            count: 24,
            color_order: FloatOutBoyLedColorOrder::Grb,
            reverse: true,
        },
    };

    assert_eq!(hardware_leds.mode, FloatOutBoyLedMode::Both);
    assert_eq!(hardware_leds.pin, FloatOutBoyLedPin::C9);
    assert_eq!(hardware_leds.pin_config, FloatOutBoyLedPinConfig::NoPullup);
    assert_eq!(
        hardware_leds.status.color_order,
        FloatOutBoyLedColorOrder::Grbw
    );
    assert_eq!(
        hardware_leds.front.color_order,
        FloatOutBoyLedColorOrder::Rgb
    );
    assert!(hardware_leds.rear.reverse);
}
