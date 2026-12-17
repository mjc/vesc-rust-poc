use super::{FloatOutBoyLedColor, FloatOutBoyLedColorOrder, FloatOutBoyLedPixel, pow_unit};
use vescpkg_rs::Ratio;

fn bar_solid(color: FloatOutBoyLedColor) -> super::FloatOutBoyLedBarConfig {
    super::FloatOutBoyLedBarConfig {
        primary_color: color,
        ..Default::default()
    }
}

fn strip_first(count: u8) -> super::FloatOutBoyLedStripConfig {
    crate::package::test_support::strip_of(super::FloatOutBoyLedStripOrder::First, count)
}

fn set_logical_pixel(
    frame: &mut super::FloatOutBoyLedStripFrame,
    index: usize,
    pixel: FloatOutBoyLedPixel,
) -> bool {
    if index >= usize::from(frame.config.count) {
        return false;
    }
    let Some(target) = frame.pixels.get_mut(index) else {
        return false;
    };
    *target = pixel;
    true
}

fn white_led_config(idle_timeout_seconds: u16) -> super::FloatOutBoyLedsConfig {
    let bar = bar_solid(FloatOutBoyLedColor::WhiteRgb);
    let status = super::FloatOutBoyStatusBarConfig {
        idle_timeout: idle_timeout_seconds,
        brightness_headlights_off: Ratio::from_ratio_const(0.5),
        ..Default::default()
    };
    super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    }
}

fn ride_only(ride: super::FloatOutBoyLedUpdate) -> super::FloatOutBoyLedUpdate {
    super::FloatOutBoyLedUpdate {
        moving: true,
        ..ride
    }
}

#[test]
fn hue_pixels_match_the_libm_power_reference_for_every_byte() {
    for hue in 0_u8..=u8::MAX {
        let normalized = f32::from(hue) / 255.0 * 3.0;
        let red = vescpkg_rs::fmod(normalized + 0.5, 3.0);
        let green = vescpkg_rs::fmod(normalized + 2.5, 3.0);
        let blue = vescpkg_rs::fmod(normalized + 1.5, 3.0);
        let tweak = |channel: f32, exponent: f32| {
            if channel < 1.0 {
                1.0 - vescpkg_rs::pow(1.0 - channel, exponent)
            } else if channel < 2.0 {
                1.0 + vescpkg_rs::pow(channel - 1.0, exponent)
            } else {
                0.0
            }
        };
        let channel = |value| {
            crate::protocol::saturating_trunc_f32_to_u8(
                super::refloat_cosine_progress(value) * 255.0,
            )
        };
        let expected = FloatOutBoyLedPixel::rgb(
            channel(tweak(red, 3.2)),
            channel(tweak(green, 2.4)),
            channel(tweak(blue, 2.2)),
        );
        assert_eq!(super::refloat_hue_to_pixel(hue), expected, "hue={hue}");
    }
}

#[test]
fn pow_unit_preserves_subnormal_base_exponents() {
    for base in [f32::from_bits(0x0040_0000), f32::from_bits(1)] {
        let actual = pow_unit(base, 0.5);
        let expected = vescpkg_rs::pow(base, 0.5);
        assert!(actual > 0.0);
        assert!(
            (actual / expected - 1.0).abs() < 0.001,
            "base={base:?} actual={actual:?} expected={expected:?}"
        );
    }

    assert_eq!(pow_unit(f32::from_bits(1), 2.2).to_bits(), 0);
}

#[test]
fn named_led_colors_match_refloat_1_2_1_rgba_channels() {
    let cases = [
        (FloatOutBoyLedColor::Black, [0x00, 0x00, 0x00, 0x00]),
        (FloatOutBoyLedColor::WhiteFull, [0xff, 0xff, 0xff, 0xff]),
        (FloatOutBoyLedColor::WhiteRgb, [0xff, 0xff, 0xff, 0x00]),
        (FloatOutBoyLedColor::WhiteSingle, [0x00, 0x00, 0x00, 0xff]),
        (FloatOutBoyLedColor::Red, [0xff, 0x00, 0x00, 0x00]),
        (FloatOutBoyLedColor::Ferrari, [0xff, 0x38, 0x00, 0x00]),
        (FloatOutBoyLedColor::Flame, [0xff, 0x50, 0x00, 0x00]),
        (FloatOutBoyLedColor::Coral, [0xff, 0x60, 0x40, 0x00]),
        (FloatOutBoyLedColor::Sunset, [0xff, 0x78, 0x30, 0x00]),
        (FloatOutBoyLedColor::Sunrise, [0xff, 0x90, 0x40, 0x00]),
        (FloatOutBoyLedColor::Gold, [0xff, 0x80, 0x20, 0x00]),
        (FloatOutBoyLedColor::Orange, [0xff, 0x78, 0x00, 0x00]),
        (FloatOutBoyLedColor::Yellow, [0xff, 0xa0, 0x00, 0x00]),
        (FloatOutBoyLedColor::Banana, [0xff, 0xb0, 0x40, 0x00]),
        (FloatOutBoyLedColor::Lime, [0xff, 0xff, 0x00, 0x00]),
        (FloatOutBoyLedColor::Acid, [0xa0, 0xff, 0x00, 0x00]),
        (FloatOutBoyLedColor::Sage, [0xa0, 0xff, 0x50, 0x00]),
        (FloatOutBoyLedColor::Green, [0x00, 0xff, 0x00, 0x00]),
        (FloatOutBoyLedColor::Mint, [0x00, 0xff, 0x50, 0x00]),
        (FloatOutBoyLedColor::Tiffany, [0x00, 0xff, 0xc0, 0x00]),
        (FloatOutBoyLedColor::Cyan, [0x00, 0xff, 0xff, 0x00]),
        (FloatOutBoyLedColor::Steel, [0x90, 0xc0, 0xff, 0x00]),
        (FloatOutBoyLedColor::Sky, [0x70, 0xd0, 0xff, 0x00]),
        (FloatOutBoyLedColor::Azure, [0x00, 0xa0, 0xff, 0x00]),
        (FloatOutBoyLedColor::Sapphire, [0x00, 0x70, 0xff, 0x00]),
        (FloatOutBoyLedColor::Blue, [0x00, 0x00, 0xff, 0x00]),
        (FloatOutBoyLedColor::Violet, [0x80, 0x00, 0xff, 0x00]),
        (FloatOutBoyLedColor::Amethyst, [0xa0, 0x60, 0xff, 0x00]),
        (FloatOutBoyLedColor::Magenta, [0xff, 0x00, 0xff, 0x00]),
        (FloatOutBoyLedColor::Pink, [0xff, 0x00, 0xc0, 0x00]),
        (FloatOutBoyLedColor::Fuchsia, [0xff, 0x00, 0x70, 0x00]),
        (FloatOutBoyLedColor::Lavender, [0xff, 0x70, 0xa0, 0x00]),
    ];

    for (color, channels) in cases {
        assert_eq!(FloatOutBoyLedPixel::from_named(color).channels, channels);
    }
}

#[test]
fn led_config_enum_ids_match_refloat_1_2_1_settings() {
    assert_eq!(
        [
            super::FloatOutBoyLedPin::B6.id(),
            super::FloatOutBoyLedPin::B7.id(),
            super::FloatOutBoyLedPin::C9.id(),
        ],
        [0, 1, 2]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedPinConfig::PullupTo5v.id(),
            super::FloatOutBoyLedPinConfig::NoPullup.id(),
        ],
        [0, 1]
    );
    assert_eq!(
        [
            FloatOutBoyLedColorOrder::Grb.id(),
            FloatOutBoyLedColorOrder::Grbw.id(),
            FloatOutBoyLedColorOrder::Rgb.id(),
            FloatOutBoyLedColorOrder::Wrgb.id(),
        ],
        [0, 1, 2, 3]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedAnimationMode::Solid.id(),
            super::FloatOutBoyLedAnimationMode::Fade.id(),
            super::FloatOutBoyLedAnimationMode::Pulse.id(),
            super::FloatOutBoyLedAnimationMode::Strobe.id(),
            super::FloatOutBoyLedAnimationMode::KnightRider.id(),
            super::FloatOutBoyLedAnimationMode::Felony.id(),
            super::FloatOutBoyLedAnimationMode::RainbowCycle.id(),
            super::FloatOutBoyLedAnimationMode::RainbowFade.id(),
            super::FloatOutBoyLedAnimationMode::RainbowRoll.id(),
        ],
        [0, 1, 2, 3, 4, 5, 6, 7, 8]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedTransition::Fade.id(),
            super::FloatOutBoyLedTransition::FadeOutIn.id(),
            super::FloatOutBoyLedTransition::Cipher.id(),
            super::FloatOutBoyLedTransition::MonoCipher.id(),
        ],
        [0, 1, 2, 3]
    );
    assert_eq!(
        [
            super::FloatOutBoyLedStripOrder::None.id(),
            super::FloatOutBoyLedStripOrder::First.id(),
            super::FloatOutBoyLedStripOrder::Second.id(),
            super::FloatOutBoyLedStripOrder::Third.id(),
        ],
        [0, 1, 2, 3]
    );

    let colors = [
        FloatOutBoyLedColor::Black,
        FloatOutBoyLedColor::WhiteFull,
        FloatOutBoyLedColor::WhiteRgb,
        FloatOutBoyLedColor::WhiteSingle,
        FloatOutBoyLedColor::Red,
        FloatOutBoyLedColor::Ferrari,
        FloatOutBoyLedColor::Flame,
        FloatOutBoyLedColor::Coral,
        FloatOutBoyLedColor::Sunset,
        FloatOutBoyLedColor::Sunrise,
        FloatOutBoyLedColor::Gold,
        FloatOutBoyLedColor::Orange,
        FloatOutBoyLedColor::Yellow,
        FloatOutBoyLedColor::Banana,
        FloatOutBoyLedColor::Lime,
        FloatOutBoyLedColor::Acid,
        FloatOutBoyLedColor::Sage,
        FloatOutBoyLedColor::Green,
        FloatOutBoyLedColor::Mint,
        FloatOutBoyLedColor::Tiffany,
        FloatOutBoyLedColor::Cyan,
        FloatOutBoyLedColor::Steel,
        FloatOutBoyLedColor::Sky,
        FloatOutBoyLedColor::Azure,
        FloatOutBoyLedColor::Sapphire,
        FloatOutBoyLedColor::Blue,
        FloatOutBoyLedColor::Violet,
        FloatOutBoyLedColor::Amethyst,
        FloatOutBoyLedColor::Magenta,
        FloatOutBoyLedColor::Pink,
        FloatOutBoyLedColor::Fuchsia,
        FloatOutBoyLedColor::Lavender,
    ];
    for (expected, color) in (0_u8..).zip(colors) {
        assert_eq!(color.id(), expected, "wrong ID for {color:?}");
    }
}

fn physical_channels(
    pixel: FloatOutBoyLedPixel,
    order: FloatOutBoyLedColorOrder,
) -> std::vec::Vec<u8> {
    let (channels, len) = pixel.physical_channels(order);
    channels[..len].to_vec()
}

#[test]
fn physical_channels_apply_refloat_gamma_and_color_order() {
    let pixel = FloatOutBoyLedPixel {
        channels: [16, 64, 128, 255],
    };

    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Grb),
        [16, 1, 64]
    );
    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Grbw),
        [16, 1, 64, 255]
    );
    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Rgb),
        [1, 16, 64]
    );
    assert_eq!(
        physical_channels(pixel, FloatOutBoyLedColorOrder::Wrgb),
        [255, 1, 16, 64]
    );
}

#[test]
fn physical_channels_match_refloat_gamma_for_every_input() {
    for channel in 0_u8..=u8::MAX {
        let pixel = FloatOutBoyLedPixel {
            channels: [channel; 4],
        };
        let widened = u16::from(channel);
        let expected = widened
            .checked_mul(widened)
            .and_then(|square| square.checked_add(widened))
            .and_then(|value| u8::try_from(value / 256).ok())
            .expect("gamma stays in u8");

        assert_eq!(
            physical_channels(pixel, FloatOutBoyLedColorOrder::Wrgb),
            [expected; 4]
        );
    }
}

#[test]
fn pixel_blend_matches_refloat_channel_math_for_every_byte_pair() {
    for first in 0_u8..=u8::MAX {
        for second in 0_u8..=u8::MAX {
            for blend in [f32::NAN, -1.0, 0.0, 0.1, 0.5, 0.999, 1.0, 2.0] {
                let expected = if blend <= 0.0 {
                    first
                } else if blend >= 1.0 {
                    second
                } else {
                    crate::protocol::saturating_trunc_f32_to_u8(
                        f32::from(first) * (1.0 - blend) + f32::from(second) * blend,
                    )
                };

                assert_eq!(
                    FloatOutBoyLedPixel::blend(
                        FloatOutBoyLedPixel {
                            channels: [first; 4],
                        },
                        FloatOutBoyLedPixel {
                            channels: [second; 4],
                        },
                        blend,
                    )
                    .channels,
                    [expected; 4],
                    "first={first}, second={second}, blend={blend}",
                );
            }
        }
    }
}

#[test]
fn strip_frame_maps_logical_pixels_to_checked_physical_order() {
    let config = super::FloatOutBoyLedStripConfig {
        reverse: true,
        ..strip_first(3)
    };
    let mut frame = super::FloatOutBoyLedStripFrame::new(config);
    let red = FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Red);
    let blue = FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Blue);

    assert!(set_logical_pixel(&mut frame, 0, red));
    assert!(set_logical_pixel(&mut frame, 2, blue));
    assert!(!set_logical_pixel(&mut frame, 3, red));
    assert_eq!(frame.physical_pixel(0), Some(blue));
    assert_eq!(
        frame.physical_pixel(1),
        Some(FloatOutBoyLedPixel::default())
    );
    assert_eq!(frame.physical_pixel(2), Some(red));
    assert_eq!(frame.physical_pixel(3), None);
}

#[test]
fn solid_bar_applies_brightness_on_off_fade_and_blend_like_refloat() {
    let config = strip_first(2);
    let mut frame = super::FloatOutBoyLedStripFrame::new(config);
    let blue = FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Blue);
    assert!(set_logical_pixel(&mut frame, 0, blue));
    assert!(set_logical_pixel(&mut frame, 1, blue));
    let bar = super::FloatOutBoyLedBarConfig {
        brightness: Ratio::from_ratio_const(0.5),
        primary_color: FloatOutBoyLedColor::Red,
        ..Default::default()
    };

    frame.render_target(
        FloatOutBoyLedPixel::from_named(bar.primary_color),
        Ratio::clamped(bar.brightness.as_ratio() * 0.5),
        Ratio::from_ratio_const(0.5),
    );

    let expected = FloatOutBoyLedPixel {
        channels: [32, 0, 127, 0],
    };
    assert_eq!(frame.physical_pixel(0), Some(expected));
    assert_eq!(frame.physical_pixel(1), Some(expected));
}

#[test]
fn fade_and_strobe_match_refloat_time_boundaries() {
    let config = strip_first(1);
    let fade = super::FloatOutBoyLedBarConfig {
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Blue,
        animation_mode: super::FloatOutBoyLedAnimationMode::Fade,
        ..Default::default()
    };
    let strobe = super::FloatOutBoyLedBarConfig {
        animation_mode: super::FloatOutBoyLedAnimationMode::Strobe,
        ..fade
    };

    let mut frame = super::FloatOutBoyLedStripFrame::new(config);
    frame.render_bar(fade, Ratio::from_ratio_const(1.0), 0.0);
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Blue))
    );
    frame.render_bar(fade, Ratio::from_ratio_const(1.0), 0.5);
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel {
            channels: [127, 0, 127, 0]
        })
    );
    frame.render_bar(fade, Ratio::from_ratio_const(1.0), 1.0);
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Red))
    );

    frame.render_bar(strobe, Ratio::from_ratio_const(1.0), 0.999);
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Red))
    );
    frame.render_bar(strobe, Ratio::from_ratio_const(1.0), 1.0);
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Blue))
    );
    frame.render_bar(strobe, Ratio::from_ratio_const(1.0), 2.0);
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Red))
    );
}

#[test]
fn felony_preserves_odd_center_blackout_across_all_three_phases() {
    let config = strip_first(5);
    let bar = super::FloatOutBoyLedBarConfig {
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Blue,
        animation_mode: super::FloatOutBoyLedAnimationMode::Felony,
        ..Default::default()
    };
    let red = FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Red);
    let blue = FloatOutBoyLedPixel::from_named(FloatOutBoyLedColor::Blue);
    let black = FloatOutBoyLedPixel::default();
    let mut frame = super::FloatOutBoyLedStripFrame::new(config);

    frame.render_bar(bar, Ratio::from_ratio_const(1.0), 0.0);
    assert_eq!(
        core::array::from_fn(|index| frame.physical_pixel(index)),
        [Some(red), Some(red), Some(black), Some(black), Some(black)]
    );
    frame.render_bar(bar, Ratio::from_ratio_const(1.0), 0.051);
    assert_eq!(
        core::array::from_fn(|index| frame.physical_pixel(index)),
        [
            Some(black),
            Some(black),
            Some(black),
            Some(blue),
            Some(blue)
        ]
    );
    frame.render_bar(bar, Ratio::from_ratio_const(1.0), 0.101);
    assert_eq!(
        core::array::from_fn(|index| frame.physical_pixel(index)),
        [Some(blue), Some(blue), Some(black), Some(red), Some(red)]
    );
}

#[test]
fn rainbow_modes_match_refloat_hue_steps_and_strip_offsets() {
    let config = strip_first(4);
    let bar = |mode| super::FloatOutBoyLedBarConfig {
        animation_mode: mode,
        ..Default::default()
    };
    let mut frame = super::FloatOutBoyLedStripFrame::new(config);

    frame.render_bar(
        bar(super::FloatOutBoyLedAnimationMode::RainbowCycle),
        Ratio::from_ratio_const(1.0),
        0.9,
    );
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel {
            channels: [0x7e, 0x00, 0xfe, 0]
        })
    );

    frame.render_bar(
        bar(super::FloatOutBoyLedAnimationMode::RainbowFade),
        Ratio::from_ratio_const(1.0),
        0.25,
    );
    assert_eq!(
        frame.physical_pixel(0),
        Some(FloatOutBoyLedPixel {
            channels: [0xfe, 0x79, 0x00, 0]
        })
    );

    frame.render_bar(
        bar(super::FloatOutBoyLedAnimationMode::RainbowRoll),
        Ratio::from_ratio_const(1.0),
        0.0,
    );
    assert_eq!(
        core::array::from_fn(|index| frame.physical_pixel(index)),
        [
            Some(FloatOutBoyLedPixel {
                channels: [0xf7, 0x00, 0xe2, 0]
            }),
            Some(FloatOutBoyLedPixel {
                channels: [0xfe, 0x79, 0x00, 0]
            }),
            Some(FloatOutBoyLedPixel {
                channels: [0x00, 0xff, 0x00, 0]
            }),
            Some(FloatOutBoyLedPixel {
                channels: [0x00, 0x80, 0xfd, 0]
            }),
        ]
    );
}

#[test]
fn pulse_and_knight_rider_match_refloat_spatial_frames() {
    let bar = |mode| super::FloatOutBoyLedBarConfig {
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Blue,
        animation_mode: mode,
        ..Default::default()
    };

    let mut pulse = super::FloatOutBoyLedStripFrame::new(strip_first(5));
    pulse.render_bar(
        bar(super::FloatOutBoyLedAnimationMode::Pulse),
        Ratio::from_ratio_const(1.0),
        0.5,
    );
    assert_eq!(
        core::array::from_fn(|index| { pulse.physical_pixel(index).map(|pixel| pixel.channels) }),
        [
            Some([0x26, 0, 0xd8, 0]),
            Some([0xbf, 0, 0x3f, 0]),
            Some([0xbf, 0, 0x3f, 0]),
            Some([0xbf, 0, 0x3f, 0]),
            Some([0x26, 0, 0xd8, 0]),
        ]
    );

    let mut knight_rider = super::FloatOutBoyLedStripFrame::new(strip_first(6));
    knight_rider.render_bar(
        bar(super::FloatOutBoyLedAnimationMode::KnightRider),
        Ratio::from_ratio_const(1.0),
        1.5,
    );
    assert_eq!(
        core::array::from_fn(|index| {
            knight_rider
                .physical_pixel(index)
                .map(|pixel| pixel.channels)
        }),
        [
            Some([0x3b, 0, 0xc3, 0]),
            Some([0x90, 0, 0x6e, 0]),
            Some([0xe5, 0, 0x19, 0]),
            Some([0x4c, 0, 0xb2, 0]),
            Some([0x14, 0, 0xea, 0]),
            Some([0x14, 0, 0xea, 0]),
        ]
    );
}

#[test]
fn all_transition_modes_match_refloat_frames() {
    let bar = |brightness, primary, secondary, mode| super::FloatOutBoyLedBarConfig {
        brightness: Ratio::from_ratio_const(brightness),
        primary_color: primary,
        secondary_color: secondary,
        animation_mode: mode,
        ..Default::default()
    };
    let from = bar(
        0.5,
        FloatOutBoyLedColor::Red,
        FloatOutBoyLedColor::Blue,
        super::FloatOutBoyLedAnimationMode::Solid,
    );
    let to = bar(
        1.0,
        FloatOutBoyLedColor::Green,
        FloatOutBoyLedColor::Yellow,
        super::FloatOutBoyLedAnimationMode::Fade,
    );
    let config = strip_first(4);

    let cases = [
        (
            super::FloatOutBoyLedTransition::Fade,
            -0.5,
            7,
            [[0x87, 0x19, 0, 0]; 4],
        ),
        (
            super::FloatOutBoyLedTransition::FadeOutIn,
            0.5,
            7,
            [[0x5f, 0x3c, 0, 0]; 4],
        ),
        (
            super::FloatOutBoyLedTransition::Cipher,
            0.0,
            7,
            [
                [0x61, 0xbf, 0x6d, 0],
                [0, 0, 0, 0],
                [0x61, 0xbf, 0x6d, 0],
                [0x74, 0xbc, 0x8c, 0],
            ],
        ),
        (
            super::FloatOutBoyLedTransition::MonoCipher,
            0.0,
            7,
            [
                [0xbf, 0x3e, 0, 0],
                [0, 0, 0, 0],
                [0xbf, 0x3e, 0, 0],
                [0xbf, 0x4b, 0, 0],
            ],
        ),
    ];

    for (transition, progress, seed, expected) in cases {
        let mut frame = super::FloatOutBoyLedStripFrame::new(config);
        frame.render_bar(from, Ratio::from_ratio_const(1.0), 0.0);
        frame.render_transition(
            transition,
            progress,
            seed,
            from,
            to,
            Ratio::from_ratio_const(1.0),
        );
        assert_eq!(
            core::array::from_fn(|index| {
                frame
                    .physical_pixel(index)
                    .map(|pixel| pixel.channels)
                    .unwrap_or_default()
            }),
            expected,
            "{transition:?}"
        );
    }
}

#[test]
fn footpad_and_status_progress_pixels_match_refloat() {
    let config = strip_first(5);
    let channels = |frame: &super::FloatOutBoyLedStripFrame| {
        core::array::from_fn(|index| {
            frame
                .physical_pixel(index)
                .map(|pixel| pixel.channels)
                .unwrap_or_default()
        })
    };
    let overlay = super::FloatOutBoyLedOverlay {
        brightness: Ratio::from_ratio_const(1.0),
        blend: Ratio::from_ratio_const(1.0),
    };

    let mut footpads = super::FloatOutBoyLedStripFrame::new(config);
    footpads.render_footpads(
        Ratio::from_ratio_const(1.0),
        Ratio::from_ratio_const(0.5),
        false,
        overlay,
    );
    assert_eq!(
        channels(&footpads),
        [
            [0, 0xc0, 0xff, 0],
            [0, 0xc0, 0xff, 0],
            [0, 0x73, 0x99, 0],
            [0, 0x60, 0x80, 0],
            [0, 0x60, 0x80, 0],
        ]
    );

    let mut battery = super::FloatOutBoyLedStripFrame::new(config);
    battery.render_status_progress(
        Ratio::from_ratio_const(0.45),
        super::FloatOutBoyStatusProgress::Battery,
        Ratio::from_ratio_const(0.4),
        false,
        overlay,
    );
    assert_eq!(
        channels(&battery),
        [
            [0x90, 0x90, 0x90, 0],
            [0x90, 0x90, 0x90, 0],
            [0x19, 0x19, 0x19, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    );

    let mut low_battery = super::FloatOutBoyLedStripFrame::new(config);
    low_battery.render_battery_status(
        Ratio::from_ratio_const(0.1),
        Ratio::ZERO,
        false,
        super::RenderTimeSeconds::finite_or_zero(0.0),
        overlay,
    );
    assert_eq!(
        channels(&low_battery),
        [
            [0x26, 0x0c, 0x08, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    );

    let mut duty_reversed = super::FloatOutBoyLedStripFrame::new(config);
    duty_reversed.render_status_progress(
        Ratio::from_ratio_const(0.8),
        super::FloatOutBoyStatusProgress::Duty,
        Ratio::from_ratio_const(0.4),
        true,
        overlay,
    );
    assert_eq!(
        channels(&duty_reversed),
        [
            [0, 0, 0, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
        ]
    );
}

#[test]
fn current_saturation_progress_pixels_match_refloat() {
    let config = strip_first(5);
    let first = |frame: &super::FloatOutBoyLedStripFrame| {
        frame
            .physical_pixel(0)
            .map(|pixel| pixel.channels)
            .unwrap_or_default()
    };
    let overlay = super::FloatOutBoyLedOverlay {
        brightness: Ratio::from_ratio_const(1.0),
        blend: Ratio::from_ratio_const(1.0),
    };

    for (kind, value, expected) in [
        (
            super::FloatOutBoyStatusProgress::MotorCurrent,
            0.4,
            [0xff, 0x50, 0x90, 0],
        ),
        (
            super::FloatOutBoyStatusProgress::BatteryCurrent,
            0.2,
            [0, 0xff, 0x80, 0],
        ),
    ] {
        let mut frame = super::FloatOutBoyLedStripFrame::new(config);
        frame.render_status_progress(
            Ratio::from_ratio_const(value),
            kind,
            Ratio::from_ratio_const(0.0),
            false,
            overlay,
        );
        assert_eq!(first(&frame), expected);
    }
}

#[test]
fn disabled_and_confirmation_pixels_match_refloat() {
    let config = strip_first(5);
    let channels = |frame: &super::FloatOutBoyLedStripFrame| {
        core::array::from_fn(|index| {
            frame
                .physical_pixel(index)
                .map(|pixel| pixel.channels)
                .unwrap_or_default()
        })
    };

    let mut disabled = super::FloatOutBoyLedStripFrame::new(config);
    disabled.render_disabled(Ratio::from_ratio_const(1.0), 1.0);
    assert_eq!(
        channels(&disabled),
        [
            [0x1d, 0, 0, 0],
            [0x3f, 0, 0, 0],
            [0x3f, 0, 0, 0],
            [0x3f, 0, 0, 0],
            [0x1d, 0, 0, 0],
        ]
    );

    let mut confirmation = super::FloatOutBoyLedStripFrame::new(config);
    confirmation.render_confirmation(Ratio::from_ratio_const(1.0), 0.5);
    assert_eq!(
        channels(&confirmation),
        [
            [0, 0, 0, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0xa0, 0x40, 0xff, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0, 0, 0, 0],
        ]
    );
}

#[test]
fn front_rear_bar_selection_matches_refloat_direction_roles() {
    let config = super::FloatOutBoyLedsConfig {
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };

    for (headlights_on, direction_forward, expected) in [
        (
            false,
            true,
            (FloatOutBoyLedColor::Blue, FloatOutBoyLedColor::Green),
        ),
        (
            false,
            false,
            (FloatOutBoyLedColor::Blue, FloatOutBoyLedColor::Green),
        ),
        (
            true,
            true,
            (FloatOutBoyLedColor::WhiteRgb, FloatOutBoyLedColor::Red),
        ),
        (
            true,
            false,
            (FloatOutBoyLedColor::Red, FloatOutBoyLedColor::WhiteRgb),
        ),
    ] {
        let (front, rear) = super::select_front_rear_bars(config, headlights_on, direction_forward);
        assert_eq!(
            (front.primary_color, rear.primary_color),
            expected,
            "headlights={headlights_on} forward={direction_forward}"
        );
    }
}

#[test]
fn front_rear_renderer_composes_headlight_and_direction_transitions() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };
    let strip = strip_first(3);
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        status: strip,
        front: strip,
        rear: strip,
        ..Default::default()
    };
    let input = |run_state, distance| super::FloatOutBoyLedUpdate {
        run_state,
        pitch_degrees: 1.0,
        distance,
        moving: true,
        ..Default::default()
    };
    let first = |frame: &super::FloatOutBoyLedStripFrame| {
        frame
            .physical_pixel(0)
            .map(|pixel| pixel.channels)
            .unwrap_or_default()
    };

    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=10 {
        renderer.update(
            config,
            input(crate::FloatOutBoyRunState::Ready, 0.0),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(first(&renderer.front), [0, 0, 0xff, 0]);
    assert_eq!(first(&renderer.rear), [0, 0xff, 0, 0]);

    renderer.update(
        config,
        input(crate::FloatOutBoyRunState::Running, 0.0),
        11.0 / 30.0,
    );
    for tick in 12..=42 {
        renderer.update(
            config,
            input(crate::FloatOutBoyRunState::Running, 0.0),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(first(&renderer.front), [0xff, 0xff, 0xff, 0]);
    assert_eq!(first(&renderer.rear), [0xff, 0, 0, 0]);

    renderer.update(
        config,
        input(crate::FloatOutBoyRunState::Running, -1.0),
        43.0 / 30.0,
    );
    assert_eq!(first(&renderer.front), [0xff, 0, 0, 0]);
    assert_eq!(first(&renderer.rear), [0xff, 0xff, 0xff, 0]);

    let mut cancelled = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=10 {
        cancelled.update(
            config,
            input(crate::FloatOutBoyRunState::Ready, 0.0),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    cancelled.update(
        config,
        input(crate::FloatOutBoyRunState::Running, 0.0),
        11.0 / 30.0,
    );
    cancelled.update(
        config,
        input(crate::FloatOutBoyRunState::Running, 0.0),
        12.0 / 30.0,
    );
    cancelled.update(
        config,
        input(crate::FloatOutBoyRunState::Ready, 0.0),
        13.0 / 30.0,
    );
    assert_eq!(first(&cancelled.front), [0, 0, 0xff, 0]);
    assert_eq!(first(&cancelled.rear), [0, 0xff, 0, 0]);
}

#[test]
#[expect(
    clippy::too_many_lines,
    reason = "one sequential trace proves the coupled status fade, duty blend, and confirmation layers"
)]
fn composed_status_frame_layers_battery_duty_footpads_and_confirmation() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        status: super::FloatOutBoyStatusBarConfig {
            duty_threshold: Ratio::from_ratio_const(0.2),
            red_bar_percentage: Ratio::from_ratio_const(0.4),
            ..Default::default()
        },
        status_idle: bar_solid(FloatOutBoyLedColor::Blue),
        ..Default::default()
    };
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        status: strip_first(5),
        ..Default::default()
    };
    let input = |footpad, duty_cycle, motor_current_saturation, battery_current_saturation| {
        super::FloatOutBoyLedUpdate {
            run_state: crate::FloatOutBoyRunState::Running,
            footpad,
            battery_level: 0.45,
            duty_cycle,
            motor_current_saturation,
            battery_current_saturation,
            moving: true,
            ..Default::default()
        }
    };
    let channels = |renderer: &super::FloatOutBoyLedRenderer| {
        core::array::from_fn(|index| {
            renderer
                .status
                .physical_pixel(index)
                .map(|pixel| pixel.channels)
                .unwrap_or_default()
        })
    };

    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=10 {
        renderer.update(
            config,
            input(crate::FloatOutBoyFootpadState::None, 0.0, 0.0, 0.0),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(
        channels(&renderer),
        [
            [0x90, 0x90, 0x90, 0],
            [0x90, 0x90, 0x90, 0],
            [0x19, 0x19, 0x19, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    );

    for tick in 11..=17 {
        renderer.update(
            config,
            input(crate::FloatOutBoyFootpadState::None, 0.9, 0.0, 0.0),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(
        channels(&renderer),
        [
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0xb0, 0x30, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0x38, 0x28, 0],
        ]
    );

    renderer.start_confirmation(17.0 / 30.0);
    renderer.update(
        config,
        input(crate::FloatOutBoyFootpadState::Both, 0.0, 0.0, 0.0),
        17.0 / 30.0 + 0.4,
    );
    assert_eq!(
        channels(&renderer),
        [
            [0, 0, 0, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0xa0, 0x40, 0xff, 0],
            [0x4e, 0x1f, 0x7d, 0],
            [0, 0, 0, 0],
        ]
    );

    let mut motor_current = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=10 {
        motor_current.update(
            config,
            input(crate::FloatOutBoyFootpadState::None, 0.7, 1.0, 0.9),
            1.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(
        channels(&motor_current),
        [
            [0xff, 0x50, 0x90, 0],
            [0xff, 0x50, 0x90, 0],
            [0xff, 0x50, 0x90, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0x38, 0x28, 0],
        ]
    );

    let mut battery_current = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=10 {
        battery_current.update(
            config,
            input(crate::FloatOutBoyFootpadState::None, 0.7, 0.9, 1.0),
            2.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(
        channels(&battery_current),
        [
            [0, 0xff, 0x80, 0],
            [0, 0xff, 0x80, 0],
            [0, 0xff, 0x80, 0],
            [0xff, 0x38, 0x28, 0],
            [0xff, 0x38, 0x28, 0],
        ]
    );
}

#[test]
fn composed_status_idle_and_sensor_fade_follow_source_order() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        status: super::FloatOutBoyStatusBarConfig {
            idle_timeout: 1,
            ..Default::default()
        },
        status_idle: super::FloatOutBoyLedBarConfig {
            brightness: Ratio::from_ratio_const(0.5),
            primary_color: FloatOutBoyLedColor::Blue,
            ..Default::default()
        },
        ..Default::default()
    };
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        status: strip_first(2),
        ..Default::default()
    };
    let frame = super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Ready,
        battery_level: 1.0,
        ..Default::default()
    };
    let pixel = |renderer: &super::FloatOutBoyLedRenderer| {
        renderer
            .status
            .physical_pixel(0)
            .map(|pixel| pixel.channels)
            .unwrap_or_default()
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);

    renderer.update(config, frame, 1.0);
    assert_eq!(pixel(&renderer), [1, 1, 1, 0]);

    for tick in 1..=40 {
        renderer.update(
            config,
            frame,
            1.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(pixel(&renderer), [0, 0, 0x80, 0]);

    let with_footpad = |footpad| super::FloatOutBoyLedUpdate { footpad, ..frame };
    for tick in 41..=43 {
        renderer.update(
            config,
            with_footpad(crate::FloatOutBoyFootpadState::Left),
            1.0 + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(pixel(&renderer), [0, 0x3a, 0x4d, 0]);

    renderer.update(config, frame, 1.0 + 44.0 / 30.0);
    assert_eq!(pixel(&renderer), [0x1c, 0x3b, 0x45, 0]);
}

#[test]
fn lifted_status_blends_onto_front_then_idles_and_restores_bars() {
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        lifted: super::FloatOutBoyLiftedLedsConfig {
            lights_off: true,
            status_on_front: true,
        },
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        front: bar_solid(FloatOutBoyLedColor::Blue),
        rear: bar_solid(FloatOutBoyLedColor::Red),
        status_idle: bar_solid(FloatOutBoyLedColor::Green),
        ..Default::default()
    };
    let strip = strip_first(2);
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        front: strip,
        rear: strip,
        ..Default::default()
    };
    let frame = |pitch_degrees| super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Ready,
        pitch_degrees,
        battery_level: 1.0,
        ..Default::default()
    };
    let pixel = |strip: &super::FloatOutBoyLedStripFrame| {
        strip
            .physical_pixel(0)
            .map(|pixel| pixel.channels)
            .unwrap_or_default()
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);

    for tick in 1..=10 {
        renderer.update(
            config,
            frame(61.0),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(pixel(&renderer.front), [0x90, 0x90, 0x90, 0]);
    assert_eq!(pixel(&renderer.rear), [0, 0, 0, 0]);

    let idle_boundary = 1.0 / 30.0 + 3.0;
    renderer.update(config, frame(61.0), idle_boundary);
    assert_eq!(pixel(&renderer.front), [0x90, 0x90, 0x90, 0]);
    for tick in 1..=10 {
        renderer.update(
            config,
            frame(61.0),
            idle_boundary + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(pixel(&renderer.front), [0, 0, 0, 0]);

    for tick in 11..=20 {
        renderer.update(
            config,
            frame(49.0),
            idle_boundary + f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    assert_eq!(pixel(&renderer.front), [0, 0, 0xff, 0]);
    assert_eq!(pixel(&renderer.rear), [0xff, 0, 0, 0]);
}

#[test]
fn headlight_transition_uses_elapsed_time_like_refloat() {
    let mut config = white_led_config(0);
    config.headlights_on = true;
    let running = super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Running,
        mode: crate::FloatOutBoyMode::Normal,
        travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
        footpad: crate::FloatOutBoyFootpadState::None,
        pitch_degrees: 0.0,
        distance: 0.0,
        battery_level: 0.0,
        duty_cycle: 0.0,
        motor_current_saturation: 0.0,
        battery_current_saturation: 0.0,
        moving: true,
    };
    let mut dynamics = super::FloatOutBoyLedDynamics::new(0.0);

    dynamics.update(config, running, 10.0);
    dynamics.update(config, running, 10.25);

    assert_eq!(dynamics.headlights(), (-0.5, false, true));
}

#[test]
fn fully_faded_leds_freeze_hidden_transitions_like_refloat() {
    let mut config = white_led_config(0);
    config.headlights_on = true;
    let mut off = config;
    off.on = false;
    let running = super::FloatOutBoyLedUpdate {
        run_state: crate::FloatOutBoyRunState::Running,
        mode: crate::FloatOutBoyMode::Normal,
        travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
        footpad: crate::FloatOutBoyFootpadState::None,
        pitch_degrees: 0.0,
        distance: 0.0,
        battery_level: 0.0,
        duty_cycle: 0.0,
        motor_current_saturation: 0.0,
        battery_current_saturation: 0.0,
        moving: true,
    };
    let mut dynamics = super::FloatOutBoyLedDynamics::new(0.0);

    dynamics.update(config, running, 1.0);
    dynamics.update(off, running, 1.01);
    let faded_out = dynamics.headlights();
    assert!(faded_out.0 > -1.0);
    dynamics.update(off, running, 2.0);

    assert_eq!(dynamics.headlights(), faded_out);

    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        ..Default::default()
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, off, 0.0);
    assert!(!renderer.update(off, ride_only(running), 2.0,));
}

#[test]
fn disabled_front_stays_dark_while_lifted_like_refloat() {
    let mut config = white_led_config(0);
    config.lifted.lights_off = true;
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        front: strip_first(1),
        ..Default::default()
    };
    let frame = |run_state| {
        ride_only(super::FloatOutBoyLedUpdate {
            run_state,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees: 61.0,
            distance: 0.0,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: true,
        })
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    for tick in 1..=12 {
        renderer.update(
            config,
            frame(crate::FloatOutBoyRunState::Ready),
            f32::from(u16::try_from(tick).unwrap_or_default()) / 30.0,
        );
    }
    renderer.update(
        config,
        frame(crate::FloatOutBoyRunState::Disabled),
        13.0 / 30.0,
    );
    renderer.update(
        config,
        frame(crate::FloatOutBoyRunState::Disabled),
        14.0 / 30.0,
    );

    assert_eq!(
        renderer.front.physical_pixel(0).map(|pixel| pixel.channels),
        Some([0; 4])
    );
}

#[test]
fn first_ready_resets_animation_and_idle_epochs_like_refloat() {
    let config = white_led_config(1);
    let hardware = crate::leds::FloatOutBoyHardwareLedsConfig {
        mode: crate::leds::FloatOutBoyLedMode::Internal,
        ..Default::default()
    };
    let frame = |run_state| {
        ride_only(super::FloatOutBoyLedUpdate {
            run_state,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction: super::FloatOutBoyLedTravelDirection::Normal,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees: 0.0,
            distance: 0.0,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: true,
        })
    };
    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);

    renderer.update(config, frame(crate::FloatOutBoyRunState::Startup), 100.0);
    renderer.update(config, frame(crate::FloatOutBoyRunState::Ready), 100.25);

    assert_eq!(
        (
            renderer.animation_start.as_seconds(),
            renderer.status_dynamics.idle_time.as_seconds(),
            renderer.status_dynamics.idle_blend.as_ratio(),
        ),
        (100.25, 100.25, 0.0)
    );
}

#[test]
#[expect(
    clippy::too_many_lines,
    reason = "one sequential trace verifies the coupled Refloat state-machine boundaries"
)]
fn led_dynamics_match_refloat_rate_hysteresis_and_mode_gates() {
    let mut current_time = 0.0_f32;
    macro_rules! update {
        ($state:expr, $config:expr, $run:expr, $mode:expr, $travel:expr, $footpad:expr, $pitch:expr, $distance:expr $(,)?) => {{
            current_time += 1.0 / 30.0;
            $state.update(
                $config,
                super::FloatOutBoyLedUpdate {
                    run_state: $run,
                    mode: $mode,
                    travel_direction: $travel,
                    footpad: $footpad,
                    pitch_degrees: $pitch,
                    distance: $distance,
                    battery_level: 0.0,
                    duty_cycle: 0.0,
                    motor_current_saturation: 0.0,
                    battery_current_saturation: 0.0,
                    moving: true,
                },
                current_time,
            )
        }};
    }
    let bar = bar_solid(FloatOutBoyLedColor::WhiteRgb);
    let status = super::FloatOutBoyStatusBarConfig {
        brightness_headlights_off: Ratio::from_ratio_const(0.5),
        ..Default::default()
    };
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    };
    let mut dynamics = super::FloatOutBoyLedDynamics::new(0.0);

    let normal = super::FloatOutBoyLedTravelDirection::Normal;
    let reversed = super::FloatOutBoyLedTravelDirection::Reversed;

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Startup,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Left,
        70.0,
        0.0,
    );
    assert_f32_eq!(dynamics.on_off_fade().as_ratio(), 0.0);
    assert!(!dynamics.is_board_upright());

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Left,
        61.0,
        0.0,
    );
    assert_f32_eq!(dynamics.on_off_fade().as_ratio(), 0.1);
    assert_f32_eq!(dynamics.sensor_fades().0.as_ratio(), 1.0 / 3.0);
    assert!(dynamics.is_board_upright());

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        50.0,
        0.0,
    );
    assert!(dynamics.is_board_upright());
    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        49.0,
        0.0,
    );
    assert!(!dynamics.is_board_upright());

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Both,
        -1.0,
        0.0,
    );
    assert_eq!(dynamics.direction(), (-1.0, false));
    assert_f32_eq!(dynamics.sensor_fades().0.as_ratio(), 0.0);
    assert_eq!(dynamics.headlights(), (-1.0, false, true));

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        0.0,
    );
    assert!(dynamics.headlights().0 > -1.0);
    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Ready,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        0.0,
    );
    assert_eq!(dynamics.headlights(), (-1.0, false, false));

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        0.0,
    );
    for _ in 0..31 {
        update!(
            dynamics,
            config,
            crate::FloatOutBoyRunState::Running,
            crate::FloatOutBoyMode::Normal,
            normal,
            crate::FloatOutBoyFootpadState::None,
            -1.0,
            0.0,
        );
    }
    assert_eq!(dynamics.headlights(), (1.0, true, false));

    update!(
        dynamics,
        config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        reversed,
        crate::FloatOutBoyFootpadState::None,
        -1.0,
        1.0,
    );
    assert_eq!(dynamics.direction(), (-1.0, false));

    let mut showing_config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights: bar,
        taillights: bar,
        front: bar,
        rear: bar,
        status,
        status_idle: bar,
        ..Default::default()
    };
    showing_config.status.show_sensors_while_running = true;
    let mut showing_dynamics = super::FloatOutBoyLedDynamics::new(0.0);
    update!(
        showing_dynamics,
        showing_config,
        crate::FloatOutBoyRunState::Running,
        crate::FloatOutBoyMode::Normal,
        normal,
        crate::FloatOutBoyFootpadState::Both,
        0.0,
        0.0,
    );
    assert_eq!(
        showing_dynamics.sensor_fades(),
        (Ratio::from_ratio_const(0.0), Ratio::from_ratio_const(0.0))
    );
}

#[test]
fn ready_to_running_headlights_off_uses_accumulated_travel_and_reversed_polarity_on_flip() {
    let mut config = white_led_config(0);
    config.headlights_on = false;

    let frame =
        |run_state, travel_direction, pitch_degrees, distance| super::FloatOutBoyLedUpdate {
            run_state,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees,
            distance,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: true,
        };

    // Distance accumulated while Ready stays relative to `split_distance` once Running starts
    // with headlights off (no headlight transition resets `split_distance`).
    let mut upright = super::FloatOutBoyLedDynamics::new(0.0);
    upright.update(
        config,
        frame(
            crate::FloatOutBoyRunState::Ready,
            super::FloatOutBoyLedTravelDirection::Normal,
            -1.0,
            0.75,
        ),
        1.0,
    );
    upright.update(
        config,
        frame(
            crate::FloatOutBoyRunState::Running,
            super::FloatOutBoyLedTravelDirection::Normal,
            -1.0,
            0.75,
        ),
        2.0,
    );
    // Initial pitch < 0 seeds direction_split = -1.0; +0.75 m delta adds +1.5 -> +0.5.
    assert_f32_eq!(upright.direction().0, 0.5);

    // Flipping polarity while deferred in Ready negates the accumulated distance on entry.
    let mut flipped = super::FloatOutBoyLedDynamics::new(0.0);
    flipped.update(
        config,
        frame(
            crate::FloatOutBoyRunState::Ready,
            super::FloatOutBoyLedTravelDirection::Normal,
            1.0,
            0.75,
        ),
        1.0,
    );
    flipped.update(
        config,
        frame(
            crate::FloatOutBoyRunState::Running,
            super::FloatOutBoyLedTravelDirection::Reversed,
            1.0,
            0.75,
        ),
        2.0,
    );
    // Initial pitch > 0 seeds direction_split = +1.0; reversed +0.75 m subtracts 1.5 -> -0.5.
    assert_f32_eq!(flipped.direction().0, -0.5);
}

#[test]
fn knight_rider_keeps_pixels_behind_tail_at_backlight_across_strip_lengths() {
    for count in [6_u8, 10, 16, 24] {
        let strip_config = super::FloatOutBoyLedStripConfig {
            order: super::FloatOutBoyLedStripOrder::First,
            count,
            color_order: super::FloatOutBoyLedColorOrder::Rgb,
            reverse: false,
        };
        let bar = super::FloatOutBoyLedBarConfig {
            brightness: Ratio::FULL,
            primary_color: super::FloatOutBoyLedColor::Red,
            secondary_color: super::FloatOutBoyLedColor::Black,
            animation_mode: super::FloatOutBoyLedAnimationMode::KnightRider,
            animation_speed: 1.0,
        };
        let mut frame = super::FloatOutBoyLedStripFrame::new(strip_config);
        // At t = 2.0 s, time * 0.7 = 1.4, x1 is near the far right and pixels at index 0 are behind the tail.
        frame.render_bar(bar, Ratio::FULL, 2.0);
        let tail = f32::from((count / 3).saturating_add(1));
        let len_f = f32::from(count);
        let t = 2.0 * 0.7;
        let x1 = len_f * vescpkg_rs::fmod(t, 2.0) - 0.5 * len_f - 1.0;
        let x2 = 1.5 * len_f - len_f * vescpkg_rs::fmod(t - 1.0, 2.0);
        for (i, px) in frame.pixels[..usize::from(count)].iter().enumerate() {
            let idx = f32::from(u8::try_from(i).unwrap_or_default());
            let d1 = x1 - idx;
            let d2 = idx - x2;
            if d1 > tail && d2 > tail {
                // Behind both tails: must be backlight (~0.08 * 255 = 20), never saturated 255.
                assert!(
                    px.channels[0] <= 25,
                    "count={count} pixel={i} behind tail saturated to red={}",
                    px.channels[0]
                );
            }
        }
    }
}

#[test]
fn rainbow_cycle_keeps_advancing_past_25_5_seconds_and_rainbow_roll_wraps_hues() {
    let strip_config = super::FloatOutBoyLedStripConfig {
        order: super::FloatOutBoyLedStripOrder::First,
        count: 8,
        color_order: super::FloatOutBoyLedColorOrder::Rgb,
        reverse: false,
    };
    let cycle_bar = super::FloatOutBoyLedBarConfig {
        brightness: Ratio::FULL,
        primary_color: super::FloatOutBoyLedColor::Red,
        secondary_color: super::FloatOutBoyLedColor::Black,
        animation_mode: super::FloatOutBoyLedAnimationMode::RainbowCycle,
        animation_speed: 1.0,
    };
    let mut at_25_5 = super::FloatOutBoyLedStripFrame::new(strip_config);
    at_25_5.render_bar(cycle_bar, Ratio::FULL, 25.55);
    let mut at_25_8 = super::FloatOutBoyLedStripFrame::new(strip_config);
    at_25_8.render_bar(cycle_bar, Ratio::FULL, 25.85);
    assert_ne!(at_25_5.pixels[0], at_25_8.pixels[0]);

    let roll_bar = super::FloatOutBoyLedBarConfig {
        animation_mode: super::FloatOutBoyLedAnimationMode::RainbowRoll,
        ..cycle_bar
    };
    let mut rolled = super::FloatOutBoyLedStripFrame::new(strip_config);
    rolled.render_bar(roll_bar, Ratio::FULL, 0.5);
    // Pixels past halfway wrap modulo 256 instead of saturating to identical hue 255.
    assert_ne!(rolled.pixels[5], rolled.pixels[7]);
}

#[test]
fn battery_status_colors_low_bar_red_up_to_configured_red_bar_percentage() {
    let config = super::FloatOutBoyLedStripConfig {
        order: super::FloatOutBoyLedStripOrder::First,
        count: 10,
        color_order: super::FloatOutBoyLedColorOrder::Rgb,
        reverse: false,
    };
    let overlay = super::FloatOutBoyLedOverlay {
        brightness: Ratio::FULL,
        blend: Ratio::FULL,
    };

    let mut low = super::FloatOutBoyLedStripFrame::new(config);
    // 20% battery on 10 LEDs -> ceil(2.0) = 2 <= red_count(2) -> RED_BAR_COLOR (0xff, 0x38, 0x28).
    low.render_battery_status(
        Ratio::from_ratio_const(0.20),
        Ratio::from_ratio_const(0.20),
        false,
        super::RenderTimeSeconds::finite_or_zero(0.0),
        overlay,
    );
    assert_eq!(
        low.pixels[0],
        super::FloatOutBoyLedPixel::rgb(0xff, 0x38, 0x28)
    );

    let mut normal = super::FloatOutBoyLedStripFrame::new(config);
    // 30% battery on 10 LEDs -> ceil(3.0) = 3 > red_count(2) -> grey battery color (0x90, 0x90, 0x90).
    normal.render_battery_status(
        Ratio::from_ratio_const(0.30),
        Ratio::from_ratio_const(0.20),
        false,
        super::RenderTimeSeconds::finite_or_zero(0.0),
        overlay,
    );
    assert_eq!(
        normal.pixels[0],
        super::FloatOutBoyLedPixel::rgb(0x90, 0x90, 0x90)
    );
}

#[test]
fn headlights_midflight_cancel_and_paused_direction_transition_keep_blended_frames() {
    let hardware = super::FloatOutBoyHardwareLedsConfig {
        mode: super::FloatOutBoyLedMode::Internal,
        status: super::FloatOutBoyLedStripConfig::default(),
        front: strip_first(2),
        rear: super::FloatOutBoyLedStripConfig {
            order: super::FloatOutBoyLedStripOrder::Second,
            ..strip_first(2)
        },
        ..Default::default()
    };
    let config = super::FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights_transition: super::FloatOutBoyLedTransition::Fade,
        direction_transition: super::FloatOutBoyLedTransition::Fade,
        front: bar_solid(FloatOutBoyLedColor::Blue),
        headlights: bar_solid(FloatOutBoyLedColor::WhiteRgb),
        taillights: bar_solid(FloatOutBoyLedColor::Red),
        ..Default::default()
    };

    let mut renderer = super::FloatOutBoyLedRenderer::new(hardware, config, 0.0);
    let make_input = |run_state, distance| super::FloatOutBoyLedUpdate {
        run_state,
        pitch_degrees: 1.0,
        distance,
        battery_level: 0.8,
        ..Default::default()
    };

    // Ramp on_off_fade to full in Ready.
    for tick in 1_u8..=25 {
        renderer.update(
            config,
            make_input(crate::FloatOutBoyRunState::Ready, 0.0),
            f32::from(tick) * 0.03,
        );
    }
    // Start headlights transition on in Running at t=1.0, advance halfway to t=1.5.
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0),
        1.0,
    );
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0),
        1.5,
    );
    let halfway_red = renderer.front.pixels[0].channels[0];
    assert!(
        halfway_red > 50,
        "expected blended white/blue, got {halfway_red}"
    );

    // Cancel mid-flight (drop back to Ready at t=1.6): split retreats smoothly, still blended.
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Ready, 0.0),
        1.6,
    );
    let retreating_red = renderer.front.pixels[0].channels[0];
    assert!(
        retreating_red > 20 && retreating_red < halfway_red,
        "mid-flight cancel should smoothly reverse (halfway={halfway_red}, retreating={retreating_red})"
    );

    // Complete headlights transition on, then move backward 0.5 m to reach direction split 0.0,
    // then stop moving: paused frame must stay blended between white and red!
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0),
        3.0,
    );
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Running, 0.0),
        4.5,
    );
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Running, -0.5),
        4.6,
    );
    let mid_dir_pixel = renderer.front.pixels[0];
    renderer.update(
        config,
        make_input(crate::FloatOutBoyRunState::Running, -0.5),
        4.7,
    );
    assert_eq!(
        renderer.front.pixels[0], mid_dir_pixel,
        "paused mid-split direction transition must stay blended instead of snapping"
    );
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use proptest::prelude::{
        Just, ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, prop_oneof, proptest,
    };
    use vescpkg_rs::Ratio;

    use super::super::{
        FloatOutBoyHardwareLedsConfig, FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig,
        FloatOutBoyLedColor, FloatOutBoyLedColorOrder, FloatOutBoyLedMode, FloatOutBoyLedPin,
        FloatOutBoyLedPinConfig, FloatOutBoyLedRenderer, FloatOutBoyLedStripConfig,
        FloatOutBoyLedStripFrame, FloatOutBoyLedStripOrder, FloatOutBoyLedTransition,
        FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
        FloatOutBoyLiftedLedsConfig, FloatOutBoyStatusBarConfig, MAX_LED_STRIP_PIXELS,
        MAX_LED_STRIP_PIXELS_U8, map_strip_index,
    };

    fn arb_led_mode() -> impl Strategy<Value = FloatOutBoyLedMode> {
        (0_u8..=3)
            .prop_map(|id| FloatOutBoyLedMode::try_from(id).unwrap_or(FloatOutBoyLedMode::Off))
    }

    fn arb_strip_order() -> impl Strategy<Value = FloatOutBoyLedStripOrder> {
        (0_u8..=3).prop_map(|id| {
            FloatOutBoyLedStripOrder::try_from(id).unwrap_or(FloatOutBoyLedStripOrder::None)
        })
    }

    fn arb_color_order() -> impl Strategy<Value = FloatOutBoyLedColorOrder> {
        (0_u8..=3).prop_map(|id| {
            FloatOutBoyLedColorOrder::try_from(id).unwrap_or(FloatOutBoyLedColorOrder::Grb)
        })
    }

    fn arb_color() -> impl Strategy<Value = FloatOutBoyLedColor> {
        (0_u8..=31)
            .prop_map(|id| FloatOutBoyLedColor::try_from(id).unwrap_or(FloatOutBoyLedColor::Black))
    }

    fn arb_animation_mode() -> impl Strategy<Value = FloatOutBoyLedAnimationMode> {
        (0_u8..=8).prop_map(|id| {
            FloatOutBoyLedAnimationMode::try_from(id).unwrap_or(FloatOutBoyLedAnimationMode::Solid)
        })
    }

    fn arb_transition() -> impl Strategy<Value = FloatOutBoyLedTransition> {
        (0_u8..=3).prop_map(|id| {
            FloatOutBoyLedTransition::try_from(id).unwrap_or(FloatOutBoyLedTransition::Fade)
        })
    }

    fn arb_run_state() -> impl Strategy<Value = crate::FloatOutBoyRunState> {
        prop_oneof![
            Just(crate::FloatOutBoyRunState::Disabled),
            Just(crate::FloatOutBoyRunState::Startup),
            Just(crate::FloatOutBoyRunState::Ready),
            Just(crate::FloatOutBoyRunState::Running),
        ]
    }

    fn arb_package_mode() -> impl Strategy<Value = crate::FloatOutBoyMode> {
        prop_oneof![
            Just(crate::FloatOutBoyMode::Normal),
            Just(crate::FloatOutBoyMode::HandTest),
            Just(crate::FloatOutBoyMode::Flywheel),
        ]
    }

    fn arb_footpad_state() -> impl Strategy<Value = crate::FloatOutBoyFootpadState> {
        prop_oneof![
            Just(crate::FloatOutBoyFootpadState::None),
            Just(crate::FloatOutBoyFootpadState::Left),
            Just(crate::FloatOutBoyFootpadState::Right),
            Just(crate::FloatOutBoyFootpadState::Both),
        ]
    }

    fn arb_travel_direction() -> impl Strategy<Value = FloatOutBoyLedTravelDirection> {
        prop_oneof![
            Just(FloatOutBoyLedTravelDirection::Normal),
            Just(FloatOutBoyLedTravelDirection::Reversed),
        ]
    }

    fn arb_strip_config() -> impl Strategy<Value = FloatOutBoyLedStripConfig> {
        (
            arb_strip_order(),
            any::<u8>(),
            arb_color_order(),
            any::<bool>(),
        )
            .prop_map(
                |(order, count, color_order, reverse)| FloatOutBoyLedStripConfig {
                    order,
                    count,
                    color_order,
                    reverse,
                },
            )
    }

    fn arb_bar_config() -> impl Strategy<Value = FloatOutBoyLedBarConfig> {
        (
            any::<f32>(),
            arb_color(),
            arb_color(),
            arb_animation_mode(),
            any::<f32>(),
        )
            .prop_map(
                |(brightness, primary_color, secondary_color, animation_mode, animation_speed)| {
                    FloatOutBoyLedBarConfig {
                        brightness: Ratio::clamped(brightness),
                        primary_color,
                        secondary_color,
                        animation_mode,
                        animation_speed,
                    }
                },
            )
    }

    fn arb_leds_config() -> impl Strategy<Value = FloatOutBoyLedsConfig> {
        (
            (
                any::<bool>(),
                any::<bool>(),
                arb_transition(),
                arb_transition(),
                any::<bool>(),
                any::<bool>(),
            ),
            (
                arb_bar_config(),
                arb_bar_config(),
                arb_bar_config(),
                arb_bar_config(),
                arb_bar_config(),
            ),
            (
                any::<u16>(),
                any::<f32>(),
                any::<f32>(),
                any::<bool>(),
                any::<f32>(),
                any::<f32>(),
            ),
        )
            .prop_map(|(flags, bars, status)| FloatOutBoyLedsConfig {
                on: flags.0,
                headlights_on: flags.1,
                headlights_transition: flags.2,
                direction_transition: flags.3,
                lifted: FloatOutBoyLiftedLedsConfig {
                    lights_off: flags.4,
                    status_on_front: flags.5,
                },
                front: bars.0,
                rear: bars.1,
                headlights: bars.2,
                taillights: bars.3,
                status: FloatOutBoyStatusBarConfig {
                    idle_timeout: status.0,
                    duty_threshold: Ratio::clamped(status.1),
                    red_bar_percentage: Ratio::clamped(status.2),
                    show_sensors_while_running: status.3,
                    brightness_headlights_on: Ratio::clamped(status.4),
                    brightness_headlights_off: Ratio::clamped(status.5),
                },
                status_idle: bars.4,
            })
    }

    fn arb_hardware_config() -> impl Strategy<Value = FloatOutBoyHardwareLedsConfig> {
        (
            arb_led_mode(),
            arb_strip_config(),
            arb_strip_config(),
            arb_strip_config(),
        )
            .prop_map(
                |(mode, status, front, rear)| FloatOutBoyHardwareLedsConfig {
                    mode,
                    pin: FloatOutBoyLedPin::B7,
                    pin_config: FloatOutBoyLedPinConfig::PullupTo5v,
                    status,
                    front,
                    rear,
                },
            )
    }

    fn arb_led_update() -> impl Strategy<Value = FloatOutBoyLedUpdate> {
        (
            (
                arb_run_state(),
                arb_package_mode(),
                arb_travel_direction(),
                arb_footpad_state(),
                any::<bool>(),
            ),
            (
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
                any::<f32>(),
            ),
        )
            .prop_map(|(discrete, telemetry)| FloatOutBoyLedUpdate {
                run_state: discrete.0,
                mode: discrete.1,
                travel_direction: discrete.2,
                footpad: discrete.3,
                pitch_degrees: telemetry.0,
                distance: telemetry.1,
                battery_level: telemetry.2,
                duty_cycle: telemetry.3,
                motor_current_saturation: telemetry.4,
                battery_current_saturation: telemetry.5,
                moving: discrete.4,
            })
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        })]

        #[test]
        fn map_strip_index_is_involution_and_strip_frame_clamps_pixel_count(
            len in 1_usize..=MAX_LED_STRIP_PIXELS,
            raw_index in 0_usize..MAX_LED_STRIP_PIXELS,
            reverse in any::<bool>(),
            strip_cfg in arb_strip_config(),
        ) {
            let index = raw_index % len;
            let mapped = map_strip_index(index, len, reverse);
            prop_assert!(
                mapped < len,
                "mapped index {mapped} must stay inside strip length {len}"
            );
            prop_assert_eq!(
                map_strip_index(mapped, len, reverse),
                index,
                "map_strip_index must be an involution"
            );

            let mut frame = FloatOutBoyLedStripFrame::new(strip_cfg);
            let clamped = usize::from(strip_cfg.count.min(MAX_LED_STRIP_PIXELS_U8));
            prop_assert_eq!(
                frame.pixel_count().as_usize(),
                clamped,
                "pixel_count must clamp raw strip count to MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.pixel_count().as_usize() <= MAX_LED_STRIP_PIXELS,
                "strip pixel count exceeded MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.pixels_mut().len() <= MAX_LED_STRIP_PIXELS,
                "mutable pixel slice exceeded MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.physical_pixel(clamped).is_none(),
                "physical_pixel at effective end {clamped} must be None"
            );
            prop_assert!(
                frame.physical_pixel(MAX_LED_STRIP_PIXELS).is_none(),
                "physical_pixel at MAX_LED_STRIP_PIXELS must be None"
            );
        }

        #[test]
        fn renderer_handles_arbitrary_strips_modes_and_float_telemetry_within_bounds(
            hardware in arb_hardware_config(),
            config in arb_leds_config(),
            first_update in arb_led_update(),
            second_update in arb_led_update(),
            confirm_time in any::<f32>(),
            first_time in any::<f32>(),
            second_time in any::<f32>(),
            trigger_confirm in any::<bool>(),
        ) {
            let mut renderer = FloatOutBoyLedRenderer::new(
                hardware,
                config,
                first_update.distance,
            );
            if trigger_confirm {
                renderer.start_confirmation(confirm_time);
            }
            let _ = renderer.update(config, first_update, first_time);
            let _ = renderer.update(config, second_update, second_time);

            for (name, frame, strip_cfg) in [
                ("status", &mut renderer.status, hardware.status),
                ("front", &mut renderer.front, hardware.front),
                ("rear", &mut renderer.rear, hardware.rear),
            ] {
                let len = frame.pixel_count().as_usize();
                prop_assert!(
                    len <= MAX_LED_STRIP_PIXELS,
                    "{name} strip emitted {len} > MAX_LED_STRIP_PIXELS"
                );
                prop_assert!(
                    frame.pixels_mut().len() <= MAX_LED_STRIP_PIXELS,
                    "{name} pixel buffer exceeded MAX_LED_STRIP_PIXELS"
                );
                prop_assert!(
                    frame.physical_pixel(MAX_LED_STRIP_PIXELS).is_none(),
                    "{name} strip must not expose pixels beyond MAX_LED_STRIP_PIXELS"
                );
                for idx in 0..len {
                    let pixel = frame.physical_pixel(idx);
                    prop_assert!(
                        pixel.is_some(),
                        "{name} strip missing pixel {idx} within length {len}"
                    );
                    if let Some(px) = pixel {
                        let (_, channel_len) = px.physical_channels(strip_cfg.color_order);
                        prop_assert!(
                            (3..=4).contains(&channel_len),
                            "physical channel width must be 3 or 4, got {channel_len}"
                        );
                    }
                }
            }
        }

        #[test]
        fn strip_frame_direct_animations_and_transitions_stay_within_bounds(
            strip_cfg in arb_strip_config(),
            from_bar in arb_bar_config(),
            to_bar in arb_bar_config(),
            transition in arb_transition(),
            seed in any::<u32>(),
            fade_scalar in any::<f32>(),
            time in any::<f32>(),
            progress in any::<f32>(),
        ) {
            let mut frame = FloatOutBoyLedStripFrame::new(strip_cfg);
            let fade = Ratio::clamped(fade_scalar);

            frame.render_bar(from_bar, fade, time);
            frame.render_transition(transition, progress, seed, from_bar, to_bar, fade);
            frame.render_disabled(fade, time);
            frame.render_confirmation(fade, progress);

            let len = frame.pixel_count().as_usize();
            prop_assert!(
                len <= MAX_LED_STRIP_PIXELS,
                "direct strip render emitted {len} > MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.pixels_mut().len() <= MAX_LED_STRIP_PIXELS,
                "direct strip buffer exceeded MAX_LED_STRIP_PIXELS"
            );
            prop_assert!(
                frame.physical_pixel(MAX_LED_STRIP_PIXELS).is_none(),
                "direct strip render must return None at MAX_LED_STRIP_PIXELS"
            );
        }
    }
}
