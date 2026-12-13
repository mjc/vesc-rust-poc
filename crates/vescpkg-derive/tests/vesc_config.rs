//! Integration tests for `#[derive(VescConfig)]` covering sequential and Refloat-offset layouts
//! under Float Out Boy's strict lint policy.

#![no_std]

mod strict_configs {
    #![deny(
        warnings,
        missing_docs,
        clippy::pedantic,
        unsafe_code,
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::panic,
        clippy::unwrap_used
    )]

    use vescpkg_rs::{
        Angle, AngularVelocity, BmsTemperature, ElectricalSpeed, Frequency, MotorCurrent,
        MotorCurrentLimit, Ratio, Rpm, SampleRate, Speed, VescConfig, VescSeconds, Voltage,
        WireByte,
    };

    /// Total Refloat custom-config image size.
    pub const REFLOAT_LEN: usize = 282;
    /// Positive constant scale for compile-time validation tests.
    pub const TEN: f32 = 10.0;

    /// Custom scaled float newtype that does not implement `CustomConfigScaledValue`.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Level(pub f32);

    /// Infallible one-byte enum compatible with `CustomConfigEnumField`.
    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
    pub enum ParkingBrakeMode {
        /// Brake disabled.
        #[default]
        Off,
        /// Gentle brake.
        Low,
        /// Strong brake.
        High,
    }

    impl From<u8> for ParkingBrakeMode {
        fn from(value: u8) -> Self {
            match value {
                1 => Self::Low,
                2 => Self::High,
                _ => Self::Off,
            }
        }
    }

    impl From<ParkingBrakeMode> for u8 {
        fn from(value: ParkingBrakeMode) -> Self {
            match value {
                ParkingBrakeMode::Off => 0,
                ParkingBrakeMode::Low => 1,
                ParkingBrakeMode::High => 2,
            }
        }
    }

    /// Strict `TryFrom<u8>` enum with no `Default` impl.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum StrictMode {
        /// Normal mode.
        Normal,
        /// Sport mode.
        Sport,
    }

    impl From<StrictMode> for u8 {
        fn from(value: StrictMode) -> Self {
            match value {
                StrictMode::Normal => 0,
                StrictMode::Sport => 1,
            }
        }
    }

    impl TryFrom<u8> for StrictMode {
        type Error = u8;

        fn try_from(value: u8) -> Result<Self, Self::Error> {
            match value {
                0 => Ok(Self::Normal),
                1 => Ok(Self::Sport),
                other => Err(other),
            }
        }
    }

    /// New-package sequential config (auto-computed `CONFIG_LEN`, 4-byte signature).
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    #[vesc_config(signature = [0x11, 0x22, 0x33, 0x44])]
    pub struct SequentialConfig {
        /// Enable flag at offset 4.
        pub enabled: bool,
        /// Raw byte at offset 5.
        pub channel: u8,
        /// Signed byte at offset 6.
        pub trim: i8,
        /// Unsigned `u16` at offset 7..9.
        pub max_erpm_raw: u16,
        /// Signed `i16` at offset 9..11.
        pub offset_counts: i16,
        /// Scaled `Angle` (`CustomConfigScaledField<Angle>`) at offset 11..13.
        #[vesc_config(scale = 100.0)]
        pub tilt_limit: Angle,
        /// Scaled raw `f32` via `u16` at offset 13..15.
        #[vesc_config(scale = 10.0, wire = u16)]
        pub cutoff_volts: f32,
        /// Big-endian `u32` at offset 15..19.
        pub serial: u32,
        /// Big-endian `i32` at offset 19..23.
        pub home_pos: i32,
        /// Big-endian IEEE-754 `f32` at offset 23..27.
        pub gain: f32,
        /// Fixed byte array at offset 27..31.
        pub label: [u8; 4],
        /// Strict `TryFrom<u8>` enum without `Default` at offset 31.
        #[vesc_config(wire = u8)]
        pub mode: StrictMode,
    }

    /// Refloat / Float Out Boy-style sparse explicit-offset config image (282 B + signature).
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    #[vesc_config(
        len = REFLOAT_LEN,
        signature = [0x19, 0x1a, 0x6c, 0x1b],
        view = RefloatSampleView,
        editor = RefloatSampleEditor,
        image = RefloatSampleImage
    )]
    pub struct RefloatSampleConfig {
        /// Scaled `Angle` at Refloat offset 64.
        #[vesc_config(offset = 64, scale = 100.0)]
        pub duty_pushback_angle: Angle,
        /// Scaled `AngularVelocity` at Refloat offset 66.
        #[vesc_config(offset = 66, scale = 100.0)]
        pub duty_pushback_speed: AngularVelocity,
        /// Scaled `Ratio` at Refloat offset 68.
        #[vesc_config(offset = 68, scale = 1000.0)]
        pub duty_pushback_threshold: Ratio,
        /// Flag at Refloat offset 70.
        #[vesc_config(offset = 70)]
        pub duty_beep_enabled: bool,
        /// Unsigned-u16 mV voltage field at Refloat offset 44.
        #[vesc_config(offset = 44, voltage, const_name = ADC1_FIELD)]
        pub adc1_voltage: Voltage,
        /// Unsigned-u16 ms duration field at Refloat offset 49.
        #[vesc_config(offset = 49, duration)]
        pub pitch_delay: VescSeconds,
        /// Unsigned-u16 ERPM field at Refloat offset 57.
        #[vesc_config(offset = 57, erpm)]
        pub adc_half_erpm: ElectricalSpeed,
        /// Infallible 1-byte enum at Refloat offset 118.
        #[vesc_config(offset = 118, enum_byte)]
        pub parking_brake_mode: ParkingBrakeMode,
        /// Scaled `Frequency` at Refloat offset 170.
        #[vesc_config(offset = 170, scale = 100.0, const_name = ATR_FILTER_FIELD)]
        pub motor_current_filter_frequency: Frequency,
        /// Raw `WireByte` at Refloat offset 114.
        #[vesc_config(offset = 114)]
        pub click_current: WireByte,
        /// Flag at Refloat offset 281 (final byte of 282-byte image).
        #[vesc_config(offset = 281)]
        pub is_default: bool,
    }

    /// Refloat-style view with one-way `map` fields (like `speed_pushback_threshold` & `ki_limit`).
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    #[vesc_config(len = REFLOAT_LEN, view = RefloatMappedView)]
    pub struct RefloatMappedFields {
        /// One-way mapped `WireByte` -> `Speed` at offset 83.
        #[vesc_config(
            offset = 83,
            wire_byte,
            map = |value: WireByte| value.scaled(1.0, 0.0, Speed::from_kilometers_per_hour)
        )]
        pub speed_pushback_threshold: Speed,
        /// One-way mapped `CustomConfigScaledField<MotorCurrent>` -> `MotorCurrentLimit` at offset 121.
        #[vesc_config(
            offset = 121,
            scale = 10.0,
            raw = MotorCurrent,
            map = |value: MotorCurrent| MotorCurrentLimit::new(value.current())
        )]
        pub ki_limit: MotorCurrentLimit,
        /// One-way mapped `CustomConfigElectricalSpeedField` -> `Rpm` at offset 153.
        #[vesc_config(offset = 153, erpm, map = ElectricalSpeed::rpm)]
        pub turn_tilt_erpm_boost_end: Rpm,
        /// Writable flag alongside read-only mapped fields.
        #[vesc_config(offset = 249)]
        pub disabled: bool,
    }

    /// Signature-less sequential config with `sample_rate`, bidirectional `read`/`write`,
    /// `try_read`, and scaled `i32`/`u8` fields.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    pub struct SignaturelessCustomConfig {
        /// Unsigned `u16` sample rate at offset 0..2.
        #[vesc_config(sample_rate)]
        pub loop_rate: SampleRate,
        /// Bidirectional `wire_byte` with `read` + `write` at offset 2.
        #[vesc_config(
            wire_byte,
            read = |value: WireByte| value.scaled(1.0, 0.0, Speed::from_kilometers_per_hour),
            write = |speed: Speed| WireByte::new(
                vescpkg_rs::__wire_support::saturating_round_f32_to_u8(speed.as_kilometers_per_hour())
            )
        )]
        pub speed_limit: Speed,
        /// Scaled `i32` at offset 3..7.
        #[vesc_config(scale = 100.0, wire = i32)]
        pub calibration_offset: f32,
        /// Fallible `try_read` + `write` on `u8` at offset 7.
        #[vesc_config(
            wire = u8,
            try_read = StrictMode::try_from,
            write = u8::from
        )]
        pub strict_mode: StrictMode,
    }

    /// Signature-less config exercising offset 0, `offset = Self::START`, positive constant
    /// `scale = TEN`, and raw `f32` `scale + read + write` on a custom `Level(f32)` type.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    pub struct SymbolicAndCustomScaledConfig {
        /// Explicit field at byte offset 0 in a signature-less layout.
        #[vesc_config(offset = 0)]
        pub header_byte: u8,
        /// Scaled `Angle` placed at `Self::START` with constant `scale = TEN`.
        #[vesc_config(offset = Self::START, scale = TEN)]
        pub angle: Angle,
        /// Custom `Level(f32)` using raw `i16` `scale + read + write` without `CustomConfigScaledValue`.
        #[vesc_config(scale = 10.0, read = Level, write = |v: Level| v.0)]
        pub level: Level,
        /// Plain `f32` scaled by constant `TEN` placed implicitly after `level`.
        #[vesc_config(scale = TEN)]
        pub raw_level: f32,
    }

    impl SymbolicAndCustomScaledConfig {
        /// Symbolic byte offset referenced via `offset = Self::START`.
        pub const START: usize = 4;
    }

    /// Trait codecs use their symbolic widths and generated typed descriptors.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    pub struct TraitCodecConfig {
        /// Electrical speed codec.
        pub erpm: ElectricalSpeed,
        /// Duration codec.
        pub duration: VescSeconds,
        /// Voltage codec.
        pub voltage: Voltage,
        /// Sample rate codec.
        pub sample_rate: SampleRate,
        /// Signed byte BMS temperature codec.
        pub temperature: BmsTemperature,
        /// Signed integer codec.
        pub signed: i16,
        /// Floating point codec.
        pub floating: f32,
    }

    /// A scale expression may refer to an associated constant on its config.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    pub struct AssociatedScaleConfig {
        /// Scaled field whose scale comes from the config type.
        #[vesc_config(scale = Self::SCALE)]
        pub angle: Angle,
    }

    impl AssociatedScaleConfig {
        /// Scale used for the encoded angle.
        pub const SCALE: f32 = 100.0;
    }

    /// First nested image section.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    #[vesc_config(len = 16, signature = [1, 2, 3, 4])]
    pub struct NestedSectionA {
        /// Section A payload.
        #[vesc_config(offset = 4)]
        pub a: u16,
    }

    /// Second nested image section.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    #[vesc_config(len = 16, signature = [1, 2, 3, 4])]
    pub struct NestedSectionB {
        /// Section B payload.
        #[vesc_config(offset = 8)]
        pub b: u8,
    }

    /// Root config whose sections share one serialized image.
    #[derive(Debug, Clone, Copy, PartialEq, VescConfig)]
    #[vesc_config(len = 16, signature = [1, 2, 3, 4], image = NestedRootImage)]
    pub struct NestedRoot {
        /// First nested section.
        #[vesc_config(section)]
        pub section_a: NestedSectionA,
        /// Second nested section.
        #[vesc_config(section)]
        pub section_b: NestedSectionB,
    }

    /// Config exercising out-of-order explicit offsets (`a` at 8, `b` at 7) followed by implicit `c`
    /// placed at the high-water mark (offset 10) without overlapping `a`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescConfig)]
    pub struct OutOfOrderExplicitThenImplicit {
        /// Explicit `u16` at bytes `8..10`.
        #[vesc_config(offset = 8)]
        pub a: u16,
        /// Earlier explicit `u8` at byte `7`.
        #[vesc_config(offset = 7)]
        pub b: u8,
        /// Implicit `u8` placed at byte `10`.
        pub c: u8,
    }
}

use strict_configs::{
    AssociatedScaleConfig, Level, NestedRoot, NestedRootImage, NestedSectionA, NestedSectionB,
    OutOfOrderExplicitThenImplicit, ParkingBrakeMode, REFLOAT_LEN, RefloatMappedFields,
    RefloatMappedView, RefloatSampleConfig, RefloatSampleImage, RefloatSampleView,
    SequentialConfig, SignaturelessCustomConfig, StrictMode, SymbolicAndCustomScaledConfig,
    TraitCodecConfig,
};
use vescpkg_rs::{
    Angle, AngularVelocity, CustomConfigImage, ElectricalSpeed, Frequency, MotorCurrent, Ratio,
    SampleRate, Speed, VescSeconds, Voltage, WireByte,
};

#[test]
fn sequential_config_round_trips_struct_view_and_editor() {
    assert_eq!(SequentialConfig::CONFIG_LEN, 32);
    assert_eq!(SequentialConfig::SIGNATURE, [0x11, 0x22, 0x33, 0x44]);

    let cfg = SequentialConfig {
        enabled: true,
        channel: 7,
        trim: -12,
        max_erpm_raw: 15_000,
        offset_counts: -321,
        tilt_limit: Angle::from_degrees(12.5),
        cutoff_volts: 42.3,
        serial: 0x0102_0304,
        home_pos: -500_000,
        gain: 1.75,
        label: *b"ABCD",
        mode: StrictMode::Sport,
    };

    let mut image = cfg.to_image().expect("to_image");
    assert_eq!(&image.as_bytes()[..4], &[0x11, 0x22, 0x33, 0x44]);

    let mut wire = [0xff_u8; SequentialConfig::CONFIG_LEN];
    assert_eq!(cfg.encode(&mut wire), Some(SequentialConfig::CONFIG_LEN));
    assert_eq!(&wire, image.as_bytes());

    let decoded = SequentialConfig::from_serialized(&wire).expect("from_serialized");
    assert_eq!(decoded.enabled, cfg.enabled);
    assert_eq!(decoded.channel, cfg.channel);
    assert_eq!(decoded.trim, cfg.trim);
    assert_eq!(decoded.max_erpm_raw, cfg.max_erpm_raw);
    assert_eq!(decoded.offset_counts, cfg.offset_counts);
    assert!((decoded.tilt_limit.as_degrees() - 12.5).abs() < 1e-4);
    assert!((decoded.cutoff_volts - 42.3).abs() < 1e-4);
    assert_eq!(decoded.serial, cfg.serial);
    assert_eq!(decoded.home_pos, cfg.home_pos);
    assert_eq!(decoded.gain.to_bits(), cfg.gain.to_bits());
    assert_eq!(decoded.label, *b"ABCD");
    assert_eq!(decoded.mode, StrictMode::Sport);

    // Zero-copy view
    let view = SequentialConfig::view(&image);
    assert!(view.enabled());
    assert_eq!(view.channel(), 7);
    assert_eq!(view.trim(), -12);
    assert_eq!(view.max_erpm_raw(), 15_000);
    assert_eq!(view.offset_counts(), -321);
    assert!((view.tilt_limit().as_degrees() - 12.5).abs() < 1e-4);
    assert!((view.cutoff_volts() - 42.3).abs() < 1e-4);
    assert_eq!(view.serial(), 0x0102_0304);
    assert_eq!(view.home_pos(), -500_000);
    assert_eq!(view.gain().to_bits(), 1.75_f32.to_bits());
    assert_eq!(view.label(), *b"ABCD");
    assert_eq!(view.mode(), Some(StrictMode::Sport));

    // In-place editor mutation
    {
        let mut editor = SequentialConfig::edit(&mut image);
        assert!(editor.set_enabled(false));
        assert!(editor.set_serial(0x89ab_cdef));
        assert!(editor.set_label(*b"WXYZ"));
        assert!(editor.set_mode(StrictMode::Normal));
    }
    let view = SequentialConfig::view(&image);
    assert!(!view.enabled());
    assert_eq!(view.serial(), 0x89ab_cdef);
    assert_eq!(view.label(), *b"WXYZ");
    assert_eq!(view.mode(), Some(StrictMode::Normal));

    // Bad signature rejected
    let mut bad_sig = wire;
    bad_sig[0] = 0x00;
    assert_eq!(SequentialConfig::from_serialized(&bad_sig), None);

    // Invalid strict enum byte rejected
    let mut bad_mode = wire;
    bad_mode[31] = 77;
    assert_eq!(SequentialConfig::from_serialized(&bad_mode), None);
}

#[test]
fn trait_codec_fields_round_trip_through_image_view_and_editor() {
    let cfg = TraitCodecConfig {
        erpm: ElectricalSpeed::from_revolutions_per_minute(1200.0),
        duration: VescSeconds::from_seconds(0.25),
        voltage: Voltage::from_volts(2.15),
        sample_rate: SampleRate::from_hertz(500.0),
        temperature: vescpkg_rs::BmsTemperature::from_degrees_celsius(-12),
        signed: -321,
        floating: 1.75,
    };
    let mut image = cfg.to_image().expect("encode trait codecs");
    let view = TraitCodecConfig::view(&image);
    assert!((view.erpm().as_revolutions_per_minute() - 1200.0).abs() < 1e-4);
    assert!((view.duration().as_seconds() - 0.25).abs() < 1e-4);
    assert!((view.voltage().as_volts() - 2.15).abs() < 1e-4);
    assert!((view.sample_rate().as_hertz() - 500.0).abs() < 1e-4);
    assert_eq!(view.temperature(), cfg.temperature);
    assert_eq!(view.signed(), -321);
    assert!((view.floating() - 1.75).abs() < 1e-6);

    let decoded = TraitCodecConfig::decode_from_image(&image).expect("decode trait codecs");
    assert_eq!(decoded, cfg);

    {
        let mut editor = TraitCodecConfig::edit(&mut image);
        assert!(editor.set_signed(222));
        assert!(editor.set_floating(2.5));
        assert!(editor.set_temperature(vescpkg_rs::BmsTemperature::from_degrees_celsius(7)));
    }
    let view = TraitCodecConfig::view(&image);
    assert_eq!(view.signed(), 222);
    assert!((view.floating() - 2.5).abs() < 1e-6);
    assert_eq!(view.temperature().to_config_byte(), 7);
}

#[test]
fn associated_scale_expression_is_supported() {
    let cfg = AssociatedScaleConfig {
        angle: Angle::from_degrees(12.5),
    };
    let image = cfg.to_image().expect("encode associated scale");
    let view = AssociatedScaleConfig::view(&image);
    assert!((view.angle().as_degrees() - 12.5).abs() < 1e-4);
}

#[test]
fn nested_sections_share_image_and_encode_decode() {
    let cfg = NestedRoot {
        section_a: NestedSectionA { a: 0x1234 },
        section_b: NestedSectionB { b: 0x56 },
    };
    let image = cfg.to_image().expect("encode nested sections");
    let typed_image = NestedRootImage::from_image(image);
    assert_eq!(typed_image.section_a().a(), 0x1234);
    assert_eq!(typed_image.section_b().b(), 0x56);

    let view = NestedRoot::view(&image);
    assert_eq!(view.section_a().a(), 0x1234);
    assert_eq!(view.section_b().b(), 0x56);

    let decoded = NestedRoot::decode_from_image(&image).expect("decode sections");
    assert_eq!(decoded, cfg);

    let replacement = NestedRoot {
        section_a: NestedSectionA { a: 0xabcd },
        section_b: NestedSectionB { b: 0xef },
    };
    let mut edited = image;
    assert!(replacement.encode_to_image(&mut edited));
    assert_eq!(NestedSectionA::view(&edited).a(), 0xabcd);
    assert_eq!(NestedSectionB::view(&edited).b(), 0xef);
}

#[test]
fn refloat_explicit_offset_config_round_trips_and_preserves_gaps() {
    assert_eq!(RefloatSampleConfig::CONFIG_LEN, REFLOAT_LEN);
    assert_eq!(RefloatSampleConfig::SIGNATURE, [0x19, 0x1a, 0x6c, 0x1b]);

    let cfg = RefloatSampleConfig {
        duty_pushback_angle: Angle::from_degrees(6.25),
        duty_pushback_speed: AngularVelocity::from_degrees_per_second(3.5),
        duty_pushback_threshold: Ratio::from_ratio(0.85).expect("ratio"),
        duty_beep_enabled: true,
        adc1_voltage: Voltage::from_volts(2.15),
        pitch_delay: VescSeconds::from_seconds(0.25),
        adc_half_erpm: ElectricalSpeed::from_revolutions_per_minute(1200.0),
        parking_brake_mode: ParkingBrakeMode::High,
        motor_current_filter_frequency: Frequency::from_hertz(45.5),
        click_current: WireByte::new(18),
        is_default: true,
    };

    // Start with a sentinel pattern in untouched gap bytes to prove `encode_to_image` preserves them.
    let mut raw = [0x5a_u8; REFLOAT_LEN];
    raw[..4].copy_from_slice(&RefloatSampleConfig::SIGNATURE);
    let mut image = CustomConfigImage::from_raw_bytes(raw);
    assert!(cfg.encode_to_image(&mut image));

    // Untouched gap byte preserved!
    assert_eq!(image.as_bytes()[10], 0x5a);
    // Explicit Refloat offsets written at exact positions!
    assert_eq!(&image.as_bytes()[64..66], &(625_i16).to_be_bytes());
    assert_eq!(&image.as_bytes()[66..68], &(350_i16).to_be_bytes());
    assert_eq!(&image.as_bytes()[68..70], &(850_i16).to_be_bytes());
    assert_eq!(image.as_bytes()[70], 1);
    assert_eq!(&image.as_bytes()[44..46], &(2150_u16).to_be_bytes());
    assert_eq!(&image.as_bytes()[49..51], &(250_u16).to_be_bytes());
    assert_eq!(&image.as_bytes()[57..59], &(1200_u16).to_be_bytes());
    assert_eq!(image.as_bytes()[118], 2);
    assert_eq!(&image.as_bytes()[170..172], &(4550_i16).to_be_bytes());
    assert_eq!(image.as_bytes()[114], 18);
    assert_eq!(image.as_bytes()[281], 1);

    // Zero-copy view using custom view name & custom descriptor const names
    let view = RefloatSampleView::new(&image);
    assert!((view.duty_pushback_angle().as_degrees() - 6.25).abs() < 1e-4);
    assert!((view.duty_pushback_speed().as_degrees_per_second() - 3.5).abs() < 1e-4);
    assert!((view.duty_pushback_threshold().as_ratio() - 0.85).abs() < 1e-4);
    assert!(view.duty_beep_enabled());
    assert!((view.adc1_voltage().as_volts() - 2.15).abs() < 1e-4);
    assert!((view.pitch_delay().as_seconds() - 0.25).abs() < 1e-4);
    assert!((view.adc_half_erpm().as_revolutions_per_minute() - 1200.0).abs() < 1e-4);
    assert_eq!(view.parking_brake_mode(), ParkingBrakeMode::High);
    assert!((view.motor_current_filter_frequency().as_hertz() - 45.5).abs() < 1e-4);
    assert_eq!(view.click_current(), WireByte::new(18));
    assert!(view.is_default());

    // Owned image wrapper exposes SIGNATURE, descriptors, Deref, and `&self` getters directly.
    let owned = RefloatSampleImage::from_image(image);
    assert_eq!(RefloatSampleImage::CONFIG_LEN, REFLOAT_LEN);
    assert_eq!(RefloatSampleImage::SIGNATURE, [0x19, 0x1a, 0x6c, 0x1b]);
    assert_eq!(owned.as_bytes(), image.as_bytes());
    assert!((owned.duty_pushback_angle().as_degrees() - 6.25).abs() < 1e-4);
    assert_eq!(owned.parking_brake_mode(), ParkingBrakeMode::High);
    assert!((owned.adc1_voltage().as_volts() - 2.15).abs() < 1e-4);
    assert_eq!(
        RefloatSampleImage::ADC1_FIELD.read(&owned),
        Some(Voltage::from_volts(2.15))
    );

    // Descriptor constants are directly usable with `CustomConfigEditor::set`
    {
        let mut raw_editor = image.editor();
        assert!(raw_editor.set(RefloatSampleView::ADC1_FIELD, Voltage::from_volts(1.5)));
        assert!(raw_editor.set(
            RefloatSampleConfig::ATR_FILTER_FIELD,
            Frequency::from_hertz(30.0)
        ));
    }
    let decoded = RefloatSampleConfig::from_serialized(image.as_bytes()).expect("decode refloat");
    assert!((decoded.adc1_voltage.as_volts() - 1.5).abs() < 1e-4);
    assert!((decoded.motor_current_filter_frequency.as_hertz() - 30.0).abs() < 1e-4);
}

#[test]
fn refloat_mapped_view_supports_readonly_maps_and_descriptor_writes() {
    let mut raw = [0_u8; REFLOAT_LEN];
    raw[..4].copy_from_slice(&[0x19, 0x1a, 0x6c, 0x1b]);
    let mut image = CustomConfigImage::from_raw_bytes(raw);

    {
        let mut raw_editor = image.editor();
        assert!(raw_editor.set(
            RefloatMappedView::SPEED_PUSHBACK_THRESHOLD_FIELD,
            WireByte::new(28)
        ));
        assert!(raw_editor.set(
            RefloatMappedView::KI_LIMIT_FIELD,
            MotorCurrent::from_amps(15.5)
        ));
        assert!(raw_editor.set(
            RefloatMappedView::TURN_TILT_ERPM_BOOST_END_FIELD,
            ElectricalSpeed::from_revolutions_per_minute(4500.0)
        ));
    }
    {
        let mut editor = RefloatMappedFields::edit(&mut image);
        assert!(editor.set_disabled(true));
    }

    let view = RefloatMappedView::new(&image);
    assert!((view.speed_pushback_threshold().as_kilometers_per_hour() - 28.0).abs() < 1e-4);
    assert!((view.ki_limit().current().as_amps() - 15.5).abs() < 1e-4);
    assert!((view.turn_tilt_erpm_boost_end().as_revolutions_per_minute() - 4500.0).abs() < 1e-4);
    assert!(view.disabled());

    let decoded = RefloatMappedFields::decode_from_image(&image).expect("decode mapped");
    assert!((decoded.speed_pushback_threshold.as_kilometers_per_hour() - 28.0).abs() < 1e-4);
    assert!((decoded.ki_limit.current().as_amps() - 15.5).abs() < 1e-4);
    assert!(decoded.disabled);
}

#[test]
fn signatureless_config_with_bidirectional_read_write_and_sample_rate() {
    assert_eq!(SignaturelessCustomConfig::CONFIG_LEN, 8);
    let cfg = SignaturelessCustomConfig {
        loop_rate: SampleRate::from_hertz(500.0),
        speed_limit: Speed::from_kilometers_per_hour(32.0),
        calibration_offset: -12.34,
        strict_mode: StrictMode::Sport,
    };

    let image = cfg.to_image().expect("to_image");
    assert_eq!(&image.as_bytes()[0..2], &(500_u16).to_be_bytes());
    assert_eq!(image.as_bytes()[2], 32);
    assert_eq!(&image.as_bytes()[3..7], &(-1234_i32).to_be_bytes());
    assert_eq!(image.as_bytes()[7], 1);

    let view = SignaturelessCustomConfig::view(&image);
    assert!((view.loop_rate().as_hertz() - 500.0).abs() < 1e-4);
    assert!((view.speed_limit().as_kilometers_per_hour() - 32.0).abs() < 1e-4);
    assert!((view.calibration_offset() - (-12.34)).abs() < 1e-4);
    assert_eq!(view.strict_mode(), Some(StrictMode::Sport));

    let decoded =
        SignaturelessCustomConfig::from_serialized(image.as_bytes()).expect("from_serialized");
    assert!((decoded.loop_rate.as_hertz() - 500.0).abs() < 1e-4);
    assert!((decoded.speed_limit.as_kilometers_per_hour() - 32.0).abs() < 1e-4);
    assert!((decoded.calibration_offset - (-12.34)).abs() < 1e-4);
    assert_eq!(decoded.strict_mode, StrictMode::Sport);

    // Invalid strict_mode byte returns None from both view and from_serialized.
    let mut bad = *image.as_bytes();
    bad[7] = 5;
    let bad_image = CustomConfigImage::from_raw_bytes(bad);
    assert_eq!(
        SignaturelessCustomConfig::view(&bad_image).strict_mode(),
        None
    );
    assert_eq!(SignaturelessCustomConfig::from_serialized(&bad), None);
}

#[test]
fn symbolic_self_start_const_scale_custom_level_and_offset_zero() {
    assert_eq!(SymbolicAndCustomScaledConfig::CONFIG_LEN, 10);
    assert_eq!(SymbolicAndCustomScaledConfig::LEVEL_FIELD_OFFSET, 6);
    assert_eq!(SymbolicAndCustomScaledConfig::RAW_LEVEL_FIELD_OFFSET, 8);

    let cfg = SymbolicAndCustomScaledConfig {
        header_byte: 0x42,
        angle: Angle::from_degrees(-12.5),
        level: Level(34.5),
        raw_level: -7.2,
    };

    let mut image = cfg.to_image().expect("to_image");
    assert_eq!(image.as_bytes()[0], 0x42);
    assert_eq!(&image.as_bytes()[4..6], &(-125_i16).to_be_bytes());
    assert_eq!(&image.as_bytes()[6..8], &345_i16.to_be_bytes());
    assert_eq!(&image.as_bytes()[8..10], &(-72_i16).to_be_bytes());

    let view = SymbolicAndCustomScaledConfig::view(&image);
    assert_eq!(view.header_byte(), 0x42);
    assert!((view.angle().as_degrees() - (-12.5)).abs() < 1e-4);
    assert!((view.level().0 - 34.5).abs() < 1e-4);
    assert!((view.raw_level() - (-7.2)).abs() < 1e-4);

    let decoded =
        SymbolicAndCustomScaledConfig::from_serialized(image.as_bytes()).expect("from_serialized");
    assert_eq!(decoded.header_byte, 0x42);
    assert!((decoded.angle.as_degrees() - (-12.5)).abs() < 1e-4);
    assert!((decoded.level.0 - 34.5).abs() < 1e-4);
    assert!((decoded.raw_level - (-7.2)).abs() < 1e-4);

    {
        let mut editor = SymbolicAndCustomScaledConfig::edit(&mut image);
        assert!(editor.set_header_byte(0x99));
        assert!(editor.set_level(Level(-18.3)));
    }
    let updated = SymbolicAndCustomScaledConfig::view(&image);
    assert_eq!(updated.header_byte(), 0x99);
    assert!((updated.level().0 - (-18.3)).abs() < 1e-4);
}

#[test]
fn out_of_order_explicit_offsets_advance_implicit_cursor_without_overlap() {
    assert_eq!(OutOfOrderExplicitThenImplicit::CONFIG_LEN, 11);

    let cfg = OutOfOrderExplicitThenImplicit {
        a: 0x1234,
        b: 0xab,
        c: 0x56,
    };

    let image = cfg.to_image().expect("to_image");
    assert_eq!(image.as_bytes()[7], 0xab);
    assert_eq!(&image.as_bytes()[8..10], &0x1234_u16.to_be_bytes());
    assert_eq!(image.as_bytes()[10], 0x56);

    let view = OutOfOrderExplicitThenImplicit::view(&image);
    assert_eq!(view.a(), 0x1234);
    assert_eq!(view.b(), 0xab);
    assert_eq!(view.c(), 0x56);

    let decoded =
        OutOfOrderExplicitThenImplicit::from_serialized(image.as_bytes()).expect("from_serialized");
    assert_eq!(decoded, cfg);
}
