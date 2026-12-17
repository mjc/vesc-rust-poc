//! Integration tests for `#[derive(VescMessage)]` under Float Out Boy's strict lint policy.

#![no_std]

mod strict_messages {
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

    use vescpkg_rs::{Angle, Ratio, VescMessage, Voltage};

    /// Fixed package ID used in prefix tests.
    pub const PKG_ID: u8 = 101;
    /// Fixed command ID used in prefix tests.
    pub const CMD_ID: u8 = 24;
    /// Fixed array size for const-expression array tests.
    pub const TAG_LEN: usize = 4;
    /// Positive constant scale for compile-time validation tests.
    pub const TEN: f32 = 10.0;

    /// Wire enum for testing `#[vesc_message(wire = u8)]`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    #[repr(u8)]
    pub enum Mode {
        /// Idle mode.
        Idle = 0,
        /// Active balancing mode.
        Running = 1,
        /// Faulted mode.
        Fault = 2,
    }

    impl From<Mode> for u8 {
        fn from(value: Mode) -> Self {
            match value {
                Mode::Idle => 0,
                Mode::Running => 1,
                Mode::Fault => 2,
            }
        }
    }

    impl TryFrom<u8> for Mode {
        type Error = u8;

        fn try_from(value: u8) -> Result<Self, Self::Error> {
            match value {
                0 => Ok(Self::Idle),
                1 => Ok(Self::Running),
                2 => Ok(Self::Fault),
                other => Err(other),
            }
        }
    }

    /// All primitive types plus `[u8; N]` in default big-endian order with a 2-byte prefix.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(prefix = [PKG_ID, CMD_ID])]
    pub struct AllPrimitivesMessage {
        /// Boolean flag (`0 | 1`).
        pub flag: bool,
        /// Unsigned byte.
        pub byte: u8,
        /// Signed byte.
        pub signed_byte: i8,
        /// Unsigned 16-bit integer.
        pub u16_val: u16,
        /// Signed 16-bit integer.
        pub i16_val: i16,
        /// Unsigned 32-bit integer.
        pub u32_val: u32,
        /// Signed 32-bit integer.
        pub i32_val: i32,
        /// IEEE-754 big-endian `f32`.
        pub float_val: f32,
        /// Fixed byte array with literal length.
        pub fixed: [u8; 3],
        /// Fixed byte array with const-expression length.
        pub tag: [u8; TAG_LEN],
    }

    /// Scaled floats and typed unit/enum conversions.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(id = 7)]
    pub struct TelemetryFrame {
        /// Enum encoded as `u8` via `From` / `TryFrom`.
        #[vesc_message(wire = u8)]
        pub mode: Mode,
        /// Plain `f32` scaled into `i16`.
        #[vesc_message(scale = 100.0, wire = i16)]
        pub temp_c: f32,
        /// Plain `f32` scaled into `u16`.
        #[vesc_message(scale = 10.0, wire = u16)]
        pub speed_kmh: f32,
        /// Plain `f32` scaled into `i32`.
        #[vesc_message(scale = 1000.0, wire = i32)]
        pub position_m: f32,
        /// Plain `f32` scaled into `u32`.
        #[vesc_message(scale = 100.0, wire = u32)]
        pub odometer_m: f32,
        /// Offset-scaled `u8` (like Float Out Boy compact setpoints).
        #[vesc_message(scale = 5.0, offset = 128.0, wire = u8)]
        pub compact_setpoint_deg: f32,
        /// Strongly-typed `Voltage` via `CustomConfigScaledValue` automatically.
        #[vesc_message(scale = 10.0, wire = i16)]
        pub voltage: Voltage,
        /// Strongly-typed `Angle` with explicit `encode` / `decode` functions.
        #[vesc_message(scale = 10.0, wire = i16, encode = Angle::as_degrees, decode = Angle::from_degrees)]
        pub pitch: Angle,
        /// Bounded `Ratio` with fallible `try_decode`.
        #[vesc_message(scale = 1000.0, wire = u16, encode = Ratio::as_ratio, try_decode = Ratio::from_ratio)]
        pub duty: Ratio,
    }

    /// Little-endian message with trailing bytes allowed on decode.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
    #[vesc_message(id = 33, endian = "le", allow_trailing)]
    pub struct LittleEndianHeader {
        /// Control flags.
        pub flags: u8,
        /// Bitmask.
        pub mask: u32,
    }

    /// Small `Copy` message (2 bytes) that exercises `clippy::trivially_copy_pass_by_ref`
    /// and partial method usage (`dead_code` on unused methods in a non-public struct).
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
    #[vesc_message(id = 9)]
    struct EncodeOnlySmall {
        code: u8,
    }

    /// Encode the small internal message to confirm partial method usage has no `dead_code` lint.
    #[must_use]
    pub fn encode_small(code: u8) -> [u8; 2] {
        EncodeOnlySmall { code }.to_wire_bytes()
    }

    /// Prefix-only unit struct command.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
    #[vesc_message(prefix = [PKG_ID, 2])]
    pub struct PingCommand;

    /// Empty named struct with a 1-byte id prefix.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
    #[vesc_message(id = 4)]
    pub struct EmptyNamedCommand {}

    /// Custom newtype tested with explicit `wire`, `encode`, and `try_decode` returning `Option`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct BoundedChannel(u8);

    impl BoundedChannel {
        /// Encode channel index to wire byte.
        #[must_use]
        pub const fn as_u8(self) -> u8 {
            self.0
        }

        /// Decode channel index in `0..=3`.
        #[must_use]
        pub const fn from_u8(raw: u8) -> Option<Self> {
            if raw <= 3 { Some(Self(raw)) } else { None }
        }
    }

    /// Message exercising `i8` scaled floats, `Option`-returning `try_decode`, and custom `encode`.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    pub struct CustomCodecAndSaturation {
        /// Channel validated through `Option`-returning `try_decode`.
        #[vesc_message(wire = u8, encode = BoundedChannel::as_u8, try_decode = BoundedChannel::from_u8)]
        pub channel: BoundedChannel,
        /// Signed 8-bit scaled float.
        #[vesc_message(scale = 2.0, wire = i8)]
        pub trim_i8: f32,
        /// Unsigned 8-bit scaled float.
        #[vesc_message(scale = 2.0, wire = u8)]
        pub gain_u8: f32,
        /// Signed 16-bit scaled float.
        #[vesc_message(scale = 10.0, wire = i16)]
        pub val_i16: f32,
        /// Unsigned 16-bit scaled float.
        #[vesc_message(scale = 10.0, wire = u16)]
        pub val_u16: f32,
        /// Signed 32-bit scaled float.
        #[vesc_message(scale = 10.0, wire = i32)]
        pub val_i32: f32,
        /// Unsigned 32-bit scaled float.
        #[vesc_message(scale = 10.0, wire = u32)]
        pub val_u32: f32,
    }

    /// Message exercising a finite negative float offset and a positive constant `scale = TEN`.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(id = 12)]
    pub struct ConstScaleAndNegativeOffset {
        /// Scaled signed value with a constant scale and finite negative offset.
        #[vesc_message(scale = TEN, offset = -12.5, wire = i16)]
        pub bias_value: f32,
        /// Scaled unsigned value with a constant scale.
        #[vesc_message(scale = TEN, wire = u16)]
        pub positive_value: f32,
    }

    /// VESC float32-auto wire representation.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    pub struct AutoFloatMessage {
        /// Float encoded with the VESC compact float32-auto format.
        #[vesc_message(float32_auto)]
        pub value: f32,
    }

    /// Exercises `Self::` references in scaled field attributes.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    pub struct SelfScaleOffset {
        /// Scaled using the associated constants above.
        #[vesc_message(scale = Self::SCALE, offset = Self::OFFSET, wire = i16)]
        pub value: f32,
    }

    impl SelfScaleOffset {
        /// Test scale value.
        pub const SCALE: f32 = 10.0;
        /// Test offset value.
        pub const OFFSET: f32 = 5.0;
    }

    /// Nested payload used by the tagged enum fixture.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
    pub struct NestedPayload {
        /// Payload byte.
        pub code: u8,
        /// Payload word.
        pub count: u16,
    }

    /// Tagged light information commands.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(prefix = [101])]
    pub enum LightInfoCommand {
        /// Light information is disabled.
        #[vesc_message(prefix = [25, 0])]
        LightInfoDisabled,
        /// Light information is enabled with fixed fields.
        #[vesc_message(prefix = [25, 3])]
        LightInfoEnabled {
            /// Brightness channel values.
            brightness: [u8; 3],
            /// Reserved bytes.
            reserved: [u8; 6],
        },
        /// Float payload variant.
        #[vesc_message(id = 29)]
        Level {
            /// Automatic compact float value.
            #[vesc_message(float32_auto)]
            level: f32,
        },
        /// Nested payload variant.
        #[vesc_message(id = 30)]
        Fault(NestedPayload),
    }

    /// Tagged tuple payload whose field codec must be applied through its helper.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(prefix = [102])]
    pub enum ScaledTuple {
        /// Angle encoded as a scaled signed integer.
        #[vesc_message(id = 4)]
        Angle(
            #[vesc_message(scale = 10.0, wire = i16, encode = Angle::as_degrees, decode = Angle::from_degrees)]
             Angle,
        ),
    }
}

use strict_messages::{
    AllPrimitivesMessage, AutoFloatMessage, BoundedChannel, CMD_ID, ConstScaleAndNegativeOffset,
    CustomCodecAndSaturation, EmptyNamedCommand, LightInfoCommand, LittleEndianHeader, Mode,
    NestedPayload, PKG_ID, PingCommand, ScaledTuple, SelfScaleOffset, TelemetryFrame, encode_small,
};
use vescpkg_rs::{Angle, Ratio, Voltage};

#[test]
fn primitives_and_prefix_round_trip_big_endian() {
    assert_eq!(
        AllPrimitivesMessage::WIRE_LEN,
        2 + 1 + 1 + 1 + 2 + 2 + 4 + 4 + 4 + 3 + 4
    );

    let msg = AllPrimitivesMessage {
        flag: true,
        byte: 0xab,
        signed_byte: -42,
        u16_val: 0x1234,
        i16_val: -1234,
        u32_val: 0xdead_beef,
        i32_val: -98_765,
        float_val: 3.25_f32,
        fixed: [1, 2, 3],
        tag: *b"VESC",
    };

    let wire = msg.to_wire_bytes();
    assert_eq!(&wire[..2], &[PKG_ID, CMD_ID]);
    assert_eq!(wire[2], 1);
    assert_eq!(wire[3], 0xab);
    assert_eq!(wire[4], (-42_i8).to_be_bytes()[0]);
    assert_eq!(&wire[5..7], &0x1234_u16.to_be_bytes());
    assert_eq!(&wire[7..9], &(-1234_i16).to_be_bytes());
    assert_eq!(&wire[9..13], &0xdead_beef_u32.to_be_bytes());
    assert_eq!(&wire[13..17], &(-98_765_i32).to_be_bytes());
    assert_eq!(&wire[17..21], &3.25_f32.to_be_bytes());
    assert_eq!(&wire[21..24], &[1, 2, 3]);
    assert_eq!(&wire[24..28], b"VESC");

    let decoded = AllPrimitivesMessage::decode(&wire).expect("decode primitives");
    assert_eq!(decoded, msg);

    // Reject wrong prefix
    let mut bad_prefix = wire;
    bad_prefix[1] = CMD_ID.wrapping_add(1);
    assert_eq!(AllPrimitivesMessage::decode(&bad_prefix), None);

    // Reject invalid bool byte (strict 0 | 1)
    let mut bad_bool = wire;
    bad_bool[2] = 2;
    assert_eq!(AllPrimitivesMessage::decode(&bad_bool), None);

    // Reject short and overlong slices
    assert_eq!(AllPrimitivesMessage::decode(&wire[..wire.len() - 1]), None);
    let mut overlong = [0_u8; AllPrimitivesMessage::WIRE_LEN + 1];
    overlong[..wire.len()].copy_from_slice(&wire);
    assert_eq!(AllPrimitivesMessage::decode(&overlong), None);

    // Encode rejects short output buffer
    let mut short_out = [0_u8; AllPrimitivesMessage::WIRE_LEN - 1];
    assert_eq!(msg.encode(&mut short_out), None);
}

#[test]
fn scaled_floats_wire_enums_and_units_round_trip() {
    assert_eq!(
        TelemetryFrame::WIRE_LEN,
        1 + 1 + 2 + 2 + 4 + 4 + 1 + 2 + 2 + 2
    );

    let frame = TelemetryFrame {
        mode: Mode::Running,
        temp_c: -12.34,
        speed_kmh: 25.6,
        position_m: -123.456,
        odometer_m: 4567.89,
        compact_setpoint_deg: -4.2,
        voltage: Voltage::from_volts(50.4),
        pitch: Angle::from_degrees(-3.5),
        duty: Ratio::from_ratio(0.75).expect("ratio"),
    };

    let wire = frame.to_wire_bytes();
    assert_eq!(wire[0], 7);
    assert_eq!(wire[1], 1);
    assert_eq!(&wire[2..4], &(-1234_i16).to_be_bytes());
    assert_eq!(&wire[4..6], &(256_u16).to_be_bytes());
    assert_eq!(&wire[6..10], &(-123_456_i32).to_be_bytes());
    assert_eq!(&wire[10..14], &(456_789_u32).to_be_bytes());
    // -4.2 * 5.0 + 128.0 = 107.0
    assert_eq!(wire[14], 107);
    assert_eq!(&wire[15..17], &(504_i16).to_be_bytes());
    assert_eq!(&wire[17..19], &(-35_i16).to_be_bytes());
    assert_eq!(&wire[19..21], &(750_u16).to_be_bytes());

    let decoded = TelemetryFrame::decode(&wire).expect("decode telemetry");
    assert_eq!(decoded.mode, Mode::Running);
    assert!((decoded.temp_c - (-12.34)).abs() < 1e-4);
    assert!((decoded.speed_kmh - 25.6).abs() < 1e-4);
    assert!((decoded.position_m - (-123.456)).abs() < 1e-3);
    assert!((decoded.odometer_m - 4567.89).abs() < 1e-2);
    assert!((decoded.compact_setpoint_deg - (-4.2)).abs() < 1e-4);
    assert!((decoded.voltage.as_volts() - 50.4).abs() < 1e-4);
    assert!((decoded.pitch.as_degrees() - (-3.5)).abs() < 1e-4);
    assert!((decoded.duty.as_ratio() - 0.75).abs() < 1e-4);

    // Invalid enum discriminant fails decode
    let mut bad_enum = wire;
    bad_enum[1] = 99;
    assert_eq!(TelemetryFrame::decode(&bad_enum), None);

    // Out-of-bounds Ratio (> 1.0) fails try_decode
    let mut bad_ratio = wire;
    bad_ratio[19..21].copy_from_slice(&1500_u16.to_be_bytes());
    assert_eq!(TelemetryFrame::decode(&bad_ratio), None);
}

#[test]
fn little_endian_trailing_and_unit_messages() {
    assert_eq!(LittleEndianHeader::WIRE_LEN, 6);
    let hdr = LittleEndianHeader {
        flags: 0x05,
        mask: 0x1122_3344,
    };
    let wire = hdr.to_wire_bytes();
    assert_eq!(wire, [33, 0x05, 0x44, 0x33, 0x22, 0x11]);

    // Trailing bytes allowed
    let extended = [33, 0x05, 0x44, 0x33, 0x22, 0x11, 0xaa, 0xbb];
    assert_eq!(LittleEndianHeader::decode(&extended), Some(hdr));
    assert_eq!(LittleEndianHeader::decode(&wire[..5]), None);

    assert_eq!(encode_small(42), [9, 42]);

    assert_eq!(PingCommand::WIRE_LEN, 2);
    assert_eq!(PingCommand.to_wire_bytes(), [PKG_ID, 2]);
    assert_eq!(PingCommand::decode(&[PKG_ID, 2]), Some(PingCommand));
    assert_eq!(PingCommand::decode(&[PKG_ID, 3]), None);

    assert_eq!(EmptyNamedCommand::WIRE_LEN, 1);
    assert_eq!(EmptyNamedCommand {}.to_wire_bytes(), [4]);
    assert_eq!(EmptyNamedCommand::decode(&[4]), Some(EmptyNamedCommand {}));
    assert_eq!(EmptyNamedCommand::decode(&[5]), None);
}

#[test]
fn scaled_saturation_nan_ties_and_oversized_encode_buffer() {
    let ch = BoundedChannel::from_u8(2).expect("valid channel");
    let msg = CustomCodecAndSaturation {
        channel: ch,
        trim_i8: -100.0,   // saturates to i8::MIN (-128)
        gain_u8: 500.0,    // saturates to u8::MAX (255)
        val_i16: f32::NAN, // NaN encodes to 0
        val_u16: -5.0,     // negative saturates to 0
        val_i32: f32::INFINITY,
        val_u32: f32::NEG_INFINITY,
    };

    // Oversized output buffer keeps trailing sentinel bytes untouched.
    let mut out = [0xee_u8; CustomCodecAndSaturation::WIRE_LEN + 2];
    assert_eq!(
        msg.encode(&mut out),
        Some(CustomCodecAndSaturation::WIRE_LEN)
    );
    assert_eq!(&out[CustomCodecAndSaturation::WIRE_LEN..], &[0xee, 0xee]);

    assert_eq!(out[0], 2);
    assert_eq!(i8::from_be_bytes([out[1]]), i8::MIN);
    assert_eq!(out[2], u8::MAX);
    assert_eq!(i16::from_be_bytes([out[3], out[4]]), 0);
    assert_eq!(u16::from_be_bytes([out[5], out[6]]), 0);
    assert_eq!(
        i32::from_be_bytes([out[7], out[8], out[9], out[10]]),
        i32::MAX
    );
    assert_eq!(u32::from_be_bytes([out[11], out[12], out[13], out[14]]), 0);

    // Invalid channel rejected by Option-returning try_decode.
    out[0] = 4;
    assert_eq!(
        CustomCodecAndSaturation::decode(&out[..CustomCodecAndSaturation::WIRE_LEN]),
        None
    );

    // Ties away from zero rounding check: 0.25 * 2 = 0.5 -> 1; -0.25 * 2 = -0.5 -> -1.
    let ties = CustomCodecAndSaturation {
        channel: ch,
        trim_i8: -0.25,
        gain_u8: 0.25,
        val_i16: -0.15,
        val_u16: 0.15,
        val_i32: -0.15,
        val_u32: 0.15,
    };
    let wire = ties.to_wire_bytes();
    assert_eq!(i8::from_be_bytes([wire[1]]), -1);
    assert_eq!(wire[2], 1);
    assert_eq!(i16::from_be_bytes([wire[3], wire[4]]), -2);
    assert_eq!(u16::from_be_bytes([wire[5], wire[6]]), 2);
    assert_eq!(
        i32::from_be_bytes([wire[7], wire[8], wire[9], wire[10]]),
        -2
    );
    assert_eq!(
        u32::from_be_bytes([wire[11], wire[12], wire[13], wire[14]]),
        2
    );
}

#[test]
fn const_scale_and_finite_negative_offset_round_trip() {
    assert_eq!(ConstScaleAndNegativeOffset::WIRE_LEN, 1 + 2 + 2);

    let msg = ConstScaleAndNegativeOffset {
        bias_value: 3.25,
        positive_value: 4.5,
    };
    let wire = msg.to_wire_bytes();
    assert_eq!(wire[0], 12);
    // 3.25 * 10.0 + (-12.5) = 20.0
    assert_eq!(&wire[1..3], &20_i16.to_be_bytes());
    assert_eq!(&wire[3..5], &45_u16.to_be_bytes());

    let decoded = ConstScaleAndNegativeOffset::decode(&wire).expect("decode const scale");
    assert!((decoded.bias_value - 3.25).abs() < 1e-4);
    assert!((decoded.positive_value - 4.5).abs() < 1e-4);

    // Negative input with negative offset: -2.0 * 10.0 + (-12.5) = -32.5 -> rounds to -33.
    let neg = ConstScaleAndNegativeOffset {
        bias_value: -2.0,
        positive_value: 0.1,
    };
    let neg_wire = neg.to_wire_bytes();
    assert_eq!(&neg_wire[1..3], &(-33_i16).to_be_bytes());
    let neg_decoded = ConstScaleAndNegativeOffset::decode(&neg_wire).expect("decode neg");
    assert!((neg_decoded.bias_value - (-2.05)).abs() < 1e-4);
    assert!((neg_decoded.positive_value - 0.1).abs() < 1e-4);
}

#[test]
fn float32_auto_round_trip_and_flushes_subnormal() {
    let msg = AutoFloatMessage { value: 1.5 };
    let bytes = msg.to_wire_bytes();
    assert_eq!(AutoFloatMessage::WIRE_LEN, 4);
    assert_eq!(AutoFloatMessage::decode(&bytes), Some(msg));

    let tiny = AutoFloatMessage { value: 1.4e-38 };
    assert_eq!(
        AutoFloatMessage::decode(&tiny.to_wire_bytes()),
        Some(AutoFloatMessage { value: 0.0 })
    );
}

#[test]
fn self_scale_and_offset_round_trip() {
    let message = SelfScaleOffset { value: 1.5 };
    let bytes = message.to_wire_bytes();
    assert_eq!(bytes, [0, 20]);
    let decoded = SelfScaleOffset::decode(&bytes).expect("decode Self constants");
    assert!((decoded.value - 1.5).abs() < 1e-4);
}

#[test]
fn tagged_enum_variants_round_trip_and_validate_lengths() {
    let values = [
        LightInfoCommand::LightInfoDisabled,
        LightInfoCommand::LightInfoEnabled {
            brightness: [1, 2, 3],
            reserved: [4, 5, 6, 7, 8, 9],
        },
        LightInfoCommand::Level { level: 1.5 },
        LightInfoCommand::Fault(NestedPayload {
            code: 9,
            count: 0x1234,
        }),
    ];
    assert_eq!(LightInfoCommand::MAX_WIRE_LEN, 12);
    assert_eq!([3, 12, 6, 5], values.map(|value| value.wire_len()));
    for value in values {
        let mut bytes = [0_u8; LightInfoCommand::MAX_WIRE_LEN];
        let written = value.encode(&mut bytes).expect("encode tagged variant");
        assert_eq!(written, value.wire_len());
        assert_eq!(LightInfoCommand::decode(&bytes[..written]), Some(value));
    }
    let mut short = [0_u8; 11];
    assert_eq!(
        LightInfoCommand::LightInfoEnabled {
            brightness: [1, 2, 3],
            reserved: [4, 5, 6, 7, 8, 9]
        }
        .encode(&mut short),
        None
    );
    assert_eq!(LightInfoCommand::decode(&[100, 25, 0]), None);
    assert_eq!(LightInfoCommand::decode(&[101, 99, 0]), None);
    assert_eq!(LightInfoCommand::decode(&[101, 25, 0, 0]), None);
}

#[test]
fn single_tuple_variant_applies_field_codec_attributes() {
    let value = ScaledTuple::Angle(Angle::from_degrees(12.3));
    let mut bytes = [0_u8; 4];
    assert_eq!(value.encode(&mut bytes), Some(4));
    assert_eq!(bytes, [102, 4, 0, 123]);
    assert_eq!(ScaledTuple::decode(&bytes), Some(value));
}
