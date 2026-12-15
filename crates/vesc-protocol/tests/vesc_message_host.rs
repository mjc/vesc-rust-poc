//! Firmware-free host/`no_std` integration tests for `#[derive(vesc_protocol::VescMessage)]`.

#![no_std]
#![cfg(feature = "derive")]

mod strict_protocol_messages {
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

    use vesc_protocol::{CustomConfigScaledValue, VescMessage, wire_enum};

    /// Fixed package ID used in prefix tests.
    pub const PKG_ID: u8 = 101;
    /// Fixed command ID used in prefix tests.
    pub const CMD_ID: u8 = 24;
    /// Fixed array size for const-expression byte array tests.
    pub const TAG_LEN: usize = 4;

    wire_enum! {
        /// Wire enum generated via `vesc_protocol::wire_enum!`.
        pub enum Mode {
            /// Idle mode.
            Idle = 0,
            /// Active mode.
            Running = 1,
            /// Faulted mode.
            Fault = 2,
        }
    }

    /// Custom unit newtype implementing `vesc_protocol::CustomConfigScaledValue`.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Volts(f32);

    impl Volts {
        /// Construct a voltage from volts.
        #[must_use]
        pub const fn from_volts(volts: f32) -> Self {
            Self(volts)
        }

        /// Return the voltage in volts.
        #[must_use]
        pub const fn as_volts(self) -> f32 {
            self.0
        }
    }

    impl CustomConfigScaledValue for Volts {
        fn decode_scaled(value: f32) -> Option<Self> {
            if value.is_finite() {
                Some(Self(value))
            } else {
                None
            }
        }

        fn encode_scaled(self) -> f32 {
            self.0
        }
    }

    /// Custom bounded ratio validated by `Result`-returning `try_decode`.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Duty(f32);

    impl Duty {
        /// Construct a duty ratio in `0.0..=1.0`.
        ///
        /// # Errors
        ///
        /// Returns `()` when `raw` is outside `0.0..=1.0` or non-finite.
        pub fn try_from_f32(raw: f32) -> Result<Self, ()> {
            if raw.is_finite() && (0.0..=1.0).contains(&raw) {
                Ok(Self(raw))
            } else {
                Err(())
            }
        }

        /// Extract the scalar ratio.
        #[must_use]
        pub const fn as_f32(self) -> f32 {
            self.0
        }
    }

    /// Custom channel newtype validated by `Option`-returning `try_decode`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct BoundedChannel(u8);

    impl BoundedChannel {
        /// Construct a channel index in `0..=3`.
        #[must_use]
        pub const fn from_u8(raw: u8) -> Option<Self> {
            if raw <= 3 { Some(Self(raw)) } else { None }
        }

        /// Return the raw channel byte.
        #[must_use]
        pub const fn as_u8(self) -> u8 {
            self.0
        }
    }

    /// All primitive types plus `[u8; N]` in big-endian order with a 2-byte prefix.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(prefix = [PKG_ID, CMD_ID])]
    pub struct AllPrimitivesMessage {
        /// Strict `0 | 1` boolean.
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

    /// Little-endian message with trailing bytes allowed on decode.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(id = 33, endian = "le", allow_trailing)]
    pub struct LittleEndianPayload {
        /// Flags byte.
        pub flags: u8,
        /// Little-endian 16-bit counter.
        pub counter: u16,
        /// Little-endian 32-bit mask.
        pub mask: u32,
        /// Little-endian `float32_auto`.
        #[vesc_message(float32_auto)]
        pub auto_val: f32,
    }

    /// Nested child struct encoded in big-endian order.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, VescMessage)]
    pub struct NestedHeader {
        /// Sequence number.
        pub seq: u16,
        /// Status code.
        pub code: u8,
    }

    /// Outer struct exercising `#[vesc_message(nested)]`, scaled integers, and custom codecs.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(id = 7)]
    pub struct TelemetryFrame {
        /// Nested struct field.
        #[vesc_message(nested)]
        pub header: NestedHeader,
        /// Enum encoded as `u8` via `From` / `TryFrom`.
        #[vesc_message(wire = u8)]
        pub mode: Mode,
        /// Channel validated through `Option`-returning `try_decode`.
        #[vesc_message(wire = u8, encode = BoundedChannel::as_u8, try_decode = BoundedChannel::from_u8)]
        pub channel: BoundedChannel,
        /// Signed 8-bit scaled float.
        #[vesc_message(scale = 2.0, wire = i8)]
        pub trim_i8: f32,
        /// Offset-scaled unsigned 8-bit float.
        #[vesc_message(scale = 5.0, offset = 128.0, wire = u8)]
        pub setpoint_u8: f32,
        /// Scaled signed 16-bit custom `Volts` via `CustomConfigScaledValue`.
        #[vesc_message(scale = 10.0, wire = i16)]
        pub voltage: Volts,
        /// Scaled unsigned 16-bit `Duty` via `Result`-returning `try_decode`.
        #[vesc_message(scale = 1000.0, wire = u16, encode = Duty::as_f32, try_decode = Duty::try_from_f32)]
        pub duty: Duty,
        /// Scaled signed 32-bit float.
        #[vesc_message(scale = 1000.0, wire = i32)]
        pub position_m: f32,
        /// Scaled unsigned 32-bit float.
        #[vesc_message(scale = 100.0, wire = u32)]
        pub odometer_m: f32,
        /// Big-endian `float32_auto`.
        #[vesc_message(float32_auto)]
        pub auto_current: f32,
    }

    /// Tagged enum command exercising multi-byte prefixes, `float32_auto`, and nested structs.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(prefix = [101])]
    pub enum HostCommand {
        /// Disabled unit variant.
        #[vesc_message(prefix = [25, 0])]
        Disabled,
        /// Named-field variant.
        #[vesc_message(prefix = [25, 3])]
        Enabled {
            /// Brightness bytes.
            brightness: [u8; 3],
            /// Reserved bytes.
            reserved: [u8; 2],
        },
        /// Float variant using `float32_auto`.
        #[vesc_message(id = 29)]
        SetLevel {
            /// Target level.
            #[vesc_message(float32_auto)]
            level: f32,
        },
        /// Tuple variant delegating to a nested struct.
        #[vesc_message(id = 30)]
        Header(NestedHeader),
    }

    /// Re-export module verifying `#[vesc_message(crate = ...)]` overrides and direct macro usage.
    pub mod proto_reexport {
        pub use vesc_protocol::{__wire_support, CustomConfigScaledValue, VescMessage};
    }

    /// Tagged enum using `#[vesc_message(crate = proto_reexport)]` on `vesc_protocol::VescMessage`.
    #[derive(Debug, Clone, Copy, PartialEq, VescMessage)]
    #[vesc_message(crate = proto_reexport, id = 42)]
    pub enum ReexportedPathMessage {
        /// Variant exercising `proto_reexport::VescMessage`, `CustomConfigScaledValue`, and `__wire_support`.
        #[vesc_message(id = 1)]
        Sample {
            /// Scaled voltage routed through `proto_reexport::CustomConfigScaledValue`.
            #[vesc_message(scale = 10.0, wire = i16)]
            voltage: Volts,
        },
    }

    /// Message invoking `vescpkg_derive::VescMessage` directly with `crate = ::vesc_protocol`.
    #[derive(Debug, Clone, Copy, PartialEq, vescpkg_derive::VescMessage)]
    #[vesc_message(crate = ::vesc_protocol, id = 43)]
    pub struct DirectDeriveWithProtocolCrate {
        /// Scaled `Volts` routed through `::vesc_protocol`.
        #[vesc_message(scale = 10.0, wire = i16)]
        pub voltage: Volts,
        /// Compact float routed through `::vesc_protocol::__wire_support`.
        #[vesc_message(float32_auto)]
        pub current: f32,
    }
}

use strict_protocol_messages::{
    AllPrimitivesMessage, BoundedChannel, CMD_ID, DirectDeriveWithProtocolCrate, Duty, HostCommand,
    LittleEndianPayload, Mode, NestedHeader, PKG_ID, ReexportedPathMessage, TelemetryFrame, Volts,
};

#[test]
fn primitives_prefix_and_malformed_inputs_be() {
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

    assert_eq!(AllPrimitivesMessage::decode(&wire), Some(msg));

    let mut bad_prefix = wire;
    bad_prefix[1] = CMD_ID.wrapping_add(1);
    assert_eq!(AllPrimitivesMessage::decode(&bad_prefix), None);

    let mut bad_bool = wire;
    bad_bool[2] = 2;
    assert_eq!(AllPrimitivesMessage::decode(&bad_bool), None);

    assert_eq!(AllPrimitivesMessage::decode(&wire[..wire.len() - 1]), None);
    let mut overlong = [0_u8; AllPrimitivesMessage::WIRE_LEN + 1];
    overlong[..wire.len()].copy_from_slice(&wire);
    assert_eq!(AllPrimitivesMessage::decode(&overlong), None);

    let mut short_out = [0_u8; AllPrimitivesMessage::WIRE_LEN - 1];
    assert_eq!(msg.encode(&mut short_out), None);
}

#[test]
fn little_endian_trailing_and_float32_auto() {
    assert_eq!(LittleEndianPayload::WIRE_LEN, 1 + 1 + 2 + 4 + 4);
    let msg = LittleEndianPayload {
        flags: 0x05,
        counter: 0x1234,
        mask: 0x1122_3344,
        auto_val: 1.5,
    };
    let wire = msg.to_wire_bytes();
    assert_eq!(wire[0], 33);
    assert_eq!(wire[1], 0x05);
    assert_eq!(&wire[2..4], &0x1234_u16.to_le_bytes());
    assert_eq!(&wire[4..8], &0x1122_3344_u32.to_le_bytes());
    assert_eq!(&wire[8..12], &1.5_f32.to_le_bytes());

    let mut extended = [0xee_u8; LittleEndianPayload::WIRE_LEN + 3];
    extended[..LittleEndianPayload::WIRE_LEN].copy_from_slice(&wire);
    assert_eq!(LittleEndianPayload::decode(&extended), Some(msg));
    assert_eq!(
        LittleEndianPayload::decode(&wire[..LittleEndianPayload::WIRE_LEN - 1]),
        None
    );

    let tiny = LittleEndianPayload {
        flags: 0,
        counter: 0,
        mask: 0,
        auto_val: 1.4e-38,
    };
    let decoded_tiny = LittleEndianPayload::decode(&tiny.to_wire_bytes()).expect("decode tiny");
    assert_eq!(decoded_tiny.auto_val.to_bits(), 0.0_f32.to_bits());
}

#[test]
fn nested_structs_scaled_integers_and_try_decode_round_trip() {
    assert_eq!(NestedHeader::WIRE_LEN, 3);
    assert_eq!(
        TelemetryFrame::WIRE_LEN,
        1 + NestedHeader::WIRE_LEN + 1 + 1 + 1 + 1 + 2 + 2 + 4 + 4 + 4
    );

    let frame = TelemetryFrame {
        header: NestedHeader {
            seq: 0x0102,
            code: 0x7f,
        },
        mode: Mode::Running,
        channel: BoundedChannel::from_u8(2).expect("valid channel"),
        trim_i8: -0.25,
        setpoint_u8: -4.2,
        voltage: Volts::from_volts(50.4),
        duty: Duty::try_from_f32(0.75).expect("valid duty"),
        position_m: -123.456,
        odometer_m: 4567.89,
        auto_current: -18.25,
    };

    let mut wire = [0xaa_u8; TelemetryFrame::WIRE_LEN + 2];
    assert_eq!(frame.encode(&mut wire), Some(TelemetryFrame::WIRE_LEN));
    assert_eq!(&wire[TelemetryFrame::WIRE_LEN..], &[0xaa, 0xaa]);

    let exact = &wire[..TelemetryFrame::WIRE_LEN];
    assert_eq!(exact[0], 7);
    assert_eq!(&exact[1..4], &[0x01, 0x02, 0x7f]);
    assert_eq!(exact[4], 1);
    assert_eq!(exact[5], 2);
    assert_eq!(i8::from_be_bytes([exact[6]]), -1);
    assert_eq!(exact[7], 107);
    assert_eq!(&exact[8..10], &(504_i16).to_be_bytes());
    assert_eq!(&exact[10..12], &(750_u16).to_be_bytes());
    assert_eq!(&exact[12..16], &(-123_456_i32).to_be_bytes());
    assert_eq!(&exact[16..20], &(456_789_u32).to_be_bytes());

    let decoded = TelemetryFrame::decode(exact).expect("decode telemetry");
    assert_eq!(decoded.header, frame.header);
    assert_eq!(decoded.mode, Mode::Running);
    assert_eq!(decoded.channel, frame.channel);
    assert!((decoded.trim_i8 - (-0.5)).abs() < 1e-4);
    assert!((decoded.setpoint_u8 - (-4.2)).abs() < 1e-4);
    assert!((decoded.voltage.as_volts() - 50.4).abs() < 1e-4);
    assert!((decoded.duty.as_f32() - 0.75).abs() < 1e-4);
    assert!((decoded.position_m - (-123.456)).abs() < 1e-3);
    assert!((decoded.odometer_m - 4567.89).abs() < 1e-2);
    assert_eq!(decoded.auto_current.to_bits(), (-18.25_f32).to_bits());

    // Reject unknown `wire_enum!` discriminant
    let mut bad_mode = [0_u8; TelemetryFrame::WIRE_LEN];
    bad_mode.copy_from_slice(exact);
    bad_mode[4] = 99;
    assert_eq!(TelemetryFrame::decode(&bad_mode), None);

    // Reject invalid channel via `Option`-returning `try_decode`
    let mut bad_channel = [0_u8; TelemetryFrame::WIRE_LEN];
    bad_channel.copy_from_slice(exact);
    bad_channel[5] = 4;
    assert_eq!(TelemetryFrame::decode(&bad_channel), None);

    // Reject out-of-range duty via `Result`-returning `try_decode`
    let mut bad_duty = [0_u8; TelemetryFrame::WIRE_LEN];
    bad_duty.copy_from_slice(exact);
    bad_duty[10..12].copy_from_slice(&1500_u16.to_be_bytes());
    assert_eq!(TelemetryFrame::decode(&bad_duty), None);
}

#[test]
fn tagged_enum_variants_round_trip_and_reject_malformed() {
    let values = [
        HostCommand::Disabled,
        HostCommand::Enabled {
            brightness: [1, 2, 3],
            reserved: [4, 5],
        },
        HostCommand::SetLevel { level: 1.5 },
        HostCommand::Header(NestedHeader {
            seq: 0x0a0b,
            code: 9,
        }),
    ];
    assert_eq!(HostCommand::MAX_WIRE_LEN, 8);
    assert_eq!([3, 8, 6, 5], values.map(|value| value.wire_len()));

    for value in values {
        let mut buf = [0_u8; HostCommand::MAX_WIRE_LEN];
        let written = value.encode(&mut buf).expect("encode enum command");
        assert_eq!(written, value.wire_len());
        assert_eq!(HostCommand::decode(&buf[..written]), Some(value));
    }

    assert_eq!(HostCommand::decode(&[100, 25, 0]), None);
    assert_eq!(HostCommand::decode(&[101, 99, 0]), None);
    assert_eq!(HostCommand::decode(&[101, 25, 0, 0]), None);

    let mut too_short = [0_u8; 7];
    assert_eq!(
        HostCommand::Enabled {
            brightness: [1, 2, 3],
            reserved: [4, 5],
        }
        .encode(&mut too_short),
        None
    );
}

#[test]
fn crate_override_and_direct_derive_with_vesc_protocol_work() {
    let reexport = ReexportedPathMessage::Sample {
        voltage: Volts::from_volts(12.3),
    };
    let mut reexport_bytes = [0_u8; ReexportedPathMessage::MAX_WIRE_LEN];
    let written = reexport
        .encode(&mut reexport_bytes)
        .expect("encode reexport");
    assert_eq!(written, 4);
    assert_eq!(&reexport_bytes[..written], &[42, 1, 0, 123]);
    assert_eq!(
        ReexportedPathMessage::decode(&reexport_bytes[..written]),
        Some(reexport)
    );

    let direct = DirectDeriveWithProtocolCrate {
        voltage: Volts::from_volts(48.2),
        current: 1.4e-38,
    };
    let direct_bytes = direct.to_wire_bytes();
    assert_eq!(direct_bytes[0], 43);
    let decoded_direct =
        DirectDeriveWithProtocolCrate::decode(&direct_bytes).expect("decode direct");
    assert!((decoded_direct.voltage.as_volts() - 48.2).abs() < 1e-4);
    assert_eq!(decoded_direct.current.to_bits(), 0.0_f32.to_bits());
}
