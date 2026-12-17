//! Realtime protocol payload types owned by Float Out Boy.
//!
//! Source map: realtime ID lists and payloads mirror the pinned Refloat cutoff at
//! `third_party/float-out-boy/src/rt_data.h:38-66` and `third_party/float-out-boy/src/main.c:1876-1960`.

use super::{
    FloatOutBoyAllDataPayloads, FloatOutBoyBeepReason, FloatOutBoyChargingState as ChargingState,
    FloatOutBoyDarkRideState, FloatOutBoyDataRecorderFlags, FloatOutBoyFootpadState,
    FloatOutBoyPacket, FloatOutBoyRideState, FloatOutBoyRunState as RunState,
    FloatOutBoyWheelSlipState,
};
use vescpkg_rs::protocol_buffer::flag_if;
use vescpkg_rs::{
    Angle, BatteryCurrent, DirectionalMotorCurrent, FirmwareFaultWireCode, MosfetTemperature,
    MotorCurrent, MotorTemperature, SampleRate, SignedRatio, SystemInstant, VescSeconds,
};

/// Numeric width selected by command 33 control bit zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FloatOutBoyRealtimePrecision {
    /// Encode selected numeric fields with the 16-bit float codec.
    Float16,
    /// Encode selected numeric fields with the 32-bit float codec.
    Float32,
}

impl FloatOutBoyRealtimePrecision {
    pub(crate) fn push<const N: usize>(self, packet: &mut FloatOutBoyPacket<N>, value: f32) {
        match self {
            Self::Float16 => packet.push_float16_auto(value),
            Self::Float32 => packet.push_float32_auto(value),
        }
    }
}

const GNSS_FIELDS_MASK2: u32 = 0x0000_7e00;

/// Parsed command 33 payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRealtimeSelectedRequest {
    control_flags: u8,
    mask1: u32,
    mask2: u32,
}

impl FloatOutBoyRealtimeSelectedRequest {
    /// Parse the cutoff command 33 request shape.
    ///
    /// A partial second mask is ignored; all four bytes must be present.
    #[must_use]
    pub fn parse(payload: &[u8]) -> Option<Self> {
        let [flags, a, b, c, d, ..] = payload else {
            return None;
        };
        let mask2 = payload
            .get(5..9)
            .and_then(|bytes| <&[u8; 4]>::try_from(bytes).ok())
            .map_or(0, |bytes| u32::from_be_bytes(*bytes));
        Some(Self {
            control_flags: *flags,
            mask1: u32::from_be_bytes([*a, *b, *c, *d]),
            mask2,
        })
    }

    vescpkg_rs::const_field_getters! {
        /// Return the opaque control byte.
        pub fn control_flags -> u8 = control_flags;
        /// Return selection mask one.
        pub fn mask1 -> u32 = mask1;
        /// Return selection mask two.
        pub fn mask2 -> u32 = mask2;
    }

    /// Return the selected numeric precision.
    #[must_use]
    pub const fn precision(self) -> FloatOutBoyRealtimePrecision {
        if self.control_flags & 1 == 0 {
            FloatOutBoyRealtimePrecision::Float16
        } else {
            FloatOutBoyRealtimePrecision::Float32
        }
    }

    /// Return whether any selected field needs a GNSS snapshot.
    #[must_use]
    pub const fn selects_gnss(self) -> bool {
        self.mask2 & GNSS_FIELDS_MASK2 != 0
    }
}

macro_rules! realtime_data_items {
    (
        project($payloads:ident, $live:ident);
        always { $( $always:ident => $always_id:literal => $always_value:expr, )+ }
        runtime { $( $runtime:ident => $runtime_id:literal => $runtime_value:expr, )+ }
        recorded { $( $recorded:ident, )+ }
    ) => {
        /// Float Out Boy realtime-data item ID.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub enum FloatOutBoyRealtimeDataItem {
            $( #[doc = concat!("`", $always_id, "`.")] $always, )+
            $( #[doc = concat!("`", $runtime_id, "`.")] $runtime, )+
        }

        /// Realtime-data items sent in every packet, in source order.
        pub const FLOAT_OUT_BOY_REALTIME_DATA_ITEMS: [FloatOutBoyRealtimeDataItem; 19] =
            [$(FloatOutBoyRealtimeDataItem::$always,)+];

        /// Realtime-data items appended while running, in source order.
        pub const FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS: [FloatOutBoyRealtimeDataItem; 11] =
            [$(FloatOutBoyRealtimeDataItem::$runtime,)+];

        /// Realtime-data items captured by the data recorder, in source order.
        pub const FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS: [FloatOutBoyRealtimeDataItem; 14] =
            [$(FloatOutBoyRealtimeDataItem::$recorded,)+];

        impl FloatOutBoyRealtimeDataItem {
            /// Return the pinned cutoff realtime-data string ID.
            #[must_use]
            pub const fn id(self) -> &'static str {
                match self {
                    $(Self::$always => $always_id,)+
                    $(Self::$runtime => $runtime_id,)+
                }
            }
        }

        /// Return the serialized length of a `count`-prefixed list of counted item ID strings.
        #[must_use]
        pub const fn counted_item_ids_len(mut items: &[FloatOutBoyRealtimeDataItem]) -> usize {
            let mut len = 1_usize;
            while let [item, rest @ ..] = items {
                len = len.saturating_add(1).saturating_add(item.id().len());
                items = rest;
            }
            len
        }

        /// Write one `count`-prefixed list of counted item ID strings into `out` at `offset`.
        #[must_use]
        #[cfg_attr(
            not(test),
            expect(
                clippy::indexing_slicing,
                reason = "const buffer writer checks cursor bounds against out.len()"
            )
        )]
        pub const fn write_counted_item_ids<const N: usize>(
            mut out: [u8; N],
            offset: usize,
            mut items: &[FloatOutBoyRealtimeDataItem],
        ) -> ([u8; N], usize) {
            let mut cursor = offset;
            let [count_byte, ..] = items.len().to_le_bytes();
            if cursor < out.len() {
                out[cursor] = count_byte;
            }
            cursor = cursor.saturating_add(1);
            while let [item, rest @ ..] = items {
                let mut bytes = item.id().as_bytes();
                let [len_byte, ..] = bytes.len().to_le_bytes();
                if cursor < out.len() {
                    out[cursor] = len_byte;
                }
                cursor = cursor.saturating_add(1);
                while let [byte, rest_bytes @ ..] = bytes {
                    if cursor < out.len() {
                        out[cursor] = *byte;
                    }
                    cursor = cursor.saturating_add(1);
                    bytes = rest_bytes;
                }
                items = rest;
            }
            (out, cursor)
        }

        /// Project one typed FOB realtime item to its protocol float value.
        #[must_use]
        pub fn realtime_value(
            $payloads: &FloatOutBoyAllDataPayloads,
            item: FloatOutBoyRealtimeDataItem,
            $live: FloatOutBoyRealtimeLiveValues,
        ) -> f32 {
            match item {
                $(FloatOutBoyRealtimeDataItem::$always => $always_value,)+
                $(FloatOutBoyRealtimeDataItem::$runtime => $runtime_value,)+
            }
        }
    };
}

// C map: order, grouping, and IDs mirror `RT_DATA_ITEMS` / `RT_DATA_RUNTIME_ITEMS` in
// Refloat e96ddab src/rt_data.h. The recorder includes each R entry in declaration order.
// Projections mirror `cmd_realtime_data` at `third_party/float-out-boy/src/main.c:1943-1948`;
// motor speed stays in the km/h expected by the VESC Tool consumer.
realtime_data_items! {
    project(payloads, live);
    always {
        ControlDt => "control.dt" => live.control_period().as_seconds() * 1000.0,
        ControlFrequency => "control.freq" => live.control_frequency().as_hertz(),
        ControlLatency => "control.latency" => live.control_latency().milliseconds(),
        MotorSpeed => "speed" => payloads.vehicle_speed().speed().as_kilometers_per_hour(),
        MotorErpm => "erpm" => payloads.electrical_speed().rpm().as_revolutions_per_minute(),
        MotorCurrent => "current" => payloads.motor_current().current().as_amps(),
        MotorDirectionalCurrent => "dir_current" => payloads.directional_motor_current().current().as_amps(),
        MotorFilteredCurrent => "filt_current" => payloads.filtered_motor_current().current().as_amps(),
        MotorDutyCycle => "duty_cycle" => payloads.duty_cycle().ratio().as_ratio(),
        MotorBatteryVoltage => "batt_voltage" => payloads.motor_battery_voltage().voltage().as_volts(),
        MotorBatteryCurrent => "batt_current" => payloads.battery_current().current().as_amps(),
        MotorMosfetTemperature => "mosfet_temp" => payloads.temperatures().mosfet().temperature().as_degrees_celsius(),
        MotorTemperature => "motor_temp" => payloads.temperatures().motor().temperature().as_degrees_celsius(),
        ImuPitch => "pitch" => super::degrees(payloads.pitch()),
        ImuBalancePitch => "balance_pitch" => super::degrees(payloads.balance_pitch()),
        ImuRoll => "roll" => super::degrees(payloads.roll()),
        FootpadAdc1 => "adc_left" => payloads.footpad().left_voltage().as_volts(),
        FootpadAdc2 => "adc_right" => payloads.footpad().right_voltage().as_volts(),
        RemoteInput => "remote.input" => live.remote_input().as_ratio(),
    }
    runtime {
        Setpoint => "setpoint" => payloads.setpoints().board().as_degrees(),
        AtrSetpoint => "atr.setpoint" => payloads.setpoints().atr().as_degrees(),
        BrakeTiltSetpoint => "brake_tilt.setpoint" => payloads.setpoints().brake_tilt().as_degrees(),
        TorqueTiltSetpoint => "torque_tilt.setpoint" => payloads.setpoints().torque_tilt().as_degrees(),
        TurnTiltSetpoint => "turn_tilt.setpoint" => payloads.setpoints().turn_tilt().as_degrees(),
        RemoteSetpoint => "remote.setpoint" => payloads.setpoints().remote().as_degrees(),
        BalanceCurrent => "balance_current" => payloads.balance_current().current().as_amps(),
        AtrAccelDiff => "atr.accel_diff" => live.atr_accel_diff().as_erpm_delta(),
        AtrSpeedBoost => "atr.speed_boost" => live.atr_speed_boost().as_units(),
        AtrTransitionBoost => "atr.transition_boost" => live.atr_transition_boost().factor(),
        BoosterTorque => "booster.torque" => payloads.booster_torque().as_newton_meters(),
    }
    recorded {
        ControlDt,
        ControlFrequency,
        ControlLatency,
        MotorErpm,
        MotorDirectionalCurrent,
        MotorDutyCycle,
        MotorBatteryVoltage,
        ImuPitch,
        ImuBalancePitch,
        Setpoint,
        AtrSetpoint,
        TorqueTiltSetpoint,
        BalanceCurrent,
        AtrTransitionBoost,
    }
}

vescpkg_rs::typed_newtypes! {
    attributes {
        #[derive(Debug, Default, Clone, Copy, PartialEq)]
        #[repr(transparent)]
    }
    /// Live cutoff ATR acceleration-difference value in ERPM delta units.
    pub struct FloatOutBoyRealtimeAtrAccelerationDiff(f32) => from_erpm_delta(value), as_erpm_delta;
    /// Live cutoff ATR speed-boost value.
    pub struct FloatOutBoyRealtimeAtrSpeedBoost(f32) => from_units(value), as_units;
    /// Measured control-loop delivery latency in milliseconds.
    pub struct FloatOutBoyRealtimeControlLatency(f32) => from_milliseconds(milliseconds), milliseconds;
    /// Live cutoff ATR transition multiplier.
    pub struct FloatOutBoyRealtimeAtrTransitionBoost(f32) => from_factor(factor), factor;
}

vescpkg_rs::typed_field_groups! {
    attributes { #[derive(Debug, Clone, Copy, PartialEq)] }
    /// Float Out Boy realtime motor-current values that are always sent.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeMotorCurrents {
        motor: MotorCurrent => motor,
        directional: DirectionalMotorCurrent => directional,
        filtered: DirectionalMotorCurrent => filtered,
        battery: BatteryCurrent => battery,
    }
    /// Float Out Boy realtime motor-temperature values that are always sent.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeMotorTemperatures {
        mosfet: MosfetTemperature => mosfet,
        motor: MotorTemperature => motor,
    }
    /// Float Out Boy runtime setpoint values sent only while running.
    #[derive(Default)]
    pub struct FloatOutBoyRealtimeRuntimeSetpoints {
        board: Angle => board => with_board,
        atr: Angle => atr,
        brake_tilt: Angle => brake_tilt,
        torque_tilt: Angle => torque_tilt,
        turn_tilt: Angle => turn_tilt,
        remote: Angle => remote,
    }
    /// Live values outside the cached all-data payload.
    pub struct FloatOutBoyRealtimeLiveValues {
        control_period: VescSeconds => control_period,
        control_frequency: SampleRate => control_frequency,
        control_latency: FloatOutBoyRealtimeControlLatency => control_latency,
        remote_input: SignedRatio => remote_input,
        atr_accel_diff: FloatOutBoyRealtimeAtrAccelerationDiff => atr_accel_diff,
        atr_speed_boost: FloatOutBoyRealtimeAtrSpeedBoost => atr_speed_boost,
        atr_transition_boost: FloatOutBoyRealtimeAtrTransitionBoost => atr_transition_boost,
    }
    /// Float Out Boy realtime tail fields appended after conditional payload values.
    ///
    /// Source map: upstream appends active-alert mask, reserved flags, and firmware
    /// fault code at `third_party/float-out-boy/src/main.c:1956-1958`.
    #[derive(Eq)]
    pub struct FloatOutBoyRealtimeTail {
        active_alert_mask: u32 => active_alert_mask,
        firmware_fault_code: FirmwareFaultWireCode => firmware_fault_code,
    }
}

/// Float Out Boy realtime-data header fields.
///
/// Source map: upstream `cmd_realtime_data` emits these header bytes at
/// `third_party/float-out-boy/src/main.c:1912-1941`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRealtimeDataHeader {
    timestamp: SystemInstant,
    ride_state: FloatOutBoyRideState,
    footpad_state: FloatOutBoyFootpadState,
    beep_reason: FloatOutBoyBeepReason,
    fatal_error: bool,
    data_recorder: FloatOutBoyDataRecorderFlags,
}

impl FloatOutBoyRealtimeDataHeader {
    /// Build the typed realtime-data header state.
    #[must_use]
    pub const fn new(
        timestamp: SystemInstant,
        ride_state: FloatOutBoyRideState,
        footpad_state: FloatOutBoyFootpadState,
        beep_reason: FloatOutBoyBeepReason,
    ) -> Self {
        Self {
            timestamp,
            ride_state,
            footpad_state,
            beep_reason,
            fatal_error: false,
            data_recorder: FloatOutBoyDataRecorderFlags::empty(),
        }
    }

    vescpkg_rs::const_field_builders! {
        /// Return this header with fatal-error state.
        pub fn with_fatal_error(fatal_error: bool) => fatal_error;
        /// Return this header with data-recorder flags.
        pub fn with_data_recorder(data_recorder: FloatOutBoyDataRecorderFlags) => data_recorder;
    }

    vescpkg_rs::const_field_getters! {
        /// Return the typed VESC system timestamp.
        pub fn timestamp -> SystemInstant = timestamp;
    }

    /// Return the Float Out Boy `v1.2.1` realtime data mask byte.
    #[must_use]
    pub const fn data_mask_compat(self) -> u8 {
        flag_if(
            match self.ride_state.run_state() {
                RunState::Running => true,
                RunState::Disabled | RunState::Startup | RunState::Ready => false,
            },
            0x1,
        ) | flag_if(
            match self.ride_state.charging() {
                ChargingState::Charging => true,
                ChargingState::NotCharging => false,
            },
            0x2,
        ) | 0x4
    }

    /// Return the cutoff internal-realtime extra-flags byte.
    #[must_use]
    pub fn extra_flags_compat(self) -> u8 {
        u8::from(
            self.data_recorder
                .contains(FloatOutBoyDataRecorderFlags::RECORDING),
        )
    }

    /// Return the cutoff internal-realtime packed state flags.
    #[must_use]
    pub fn state_flags_compat(self) -> u32 {
        let charging = u32::from(self.ride_state.charging() == ChargingState::Charging);
        let fatal_error = u32::from(self.fatal_error);
        let darkride = u32::from(self.ride_state.darkride() == FloatOutBoyDarkRideState::Active);
        let wheelslip =
            u32::from(self.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected);
        u32::from(self.ride_state.mode().id()) << 28
            | u32::from(self.ride_state.run_state().id()) << 24
            | u32::from(self.footpad_state.id()) << 22
            | charging << 21
            | fatal_error << 20
            | darkride << 17
            | wheelslip << 16
            | u32::from(self.ride_state.setpoint_adjustment().id()) << 12
            | u32::from(self.ride_state.stop_condition().id()) << 8
            | u32::from(self.beep_reason.id())
    }
}

#[cfg(test)]
mod selected_request_tests {
    use super::{FloatOutBoyRealtimePrecision, FloatOutBoyRealtimeSelectedRequest};

    #[test]
    fn rejects_truncated_required_header() {
        for len in 0..5 {
            assert!(FloatOutBoyRealtimeSelectedRequest::parse(&[0; 4][..len]).is_none());
        }
    }

    #[test]
    fn reads_required_fields_and_ignores_partial_second_mask() {
        let request =
            FloatOutBoyRealtimeSelectedRequest::parse(&[0x80, 1, 2, 3, 4, 0xaa]).expect("request");
        assert_eq!(request.control_flags(), 0x80);
        assert_eq!(request.precision(), FloatOutBoyRealtimePrecision::Float16);
        assert_eq!(request.mask1(), 0x0102_0304);
        assert_eq!(request.mask2(), 0);
    }

    #[test]
    fn reads_complete_second_mask_and_ignores_trailing_bytes() {
        let request = FloatOutBoyRealtimeSelectedRequest::parse(&[
            1, 0, 0, 0, 0, 0xaa, 0xbb, 0xcc, 0xdd, 0xee,
        ])
        .expect("request");
        assert_eq!(request.precision(), FloatOutBoyRealtimePrecision::Float32);
        assert_eq!(request.mask2(), 0xaabb_ccdd);
    }

    #[test]
    fn detects_gnss_selection() {
        let no_gnss = FloatOutBoyRealtimeSelectedRequest::parse(&[0, 0, 0, 0, 0, 0, 0, 1, 0])
            .expect("request");
        let gnss = FloatOutBoyRealtimeSelectedRequest::parse(&[0, 0, 0, 0, 0, 0, 0, 2, 0])
            .expect("request");
        assert!(!no_gnss.selects_gnss());
        assert!(gnss.selects_gnss());
    }
}

#[cfg(test)]
#[path = "realtime/tests.rs"]
mod encoder_tests;
