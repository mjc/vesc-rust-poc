//! Compact Float Out Boy all-data response types and wire helpers.
//!
//! C map: `cmd_send_all_data` encodes these response variants at
//! `third_party/float-out-boy/src/main.c:1313-1399`.

use super::realtime::{
    FloatOutBoyRealtimeMotorCurrents, FloatOutBoyRealtimeMotorTemperatures,
    FloatOutBoyRealtimeRuntimeSetpoints,
};
use super::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataRequest, FloatOutBoyAppDataCommand,
    FloatOutBoyBeepReason, FloatOutBoyFootpadSample, FloatOutBoyMode, FloatOutBoyPacket,
    FloatOutBoyRideState, degrees, saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8,
    truncating_u64_to_u32,
};
use vescpkg_rs::VescMessage;
use vescpkg_rs::prelude::{
    AmpHoursCharged, AmpHoursDischarged, Angle, BatteryCurrent, BatteryLevel, BatteryVoltage,
    DirectionalMotorCurrent, DutyCycle, ElectricalSpeed, FirmwareFaultWireCode, MotorCurrent,
    MotorTorque, OdometerMeters, Temperature, TripDistance, VehicleSpeed, WattHoursCharged,
    WattHoursDischarged,
};
use vescpkg_rs::protocol_buffer::float32_auto_bits;

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::GetAllData.id(),
    69
])]
struct AllDataFaultResponse {
    fault: u8,
}

#[derive(VescMessage)]
#[vesc_message(prefix = [
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
    FloatOutBoyAppDataCommand::GetAllData.id()
])]
struct AllDataBaseResponse {
    mode: u8,
    #[vesc_message(scale = 10.0, wire = i16)]
    balance_current: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    balance_pitch: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    roll: f32,
    compat_state_and_switch: [u8; 2],
    left_footpad: u8,
    right_footpad: u8,
    setpoints: [u8; 6],
    #[vesc_message(scale = 10.0, wire = i16)]
    pitch: f32,
    booster_torque: u8,
    #[vesc_message(scale = 10.0, wire = i16)]
    motor_battery_voltage: f32,
    electrical_speed: i16,
    #[vesc_message(scale = 10.0, wire = i16)]
    vehicle_speed: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    motor_current: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    battery_current: f32,
    duty_cycle: u8,
    foc_id_current: u8,
}

#[derive(VescMessage)]
struct AllDataMode2Block {
    distance_abs_bits: u32,
    mosfet_temp: u8,
    motor_temp: u8,
    battery_temp: u8,
}

#[derive(VescMessage)]
struct AllDataMode3Block {
    odometer: u32,
    #[vesc_message(scale = 10.0, wire = i16)]
    discharged_charge: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    charged_charge: f32,
    #[vesc_message(scale = 1.0, wire = i16)]
    discharged_energy: f32,
    #[vesc_message(scale = 1.0, wire = i16)]
    charged_energy: f32,
    battery_level: u8,
}

#[derive(VescMessage)]
struct AllDataMode4Block {
    #[vesc_message(scale = 10.0, wire = i16)]
    charging_current: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    charging_voltage: f32,
}

/// Maximum-capacity Float Out Boy all-data response bytes.
pub type FloatOutBoyAllDataResponse = FloatOutBoyPacket<
    {
        AllDataBaseResponse::WIRE_LEN
            + AllDataMode2Block::WIRE_LEN
            + AllDataMode3Block::WIRE_LEN
            + AllDataMode4Block::WIRE_LEN
    },
>;

/// Encode a Float Out Boy all-data fault response.
#[must_use]
pub fn encode_float_out_boy_all_data_fault_response(
    fault: FirmwareFaultWireCode,
) -> FloatOutBoyAllDataResponse {
    let mut response = FloatOutBoyAllDataResponse::new();
    response.extend(
        &AllDataFaultResponse {
            fault: fault.wire_code(),
        }
        .to_wire_bytes(),
    );
    response
}

vescpkg_rs::typed_field_groups! {
    attributes { #[derive(Debug, Default, Clone, Copy, PartialEq)] }
    /// One flat, typed telemetry snapshot shared by control and wire encoders.
    pub struct FloatOutBoyAllDataPayloads {
        balance_current: MotorCurrent => balance_current => with_balance_current,
        balance_pitch: Angle => balance_pitch => with_balance_pitch,
        roll: Angle => roll => with_roll,
        pitch: Angle => pitch => with_pitch,
        ride_state: FloatOutBoyRideState => ride_state => with_ride_state,
        beep_reason: FloatOutBoyBeepReason => beep_reason => with_beep_reason,
        footpad: FloatOutBoyFootpadSample => footpad => with_footpad,
        setpoints: FloatOutBoyRealtimeRuntimeSetpoints => setpoints => with_setpoints,
        booster_torque: MotorTorque => booster_torque => with_booster_torque,
        motor_battery_voltage: BatteryVoltage => motor_battery_voltage => with_motor_battery_voltage,
        electrical_speed: ElectricalSpeed => electrical_speed => with_electrical_speed,
        vehicle_speed: VehicleSpeed => vehicle_speed => with_vehicle_speed,
        currents: FloatOutBoyRealtimeMotorCurrents => currents => with_currents,
        duty_cycle: DutyCycle => duty_cycle => with_duty_cycle,
        foc_id_current: Option<MotorCurrent> => foc_id_current => with_foc_id_current,
        distance_abs: TripDistance => distance_abs => with_distance_abs,
        temperatures: FloatOutBoyRealtimeMotorTemperatures => temperatures => with_temperatures,
        battery_temperature: Option<Temperature> => battery_temperature => with_battery_temperature,
        odometer: OdometerMeters => odometer => with_odometer,
        discharged_charge: AmpHoursDischarged => discharged_charge => with_discharged_charge,
        charged_charge: AmpHoursCharged => charged_charge => with_charged_charge,
        discharged_energy: WattHoursDischarged => discharged_energy => with_discharged_energy,
        charged_energy: WattHoursCharged => charged_energy => with_charged_energy,
        battery_level: BatteryLevel => battery_level => with_battery_level,
        charging_current: BatteryCurrent => charging_current => with_charging_current,
        charging_voltage: BatteryVoltage => charging_voltage => with_charging_voltage,
    }
}

#[cfg(test)]
#[path = "all_data/tests.rs"]
mod tests;

pub(super) fn compat_state_and_switch_bytes(payloads: &FloatOutBoyAllDataPayloads) -> [u8; 2] {
    let ride_state = payloads.ride_state();
    let state =
        (ride_state.float_state_compat() & 0x0f) | (ride_state.setpoint_adjustment_compat() << 4);
    let handtest = matches!(ride_state.mode(), FloatOutBoyMode::HandTest);
    let switch_state = payloads.footpad().state().switch_compat() | u8::from(handtest) << 3;
    [
        state,
        (switch_state & 0x0f) | (payloads.beep_reason().id() << 4),
    ]
}

impl FloatOutBoyAllDataPayloads {
    vescpkg_rs::const_forward_getters! {
        /// Return motor current.
        pub fn motor_current -> MotorCurrent = currents.motor();
        /// Return directional motor current.
        pub fn directional_motor_current -> DirectionalMotorCurrent = currents.directional();
        /// Return Float Out Boy's filtered directional motor current.
        pub fn filtered_motor_current -> DirectionalMotorCurrent = currents.filtered();
        /// Return battery current.
        pub fn battery_current -> BatteryCurrent = currents.battery();
    }

    /// Encode the compact all-data base response bytes.
    ///
    /// C map: `cmd_all_data` writes degree-valued IMU fields with scale 10 at
    /// `third_party/float-out-boy/src/main.c:1328-1365`; Rust stores the source IMU
    /// readings as typed radians and converts at this wire boundary.
    #[must_use]
    pub fn encode_base_response(&self, mode: u8) -> [u8; 34] {
        self.base_wire_frame(mode).to_wire_bytes()
    }

    fn base_wire_frame(&self, mode: u8) -> AllDataBaseResponse {
        let setpoints = [
            self.setpoints().board(),
            self.setpoints().atr(),
            self.setpoints().brake_tilt(),
            self.setpoints().torque_tilt(),
            self.setpoints().turn_tilt(),
            self.setpoints().remote(),
        ]
        .map(|setpoint| offset_scaled_u8(setpoint.as_degrees(), 5.0, 128.0));

        AllDataBaseResponse {
            mode,
            balance_current: self.balance_current().current().as_amps(),
            balance_pitch: degrees(self.balance_pitch()),
            roll: degrees(self.roll()),
            compat_state_and_switch: compat_state_and_switch_bytes(self),
            left_footpad: scaled_u8(self.footpad().left_voltage().as_volts(), 50.0),
            right_footpad: scaled_u8(self.footpad().right_voltage().as_volts(), 50.0),
            setpoints,
            pitch: degrees(self.pitch()),
            booster_torque: offset_scaled_u8(self.booster_torque().as_newton_meters(), 1.0, 128.0),
            motor_battery_voltage: self.motor_battery_voltage().voltage().as_volts(),
            electrical_speed: saturating_trunc_f32_to_i16(
                self.electrical_speed().rpm().as_revolutions_per_minute(),
            ),
            vehicle_speed: self.vehicle_speed().speed().as_meters_per_second(),
            motor_current: self.motor_current().current().as_amps(),
            battery_current: self.battery_current().current().as_amps(),
            duty_cycle: offset_scaled_u8(self.duty_cycle().ratio().as_ratio(), 100.0, 128.0),
            foc_id_current: self.foc_id_current().map_or(222, |current| {
                scaled_u8(current.current().as_amps().abs(), 3.0)
            }),
        }
    }

    fn mode2_wire_block(&self) -> AllDataMode2Block {
        // C map: mode >= 2 appends distance, motor temperatures, and the zero
        // battery-temperature placeholder at `third_party/float-out-boy/src/main.c:1373-1379`.
        AllDataMode2Block {
            distance_abs_bits: float32_auto_bits(self.distance_abs().distance().as_meters()),
            mosfet_temp: nonnegative_scaled_u8(
                self.temperatures()
                    .mosfet()
                    .temperature()
                    .as_degrees_celsius(),
                2.0,
            ),
            motor_temp: nonnegative_scaled_u8(
                self.temperatures()
                    .motor()
                    .temperature()
                    .as_degrees_celsius(),
                2.0,
            ),
            battery_temp: self.battery_temperature().map_or(0, |temp| {
                nonnegative_scaled_u8(temp.as_degrees_celsius(), 2.0)
            }),
        }
    }

    fn mode3_wire_block(&self) -> AllDataMode3Block {
        // C map: mode >= 3 appends odometer, Ah/Wh totals, and battery level at
        // `third_party/float-out-boy/src/main.c:1381-1389`.
        AllDataMode3Block {
            odometer: truncating_u64_to_u32(self.odometer().as_meters()),
            discharged_charge: self.discharged_charge().charge().as_amp_hours(),
            charged_charge: self.charged_charge().charge().as_amp_hours(),
            discharged_energy: self.discharged_energy().energy().as_watt_hours(),
            charged_energy: self.charged_energy().energy().as_watt_hours(),
            battery_level: scaled_u8(self.battery_level().as_fraction().min(1.25), 200.0),
        }
    }

    fn mode4_wire_block(&self) -> AllDataMode4Block {
        // C map: mode >= 4 appends charging current and voltage at
        // `third_party/float-out-boy/src/main.c:1391-1395`.
        AllDataMode4Block {
            charging_current: self.charging_current().current().as_amps(),
            charging_voltage: self.charging_voltage().voltage().as_volts(),
        }
    }

    /// Update the IMU-derived telemetry fields in place without copying the full snapshot.
    pub fn update_imu_fields(
        &mut self,
        balance_current: MotorCurrent,
        balance_pitch: Angle,
        roll: Angle,
        pitch: Angle,
        booster_torque: MotorTorque,
    ) {
        self.balance_current = balance_current;
        self.balance_pitch = balance_pitch;
        self.roll = roll;
        self.pitch = pitch;
        self.booster_torque = booster_torque;
    }

    /// Update the ride state in place.
    pub fn set_ride_state(&mut self, ride_state: FloatOutBoyRideState) {
        self.ride_state = ride_state;
    }

    /// Update the beep reason in place.
    pub fn set_beep_reason(&mut self, beep_reason: FloatOutBoyBeepReason) {
        self.beep_reason = beep_reason;
    }

    /// Update the footpad sample in place.
    pub fn set_footpad(&mut self, footpad: FloatOutBoyFootpadSample) {
        self.footpad = footpad;
    }

    /// Update the runtime setpoints in place.
    pub fn set_setpoints(&mut self, setpoints: FloatOutBoyRealtimeRuntimeSetpoints) {
        self.setpoints = setpoints;
    }

    /// Reset runtime control outputs in place when transitioning into READY or RUNNING.
    pub fn reset_runtime_outputs(&mut self, board_setpoint: vescpkg_rs::prelude::Angle) {
        self.balance_current = MotorCurrent::default();
        self.setpoints = FloatOutBoyRealtimeRuntimeSetpoints::default().with_board(board_setpoint);
        self.booster_torque = MotorTorque::default();
        self.duty_cycle = DutyCycle::new(vescpkg_rs::prelude::SignedRatio::from_ratio_const(0.0));
    }

    /// Update the motor telemetry fields in place without copying the full snapshot.
    pub fn update_motor_fields(
        &mut self,
        motor_battery_voltage: BatteryVoltage,
        electrical_speed: ElectricalSpeed,
        vehicle_speed: VehicleSpeed,
        currents: FloatOutBoyRealtimeMotorCurrents,
        duty_cycle: DutyCycle,
        foc_id_current: Option<MotorCurrent>,
    ) {
        self.motor_battery_voltage = motor_battery_voltage;
        self.electrical_speed = electrical_speed;
        self.vehicle_speed = vehicle_speed;
        self.currents = currents;
        self.duty_cycle = duty_cycle;
        self.foc_id_current = foc_id_current;
    }

    /// Update the IMU runtime fields in place without copying the full snapshot.
    pub fn update_imu_runtime_fields(
        &mut self,
        balance_pitch: Angle,
        roll: Angle,
        pitch: Angle,
        ride_state: FloatOutBoyRideState,
        beep_reason: FloatOutBoyBeepReason,
    ) {
        self.balance_pitch = balance_pitch;
        self.roll = roll;
        self.pitch = pitch;
        self.ride_state = ride_state;
        self.beep_reason = beep_reason;
    }

    /// Update the charging state and measurements in place without copying the full snapshot.
    pub fn update_charging_fields(
        &mut self,
        ride_state: FloatOutBoyRideState,
        charging_current: BatteryCurrent,
        charging_voltage: BatteryVoltage,
    ) {
        self.ride_state = ride_state;
        self.charging_current = charging_current;
        self.charging_voltage = charging_voltage;
    }

    /// Update the motor battery voltage in place.
    pub fn set_motor_battery_voltage(&mut self, motor_battery_voltage: BatteryVoltage) {
        self.motor_battery_voltage = motor_battery_voltage;
    }

    /// Update the duty cycle in place.
    pub fn set_duty_cycle(&mut self, duty_cycle: DutyCycle) {
        self.duty_cycle = duty_cycle;
    }

    /// Update the motor temperatures in place.
    pub fn set_temperatures(&mut self, temperatures: FloatOutBoyRealtimeMotorTemperatures) {
        self.temperatures = temperatures;
    }

    /// Update the mode-2 slower telemetry fields in place.
    pub fn set_mode2_telemetry(
        &mut self,
        distance_abs: TripDistance,
        temperatures: FloatOutBoyRealtimeMotorTemperatures,
    ) {
        self.distance_abs = distance_abs;
        self.temperatures = temperatures;
    }

    /// Update the mode-3 ride totals in place.
    pub fn set_mode3_telemetry(
        &mut self,
        odometer: OdometerMeters,
        discharged_charge: AmpHoursDischarged,
        charged_charge: AmpHoursCharged,
        discharged_energy: WattHoursDischarged,
        charged_energy: WattHoursCharged,
        battery_level: BatteryLevel,
    ) {
        self.odometer = odometer;
        self.discharged_charge = discharged_charge;
        self.charged_charge = charged_charge;
        self.discharged_energy = discharged_energy;
        self.charged_energy = charged_energy;
        self.battery_level = battery_level;
    }

    /// Encode the source-compatible response for a parsed all-data request.
    ///
    /// The byte order and mode gates mirror `cmd_send_all_data` in upstream
    /// `third_party/float-out-boy/src/main.c:1313-1399`.
    #[inline(never)]
    #[must_use]
    pub fn encode_response(
        &self,
        request: FloatOutBoyAllDataRequest,
    ) -> FloatOutBoyAllDataResponse {
        let mode = request.mode();
        let mut response = FloatOutBoyAllDataResponse::new();
        response.extend(&self.encode_base_response(mode.source_id()));
        if mode.includes_mode2() {
            response.extend(&self.mode2_wire_block().to_wire_bytes());
        }
        if mode.includes_mode3() {
            response.extend(&self.mode3_wire_block().to_wire_bytes());
        }
        if mode.includes_mode4() {
            response.extend(&self.mode4_wire_block().to_wire_bytes());
        }
        response
    }
}

fn scaled_u8(value: f32, scale: f32) -> u8 {
    // C map: packet helpers use direct scale/cast encoding for compact
    // integer fields at `third_party/float-out-boy/src/main.c:1328-1399`.
    saturating_trunc_f32_to_u8(value * scale)
}

fn nonnegative_scaled_u8(value: f32, scale: f32) -> u8 {
    // C map: zero-clamp the temperature and battery placeholders before the
    // compact packet cast at `third_party/float-out-boy/src/main.c:1373-1395`.
    scaled_u8(value.max(0.0), scale)
}

fn offset_scaled_u8(value: f32, scale: f32, offset: f32) -> u8 {
    // C map: compact packet helpers add a fixed offset before the integer cast
    // at `third_party/float-out-boy/src/main.c:1241-1399`.
    saturating_trunc_f32_to_u8(value * scale + offset)
}
