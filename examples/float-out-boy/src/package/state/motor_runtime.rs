use super::FloatOutBoyPackageState;
use super::limits::traction_loss;
use super::motor_kinematics::MOTOR_KINEMATICS_CONFIG;
use crate::protocol::FloatOutBoyRealtimeMotorCurrents;
use vescpkg_rs::prelude::{Current, Frequency, Ratio, Resistance, SampleRate, SignedRatio};
use vescpkg_rs::{
    BatteryCellCount, BatteryCurrent, BatteryVoltage, DCurrent, DVoltage, DirectionalCurrentLimits,
    DirectionalMotorCurrent, DutyCycle, DutyCycleLimit, ElectricalSpeed, FirmwareFault,
    FluxLinkage, Inductance, InputCurrent, InputVoltage, MosfetTemperature, MotorCurrent,
    MotorCurrentLimit, MotorTelemetry, MotorTemperature, QCurrent, QVoltage, SignedTripDistance,
    TemperatureLimitStart, TotalMotorCurrent, VehicleSpeed,
};

const CURRENT_FILTER_Q: f32 = 0.707;
const DEFAULT_CURRENT_FILTER_FREQUENCY: Frequency = Frequency::from_hertz(20.0);
const MOTOR_DATA_EMA_CUTOFF: Frequency = Frequency::from_hertz(1.0);

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(in crate::package) struct TrailOnlineIdMotorSample {
    pub(in crate::package) v_bus: InputVoltage,
    pub(in crate::package) i_batt_unfiltered: InputCurrent,
    pub(in crate::package) foc_i_d: Option<DCurrent>,
    pub(in crate::package) foc_i_q: Option<QCurrent>,
    pub(in crate::package) foc_v_d: Option<DVoltage>,
    pub(in crate::package) foc_v_q: Option<QVoltage>,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(in crate::package) struct MotorConfigSnapshot {
    pub(super) duty_max_with_margin: DutyCycleLimit,
    pub(super) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(super) battery_current_limits: DirectionalCurrentLimits<InputCurrent>,
    pub(super) mosfet_temperature_limit_start: TemperatureLimitStart,
    pub(super) mosfet_temperature_limit_end: vescpkg_rs::TemperatureLimitEnd,
    pub(super) motor_temperature_limit_start: TemperatureLimitStart,
    pub(super) motor_temperature_limit_end: vescpkg_rs::TemperatureLimitEnd,
    pub(super) temp_accel_dec: Ratio,
    pub(super) battery_cell_count: Option<BatteryCellCount>,
    pub(super) motor_torque_constant: Option<crate::motor_torque::MotorTorqueConstant>,
    pub(super) wheel_radius: Option<crate::trail::WheelRadius>,
    pub(super) foc_motor_r: Resistance,
    pub(super) foc_motor_l: Inductance,
    pub(super) foc_motor_flux_linkage: FluxLinkage,
    #[cfg(test)]
    pub(super) initialized: bool,
}

pub(super) fn current_filter_frequency(configured: Frequency) -> Frequency {
    if configured < Frequency::from_hertz(1.0) {
        DEFAULT_CURRENT_FILTER_FREQUENCY
    } else {
        configured
    }
}

pub(in crate::package) fn wheel_radius_from_firmware_diameter(
    wheel_diameter: vescpkg_rs::prelude::Distance,
) -> Option<crate::trail::WheelRadius> {
    crate::trail::WheelRadius::try_new(wheel_diameter.as_meters() * 0.5)
}

pub(in crate::package) fn snapshot_motor_config(
    telemetry: &impl MotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
) -> MotorConfigSnapshot {
    MotorConfigSnapshot {
        duty_max_with_margin: telemetry
            .duty_cycle_limit()
            .reduced_by(traction_loss::DUTY_MARGIN),
        motor_current_limits: DirectionalCurrentLimits::new(
            telemetry.drive_current_limit(),
            telemetry.brake_current_limit(),
        ),
        battery_current_limits: DirectionalCurrentLimits::new(
            settings.input_current_max(),
            settings.input_current_min(),
        ),
        mosfet_temperature_limit_start: telemetry.mosfet_temperature_limit_start(),
        mosfet_temperature_limit_end: settings.mosfet_temperature_end(),
        motor_temperature_limit_start: telemetry.motor_temperature_limit_start(),
        motor_temperature_limit_end: settings.motor_temperature_end(),
        temp_accel_dec: settings.temperature_acceleration_decrease(),
        battery_cell_count: telemetry.battery_cell_count(),
        motor_torque_constant: Some(
            crate::motor_torque::motor_torque_constant_from_firmware_config(
                settings.foc_motor_flux_linkage(),
                settings.motor_pole_count().ok(),
            ),
        ),
        wheel_radius: wheel_radius_from_firmware_diameter(settings.wheel_diameter()),
        foc_motor_r: settings.foc_motor_resistance(),
        foc_motor_l: settings.foc_motor_inductance(),
        foc_motor_flux_linkage: settings.foc_motor_flux_linkage(),
        #[cfg(test)]
        initialized: true,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct MotorRuntimeSnapshot {
    pub(in crate::package) sampled_at: Option<vescpkg_rs::prelude::TimestampTicks>,
    pub(super) battery_current: InputCurrent,
    pub(super) battery_current_unfiltered: InputCurrent,
    pub(super) duty_cycle: DutyCycle,
    pub(super) signed_trip_distance: SignedTripDistance,
    pub(super) mosfet_temperature: MosfetTemperature,
    pub(super) motor_temperature: MotorTemperature,
    pub(super) directional_motor_current: DirectionalMotorCurrent,
    pub(super) electrical_speed: ElectricalSpeed,
    pub(super) input_voltage: InputVoltage,
    pub(super) vehicle_speed: VehicleSpeed,
    pub(super) motor_current: TotalMotorCurrent,
    pub(super) d_axis_current: Option<DCurrent>,
    pub(super) q_axis_current: Option<QCurrent>,
    pub(super) d_axis_voltage: Option<DVoltage>,
    pub(super) q_axis_voltage: Option<QVoltage>,
    pub(super) firmware_fault: FirmwareFault,
}

pub(in crate::package) fn snapshot_motor_runtime(
    telemetry: &impl MotorTelemetry,
) -> MotorRuntimeSnapshot {
    MotorRuntimeSnapshot {
        sampled_at: None,
        battery_current: telemetry.battery_current(),
        battery_current_unfiltered: telemetry.battery_current_unfiltered(),
        duty_cycle: telemetry.duty_cycle(),
        signed_trip_distance: telemetry.signed_trip_distance(),
        mosfet_temperature: telemetry.mosfet_temperature(),
        motor_temperature: telemetry.motor_temperature(),
        directional_motor_current: telemetry.directional_motor_current(),
        electrical_speed: telemetry.electrical_speed(),
        input_voltage: telemetry.input_voltage(),
        vehicle_speed: telemetry.vehicle_speed(),
        motor_current: telemetry.motor_current(),
        d_axis_current: telemetry.d_axis_current(),
        q_axis_current: telemetry.q_axis_current(),
        d_axis_voltage: telemetry.d_axis_voltage(),
        q_axis_voltage: telemetry.q_axis_voltage(),
        firmware_fault: telemetry.firmware_fault(),
    }
}

pub(super) fn refresh_config(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
) {
    state.motor_config = snapshot_motor_config(telemetry, settings);
}

pub(super) fn refresh(
    state: &mut FloatOutBoyPackageState,
    telemetry: &MotorRuntimeSnapshot,
    elapsed: vescpkg_rs::prelude::VescSeconds,
) {
    // C map: Float Out Boy v1.2.1 updates motor fields in `motor_data_update` at
    // `third_party/float-out-boy/src/motor_data.c:108-145`. Battery current uses the same first-order
    // smoothing expression from `third_party/float-out-boy/src/motor_data.c:140`; the package main
    // loop invokes this refresh before control aggregation like the source loop.
    let previous_battery_current = state.all_data_payloads.battery_current().current();
    let next_battery_current = telemetry.battery_current.current();
    let previous_duty_cycle = state.all_data_payloads.duty_cycle().ratio();
    let motor_duty = telemetry.duty_cycle.magnitude();
    let smoothing = vescpkg_rs::ema_alpha(
        MOTOR_DATA_EMA_CUTOFF,
        state.frequency_trackers.main.filter_frequency(),
    );
    state.motor_duty_raw = motor_duty;
    state.motor_distance = telemetry.signed_trip_distance.distance();
    state.mosfet_temperature = telemetry.mosfet_temperature;
    state.motor_temperature = telemetry.motor_temperature;
    let directional_current = telemetry.directional_motor_current;
    let filtered_current = DirectionalMotorCurrent::new(Current::from_amps(
        state
            .motor_current_filter
            .process(directional_current.current().as_amps()),
    ));
    let electrical_speed = telemetry.electrical_speed;
    let motor_erpm = electrical_speed.rpm();
    // Upstream averages acceleration over `ACCEL_ARRAY_SIZE == 40` samples
    // in `third_party/float-out-boy/src/motor_data.c:128-133`.
    state.motor_kinematics.0.record(motor_erpm, elapsed);
    state.trail_motor_id_sample = TrailOnlineIdMotorSample {
        v_bus: telemetry.input_voltage,
        i_batt_unfiltered: telemetry.battery_current_unfiltered,
        foc_i_d: telemetry.d_axis_current,
        foc_i_q: telemetry.q_axis_current,
        foc_v_d: telemetry.d_axis_voltage,
        foc_v_q: telemetry.q_axis_voltage,
    };
    state.all_data_payloads.update_motor_fields(
        BatteryVoltage::new(telemetry.input_voltage.voltage()),
        electrical_speed,
        telemetry.vehicle_speed,
        FloatOutBoyRealtimeMotorCurrents::new(
            MotorCurrent::new(telemetry.motor_current.current()),
            directional_current,
            filtered_current,
            BatteryCurrent::new(previous_battery_current.lerp(next_battery_current, smoothing)),
        ),
        DutyCycle::new(previous_duty_cycle.lerp(SignedRatio::from(motor_duty), smoothing)),
        // Upstream compact all-data reads optional `VESC_IF->foc_get_id` at
        // `third_party/float-out-boy/src/main.c:1364-1368` and writes 222 when the slot is absent.
        telemetry
            .d_axis_current
            .map(|current| MotorCurrent::new(current.current())),
    );
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn reconfigure_filters(state: &mut FloatOutBoyPackageState, frequency: SampleRate) {
    state.motor_current_filter.configure(
        current_filter_frequency(state.serialized_config.motor_current_filter_frequency()),
        frequency,
        CURRENT_FILTER_Q,
    );
    MOTOR_KINEMATICS_CONFIG.configure(&mut state.motor_kinematics.0, frequency);
}
