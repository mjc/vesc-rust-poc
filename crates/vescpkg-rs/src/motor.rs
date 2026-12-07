//! Motor telemetry helpers built on firmware motor-control table slots.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::CStr;

use crate::types::{
    AbsoluteTachometerSteps, AmpHoursCharged, AmpHoursDischarged, AverageMosfetTemperature,
    AverageMotorCurrent, AverageMotorTemperature, AveragePower, AverageVehicleSpeed,
    BatteryCellCount, BatteryLevel, BatteryLevelSnapshot, BrakeCurrent, BrakeCurrentRelative,
    CurrentOffDelay, CurrentRelative, DCurrent, DVoltage, DirectionalMotorCurrent, DutyCycle,
    DutyCycleLimit, ElectricalSpeed, EnergyCounterReset, FirmwareFault, FirmwareFaultWireCode,
    HandbrakeCurrent, HandbrakeRelative, InputCurrent, InputVoltage, MosfetTemperature,
    MotorCurrent, MotorCurrentLimit, MotorSelection, MotorSelectionError, MotorStatisticDuration,
    MotorTemperature, PeakMosfetTemperature, PeakMotorCurrent, PeakMotorTemperature, PeakPower,
    PeakVehicleSpeed, PidPosition, PidPositionOffsetPersistence, QCurrent, QVoltage,
    SignedTripDistance, TachometerReset, TachometerSteps, TemperatureLimitStart, TotalMotorCurrent,
    TripDistance, VehicleSpeed, WattHoursCharged, WattHoursDischarged,
};
use crate::units::{Charge, Distance, Energy, Power, Rpm, Speed, Temperature, Voltage};
use crate::units::{Current, Frequency, OdometerMeters, Ratio, SignedRatio, VescSeconds};
use crate::{PwmCallback, PwmCallbackError, PwmCallbackLease};

/// Outcome of waiting for firmware to release motor output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorReleaseOutcome {
    /// The motor output was released before the timeout elapsed.
    Released,
    /// The timeout elapsed before the motor output was released.
    TimedOut,
}

/// Failure returned before an invalid motor command reaches firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum MotorCommandError {
    /// A floating-point command value is NaN or infinite.
    NonFinite,
}

impl_error!(MotorCommandError {
    NonFinite => "motor command must be finite",
});

#[cfg_attr(test, allow(dead_code))]
fn ensure_finite(value: f32) -> Result<(), MotorCommandError> {
    value
        .is_finite()
        .then_some(())
        .ok_or(MotorCommandError::NonFinite)
}

impl MotorReleaseOutcome {
    /// Return whether firmware reported that motor output was released.
    #[must_use]
    pub const fn is_released(self) -> bool {
        matches!(self, Self::Released)
    }

    /// Return whether the release wait elapsed without releasing output.
    #[must_use]
    pub const fn is_timed_out(self) -> bool {
        matches!(self, Self::TimedOut)
    }
}

/// Positive and negative current limits selected by the current direction.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct DirectionalCurrentLimits<T> {
    positive: T,
    negative: T,
}

impl<T: Copy> DirectionalCurrentLimits<T> {
    /// Build a directional limit pair.
    #[must_use]
    pub const fn new(positive: T, negative: T) -> Self {
        Self { positive, negative }
    }

    /// Return the limit for the current's sign; zero uses the positive limit.
    #[must_use]
    pub const fn for_current(self, current: Current) -> T {
        if current.is_negative() {
            self.negative
        } else {
            self.positive
        }
    }

    /// Return the positive-current limit.
    #[must_use]
    pub const fn positive(self) -> T {
        self.positive
    }

    /// Return the negative-current limit.
    #[must_use]
    pub const fn negative(self) -> T {
        self.negative
    }
}

/// Return the bounded magnitude of current relative to a signed current limit.
#[must_use]
pub fn current_limit_saturation(current: Current, limit: Current) -> Ratio {
    let limit = limit.abs();
    if limit.is_positive() {
        Ratio::clamped(current.abs().as_amps() / limit.as_amps())
    } else {
        Ratio::ZERO
    }
}

fn motor_release_outcome(released: bool) -> MotorReleaseOutcome {
    if released {
        MotorReleaseOutcome::Released
    } else {
        MotorReleaseOutcome::TimedOut
    }
}

const CFG_PARAM_L_CURRENT_MAX: vescpkg_rs_sys::CfgParam = vescpkg_rs_sys::CfgParam::L_CURRENT_MAX;
const CFG_PARAM_L_CURRENT_MIN: vescpkg_rs_sys::CfgParam = vescpkg_rs_sys::CfgParam::L_CURRENT_MIN;
const CFG_PARAM_L_TEMP_FET_START: vescpkg_rs_sys::CfgParam =
    vescpkg_rs_sys::CfgParam::L_TEMP_FET_START;
const CFG_PARAM_L_TEMP_MOTOR_START: vescpkg_rs_sys::CfgParam =
    vescpkg_rs_sys::CfgParam::L_TEMP_MOTOR_START;
const CFG_PARAM_L_MAX_DUTY: vescpkg_rs_sys::CfgParam = vescpkg_rs_sys::CfgParam::L_MAX_DUTY;
const CFG_PARAM_SI_BATTERY_CELLS: vescpkg_rs_sys::CfgParam =
    vescpkg_rs_sys::CfgParam::SI_BATTERY_CELLS;

/// Motor telemetry operations backed by firmware slots.
pub trait MotorTelemetryBindings {
    /// Return the current motor electrical RPM.
    ///
    /// Float Out Boy v1.2.1 reads `mc_get_rpm()` in `src/motor_data.c:108`; the VESC
    /// ABI slot is declared at `vesc_pkg_lib/vesc_c_if.h:450`.
    fn electrical_speed(&self) -> ElectricalSpeed;
    /// Return firmware-calculated vehicle speed.
    ///
    /// Float Out Boy v1.2.1 reads `mc_get_speed()` in `src/motor_data.c:118`; the
    /// VESC ABI slot is declared at `vesc_pkg_lib/vesc_c_if.h:470`.
    fn vehicle_speed(&self) -> VehicleSpeed;
    /// Return filtered total motor current.
    ///
    /// Float Out Boy v1.2.1 reads `mc_get_tot_current_filtered()` in
    /// `src/motor_data.c:120`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:456`.
    fn motor_current(&self) -> TotalMotorCurrent;
    /// Return instantaneous total motor current.
    fn motor_current_unfiltered(&self) -> TotalMotorCurrent;
    /// Return filtered motor current with the configured motor direction applied.
    fn directional_motor_current(&self) -> DirectionalMotorCurrent;
    /// Return instantaneous total motor current with motor direction applied.
    fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent;
    /// Return the configured positive motor-current limit.
    ///
    /// Float Out Boy v1.2.1 reads `CFG_PARAM_l_current_max` through `get_cfg_float`
    /// in `src/motor_data.c:91`; the VESC config id is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:243`.
    fn drive_current_limit(&self) -> MotorCurrentLimit;
    /// Return the configured braking-current magnitude.
    ///
    /// Float Out Boy v1.2.1 stores `fabsf(CFG_PARAM_l_current_min)` in
    /// `src/motor_data.c:90`; the VESC config id is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:244`.
    fn brake_current_limit(&self) -> MotorCurrentLimit;
    /// Return the configured MOSFET temperature limit-start threshold.
    fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart;
    /// Return the configured motor temperature limit-start threshold.
    fn motor_temperature_limit_start(&self) -> TemperatureLimitStart;
    /// Return the configured maximum duty-cycle limit.
    ///
    /// Float Out Boy v1.2.1 reads `CFG_PARAM_l_max_duty` through `get_cfg_float`
    /// in `src/motor_data.c:97`; the VESC config id is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:271` and has ABI value 22.
    fn duty_cycle_limit(&self) -> DutyCycleLimit;
    /// Return the configured battery cell count, when positive and representable.
    fn battery_cell_count(&self) -> Option<BatteryCellCount>;
    /// Return filtered input/battery current.
    ///
    /// Float Out Boy v1.2.1 reads `mc_get_tot_current_in_filtered()` in
    /// `src/motor_data.c:140`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:460`.
    fn battery_current(&self) -> InputCurrent;
    /// Return instantaneous input/battery current.
    fn battery_current_unfiltered(&self) -> InputCurrent;
    /// Return average motor power statistics.
    fn average_power(&self) -> AveragePower;
    /// Return peak motor power statistics.
    fn peak_power(&self) -> PeakPower;
    /// Return average vehicle speed statistics.
    fn average_speed(&self) -> AverageVehicleSpeed;
    /// Return peak vehicle speed statistics.
    fn peak_speed(&self) -> PeakVehicleSpeed;
    /// Return average motor current statistics.
    fn average_motor_current(&self) -> AverageMotorCurrent;
    /// Return peak motor current statistics.
    fn peak_motor_current(&self) -> PeakMotorCurrent;
    /// Return average MOSFET temperature statistics.
    fn average_mosfet_temperature(&self) -> AverageMosfetTemperature;
    /// Return peak MOSFET temperature statistics.
    fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature;
    /// Return average motor temperature statistics.
    fn average_motor_temperature(&self) -> AverageMotorTemperature;
    /// Return peak motor temperature statistics.
    fn peak_motor_temperature(&self) -> PeakMotorTemperature;
    /// Return elapsed motor-statistics count time.
    fn statistics_count_time(&self) -> MotorStatisticDuration;
    /// Return the current signed duty cycle.
    ///
    /// The firmware value is clamped to the signed ratio range, with NaN
    /// normalized to zero.
    ///
    /// VESC applies motor direction in `mc_interface_get_duty_cycle_now`; the
    /// ABI slot is declared at `vesc_pkg_lib/vesc_c_if.h:448`.
    fn duty_cycle(&self) -> DutyCycle;
    /// Return optional FOC d-axis Id current.
    ///
    /// Float Out Boy v1.2.1 reads optional `foc_get_id` while encoding compact
    /// all-data at `src/main.c:1364-1368`; the VESC ABI slot is declared at
    /// `vesc_pkg_lib/vesc_c_if.h:616`.
    fn d_axis_current(&self) -> Option<DCurrent>;
    /// Return optional FOC q-axis Iq current.
    fn q_axis_current(&self) -> Option<QCurrent>;
    /// Return optional FOC d-axis Vd voltage.
    fn d_axis_voltage(&self) -> Option<DVoltage>;
    /// Return optional FOC q-axis Vq voltage.
    fn q_axis_voltage(&self) -> Option<QVoltage>;
    /// Return the absolute distance travelled by the motor/vehicle.
    fn trip_distance(&self) -> TripDistance;
    /// Return signed distance travelled by the motor/vehicle.
    fn signed_trip_distance(&self) -> SignedTripDistance;
    /// Return the firmware PID-position setpoint.
    fn pid_position_setpoint(&self) -> PidPosition;
    /// Return the current firmware PID position.
    fn pid_position(&self) -> PidPosition;
    /// Return the filtered MOSFET/FET temperature.
    fn mosfet_temperature(&self) -> MosfetTemperature;
    /// Return the filtered motor temperature.
    fn motor_temperature(&self) -> MotorTemperature;
    /// Return the stored odometer distance.
    fn odometer(&self) -> OdometerMeters;
    /// Return discharged amp-hours.
    fn amp_hours_discharged(&self) -> AmpHoursDischarged;
    /// Return discharged amp-hours with an explicit preserve/reset policy.
    fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged;
    /// Return charged amp-hours.
    fn amp_hours_charged(&self) -> AmpHoursCharged;
    /// Return charged amp-hours with an explicit preserve/reset policy.
    fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged;
    /// Return discharged watt-hours.
    fn watt_hours_discharged(&self) -> WattHoursDischarged;
    /// Return discharged watt-hours with an explicit preserve/reset policy.
    fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged;
    /// Return charged watt-hours.
    fn watt_hours_charged(&self) -> WattHoursCharged;
    /// Return charged watt-hours with an explicit preserve/reset policy.
    fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged;
    /// Return estimated battery level.
    fn battery_level(&self) -> BatteryLevel;
    /// Return the battery level and firmware-estimated remaining energy.
    fn battery_level_snapshot(&self) -> BatteryLevelSnapshot;
    /// Return the active firmware motor fault code.
    fn firmware_fault(&self) -> FirmwareFault;
    /// Borrow the firmware-provided fault description for this telemetry handle.
    ///
    /// The string is owned by firmware and must not outlive the telemetry borrow.
    fn firmware_fault_description(&self) -> Option<&str>;

    /// Borrow the firmware-provided description for one encoded fault code.
    fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str>;
    /// Return the filtered controller input voltage.
    fn input_voltage(&self) -> InputVoltage;
    /// Return the relative motor tachometer, optionally resetting it.
    fn tachometer(&self, reset: bool) -> TachometerSteps;
    /// Return the absolute motor tachometer, optionally resetting it.
    fn absolute_tachometer(&self, reset: bool) -> AbsoluteTachometerSteps;
    /// Return the current motor-control sampling frequency.
    fn sampling_frequency(&self) -> Frequency;
}

/// Motor-control operations backed by firmware slots.
pub trait MotorControlBindings {
    /// Return whether controller DC calibration has completed.
    fn dc_calibration_done(&self) -> bool;
    /// Register an exclusive low-level PWM callback.
    ///
    /// # Safety
    ///
    /// `callback` must be a valid firmware-compatible callback for the entire
    /// time the returned lease is alive.
    unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError>;
    /// Return the firmware-selected motor-control thread.
    fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError>;
    /// Select the active firmware motor-control thread.
    fn select_motor(&self, motor: MotorSelection);
    /// Reset the firmware motor-command safety timeout.
    ///
    /// Float Out Boy v1.2.1 calls this before motor-control output at
    /// `third_party/float-out-boy/src/motor_control.c:92-93`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:538`.
    fn timeout_reset(&self);
    /// Keep current control enabled after a current command.
    ///
    /// Float Out Boy v1.2.1 sets `0.05f` seconds before sending requested current at
    /// `third_party/float-out-boy/src/motor_control.c:96-99`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:476`.
    fn set_current_off_delay(&self, delay: CurrentOffDelay);
    /// Set motor current in amps.
    ///
    /// Float Out Boy v1.2.1 sends the requested current at
    /// `third_party/float-out-boy/src/motor_control.c:99`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:440`.
    fn set_current(&self, current: MotorCurrent);
    /// Set motor current as a normalized relative command.
    fn set_current_relative(&self, current: CurrentRelative);
    /// Set braking current as a normalized relative command.
    fn set_brake_current_relative(&self, current: BrakeCurrentRelative);
    /// Set the firmware PID speed target.
    fn set_pid_speed(&self, speed: ElectricalSpeed);
    /// Set the firmware PID position target.
    fn set_pid_position(&self, position: PidPosition);
    /// Set motor duty cycle.
    ///
    /// Float Out Boy v1.2.1 sends parking-brake duty zero at
    /// `third_party/float-out-boy/src/motor_control.c:112-114`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:436`.
    fn set_duty_cycle(&self, duty: DutyCycle);
    /// Set motor duty cycle without firmware ramping.
    fn set_duty_cycle_without_ramping(&self, duty: DutyCycle);
    /// Set motor brake current in amps.
    ///
    /// Float Out Boy v1.2.1 sends idle brake current at
    /// `third_party/float-out-boy/src/motor_control.c:115-117`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:441`.
    fn set_brake_current(&self, current: BrakeCurrent);
    /// Set motor handbrake current in amps.
    fn set_handbrake(&self, current: HandbrakeCurrent);
    /// Set motor handbrake as a relative command.
    fn set_handbrake_relative(&self, current: HandbrakeRelative);
    /// Reset accumulated motor statistics.
    fn reset_statistics(&self);
    /// Update the firmware PID-position offset and optionally persist it.
    fn update_pid_position_offset(&self, position: PidPosition, store: bool);
    /// Set the firmware-owned odometer distance in meters.
    fn set_odometer(&self, odometer: OdometerMeters);
    /// Set the relative tachometer and return its previous value.
    fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps;
    /// Release the motor output.
    fn release_motor(&self);
    /// Wait up to `timeout` for the motor output to be released.
    fn wait_for_motor_release(&self, timeout: VescSeconds) -> bool;
}

/// Motor telemetry binding implementation that forwards to the live firmware ABI.
#[derive(Debug, Clone, Copy)]
pub struct RealMotorTelemetryBindings;

/// Motor-control binding implementation that forwards to the live firmware ABI.
#[derive(Debug, Clone, Copy)]
pub struct RealMotorControlBindings;

/// Borrow a static NUL-terminated firmware C string when its bytes are valid ASCII.
///
/// # Safety
///
/// When `ptr` is non-null, it must point to a valid, NUL-terminated C string
/// backed by immutable memory that remains valid for the `'static` lifetime.
unsafe fn ascii_cstr_from_firmware(ptr: *const core::ffi::c_char) -> Option<&'static str> {
    if ptr.is_null() {
        return None;
    }
    // SAFETY: Caller guarantees non-null `ptr` points to a valid NUL-terminated
    // `'static` C string.
    let bytes = unsafe { CStr::from_ptr(ptr) }.to_bytes();
    if !bytes.is_ascii() {
        return None;
    }
    // SAFETY: Every ASCII byte sequence is valid UTF-8.
    Some(unsafe { core::str::from_utf8_unchecked(bytes) })
}

impl MotorTelemetryBindings for RealMotorTelemetryBindings {
    fn electrical_speed(&self) -> ElectricalSpeed {
        // SAFETY: `mc_get_rpm` takes no pointers and reads scalar motor telemetry.
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(unsafe {
            crate::ffi::mc_get_rpm()
        }))
    }

    fn vehicle_speed(&self) -> VehicleSpeed {
        // SAFETY: `mc_get_speed` takes no pointers and reads scalar motor telemetry.
        VehicleSpeed::new(Speed::from_meters_per_second(unsafe {
            crate::ffi::mc_get_speed()
        }))
    }

    fn motor_current(&self) -> TotalMotorCurrent {
        // SAFETY: `mc_get_tot_current_filtered` takes no pointers and reads scalar motor telemetry.
        TotalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_filtered()
        }))
    }

    fn motor_current_unfiltered(&self) -> TotalMotorCurrent {
        // SAFETY: `mc_get_tot_current` takes no pointers and reads scalar motor telemetry.
        TotalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current()
        }))
    }

    fn directional_motor_current(&self) -> DirectionalMotorCurrent {
        // SAFETY: `mc_get_tot_current_directional_filtered` takes no pointers and reads scalar telemetry.
        DirectionalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_directional_filtered()
        }))
    }

    fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent {
        // SAFETY: `mc_get_tot_current_directional` takes no pointers and reads scalar telemetry.
        DirectionalMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_directional()
        }))
    }

    fn drive_current_limit(&self) -> MotorCurrentLimit {
        // SAFETY: `CFG_PARAM_L_CURRENT_MAX` is a valid firmware float parameter ID.
        MotorCurrentLimit::from_positive_current(Current::from_amps(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_CURRENT_MAX)
        }))
    }

    fn brake_current_limit(&self) -> MotorCurrentLimit {
        // SAFETY: `CFG_PARAM_L_CURRENT_MIN` is a valid firmware float parameter ID.
        MotorCurrentLimit::new(Current::from_amps(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_CURRENT_MIN)
        }))
    }

    fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart {
        // SAFETY: `CFG_PARAM_L_TEMP_FET_START` is a valid firmware float parameter ID.
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_TEMP_FET_START)
        }))
    }

    fn motor_temperature_limit_start(&self) -> TemperatureLimitStart {
        // SAFETY: `CFG_PARAM_L_TEMP_MOTOR_START` is a valid firmware float parameter ID.
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::get_cfg_float(CFG_PARAM_L_TEMP_MOTOR_START)
        }))
    }

    fn duty_cycle_limit(&self) -> DutyCycleLimit {
        // SAFETY: `CFG_PARAM_L_MAX_DUTY` is a valid firmware float parameter ID.
        duty_cycle_limit_from_firmware(unsafe { crate::ffi::get_cfg_float(CFG_PARAM_L_MAX_DUTY) })
    }

    fn battery_cell_count(&self) -> Option<BatteryCellCount> {
        // SAFETY: `CFG_PARAM_SI_BATTERY_CELLS` is a valid firmware integer parameter ID.
        battery_cell_count_from_firmware(unsafe {
            crate::ffi::get_cfg_int(CFG_PARAM_SI_BATTERY_CELLS)
        })
    }

    fn battery_current(&self) -> InputCurrent {
        // SAFETY: `mc_get_tot_current_in_filtered` takes no pointers and reads scalar telemetry.
        InputCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_in_filtered()
        }))
    }

    fn battery_current_unfiltered(&self) -> InputCurrent {
        // SAFETY: `mc_get_tot_current_in` takes no pointers and reads scalar telemetry.
        InputCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_get_tot_current_in()
        }))
    }

    fn average_power(&self) -> AveragePower {
        // SAFETY: `mc_stat_power_avg` takes no pointers and reads scalar telemetry.
        AveragePower::new(Power::from_watts(unsafe {
            crate::ffi::mc_stat_power_avg()
        }))
    }

    fn peak_power(&self) -> PeakPower {
        // SAFETY: `mc_stat_power_max` takes no pointers and reads scalar telemetry.
        PeakPower::new(Power::from_watts(unsafe {
            crate::ffi::mc_stat_power_max()
        }))
    }

    fn average_speed(&self) -> AverageVehicleSpeed {
        // SAFETY: `mc_stat_speed_avg` takes no pointers and reads scalar telemetry.
        AverageVehicleSpeed::new(Speed::from_meters_per_second(unsafe {
            crate::ffi::mc_stat_speed_avg()
        }))
    }

    fn peak_speed(&self) -> PeakVehicleSpeed {
        // SAFETY: `mc_stat_speed_max` takes no pointers and reads scalar telemetry.
        PeakVehicleSpeed::new(Speed::from_meters_per_second(unsafe {
            crate::ffi::mc_stat_speed_max()
        }))
    }

    fn average_motor_current(&self) -> AverageMotorCurrent {
        // SAFETY: `mc_stat_current_avg` takes no pointers and reads scalar telemetry.
        AverageMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_stat_current_avg()
        }))
    }

    fn peak_motor_current(&self) -> PeakMotorCurrent {
        // SAFETY: `mc_stat_current_max` takes no pointers and reads scalar telemetry.
        PeakMotorCurrent::new(Current::from_amps(unsafe {
            crate::ffi::mc_stat_current_max()
        }))
    }

    fn average_mosfet_temperature(&self) -> AverageMosfetTemperature {
        // SAFETY: `mc_stat_temp_mosfet_avg` takes no pointers and reads scalar telemetry.
        AverageMosfetTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_mosfet_avg()
        }))
    }

    fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature {
        // SAFETY: `mc_stat_temp_mosfet_max` takes no pointers and reads scalar telemetry.
        PeakMosfetTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_mosfet_max()
        }))
    }

    fn average_motor_temperature(&self) -> AverageMotorTemperature {
        // SAFETY: `mc_stat_temp_motor_avg` takes no pointers and reads scalar telemetry.
        AverageMotorTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_motor_avg()
        }))
    }

    fn peak_motor_temperature(&self) -> PeakMotorTemperature {
        // SAFETY: `mc_stat_temp_motor_max` takes no pointers and reads scalar telemetry.
        PeakMotorTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_stat_temp_motor_max()
        }))
    }

    fn statistics_count_time(&self) -> MotorStatisticDuration {
        // SAFETY: `mc_stat_count_time` takes no pointers and reads scalar telemetry.
        MotorStatisticDuration::new(VescSeconds::from_seconds(unsafe {
            crate::ffi::mc_stat_count_time()
        }))
    }

    fn duty_cycle(&self) -> DutyCycle {
        // SAFETY: `mc_get_duty_cycle_now` takes no pointers and reads scalar telemetry.
        duty_cycle_from_firmware(unsafe { crate::ffi::mc_get_duty_cycle_now() })
    }

    fn d_axis_current(&self) -> Option<DCurrent> {
        // SAFETY: `foc_get_id` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_id() }.map(|amps| DCurrent::new(Current::from_amps(amps)))
    }

    fn q_axis_current(&self) -> Option<QCurrent> {
        // SAFETY: `foc_get_iq` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_iq() }.map(|amps| QCurrent::new(Current::from_amps(amps)))
    }

    fn d_axis_voltage(&self) -> Option<DVoltage> {
        // SAFETY: `foc_get_vd` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_vd() }.map(|volts| DVoltage::new(Voltage::from_volts(volts)))
    }

    fn q_axis_voltage(&self) -> Option<QVoltage> {
        // SAFETY: `foc_get_vq` takes no pointers and reads optional scalar telemetry.
        unsafe { crate::ffi::foc_get_vq() }.map(|volts| QVoltage::new(Voltage::from_volts(volts)))
    }

    fn trip_distance(&self) -> TripDistance {
        // SAFETY: `mc_get_distance_abs` takes no pointers and reads scalar telemetry.
        TripDistance::new(Distance::from_meters(unsafe {
            crate::ffi::mc_get_distance_abs()
        }))
    }

    fn signed_trip_distance(&self) -> SignedTripDistance {
        // SAFETY: `mc_get_distance` takes no pointers and reads scalar telemetry.
        SignedTripDistance::new(Distance::from_meters(unsafe {
            crate::ffi::mc_get_distance()
        }))
    }

    fn pid_position_setpoint(&self) -> PidPosition {
        // SAFETY: `mc_get_pid_pos_set` takes no pointers and reads scalar telemetry.
        PidPosition::new(crate::units::AngleDegrees::from_degrees(unsafe {
            crate::ffi::mc_get_pid_pos_set()
        }))
    }

    fn pid_position(&self) -> PidPosition {
        // SAFETY: `mc_get_pid_pos_now` takes no pointers and reads scalar telemetry.
        PidPosition::new(crate::units::AngleDegrees::from_degrees(unsafe {
            crate::ffi::mc_get_pid_pos_now()
        }))
    }

    fn mosfet_temperature(&self) -> MosfetTemperature {
        // SAFETY: `mc_temp_fet_filtered` takes no pointers and reads scalar telemetry.
        MosfetTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_temp_fet_filtered()
        }))
    }

    fn motor_temperature(&self) -> MotorTemperature {
        // SAFETY: `mc_temp_motor_filtered` takes no pointers and reads scalar telemetry.
        MotorTemperature::new(Temperature::from_degrees_celsius(unsafe {
            crate::ffi::mc_temp_motor_filtered()
        }))
    }

    fn odometer(&self) -> OdometerMeters {
        // SAFETY: `mc_get_odometer` takes no pointers and reads scalar telemetry.
        OdometerMeters::from_meters(unsafe { crate::ffi::mc_get_odometer() })
    }

    fn amp_hours_discharged(&self) -> AmpHoursDischarged {
        self.amp_hours_discharged_with(EnergyCounterReset::Preserve)
    }

    fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged {
        // SAFETY: `mc_get_amp_hours` takes a boolean scalar with no pointer preconditions.
        AmpHoursDischarged::new(Charge::from_amp_hours(unsafe {
            crate::ffi::mc_get_amp_hours(reset.resets())
        }))
    }

    fn amp_hours_charged(&self) -> AmpHoursCharged {
        self.amp_hours_charged_with(EnergyCounterReset::Preserve)
    }

    fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged {
        // SAFETY: `mc_get_amp_hours_charged` takes a boolean scalar with no pointer preconditions.
        AmpHoursCharged::new(Charge::from_amp_hours(unsafe {
            crate::ffi::mc_get_amp_hours_charged(reset.resets())
        }))
    }

    fn watt_hours_discharged(&self) -> WattHoursDischarged {
        self.watt_hours_discharged_with(EnergyCounterReset::Preserve)
    }

    fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged {
        // SAFETY: `mc_get_watt_hours` takes a boolean scalar with no pointer preconditions.
        WattHoursDischarged::new(Energy::from_watt_hours(unsafe {
            crate::ffi::mc_get_watt_hours(reset.resets())
        }))
    }

    fn watt_hours_charged(&self) -> WattHoursCharged {
        self.watt_hours_charged_with(EnergyCounterReset::Preserve)
    }

    fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged {
        // SAFETY: `mc_get_watt_hours_charged` takes a boolean scalar with no pointer preconditions.
        WattHoursCharged::new(Energy::from_watt_hours(unsafe {
            crate::ffi::mc_get_watt_hours_charged(reset.resets())
        }))
    }

    fn battery_level(&self) -> BatteryLevel {
        self.battery_level_snapshot().level()
    }

    fn battery_level_snapshot(&self) -> BatteryLevelSnapshot {
        let mut watt_hours_remaining = 0.0;
        // SAFETY: `&raw mut watt_hours_remaining` points to a valid, aligned writable `f32`.
        let level = unsafe { crate::ffi::mc_get_battery_level(&raw mut watt_hours_remaining) };
        BatteryLevelSnapshot::new(
            BatteryLevel::from_fraction(level),
            crate::WattHoursRemaining::new(Energy::from_watt_hours(watt_hours_remaining)),
        )
    }

    fn firmware_fault(&self) -> FirmwareFault {
        // C map: `mc_get_fault` returns the `mc_fault_code` enum declared at
        // `third_party/vesc_pkg_lib/vesc_c_if.h:84-112` (the function slot is
        // `:434`). Keep the raw integer conversion private to this boundary so
        // unknown firmware values cannot leak into the public SDK API.
        // SAFETY: `mc_get_fault` takes no pointers and returns a firmware fault code scalar.
        FirmwareFault::from_raw_code(unsafe { crate::ffi::mc_get_fault() }.0.cast_signed())
    }

    fn firmware_fault_description(&self) -> Option<&str> {
        // SAFETY: `mc_get_fault` takes no pointers and returns a firmware fault code scalar.
        let fault = unsafe { crate::ffi::mc_get_fault() };
        // SAFETY: `mc_fault_to_string` takes a scalar fault code and returns null or a static C string.
        let ptr = unsafe { crate::ffi::mc_fault_to_string(fault) };
        // SAFETY: Firmware `mc_fault_to_string` returns null or a static
        // NUL-terminated C string literal from firmware flash.
        unsafe { ascii_cstr_from_firmware(ptr) }
    }

    fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str> {
        let fault = vescpkg_rs_sys::FaultCode(u32::from(code.wire_code()));
        // SAFETY: `mc_fault_to_string` takes a scalar fault code and returns null or a static C string.
        let ptr = unsafe { crate::ffi::mc_fault_to_string(fault) };
        // SAFETY: Firmware `mc_fault_to_string` returns null or a static
        // NUL-terminated C string literal from firmware flash.
        unsafe { ascii_cstr_from_firmware(ptr) }
    }

    fn input_voltage(&self) -> InputVoltage {
        // SAFETY: `mc_get_input_voltage_filtered` takes no pointers and reads scalar telemetry.
        InputVoltage::new(Voltage::from_volts(unsafe {
            crate::ffi::mc_get_input_voltage_filtered()
        }))
    }

    fn tachometer(&self, reset: bool) -> TachometerSteps {
        // SAFETY: `mc_get_tachometer_value` takes a boolean scalar with no pointer preconditions.
        TachometerSteps::new(crate::units::TachometerSteps::from_steps(unsafe {
            crate::ffi::mc_get_tachometer_value(reset)
        }))
    }

    fn absolute_tachometer(&self, reset: bool) -> AbsoluteTachometerSteps {
        // SAFETY: `mc_get_tachometer_abs_value` takes a boolean scalar with no pointer preconditions.
        AbsoluteTachometerSteps::new(crate::units::TachometerSteps::from_steps(unsafe {
            crate::ffi::mc_get_tachometer_abs_value(reset)
        }))
    }

    fn sampling_frequency(&self) -> Frequency {
        // SAFETY: `mc_get_sampling_frequency_now` takes no pointers and reads scalar telemetry.
        Frequency::from_hertz(unsafe { crate::ffi::mc_get_sampling_frequency_now() })
    }
}

impl MotorControlBindings for RealMotorControlBindings {
    fn dc_calibration_done(&self) -> bool {
        // SAFETY: `mc_dccal_done` takes no pointers and reads a firmware status flag.
        unsafe { crate::ffi::mc_dccal_done() }
    }

    unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError> {
        // SAFETY: the caller upholds the PWM callback lifetime and ISR-context contract.
        unsafe { PwmCallbackLease::register(callback) }
    }

    fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError> {
        // SAFETY: `mc_get_motor_thread` takes no pointers and returns a motor thread index scalar.
        MotorSelection::try_from(unsafe { crate::ffi::mc_get_motor_thread() })
    }

    fn select_motor(&self, motor: MotorSelection) {
        // SAFETY: `motor.index()` is a validated firmware motor-thread index scalar.
        unsafe { crate::ffi::mc_select_motor_thread(motor.index()) };
    }

    fn timeout_reset(&self) {
        // SAFETY: `timeout_reset` takes no pointers and refreshes firmware's command timeout.
        unsafe { crate::ffi::timeout_reset() };
    }

    fn set_current_off_delay(&self, delay: CurrentOffDelay) {
        // SAFETY: `mc_set_current_off_delay` takes a scalar duration with no pointer preconditions.
        unsafe { crate::ffi::mc_set_current_off_delay(delay.duration().as_seconds()) };
    }

    fn set_current(&self, current: MotorCurrent) {
        // SAFETY: `mc_set_current` takes a scalar current with no pointer preconditions.
        unsafe { crate::ffi::mc_set_current(current.current().as_amps()) };
    }

    fn set_current_relative(&self, current: CurrentRelative) {
        // SAFETY: `mc_set_current_rel` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_current_rel(current.ratio().as_ratio()) };
    }

    fn set_brake_current_relative(&self, current: BrakeCurrentRelative) {
        // SAFETY: `mc_set_brake_current_rel` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_brake_current_rel(current.ratio().as_ratio()) };
    }

    fn set_pid_speed(&self, speed: ElectricalSpeed) {
        // SAFETY: `mc_set_pid_speed` takes a scalar electrical RPM with no pointer preconditions.
        unsafe { crate::ffi::mc_set_pid_speed(speed.rpm().as_revolutions_per_minute()) };
    }

    fn set_pid_position(&self, position: PidPosition) {
        // SAFETY: `mc_set_pid_pos` takes a scalar angle with no pointer preconditions.
        unsafe { crate::ffi::mc_set_pid_pos(position.angle().as_degrees()) };
    }

    fn set_duty_cycle(&self, duty: DutyCycle) {
        // SAFETY: `mc_set_duty` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_duty(duty.ratio().as_ratio()) };
    }

    fn set_duty_cycle_without_ramping(&self, duty: DutyCycle) {
        // SAFETY: `mc_set_duty_noramp` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_duty_noramp(duty.ratio().as_ratio()) };
    }

    fn set_brake_current(&self, current: BrakeCurrent) {
        // SAFETY: `mc_set_brake_current` takes a scalar current with no pointer preconditions.
        unsafe { crate::ffi::mc_set_brake_current(current.current().as_amps()) };
    }

    fn set_handbrake(&self, current: HandbrakeCurrent) {
        // SAFETY: `mc_set_handbrake` takes a scalar current with no pointer preconditions.
        unsafe { crate::ffi::mc_set_handbrake(current.current().as_amps()) };
    }

    fn set_handbrake_relative(&self, current: HandbrakeRelative) {
        // SAFETY: `mc_set_handbrake_rel` takes a bounded scalar ratio with no pointer preconditions.
        unsafe { crate::ffi::mc_set_handbrake_rel(current.ratio().as_ratio()) };
    }

    fn reset_statistics(&self) {
        // SAFETY: `mc_stat_reset` takes no pointers and resets firmware motor statistics.
        unsafe { crate::ffi::mc_stat_reset() };
    }

    fn update_pid_position_offset(&self, position: PidPosition, store: bool) {
        // SAFETY: `mc_update_pid_pos_offset` takes scalar angle and persistence flags.
        unsafe { crate::ffi::mc_update_pid_pos_offset(position.angle().as_degrees(), store) };
    }

    fn set_odometer(&self, odometer: OdometerMeters) {
        // SAFETY: `mc_set_odometer` takes a scalar meter count with no pointer preconditions.
        unsafe { crate::ffi::mc_set_odometer(odometer.as_meters()) };
    }

    fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps {
        // SAFETY: `mc_set_tachometer_value` takes a scalar step count with no pointer preconditions.
        TachometerSteps::new(crate::units::TachometerSteps::from_steps(unsafe {
            crate::ffi::mc_set_tachometer_value(steps.steps().as_steps())
        }))
    }

    fn release_motor(&self) {
        // SAFETY: `mc_release_motor` takes no pointers and releases the firmware motor output.
        unsafe { crate::ffi::mc_release_motor() };
    }

    fn wait_for_motor_release(&self, timeout: VescSeconds) -> bool {
        // SAFETY: `mc_wait_for_motor_release` takes a scalar timeout with no pointer preconditions.
        unsafe { crate::ffi::mc_wait_for_motor_release(timeout.as_seconds()) }
    }
}

fn duty_cycle_from_firmware(raw_duty: f32) -> DutyCycle {
    DutyCycle::new(SignedRatio::clamped(if raw_duty.is_nan() {
        0.0
    } else {
        raw_duty
    }))
}

fn duty_cycle_limit_from_firmware(raw_limit: f32) -> DutyCycleLimit {
    DutyCycleLimit::new(Ratio::clamped(if raw_limit.is_nan() {
        0.0
    } else {
        raw_limit
    }))
}

fn battery_cell_count_from_firmware(raw_count: i32) -> Option<BatteryCellCount> {
    u16::try_from(raw_count)
        .ok()
        .and_then(|count| BatteryCellCount::try_new(count).ok())
}

/// High-level motor telemetry API built on a binding implementation.
#[derive(Debug, Clone, Copy)]
pub struct MotorTelemetryApi<B> {
    bindings: B,
}

/// Concrete `Copy` handle for live firmware motor telemetry.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareMotorTelemetry {
    api: MotorTelemetryApi<RealMotorTelemetryBindings>,
}

impl FirmwareMotorTelemetry {
    pub(crate) const fn new() -> Self {
        Self {
            api: MotorTelemetryApi::new(RealMotorTelemetryBindings),
        }
    }
}

mod private {
    pub trait MotorTelemetry {}
    pub trait MotorOutput {}
}

/// Semantic motor telemetry capability used by package code.
pub trait MotorTelemetry: private::MotorTelemetry {
    /// Return the current motor electrical speed.
    fn electrical_speed(&self) -> ElectricalSpeed;
    /// Return firmware-calculated vehicle speed.
    fn vehicle_speed(&self) -> VehicleSpeed;
    /// Return filtered total motor current.
    fn motor_current(&self) -> TotalMotorCurrent;
    /// Return instantaneous total motor current.
    fn motor_current_unfiltered(&self) -> TotalMotorCurrent;
    /// Return filtered motor current with the configured motor direction applied.
    fn directional_motor_current(&self) -> DirectionalMotorCurrent;
    /// Return instantaneous total motor current with motor direction applied.
    fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent;
    /// Return the configured positive motor-current limit.
    fn drive_current_limit(&self) -> MotorCurrentLimit;
    /// Return the configured braking-current magnitude.
    fn brake_current_limit(&self) -> MotorCurrentLimit;
    /// Return the configured MOSFET temperature limit-start threshold.
    fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart;
    /// Return the configured motor temperature limit-start threshold.
    fn motor_temperature_limit_start(&self) -> TemperatureLimitStart;
    /// Return the configured maximum duty-cycle limit.
    fn duty_cycle_limit(&self) -> DutyCycleLimit;
    /// Return the configured battery cell count, when available.
    fn battery_cell_count(&self) -> Option<BatteryCellCount>;
    /// Return filtered input/battery current.
    fn battery_current(&self) -> InputCurrent;
    /// Return instantaneous input/battery current.
    fn battery_current_unfiltered(&self) -> InputCurrent;
    /// Return average motor power statistics.
    fn average_power(&self) -> AveragePower;
    /// Return peak motor power statistics.
    fn peak_power(&self) -> PeakPower;
    /// Return average vehicle speed statistics.
    fn average_speed(&self) -> AverageVehicleSpeed;
    /// Return peak vehicle speed statistics.
    fn peak_speed(&self) -> PeakVehicleSpeed;
    /// Return average motor current statistics.
    fn average_motor_current(&self) -> AverageMotorCurrent;
    /// Return peak motor current statistics.
    fn peak_motor_current(&self) -> PeakMotorCurrent;
    /// Return average MOSFET temperature statistics.
    fn average_mosfet_temperature(&self) -> AverageMosfetTemperature;
    /// Return peak MOSFET temperature statistics.
    fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature;
    /// Return average motor temperature statistics.
    fn average_motor_temperature(&self) -> AverageMotorTemperature;
    /// Return peak motor temperature statistics.
    fn peak_motor_temperature(&self) -> PeakMotorTemperature;
    /// Return elapsed motor-statistics count time.
    fn statistics_count_time(&self) -> MotorStatisticDuration;
    /// Return the current signed duty cycle.
    fn duty_cycle(&self) -> DutyCycle;
    /// Return optional FOC d-axis current.
    fn d_axis_current(&self) -> Option<DCurrent>;
    /// Return optional FOC q-axis current.
    fn q_axis_current(&self) -> Option<QCurrent>;
    /// Return optional FOC d-axis voltage.
    fn d_axis_voltage(&self) -> Option<DVoltage>;
    /// Return optional FOC q-axis voltage.
    fn q_axis_voltage(&self) -> Option<QVoltage>;
    /// Return the absolute distance travelled by the motor/vehicle.
    fn trip_distance(&self) -> TripDistance;
    /// Return signed distance travelled by the motor/vehicle.
    fn signed_trip_distance(&self) -> SignedTripDistance;
    /// Return the firmware PID-position setpoint.
    fn pid_position_setpoint(&self) -> PidPosition;
    /// Return the current firmware PID position.
    fn pid_position(&self) -> PidPosition;
    /// Return the filtered MOSFET/FET temperature.
    fn mosfet_temperature(&self) -> MosfetTemperature;
    /// Return the filtered motor temperature.
    fn motor_temperature(&self) -> MotorTemperature;
    /// Return the stored odometer distance.
    fn odometer(&self) -> OdometerMeters;
    /// Return discharged amp-hours.
    fn amp_hours_discharged(&self) -> AmpHoursDischarged;
    /// Return discharged amp-hours with an explicit preserve/reset policy.
    fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged;
    /// Return charged amp-hours.
    fn amp_hours_charged(&self) -> AmpHoursCharged;
    /// Return charged amp-hours with an explicit preserve/reset policy.
    fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged;
    /// Return discharged watt-hours.
    fn watt_hours_discharged(&self) -> WattHoursDischarged;
    /// Return discharged watt-hours with an explicit preserve/reset policy.
    fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged;
    /// Return charged watt-hours.
    fn watt_hours_charged(&self) -> WattHoursCharged;
    /// Return charged watt-hours with an explicit preserve/reset policy.
    fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged;
    /// Return estimated battery level.
    fn battery_level(&self) -> BatteryLevel;
    /// Return the battery level and firmware-estimated remaining energy.
    fn battery_level_snapshot(&self) -> BatteryLevelSnapshot;
    /// Return the active firmware motor fault code.
    fn firmware_fault(&self) -> FirmwareFault;
    /// Borrow the firmware-provided fault description for this telemetry handle.
    ///
    /// The string is owned by firmware and must not outlive the telemetry borrow.
    fn firmware_fault_description(&self) -> Option<&str>;

    /// Borrow the firmware-provided description for one encoded fault code.
    fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str>;
    /// Return the filtered controller input voltage.
    fn input_voltage(&self) -> InputVoltage;
    /// Return the relative motor tachometer with an explicit read/reset policy.
    fn tachometer(&self, reset: TachometerReset) -> TachometerSteps;
    /// Return the absolute motor tachometer with an explicit read/reset policy.
    fn absolute_tachometer(&self, reset: TachometerReset) -> AbsoluteTachometerSteps;
    /// Return the current motor-control sampling frequency.
    fn sampling_frequency(&self) -> Frequency;
}

/// Semantic motor-output capability used by package code.
pub trait MotorOutput: private::MotorOutput {
    /// Return whether controller DC calibration has completed.
    fn dc_calibration_done(&self) -> bool;
    /// Register an exclusive low-level PWM callback.
    ///
    /// # Safety
    ///
    /// `callback` must be a valid firmware-compatible callback for the entire
    /// time the returned lease is alive.
    unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError>;
    /// Return the firmware-selected motor-control thread.
    fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError>;
    /// Select the active firmware motor-control thread.
    fn select_motor(&self, motor: MotorSelection);
    /// Keep the controller's motor command watchdog alive.
    fn keep_alive(&self);

    /// Set the delay used when the controller turns current off.
    fn set_current_off_delay(&self, delay: CurrentOffDelay) -> Result<(), MotorCommandError>;

    /// Apply a signed motor-current command.
    fn set_current(&self, current: MotorCurrent) -> Result<(), MotorCommandError>;
    /// Apply a normalized relative motor-current command.
    fn set_current_relative(&self, current: CurrentRelative);
    /// Apply a normalized relative braking-current command.
    fn set_brake_current_relative(&self, current: BrakeCurrentRelative);
    /// Apply a firmware PID speed target.
    fn set_pid_speed(&self, speed: ElectricalSpeed) -> Result<(), MotorCommandError>;
    /// Apply a firmware PID position target.
    fn set_pid_position(&self, position: PidPosition) -> Result<(), MotorCommandError>;

    /// Apply a duty-cycle command.
    fn set_duty_cycle(&self, duty: DutyCycle);
    /// Apply a duty-cycle command without firmware ramping.
    fn set_duty_cycle_without_ramping(&self, duty: DutyCycle);

    /// Apply a braking-current command.
    fn set_brake_current(&self, current: BrakeCurrent) -> Result<(), MotorCommandError>;
    /// Apply a handbrake-current command.
    fn set_handbrake(&self, current: HandbrakeCurrent) -> Result<(), MotorCommandError>;
    /// Apply a relative handbrake command.
    fn set_handbrake_relative(&self, current: HandbrakeRelative);
    /// Reset accumulated motor statistics.
    fn reset_statistics(&self);
    /// Update the firmware PID-position offset with an explicit persistence policy.
    fn update_pid_position_offset(
        &self,
        position: PidPosition,
        persistence: PidPositionOffsetPersistence,
    );
    /// Set the firmware-owned odometer distance in meters.
    fn set_odometer(&self, odometer: OdometerMeters);
    /// Set the relative tachometer and return its previous value.
    fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps;
    /// Release the motor output.
    fn release_motor(&self);
    /// Wait up to `timeout` for the motor output to be released.
    fn wait_for_motor_release(
        &self,
        timeout: VescSeconds,
    ) -> Result<MotorReleaseOutcome, MotorCommandError>;
}

/// High-level motor-control API built on a binding implementation.
#[derive(Debug, Clone, Copy)]
pub struct MotorControlApi<B> {
    bindings: B,
}

/// Concrete `Copy` handle for live firmware motor output commands.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareMotorOutput {
    api: MotorControlApi<RealMotorControlBindings>,
}

impl FirmwareMotorOutput {
    pub(crate) const fn new() -> Self {
        Self {
            api: MotorControlApi::from_firmware(RealMotorControlBindings),
        }
    }
}

impl<B: MotorTelemetryBindings> MotorTelemetryApi<B> {
    /// Construct a new motor telemetry API wrapper.
    #[must_use]
    pub const fn new(bindings: B) -> Self {
        Self { bindings }
    }

    /// Return the current motor electrical RPM.
    #[must_use]
    pub fn electrical_speed(&self) -> ElectricalSpeed {
        self.bindings.electrical_speed()
    }

    /// Return firmware-calculated vehicle speed.
    #[must_use]
    pub fn vehicle_speed(&self) -> VehicleSpeed {
        self.bindings.vehicle_speed()
    }

    /// Return filtered total motor current.
    #[must_use]
    pub fn motor_current(&self) -> TotalMotorCurrent {
        self.bindings.motor_current()
    }

    /// Return instantaneous total motor current.
    #[must_use]
    pub fn motor_current_unfiltered(&self) -> TotalMotorCurrent {
        self.bindings.motor_current_unfiltered()
    }

    /// Return filtered motor current with the configured motor direction applied.
    #[must_use]
    pub fn directional_motor_current(&self) -> DirectionalMotorCurrent {
        self.bindings.directional_motor_current()
    }

    /// Return instantaneous total motor current with motor direction applied.
    #[must_use]
    pub fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent {
        self.bindings.directional_motor_current_unfiltered()
    }

    /// Return the configured positive motor-current limit.
    #[must_use]
    pub fn drive_current_limit(&self) -> MotorCurrentLimit {
        self.bindings.drive_current_limit()
    }

    /// Return the configured braking-current magnitude.
    #[must_use]
    pub fn brake_current_limit(&self) -> MotorCurrentLimit {
        self.bindings.brake_current_limit()
    }

    /// Return the configured MOSFET temperature limit-start threshold.
    #[must_use]
    pub fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart {
        self.bindings.mosfet_temperature_limit_start()
    }

    /// Return the configured motor temperature limit-start threshold.
    #[must_use]
    pub fn motor_temperature_limit_start(&self) -> TemperatureLimitStart {
        self.bindings.motor_temperature_limit_start()
    }

    /// Return the configured maximum duty-cycle limit.
    #[must_use]
    pub fn duty_cycle_limit(&self) -> DutyCycleLimit {
        self.bindings.duty_cycle_limit()
    }

    /// Return the configured battery cell count, when available.
    #[must_use]
    pub fn battery_cell_count(&self) -> Option<BatteryCellCount> {
        self.bindings.battery_cell_count()
    }

    /// Return filtered input/battery current.
    #[must_use]
    pub fn battery_current(&self) -> InputCurrent {
        self.bindings.battery_current()
    }

    /// Return instantaneous input/battery current.
    #[must_use]
    pub fn battery_current_unfiltered(&self) -> InputCurrent {
        self.bindings.battery_current_unfiltered()
    }

    /// Return average motor power statistics.
    #[must_use]
    pub fn average_power(&self) -> AveragePower {
        self.bindings.average_power()
    }

    /// Return peak motor power statistics.
    #[must_use]
    pub fn peak_power(&self) -> PeakPower {
        self.bindings.peak_power()
    }

    /// Return average vehicle speed statistics.
    #[must_use]
    pub fn average_speed(&self) -> AverageVehicleSpeed {
        self.bindings.average_speed()
    }

    /// Return peak vehicle speed statistics.
    #[must_use]
    pub fn peak_speed(&self) -> PeakVehicleSpeed {
        self.bindings.peak_speed()
    }

    /// Return average motor current statistics.
    #[must_use]
    pub fn average_motor_current(&self) -> AverageMotorCurrent {
        self.bindings.average_motor_current()
    }

    /// Return peak motor current statistics.
    #[must_use]
    pub fn peak_motor_current(&self) -> PeakMotorCurrent {
        self.bindings.peak_motor_current()
    }

    /// Return average MOSFET temperature statistics.
    #[must_use]
    pub fn average_mosfet_temperature(&self) -> AverageMosfetTemperature {
        self.bindings.average_mosfet_temperature()
    }

    /// Return peak MOSFET temperature statistics.
    #[must_use]
    pub fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature {
        self.bindings.peak_mosfet_temperature()
    }

    /// Return average motor temperature statistics.
    #[must_use]
    pub fn average_motor_temperature(&self) -> AverageMotorTemperature {
        self.bindings.average_motor_temperature()
    }

    /// Return peak motor temperature statistics.
    #[must_use]
    pub fn peak_motor_temperature(&self) -> PeakMotorTemperature {
        self.bindings.peak_motor_temperature()
    }

    /// Return elapsed motor-statistics count time.
    #[must_use]
    pub fn statistics_count_time(&self) -> MotorStatisticDuration {
        self.bindings.statistics_count_time()
    }

    /// Return the current signed duty cycle.
    #[must_use]
    pub fn duty_cycle(&self) -> DutyCycle {
        self.bindings.duty_cycle()
    }

    /// Return optional FOC d-axis Id current.
    #[must_use]
    pub fn d_axis_current(&self) -> Option<DCurrent> {
        self.bindings.d_axis_current()
    }

    /// Return optional FOC q-axis current.
    #[must_use]
    pub fn q_axis_current(&self) -> Option<QCurrent> {
        self.bindings.q_axis_current()
    }

    /// Return optional FOC d-axis voltage.
    #[must_use]
    pub fn d_axis_voltage(&self) -> Option<DVoltage> {
        self.bindings.d_axis_voltage()
    }

    /// Return optional FOC q-axis voltage.
    #[must_use]
    pub fn q_axis_voltage(&self) -> Option<QVoltage> {
        self.bindings.q_axis_voltage()
    }

    /// Return the absolute distance travelled by the motor/vehicle.
    #[must_use]
    pub fn trip_distance(&self) -> TripDistance {
        self.bindings.trip_distance()
    }

    /// Return signed distance travelled by the motor/vehicle.
    #[must_use]
    pub fn signed_trip_distance(&self) -> SignedTripDistance {
        self.bindings.signed_trip_distance()
    }

    /// Return the firmware PID-position setpoint.
    #[must_use]
    pub fn pid_position_setpoint(&self) -> PidPosition {
        self.bindings.pid_position_setpoint()
    }

    /// Return the current firmware PID position.
    #[must_use]
    pub fn pid_position(&self) -> PidPosition {
        self.bindings.pid_position()
    }

    /// Return the filtered MOSFET/FET temperature.
    #[must_use]
    pub fn mosfet_temperature(&self) -> MosfetTemperature {
        self.bindings.mosfet_temperature()
    }

    /// Return the filtered motor temperature.
    #[must_use]
    pub fn motor_temperature(&self) -> MotorTemperature {
        self.bindings.motor_temperature()
    }

    /// Return the stored odometer distance.
    #[must_use]
    pub fn odometer(&self) -> OdometerMeters {
        self.bindings.odometer()
    }

    /// Return discharged amp-hours.
    #[must_use]
    pub fn amp_hours_discharged(&self) -> AmpHoursDischarged {
        self.bindings.amp_hours_discharged()
    }

    /// Return discharged amp-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged {
        self.bindings.amp_hours_discharged_with(reset)
    }

    /// Return charged amp-hours.
    #[must_use]
    pub fn amp_hours_charged(&self) -> AmpHoursCharged {
        self.bindings.amp_hours_charged()
    }

    /// Return charged amp-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged {
        self.bindings.amp_hours_charged_with(reset)
    }

    /// Return discharged watt-hours.
    #[must_use]
    pub fn watt_hours_discharged(&self) -> WattHoursDischarged {
        self.bindings.watt_hours_discharged()
    }

    /// Return discharged watt-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged {
        self.bindings.watt_hours_discharged_with(reset)
    }

    /// Return charged watt-hours.
    #[must_use]
    pub fn watt_hours_charged(&self) -> WattHoursCharged {
        self.bindings.watt_hours_charged()
    }

    /// Return charged watt-hours with an explicit preserve/reset policy.
    #[must_use]
    pub fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged {
        self.bindings.watt_hours_charged_with(reset)
    }

    /// Return estimated battery level.
    #[must_use]
    pub fn battery_level(&self) -> BatteryLevel {
        self.bindings.battery_level()
    }

    /// Return the battery level and firmware-estimated remaining energy.
    #[must_use]
    pub fn battery_level_snapshot(&self) -> BatteryLevelSnapshot {
        self.bindings.battery_level_snapshot()
    }

    /// Return the active firmware motor fault code.
    #[must_use]
    pub fn firmware_fault(&self) -> FirmwareFault {
        self.bindings.firmware_fault()
    }

    /// Borrow the firmware-provided fault description for this telemetry handle.
    ///
    /// The string is owned by firmware and must not outlive the telemetry borrow.
    #[must_use]
    pub fn firmware_fault_description(&self) -> Option<&str> {
        self.bindings.firmware_fault_description()
    }

    /// Borrow the firmware-provided description for one encoded fault code.
    #[must_use]
    pub fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str> {
        self.bindings.firmware_fault_description_for(code)
    }

    /// Return the filtered controller input voltage.
    #[must_use]
    pub fn input_voltage(&self) -> InputVoltage {
        self.bindings.input_voltage()
    }

    /// Return the relative motor tachometer with an explicit read/reset policy.
    #[must_use]
    pub fn tachometer(&self, reset: TachometerReset) -> TachometerSteps {
        self.bindings.tachometer(reset.resets())
    }

    /// Return the absolute motor tachometer with an explicit read/reset policy.
    #[must_use]
    pub fn absolute_tachometer(&self, reset: TachometerReset) -> AbsoluteTachometerSteps {
        self.bindings.absolute_tachometer(reset.resets())
    }

    /// Return the current motor-control sampling frequency.
    #[must_use]
    pub fn sampling_frequency(&self) -> Frequency {
        self.bindings.sampling_frequency()
    }
}

impl<B: MotorTelemetryBindings> private::MotorTelemetry for MotorTelemetryApi<B> {}

impl<B: MotorTelemetryBindings> MotorTelemetry for MotorTelemetryApi<B> {
    fn electrical_speed(&self) -> ElectricalSpeed {
        self.electrical_speed()
    }

    fn vehicle_speed(&self) -> VehicleSpeed {
        self.vehicle_speed()
    }

    fn motor_current(&self) -> TotalMotorCurrent {
        self.motor_current()
    }

    fn motor_current_unfiltered(&self) -> TotalMotorCurrent {
        self.motor_current_unfiltered()
    }

    fn directional_motor_current(&self) -> DirectionalMotorCurrent {
        self.directional_motor_current()
    }

    fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent {
        self.directional_motor_current_unfiltered()
    }

    fn drive_current_limit(&self) -> MotorCurrentLimit {
        self.drive_current_limit()
    }

    fn brake_current_limit(&self) -> MotorCurrentLimit {
        self.brake_current_limit()
    }

    fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart {
        self.mosfet_temperature_limit_start()
    }

    fn motor_temperature_limit_start(&self) -> TemperatureLimitStart {
        self.motor_temperature_limit_start()
    }

    fn duty_cycle_limit(&self) -> DutyCycleLimit {
        self.duty_cycle_limit()
    }

    fn battery_cell_count(&self) -> Option<BatteryCellCount> {
        self.battery_cell_count()
    }

    fn battery_current(&self) -> InputCurrent {
        self.battery_current()
    }

    fn battery_current_unfiltered(&self) -> InputCurrent {
        self.battery_current_unfiltered()
    }

    fn average_power(&self) -> AveragePower {
        self.average_power()
    }

    fn peak_power(&self) -> PeakPower {
        self.peak_power()
    }

    fn average_speed(&self) -> AverageVehicleSpeed {
        self.average_speed()
    }

    fn peak_speed(&self) -> PeakVehicleSpeed {
        self.peak_speed()
    }

    fn average_motor_current(&self) -> AverageMotorCurrent {
        self.average_motor_current()
    }

    fn peak_motor_current(&self) -> PeakMotorCurrent {
        self.peak_motor_current()
    }

    fn average_mosfet_temperature(&self) -> AverageMosfetTemperature {
        self.average_mosfet_temperature()
    }

    fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature {
        self.peak_mosfet_temperature()
    }

    fn average_motor_temperature(&self) -> AverageMotorTemperature {
        self.average_motor_temperature()
    }

    fn peak_motor_temperature(&self) -> PeakMotorTemperature {
        self.peak_motor_temperature()
    }

    fn statistics_count_time(&self) -> MotorStatisticDuration {
        self.statistics_count_time()
    }

    fn duty_cycle(&self) -> DutyCycle {
        self.duty_cycle()
    }

    fn d_axis_current(&self) -> Option<DCurrent> {
        self.d_axis_current()
    }

    fn q_axis_current(&self) -> Option<QCurrent> {
        self.q_axis_current()
    }

    fn d_axis_voltage(&self) -> Option<DVoltage> {
        self.d_axis_voltage()
    }

    fn q_axis_voltage(&self) -> Option<QVoltage> {
        self.q_axis_voltage()
    }

    fn trip_distance(&self) -> TripDistance {
        self.trip_distance()
    }

    fn signed_trip_distance(&self) -> SignedTripDistance {
        self.signed_trip_distance()
    }

    fn pid_position_setpoint(&self) -> PidPosition {
        self.pid_position_setpoint()
    }

    fn pid_position(&self) -> PidPosition {
        self.pid_position()
    }

    fn mosfet_temperature(&self) -> MosfetTemperature {
        self.mosfet_temperature()
    }

    fn motor_temperature(&self) -> MotorTemperature {
        self.motor_temperature()
    }

    fn odometer(&self) -> OdometerMeters {
        self.odometer()
    }

    fn amp_hours_discharged(&self) -> AmpHoursDischarged {
        self.amp_hours_discharged()
    }

    fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged {
        self.amp_hours_discharged_with(reset)
    }

    fn amp_hours_charged(&self) -> AmpHoursCharged {
        self.amp_hours_charged()
    }

    fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged {
        self.amp_hours_charged_with(reset)
    }

    fn watt_hours_discharged(&self) -> WattHoursDischarged {
        self.watt_hours_discharged()
    }

    fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged {
        self.watt_hours_discharged_with(reset)
    }

    fn watt_hours_charged(&self) -> WattHoursCharged {
        self.watt_hours_charged()
    }

    fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged {
        self.watt_hours_charged_with(reset)
    }

    fn battery_level(&self) -> BatteryLevel {
        self.battery_level()
    }

    fn battery_level_snapshot(&self) -> BatteryLevelSnapshot {
        self.battery_level_snapshot()
    }

    fn firmware_fault(&self) -> FirmwareFault {
        self.firmware_fault()
    }

    fn firmware_fault_description(&self) -> Option<&str> {
        self.firmware_fault_description()
    }

    fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str> {
        self.firmware_fault_description_for(code)
    }

    fn input_voltage(&self) -> InputVoltage {
        self.input_voltage()
    }

    fn tachometer(&self, reset: TachometerReset) -> TachometerSteps {
        self.tachometer(reset)
    }

    fn absolute_tachometer(&self, reset: TachometerReset) -> AbsoluteTachometerSteps {
        self.absolute_tachometer(reset)
    }

    fn sampling_frequency(&self) -> Frequency {
        self.sampling_frequency()
    }
}

impl<B: MotorControlBindings> MotorControlApi<B> {
    pub(crate) const fn from_firmware(bindings: B) -> Self {
        Self { bindings }
    }

    /// Return whether controller DC calibration has completed.
    pub fn dc_calibration_done(&self) -> bool {
        self.bindings.dc_calibration_done()
    }

    /// Register an exclusive low-level PWM callback.
    ///
    /// # Safety
    ///
    /// The callback must remain valid for the lease lifetime and obey the
    /// firmware's interrupt-context restrictions.
    pub unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError> {
        // SAFETY: the caller upholds the PWM callback lifetime and ISR-context contract.
        unsafe { self.bindings.register_pwm_callback(callback) }
    }

    /// Return the firmware-selected motor-control thread.
    pub fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError> {
        self.bindings.selected_motor()
    }

    /// Select the active firmware motor-control thread.
    pub fn select_motor(&self, motor: MotorSelection) {
        self.bindings.select_motor(motor);
    }

    /// Reset the firmware motor-command safety timeout.
    pub fn timeout_reset(&self) {
        self.bindings.timeout_reset();
    }

    /// Keep current control enabled after a current command.
    pub fn set_current_off_delay(&self, delay: CurrentOffDelay) -> Result<(), MotorCommandError> {
        ensure_finite(delay.duration().as_seconds())?;
        self.bindings.set_current_off_delay(delay);
        Ok(())
    }

    /// Set motor current.
    pub fn set_current(&self, current: MotorCurrent) -> Result<(), MotorCommandError> {
        ensure_finite(current.current().as_amps())?;
        self.bindings.set_current(current);
        Ok(())
    }

    /// Apply a normalized relative motor-current command.
    pub fn set_current_relative(&self, current: CurrentRelative) {
        self.bindings.set_current_relative(current);
    }

    /// Apply a normalized relative braking-current command.
    pub fn set_brake_current_relative(&self, current: BrakeCurrentRelative) {
        self.bindings.set_brake_current_relative(current);
    }

    /// Apply a firmware PID speed target.
    pub fn set_pid_speed(&self, speed: ElectricalSpeed) -> Result<(), MotorCommandError> {
        ensure_finite(speed.rpm().as_revolutions_per_minute())?;
        self.bindings.set_pid_speed(speed);
        Ok(())
    }

    /// Apply a firmware PID position target.
    pub fn set_pid_position(&self, position: PidPosition) -> Result<(), MotorCommandError> {
        ensure_finite(position.angle().as_degrees())?;
        self.bindings.set_pid_position(position);
        Ok(())
    }

    /// Set motor duty cycle.
    ///
    /// Float Out Boy uses this for parking brake duty zero at
    /// `third_party/float-out-boy/src/motor_control.c:112-114`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:436`.
    pub fn set_duty_cycle(&self, duty: DutyCycle) {
        self.bindings.set_duty_cycle(duty);
    }

    /// Apply a duty-cycle command without firmware ramping.
    pub fn set_duty_cycle_without_ramping(&self, duty: DutyCycle) {
        self.bindings.set_duty_cycle_without_ramping(duty);
    }

    /// Set motor brake current.
    ///
    /// Float Out Boy uses this for idle brake current at
    /// `third_party/float-out-boy/src/motor_control.c:115-117`; the VESC ABI slot is
    /// declared at `third_party/vesc_pkg_lib/vesc_c_if.h:441`.
    pub fn set_brake_current(&self, current: BrakeCurrent) -> Result<(), MotorCommandError> {
        ensure_finite(current.current().as_amps())?;
        self.bindings.set_brake_current(current);
        Ok(())
    }

    /// Set motor handbrake current.
    pub fn set_handbrake(&self, current: HandbrakeCurrent) -> Result<(), MotorCommandError> {
        ensure_finite(current.current().as_amps())?;
        self.bindings.set_handbrake(current);
        Ok(())
    }

    /// Set motor handbrake as a relative command.
    pub fn set_handbrake_relative(&self, current: HandbrakeRelative) {
        self.bindings.set_handbrake_relative(current);
    }

    /// Reset accumulated motor statistics.
    pub fn reset_statistics(&self) {
        self.bindings.reset_statistics();
    }

    /// Update the firmware PID-position offset with an explicit persistence policy.
    pub fn update_pid_position_offset(
        &self,
        position: PidPosition,
        persistence: PidPositionOffsetPersistence,
    ) {
        self.bindings
            .update_pid_position_offset(position, persistence.stores());
    }

    /// Set the firmware-owned odometer distance in meters.
    pub fn set_odometer(&self, odometer: OdometerMeters) {
        self.bindings.set_odometer(odometer);
    }

    /// Set the relative tachometer and return its previous value.
    pub fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps {
        self.bindings.set_tachometer(steps)
    }

    /// Release the motor output.
    pub fn release_motor(&self) {
        self.bindings.release_motor();
    }

    /// Wait until the motor output has been released.
    pub fn wait_for_motor_release(
        &self,
        timeout: VescSeconds,
    ) -> Result<MotorReleaseOutcome, MotorCommandError> {
        ensure_finite(timeout.as_seconds())?;
        Ok(motor_release_outcome(
            self.bindings.wait_for_motor_release(timeout),
        ))
    }
}

impl<B: MotorControlBindings> private::MotorOutput for MotorControlApi<B> {}

impl<B: MotorControlBindings> MotorOutput for MotorControlApi<B> {
    fn dc_calibration_done(&self) -> bool {
        MotorControlApi::dc_calibration_done(self)
    }

    unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError> {
        // SAFETY: the caller upholds the PWM callback lifetime and ISR-context contract.
        unsafe { MotorControlApi::register_pwm_callback(self, callback) }
    }

    fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError> {
        MotorControlApi::selected_motor(self)
    }

    fn select_motor(&self, motor: MotorSelection) {
        MotorControlApi::select_motor(self, motor);
    }

    fn keep_alive(&self) {
        self.timeout_reset();
    }

    fn set_current_off_delay(&self, delay: CurrentOffDelay) -> Result<(), MotorCommandError> {
        MotorControlApi::set_current_off_delay(self, delay)
    }

    fn set_current(&self, current: MotorCurrent) -> Result<(), MotorCommandError> {
        MotorControlApi::set_current(self, current)
    }

    fn set_current_relative(&self, current: CurrentRelative) {
        MotorControlApi::set_current_relative(self, current);
    }

    fn set_brake_current_relative(&self, current: BrakeCurrentRelative) {
        MotorControlApi::set_brake_current_relative(self, current);
    }

    fn set_pid_speed(&self, speed: ElectricalSpeed) -> Result<(), MotorCommandError> {
        MotorControlApi::set_pid_speed(self, speed)
    }

    fn set_pid_position(&self, position: PidPosition) -> Result<(), MotorCommandError> {
        MotorControlApi::set_pid_position(self, position)
    }

    fn set_duty_cycle(&self, duty: DutyCycle) {
        MotorControlApi::set_duty_cycle(self, duty);
    }

    fn set_duty_cycle_without_ramping(&self, duty: DutyCycle) {
        MotorControlApi::set_duty_cycle_without_ramping(self, duty);
    }

    fn set_brake_current(&self, current: BrakeCurrent) -> Result<(), MotorCommandError> {
        MotorControlApi::set_brake_current(self, current)
    }

    fn set_handbrake(&self, current: HandbrakeCurrent) -> Result<(), MotorCommandError> {
        MotorControlApi::set_handbrake(self, current)
    }

    fn set_handbrake_relative(&self, current: HandbrakeRelative) {
        MotorControlApi::set_handbrake_relative(self, current);
    }

    fn reset_statistics(&self) {
        MotorControlApi::reset_statistics(self);
    }

    fn update_pid_position_offset(
        &self,
        position: PidPosition,
        persistence: PidPositionOffsetPersistence,
    ) {
        MotorControlApi::update_pid_position_offset(self, position, persistence);
    }

    fn set_odometer(&self, odometer: OdometerMeters) {
        MotorControlApi::set_odometer(self, odometer);
    }

    fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps {
        MotorControlApi::set_tachometer(self, steps)
    }

    fn release_motor(&self) {
        MotorControlApi::release_motor(self);
    }

    fn wait_for_motor_release(
        &self,
        timeout: VescSeconds,
    ) -> Result<MotorReleaseOutcome, MotorCommandError> {
        MotorControlApi::wait_for_motor_release(self, timeout)
    }
}

impl private::MotorTelemetry for FirmwareMotorTelemetry {}

impl MotorTelemetry for FirmwareMotorTelemetry {
    fn electrical_speed(&self) -> ElectricalSpeed {
        self.api.electrical_speed()
    }

    fn vehicle_speed(&self) -> VehicleSpeed {
        self.api.vehicle_speed()
    }

    fn motor_current(&self) -> TotalMotorCurrent {
        self.api.motor_current()
    }

    fn motor_current_unfiltered(&self) -> TotalMotorCurrent {
        self.api.motor_current_unfiltered()
    }

    fn directional_motor_current(&self) -> DirectionalMotorCurrent {
        self.api.directional_motor_current()
    }

    fn directional_motor_current_unfiltered(&self) -> DirectionalMotorCurrent {
        self.api.directional_motor_current_unfiltered()
    }

    fn drive_current_limit(&self) -> MotorCurrentLimit {
        self.api.drive_current_limit()
    }

    fn brake_current_limit(&self) -> MotorCurrentLimit {
        self.api.brake_current_limit()
    }

    fn mosfet_temperature_limit_start(&self) -> TemperatureLimitStart {
        self.api.mosfet_temperature_limit_start()
    }

    fn motor_temperature_limit_start(&self) -> TemperatureLimitStart {
        self.api.motor_temperature_limit_start()
    }

    fn duty_cycle_limit(&self) -> DutyCycleLimit {
        self.api.duty_cycle_limit()
    }

    fn battery_cell_count(&self) -> Option<BatteryCellCount> {
        self.api.battery_cell_count()
    }

    fn battery_current(&self) -> InputCurrent {
        self.api.battery_current()
    }

    fn battery_current_unfiltered(&self) -> InputCurrent {
        self.api.battery_current_unfiltered()
    }

    fn average_power(&self) -> AveragePower {
        self.api.average_power()
    }

    fn peak_power(&self) -> PeakPower {
        self.api.peak_power()
    }

    fn average_speed(&self) -> AverageVehicleSpeed {
        self.api.average_speed()
    }

    fn peak_speed(&self) -> PeakVehicleSpeed {
        self.api.peak_speed()
    }

    fn average_motor_current(&self) -> AverageMotorCurrent {
        self.api.average_motor_current()
    }

    fn peak_motor_current(&self) -> PeakMotorCurrent {
        self.api.peak_motor_current()
    }

    fn average_mosfet_temperature(&self) -> AverageMosfetTemperature {
        self.api.average_mosfet_temperature()
    }

    fn peak_mosfet_temperature(&self) -> PeakMosfetTemperature {
        self.api.peak_mosfet_temperature()
    }

    fn average_motor_temperature(&self) -> AverageMotorTemperature {
        self.api.average_motor_temperature()
    }

    fn peak_motor_temperature(&self) -> PeakMotorTemperature {
        self.api.peak_motor_temperature()
    }

    fn statistics_count_time(&self) -> MotorStatisticDuration {
        self.api.statistics_count_time()
    }

    fn duty_cycle(&self) -> DutyCycle {
        self.api.duty_cycle()
    }

    fn d_axis_current(&self) -> Option<DCurrent> {
        self.api.d_axis_current()
    }

    fn q_axis_current(&self) -> Option<QCurrent> {
        self.api.q_axis_current()
    }

    fn d_axis_voltage(&self) -> Option<DVoltage> {
        self.api.d_axis_voltage()
    }

    fn q_axis_voltage(&self) -> Option<QVoltage> {
        self.api.q_axis_voltage()
    }

    fn trip_distance(&self) -> TripDistance {
        self.api.trip_distance()
    }

    fn signed_trip_distance(&self) -> SignedTripDistance {
        self.api.signed_trip_distance()
    }

    fn pid_position_setpoint(&self) -> PidPosition {
        self.api.pid_position_setpoint()
    }

    fn pid_position(&self) -> PidPosition {
        self.api.pid_position()
    }

    fn mosfet_temperature(&self) -> MosfetTemperature {
        self.api.mosfet_temperature()
    }

    fn motor_temperature(&self) -> MotorTemperature {
        self.api.motor_temperature()
    }

    fn odometer(&self) -> OdometerMeters {
        self.api.odometer()
    }

    fn amp_hours_discharged(&self) -> AmpHoursDischarged {
        self.api.amp_hours_discharged()
    }

    fn amp_hours_discharged_with(&self, reset: EnergyCounterReset) -> AmpHoursDischarged {
        self.api.amp_hours_discharged_with(reset)
    }

    fn amp_hours_charged(&self) -> AmpHoursCharged {
        self.api.amp_hours_charged()
    }

    fn amp_hours_charged_with(&self, reset: EnergyCounterReset) -> AmpHoursCharged {
        self.api.amp_hours_charged_with(reset)
    }

    fn watt_hours_discharged(&self) -> WattHoursDischarged {
        self.api.watt_hours_discharged()
    }

    fn watt_hours_discharged_with(&self, reset: EnergyCounterReset) -> WattHoursDischarged {
        self.api.watt_hours_discharged_with(reset)
    }

    fn watt_hours_charged(&self) -> WattHoursCharged {
        self.api.watt_hours_charged()
    }

    fn watt_hours_charged_with(&self, reset: EnergyCounterReset) -> WattHoursCharged {
        self.api.watt_hours_charged_with(reset)
    }

    fn battery_level(&self) -> BatteryLevel {
        self.api.battery_level()
    }

    fn battery_level_snapshot(&self) -> BatteryLevelSnapshot {
        self.api.battery_level_snapshot()
    }

    fn firmware_fault(&self) -> FirmwareFault {
        self.api.firmware_fault()
    }

    fn firmware_fault_description(&self) -> Option<&str> {
        self.api.firmware_fault_description()
    }

    fn firmware_fault_description_for(&self, code: FirmwareFaultWireCode) -> Option<&str> {
        self.api.firmware_fault_description_for(code)
    }

    fn input_voltage(&self) -> InputVoltage {
        self.api.input_voltage()
    }

    fn tachometer(&self, reset: TachometerReset) -> TachometerSteps {
        self.api.tachometer(reset)
    }

    fn absolute_tachometer(&self, reset: TachometerReset) -> AbsoluteTachometerSteps {
        self.api.absolute_tachometer(reset)
    }

    fn sampling_frequency(&self) -> Frequency {
        self.api.sampling_frequency()
    }
}

impl private::MotorOutput for FirmwareMotorOutput {}

impl MotorOutput for FirmwareMotorOutput {
    fn dc_calibration_done(&self) -> bool {
        self.api.dc_calibration_done()
    }

    unsafe fn register_pwm_callback(
        &self,
        callback: PwmCallback,
    ) -> Result<PwmCallbackLease, PwmCallbackError> {
        // SAFETY: the caller upholds the PWM callback lifetime and ISR-context contract.
        unsafe { self.api.register_pwm_callback(callback) }
    }

    fn selected_motor(&self) -> Result<MotorSelection, MotorSelectionError> {
        self.api.selected_motor()
    }

    fn select_motor(&self, motor: MotorSelection) {
        self.api.select_motor(motor);
    }

    fn keep_alive(&self) {
        self.api.timeout_reset();
    }

    fn set_current_off_delay(&self, delay: CurrentOffDelay) -> Result<(), MotorCommandError> {
        self.api.set_current_off_delay(delay)
    }

    fn set_current(&self, current: MotorCurrent) -> Result<(), MotorCommandError> {
        self.api.set_current(current)
    }

    fn set_current_relative(&self, current: CurrentRelative) {
        self.api.set_current_relative(current);
    }

    fn set_brake_current_relative(&self, current: BrakeCurrentRelative) {
        self.api.set_brake_current_relative(current);
    }

    fn set_pid_speed(&self, speed: ElectricalSpeed) -> Result<(), MotorCommandError> {
        self.api.set_pid_speed(speed)
    }

    fn set_pid_position(&self, position: PidPosition) -> Result<(), MotorCommandError> {
        self.api.set_pid_position(position)
    }

    fn set_duty_cycle(&self, duty: DutyCycle) {
        self.api.set_duty_cycle(duty);
    }

    fn set_duty_cycle_without_ramping(&self, duty: DutyCycle) {
        self.api.set_duty_cycle_without_ramping(duty);
    }

    fn set_brake_current(&self, current: BrakeCurrent) -> Result<(), MotorCommandError> {
        self.api.set_brake_current(current)
    }

    fn set_handbrake(&self, current: HandbrakeCurrent) -> Result<(), MotorCommandError> {
        self.api.set_handbrake(current)
    }

    fn set_handbrake_relative(&self, current: HandbrakeRelative) {
        self.api.set_handbrake_relative(current);
    }

    fn reset_statistics(&self) {
        self.api.reset_statistics();
    }

    fn update_pid_position_offset(
        &self,
        position: PidPosition,
        persistence: PidPositionOffsetPersistence,
    ) {
        self.api.update_pid_position_offset(position, persistence);
    }

    fn set_odometer(&self, odometer: OdometerMeters) {
        self.api.set_odometer(odometer);
    }

    fn set_tachometer(&self, steps: TachometerSteps) -> TachometerSteps {
        self.api.set_tachometer(steps)
    }

    fn release_motor(&self) {
        self.api.release_motor();
    }

    fn wait_for_motor_release(
        &self,
        timeout: VescSeconds,
    ) -> Result<MotorReleaseOutcome, MotorCommandError> {
        self.api.wait_for_motor_release(timeout)
    }
}

#[cfg(test)]
mod tests {
    use super::{
        DirectionalCurrentLimits, battery_cell_count_from_firmware, current_limit_saturation,
        duty_cycle_from_firmware, duty_cycle_limit_from_firmware,
    };
    use crate::{Current, DutyCycle, Ratio, SignedRatio};

    #[test]
    fn duty_cycle_preserves_direction_and_normalizes_invalid_values() {
        assert_eq!(duty_cycle_from_firmware(f32::NAN).ratio().as_ratio(), 0.0);
        assert_eq!(duty_cycle_from_firmware(-0.42).ratio().as_ratio(), -0.42);
        assert_eq!(duty_cycle_from_firmware(2.0).ratio().as_ratio(), 1.0);
    }

    #[test]
    fn battery_cell_count_accepts_only_positive_u16_firmware_values() {
        assert_eq!(battery_cell_count_from_firmware(-1), None);
        assert_eq!(battery_cell_count_from_firmware(0), None);
        assert_eq!(battery_cell_count_from_firmware(65_536), None);
        assert_eq!(
            battery_cell_count_from_firmware(18),
            Some(crate::BatteryCellCount::try_new(18).expect("positive count")),
        );
    }

    #[test]
    fn duty_cycle_limit_normalizes_firmware_config_at_the_boundary() {
        assert_eq!(
            duty_cycle_limit_from_firmware(f32::NAN).ratio().as_ratio(),
            0.0
        );
        assert_eq!(
            duty_cycle_limit_from_firmware(0.95).ratio().as_ratio(),
            0.95
        );
        assert_eq!(duty_cycle_limit_from_firmware(2.0).ratio().as_ratio(), 1.0);
        assert_eq!(
            duty_cycle_limit_from_firmware(0.95)
                .reduced_by(Ratio::from_ratio_const(0.05))
                .ratio()
                .as_ratio(),
            0.9
        );
        assert_eq!(
            DutyCycle::new(SignedRatio::from_ratio_const(-0.85))
                .magnitude()
                .as_ratio(),
            0.85
        );
    }

    #[test]
    fn current_limit_saturation_normalizes_sign_zero_and_overload() {
        assert_eq!(
            current_limit_saturation(Current::from_amps(-10.0), Current::from_amps(-20.0)),
            Ratio::from_ratio_const(0.5)
        );
        assert_eq!(
            current_limit_saturation(Current::from_amps(5.0), Current::ZERO),
            Ratio::ZERO
        );
        assert_eq!(
            current_limit_saturation(Current::from_amps(30.0), Current::from_amps(20.0)),
            Ratio::FULL
        );
    }

    #[test]
    fn directional_current_limits_select_by_current_sign() {
        let limits = DirectionalCurrentLimits::new(20_u8, 10_u8);

        assert_eq!(limits.for_current(Current::from_amps(1.0)), 20);
        assert_eq!(limits.for_current(Current::ZERO), 20);
        assert_eq!(limits.for_current(Current::from_amps(-1.0)), 10);
        assert_eq!(limits.positive(), 20);
        assert_eq!(limits.negative(), 10);
    }
}
