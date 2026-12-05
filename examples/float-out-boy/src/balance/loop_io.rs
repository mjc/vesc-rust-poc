use crate::motor_torque::{MotorTorque, MotorTorqueConstant};
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::DirectionalCurrentLimits;
use vescpkg_rs::prelude::{
    AngleCurrentGain, AngleDegrees, AngularVelocity, ElectricalSpeed, IntegralCurrentGain,
    MotorCurrent, MotorCurrentLimit, PidScale, RateCurrentGain,
};

/// Config inputs consumed by one Float Out Boy RUNNING balance-current step.
///
/// Source map: upstream reads these values from `FloatOutBoyConfig` in
/// `third_party/float-out-boy/src/pid.c:37-73`,
/// `third_party/float-out-boy/src/booster.c:32-75`, and
/// `third_party/float-out-boy/src/main.c:924-942`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LoopConfig {
    pub(crate) kp: AngleCurrentGain,
    pub(crate) kp2: RateCurrentGain,
    pub(crate) ki: IntegralCurrentGain,
    pub(crate) kp_brake: PidScale,
    pub(crate) kp2_brake: PidScale,
    pub(crate) ki_limit: MotorCurrentLimit,
    pub(crate) booster_angle: AngleDegrees,
    pub(crate) booster_ramp: AngleDegrees,
    pub(crate) booster_current: MotorCurrent,
    pub(crate) brkbooster_angle: AngleDegrees,
    pub(crate) brkbooster_ramp: AngleDegrees,
    pub(crate) brkbooster_current: MotorCurrent,
}

/// Runtime inputs consumed by one Float Out Boy RUNNING balance-current step.
///
/// Source map: upstream combines setpoint, IMU, motor, and mode state in
/// `third_party/float-out-boy/src/main.c:918-942`; callers project and orient
/// `pitch_rate` before invoking the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LoopInput {
    pub(crate) setpoint: AngleDegrees,
    pub(crate) brake_tilt_setpoint: AngleDegrees,
    pub(crate) balance_pitch: AngleDegrees,
    pub(crate) raw_pitch: AngleDegrees,
    pub(crate) pitch_rate: AngularVelocity,
    pub(crate) motor_erpm: ElectricalSpeed,
    pub(crate) motor_current: MotorCurrent,
    pub(crate) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(crate) mode: FloatOutBoyMode,
    pub(crate) motor_torque_constant: MotorTorqueConstant,
}

/// Mutable PID state for one Float Out Boy balance-current step.
///
/// Source map: upstream stores these fields together in `Data.pid` and updates
/// them at `third_party/float-out-boy/src/pid.c:31-73`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct PidState {
    pub(crate) integral_torque: MotorTorque,
    pub(crate) kp_brake_scale: PidScale,
    pub(crate) kp2_brake_scale: PidScale,
    pub(crate) kp_accel_scale: PidScale,
    pub(crate) kp2_accel_scale: PidScale,
}

impl Default for PidState {
    fn default() -> Self {
        Self {
            integral_torque: MotorTorque::ZERO,
            kp_brake_scale: PidScale::new(1.0),
            kp2_brake_scale: PidScale::new(1.0),
            kp_accel_scale: PidScale::new(1.0),
            kp2_accel_scale: PidScale::new(1.0),
        }
    }
}

/// Mutable control-loop state surrounding Float Out Boy's PID state.
///
/// Source map: upstream stores these fields in `Data.pid`, `Data.booster`,
/// `Data.softstart_pid_limit`, and `Data.balance_current` while running
/// `third_party/float-out-boy/src/main.c:924-954`.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(crate) struct LoopState {
    pub(crate) balance_current: MotorCurrent,
    pub(crate) booster_torque: MotorTorque,
    pub(crate) pid: PidState,
    pub(crate) softstart_pid_limit: MotorCurrent,
}

impl LoopState {
    /// Reset transient PID, booster, and filtered balance-current state like upstream
    /// `pid_reset`, `booster_reset`, and `ema_reset(&d->balance_current, 0.0f)`.
    pub(crate) fn reset_pid(&mut self) {
        self.pid = PidState::default();
        self.balance_current = MotorCurrent::new(vescpkg_rs::prelude::Current::ZERO);
        self.booster_torque = MotorTorque::ZERO;
    }
}

/// Result of one Float Out Boy RUNNING balance-current step before motor-frame
/// sign selection and output EMA filtering.
///
/// Source map: `target_current` corresponds to the clamped `new_current` at
/// `third_party/float-out-boy/src/main.c:941-942`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LoopOutput {
    pub(crate) state: LoopState,
    pub(crate) target_current: MotorCurrent,
}
