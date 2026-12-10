use crate::motor_torque::{MotorTorque, MotorTorqueConstant};
use crate::protocol::FloatOutBoyMode;
use vescpkg_rs::prelude::{Angle, AngularVelocity};
use vescpkg_rs::{
    AngleCurrentGain, DirectionalCurrentLimits, ElectricalSpeed, IntegralCurrentGain, MotorCurrent,
    MotorCurrentLimit, RateCurrentGain,
};

/// Config inputs consumed by one Float Out Boy RUNNING balance-current step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LoopConfig {
    pub(crate) kp: AngleCurrentGain,
    pub(crate) kp2: RateCurrentGain,
    pub(crate) ki: IntegralCurrentGain,
    pub(crate) ki_limit: MotorCurrentLimit,
}

/// Runtime inputs consumed by one Float Out Boy RUNNING balance-current step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LoopInput {
    pub(crate) setpoint: Angle,
    pub(crate) balance_pitch: Angle,
    pub(crate) pitch_rate: AngularVelocity,
    pub(crate) motor_erpm: ElectricalSpeed,
    pub(crate) motor_current: MotorCurrent,
    pub(crate) motor_current_limits: DirectionalCurrentLimits<MotorCurrentLimit>,
    pub(crate) mode: FloatOutBoyMode,
    pub(crate) motor_torque_constant: MotorTorqueConstant,
}

/// Mutable PID state for one Float Out Boy balance-current step.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(crate) struct PidState {
    pub(crate) integral_torque: MotorTorque,
}

/// Mutable control-loop state surrounding Float Out Boy's PID state.
///
/// Source map: upstream stores these fields in `Data.pid`, `Data.booster`,
/// `Data.softstart_pid_limit`, and `Data.balance_current` while running
/// `third_party/float-out-boy/src/main.c:924-954`.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(crate) struct LoopState {
    pub(crate) balance_current: MotorCurrent,
    pub(crate) pid: PidState,
    pub(crate) softstart_pid_limit: MotorCurrent,
}

impl LoopState {
    /// Reset transient PID and filtered balance-current state.
    pub(crate) fn reset_pid(&mut self) {
        self.pid = PidState::default();
        self.balance_current = MotorCurrent::new(vescpkg_rs::prelude::Current::ZERO);
    }
}
