use crate::motor_torque::{MotorTorque, MotorTorqueConstant};
use vescpkg_rs::prelude::{Current, VescSeconds};
use vescpkg_rs::{MotorCurrent, MotorCurrentLimit};

// C map: upstream chooses this scalar ramp value inside
// `third_party/float-out-boy/src/main.c:924-954`.
const SOFTSTART_CURRENT_RAMP_AMPS_PER_SECOND: f32 = 100.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct PitchBasedCurrent {
    pub(super) current: MotorCurrent,
    pub(super) softstart_pid_limit: MotorCurrent,
}

impl PitchBasedCurrent {
    /// Source map: upstream soft-start clamps pitch-based current at
    /// `third_party/float-out-boy/src/main.c:924-930`.
    #[inline]
    pub(super) fn from_rate(
        rate_p: MotorTorque,
        torque_constant: MotorTorqueConstant,
        softstart_pid_limit: MotorCurrent,
        motor_current_max: MotorCurrentLimit,
        elapsed: VescSeconds,
    ) -> Self {
        let demand = torque_constant.motor_current_from_torque(rate_p);
        if softstart_pid_limit.current() < motor_current_max.current() {
            Self {
                // C map: `third_party/float-out-boy/src/main.c:927-929` clamps only
                // magnitude; sign remains the requested direction.
                current: MotorCurrentLimit::new(softstart_pid_limit.current()).clamp(demand),
                // C map: `third_party/float-out-boy/src/main.c:927-929` advances the
                // soft-start current limit at 100 A/s.
                softstart_pid_limit: softstart_pid_limit
                    + MotorCurrent::new(Current::from_amps(
                        SOFTSTART_CURRENT_RAMP_AMPS_PER_SECOND * valid_elapsed_seconds(elapsed),
                    )),
            }
        } else {
            Self {
                current: demand,
                softstart_pid_limit,
            }
        }
    }
}

fn valid_elapsed_seconds(elapsed: VescSeconds) -> f32 {
    let seconds = elapsed.as_seconds();
    if seconds.is_finite() && seconds > 0.0 {
        seconds
    } else {
        0.0
    }
}
