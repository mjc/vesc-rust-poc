use super::loop_io::{LoopConfig, LoopInput, LoopOutput, LoopState};
use vescpkg_rs::{MotorCurrent, VescSeconds};

impl LoopState {
    #[inline]
    pub(crate) fn advance_balance_loop_elapsed(
        self,
        config: LoopConfig,
        input: LoopInput,
        elapsed: VescSeconds,
    ) -> LoopOutput {
        let alpha_1hz = super::ema_alpha(1.0, elapsed);
        let (pid_torques, state) = self.update_pid(&config, &input, elapsed, alpha_1hz);
        let booster_torque =
            input.filtered_booster_torque(&config, state.booster_torque, alpha_1hz);
        let pitch_based = super::current::PitchBasedCurrent::from_rate_and_booster(
            pid_torques.rate_damping,
            booster_torque,
            input.motor_torque_constant,
            state.softstart_pid_limit,
            input.motor_current_limits.positive(),
            elapsed,
        );

        // C map: `third_party/float-out-boy/src/main.c:941-942` clamps the requested
        // balance current to the selected magnitude while preserving sign and NaN.
        let target_current = input.current_limit().clamp(
            input.motor_torque_constant.motor_current_from_torque(
                pid_torques.angle_proportional.plus(pid_torques.integral),
            ) + pitch_based.current,
        );
        let state = LoopState {
            booster_torque,
            softstart_pid_limit: pitch_based.softstart_pid_limit,
            ..state
        };

        LoopOutput {
            state,
            target_current,
        }
    }

    /// Filter a motor-coordinate target current into `balance_current` with a 25 Hz EMA.
    #[inline]
    pub(crate) fn smooth_current(
        &mut self,
        target: MotorCurrent,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        self.balance_current = self
            .balance_current
            .lerp(target, super::ema_alpha(25.0, elapsed).as_ratio());
        self.balance_current
    }
}

#[cfg(test)]
mod tests;
