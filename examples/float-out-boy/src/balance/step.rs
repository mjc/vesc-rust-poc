use super::loop_io::{LoopConfig, LoopInput, LoopOutput, LoopState};
use vescpkg_rs::prelude::VescSeconds;

impl LoopState {
    #[inline]
    pub(crate) fn advance_balance_loop_elapsed(
        self,
        config: LoopConfig,
        input: LoopInput,
        elapsed: VescSeconds,
    ) -> LoopOutput {
        let (pid_torques, state) = self.update_pid(config, input, elapsed);
        let booster_torque = input.filtered_booster_torque(config, state.booster_torque, elapsed);
        let pitch_based = super::current::PitchBasedCurrent::from_rate_and_booster(
            pid_torques.rate_damping,
            booster_torque,
            input.motor_torque_constant,
            state.softstart_pid_limit,
            input.motor_current_limits.positive(),
            elapsed,
        );

        let balance_current = super::current::RequestedCurrent(
            input.motor_torque_constant.motor_current_from_torque(
                pid_torques.angle_proportional.plus(pid_torques.integral),
            ) + pitch_based.current,
        )
        .clamped_to(input.current_limit())
        .adjusted_for_darkride(input.darkride)
        .filtered_from(state.balance_current, input.traction_control, elapsed);
        let state = LoopState {
            balance_current,
            booster_torque,
            softstart_pid_limit: pitch_based.softstart_pid_limit,
            ..state
        };

        LoopOutput {
            requested_current: state.balance_current,
            state,
        }
    }
}

#[cfg(test)]
mod tests;
