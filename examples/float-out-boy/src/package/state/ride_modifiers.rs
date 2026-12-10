use crate::config::FloatOutBoyConfigImage;
use crate::protocol::{FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyWheelSlipState};
use vescpkg_rs::prelude::{Angle, Rpm, VescSeconds};

fn clamp<T: PartialOrd>(value: T, min: T, max: T) -> T {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

fn nose_target(config: &FloatOutBoyConfigImage, erpm: Rpm) -> Angle {
    let abs_erpm = erpm.abs();
    let variable_max = config.tiltback_variable_max();
    let variable_rate = config.tiltback_variable();
    let variable_max_erpm = variable_rate.erpm_for_max_angle(variable_max);
    let variable_erpm = clamp(
        abs_erpm - config.tiltback_variable_erpm().rpm(),
        Rpm::ZERO,
        variable_max_erpm,
    );
    let mut target = variable_rate.angle_for_erpm(variable_erpm, variable_max) * erpm.signum();
    if abs_erpm > config.tiltback_constant_erpm().rpm() {
        target += config.tiltback_constant() * erpm.signum();
    }
    target
}

/// Active nose-angling state (`tiltback_constant` + `tiltback_variable` + `noseangling_speed`).
///
/// Trail Feel (`TrailLoadSetpointState`, `TrailBrakeState`, `TrailTurnState`) owns all
/// longitudinal load, downhill brake, and carve tilt channels directly.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct RideModifierState {
    nose: Angle,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct RideModifierInput {
    pub(super) base_setpoint: Angle,
    pub(super) remote_setpoint: Angle,
    pub(super) motor_erpm: Rpm,
    pub(super) wheelslip: FloatOutBoyWheelSlipState,
}

impl RideModifierState {
    /// Advance nose angling over `elapsed` when traction holds and return the combined setpoint channels.
    pub(super) fn advance_elapsed(
        &mut self,
        config: &FloatOutBoyConfigImage,
        input: RideModifierInput,
        elapsed: VescSeconds,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        if input.wheelslip != FloatOutBoyWheelSlipState::Detected {
            self.update_nose(config, input.motor_erpm, elapsed);
        }
        self.applied_setpoints(input.base_setpoint, input.remote_setpoint)
    }

    /// Package the active nose-angling offset into the board setpoint and telemetry channels.
    fn applied_setpoints(
        self,
        base_setpoint: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        Self::package_setpoints(base_setpoint + remote_setpoint + self.nose, remote_setpoint)
    }

    /// Package frozen setpoints without adding modifier offsets to `board_setpoint`.
    pub(super) fn frozen_setpoints(
        base_setpoint: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        Self::package_setpoints(base_setpoint + remote_setpoint, remote_setpoint)
    }

    const fn package_setpoints(
        board: Angle,
        remote_setpoint: Angle,
    ) -> FloatOutBoyRealtimeRuntimeSetpoints {
        FloatOutBoyRealtimeRuntimeSetpoints::new(
            board,
            Angle::ZERO,
            Angle::ZERO,
            Angle::ZERO,
            Angle::ZERO,
            remote_setpoint,
        )
    }

    fn update_nose(&mut self, config: &FloatOutBoyConfigImage, erpm: Rpm, elapsed: VescSeconds) {
        // C map: constant/variable nose target and rate limit mirror
        // `third_party/float-out-boy/src/main.c:746-758` and configuration at `:165-173`.
        self.nose = vescpkg_rs::slew_toward(
            self.nose,
            nose_target(config, erpm),
            vescpkg_rs::angle_step(config.nose_angling_speed(), elapsed),
        );
    }

    pub(super) const fn reset(&mut self) {
        self.nose = Angle::ZERO;
    }
}

#[cfg(test)]
mod tests;
