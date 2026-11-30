use super::loop_io::{LoopConfig, LoopInput, LoopState, PidState};
use crate::domain::FloatOutBoyDarkRideState;
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use vescpkg_rs::Rpm;
use vescpkg_rs::prelude::{AngleRadians, AngularVelocity, ElectricalSpeed, PidScale};

/// Evaluate `(sin(angle), cos(angle))` in pure `f32` without `libm::rem_pio2f`'s
/// stack-heavy Payne-Hanek tables so the IMU callback stays inside its 640 B budget.
fn bounded_sin_cos(angle: f32) -> (f32, f32) {
    if !angle.is_finite() {
        return (f32::NAN, f32::NAN);
    }
    // Flywheel wraps roll at +-200 deg (+-3.49 rad), so clamp to +-TAU and wrap
    // once into [-PI, PI] before octant reduction.
    let angle = angle.clamp(-core::f32::consts::TAU, core::f32::consts::TAU);
    let angle = if angle > core::f32::consts::PI {
        angle - core::f32::consts::TAU
    } else if angle < -core::f32::consts::PI {
        angle + core::f32::consts::TAU
    } else {
        angle
    };
    let (half_angle, cos_sign) = if angle > core::f32::consts::FRAC_PI_2 {
        (core::f32::consts::PI - angle, -1.0)
    } else if angle < -core::f32::consts::FRAC_PI_2 {
        (-core::f32::consts::PI - angle, -1.0)
    } else {
        (angle, 1.0)
    };
    let abs_angle = half_angle.abs();
    let (reduced, swap) = if abs_angle > core::f32::consts::FRAC_PI_4 {
        (core::f32::consts::FRAC_PI_2 - abs_angle, true)
    } else {
        (abs_angle, false)
    };
    let sq = reduced * reduced;
    let poly_sin = reduced
        * (1.0 + sq * (-1.0 / 6.0 + sq * (1.0 / 120.0 + sq * (-1.0 / 5040.0 + sq / 362_880.0))));
    let poly_cos = 1.0 + sq * (-0.5 + sq * (1.0 / 24.0 + sq * (-1.0 / 720.0 + sq / 40_320.0)));
    let (sin_mag, cos_mag) = if swap {
        (poly_cos, poly_sin)
    } else {
        (poly_sin, poly_cos)
    };
    (sin_mag.copysign(half_angle), cos_sign * cos_mag)
}

/// Float Out Boy pitch rate after roll/yaw mixing and darkride sign handling.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub(super) struct PitchRate(AngularVelocity);

impl PitchRate {
    #[inline]
    pub(super) fn from_imu(
        roll: AngleRadians,
        gyro_pitch: AngularVelocity,
        gyro_yaw: AngularVelocity,
        darkride: FloatOutBoyDarkRideState,
    ) -> Self {
        // C map: `imu_update` projects yaw through roll at `imu.c:46-51`, then
        // flips pitch rate for darkride at `imu.c:52-54`.
        let (sin, cos) = bounded_sin_cos(roll.as_radians());
        let rate = gyro_pitch * (cos * cos) + gyro_yaw * (sin * cos);
        Self(match darkride {
            FloatOutBoyDarkRideState::Active => -rate,
            FloatOutBoyDarkRideState::Upright => rate,
        })
    }

    #[inline]
    pub(super) const fn rate(self) -> AngularVelocity {
        self.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Torques {
    pub(super) angle_proportional: MotorTorque,
    pub(super) rate_damping: MotorTorque,
    pub(super) integral: MotorTorque,
}

#[inline]
const fn selected_scale(positive: bool, accel: PidScale, brake: PidScale) -> PidScale {
    if positive { accel } else { brake }
}

impl LoopInput {
    #[inline]
    pub(super) fn pitch_rate(&self) -> PitchRate {
        PitchRate::from_imu(self.roll, self.gyro_pitch, self.gyro_yaw, self.darkride)
    }
}

impl LoopState {
    /// Update Float Out Boy's P/I/rate-P currents and scale state for one tick.
    #[inline]
    pub(super) fn update_pid(
        self,
        config: LoopConfig,
        input: LoopInput,
        elapsed: vescpkg_rs::prelude::VescSeconds,
    ) -> (Torques, Self) {
        // C map: `pid.c:37-73` computes currents from the old scales, then smooths
        // the direction-dependent scale targets for the next tick.
        let error = input.setpoint.angle() - input.balance_pitch;
        let angle_scale = selected_scale(
            error.is_positive(),
            self.pid.kp_accel_scale,
            self.pid.kp_brake_scale,
        );
        let angle_proportional = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(error * config.kp.scaled_by(angle_scale));

        let rate_damping = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(input.pitch_rate().rate() * -config.kp2);
        let rate_scale = selected_scale(
            rate_damping.is_positive(),
            self.pid.kp2_accel_scale,
            self.pid.kp2_brake_scale,
        );
        let rate_damping = rate_damping.scaled_by(rate_scale.value());

        let increment = (error * config.ki).scaled_by(PidScale::new(720.0 * elapsed.as_seconds()));
        let integral = self
            .pid
            .integral_torque
            .plus(REFLOAT_COMPAT_TORQUE_CONSTANT.torque_from_motor_current(increment));
        let integral = if config.ki_limit.current().is_positive() {
            integral.clamped_to(
                REFLOAT_COMPAT_TORQUE_CONSTANT.torque_limit_from_current_limit(config.ki_limit),
            )
        } else {
            integral
        };
        let torques = Torques {
            angle_proportional,
            rate_damping,
            integral,
        };

        (
            torques,
            self.with_updated_pid_state(config, input.motor_erpm, integral, elapsed),
        )
    }

    /// Store integral current and smooth PID scales like upstream `pid_update`.
    #[inline]
    pub(super) fn with_updated_pid_state(
        self,
        config: LoopConfig,
        motor_erpm: ElectricalSpeed,
        integral: MotorTorque,
        elapsed: vescpkg_rs::prelude::VescSeconds,
    ) -> Self {
        let alpha = super::ema_alpha(1.0, elapsed);
        let unity = PidScale::new(1.0);
        let erpm = motor_erpm.rpm();
        let ((brake_angle_target, brake_rate_target), (accel_angle_target, accel_rate_target)) =
            if erpm.abs() < Rpm::from_revolutions_per_minute(500.0) {
                ((unity, unity), (unity, unity))
            } else if erpm.is_positive() {
                ((config.kp_brake, config.kp2_brake), (unity, unity))
            } else {
                ((unity, unity), (config.kp_brake, config.kp2_brake))
            };
        Self {
            pid: PidState {
                integral_torque: integral,
                kp_brake_scale: self.pid.kp_brake_scale.lerp(brake_angle_target, alpha),
                kp2_brake_scale: self.pid.kp2_brake_scale.lerp(brake_rate_target, alpha),
                kp_accel_scale: self.pid.kp_accel_scale.lerp(accel_angle_target, alpha),
                kp2_accel_scale: self.pid.kp2_accel_scale.lerp(accel_rate_target, alpha),
            },
            ..self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::bounded_sin_cos;

    #[test]
    fn bounded_sin_cos_matches_libm_across_flywheel_roll_range() {
        for degrees in -200_i16..=200_i16 {
            let radians = f32::from(degrees).to_radians();
            let (sin, cos) = bounded_sin_cos(radians);
            assert!(
                (sin - vescpkg_rs::sin(radians)).abs() < 1e-6,
                "sin mismatch at {degrees} deg: {sin} vs {}",
                vescpkg_rs::sin(radians)
            );
            assert!(
                (cos - vescpkg_rs::cos(radians)).abs() < 1e-6,
                "cos mismatch at {degrees} deg: {cos} vs {}",
                vescpkg_rs::cos(radians)
            );
        }
        let (nan_sin, nan_cos) = bounded_sin_cos(f32::NAN);
        assert!(nan_sin.is_nan() && nan_cos.is_nan());
    }
}
