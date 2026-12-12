use super::loop_io::{LoopConfig, LoopInput, LoopState, PidState};
use crate::motor_torque::{MotorTorque, REFLOAT_COMPAT_TORQUE_CONSTANT};
use crate::trail::{GainScheduleOutput, RideCurrent};
use vescpkg_rs::prelude::{Angle, AngularVelocity, SampleRate, VescSeconds};
use vescpkg_rs::{MotorCurrentLimit, PidScale};

const COMPAT_INTEGRAL_RATE: SampleRate = SampleRate::from_hertz(720.0);

#[inline]
fn compat_integral_tick_scale(elapsed: VescSeconds) -> PidScale {
    PidScale::new(COMPAT_INTEGRAL_RATE * elapsed)
}

/// Evaluate `(sin(angle), cos(angle))` in pure `f32` without `libm::rem_pio2f`'s
/// stack-heavy Payne-Hanek tables so the IMU callback stays inside its 640 B budget.
pub(crate) fn bounded_sin_cos(angle: f32) -> (f32, f32) {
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

/// Project pitch and yaw gyro rates onto the board pitch axis using roll.
#[inline]
pub(crate) fn pitch_rate(
    roll: Angle,
    gyro_pitch: AngularVelocity,
    gyro_yaw: AngularVelocity,
) -> AngularVelocity {
    // C map: `imu_update` projects yaw through roll at `imu.c:46-51`.
    let (sin, cos) = bounded_sin_cos(roll.as_radians());
    gyro_pitch * (cos * cos) + gyro_yaw * (sin * cos)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Torques {
    pub(super) angle_proportional: MotorTorque,
    pub(super) rate_damping: MotorTorque,
    pub(super) integral: MotorTorque,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct TrailPidEval {
    pub(super) torques: Torques,
    pub(super) raw_increment: MotorTorque,
    pub(super) prev_integral: MotorTorque,
    pub(super) next_state: LoopState,
}

#[inline]
fn clamp_ki_torque(torque: MotorTorque, ki_limit: MotorCurrentLimit) -> MotorTorque {
    if ki_limit.current().is_positive() {
        torque.clamped_to(REFLOAT_COMPAT_TORQUE_CONSTANT.torque_limit_from_current_limit(ki_limit))
    } else {
        torque
    }
}

impl LoopState {
    // Keep both evaluations in registers on the fixed-stack IMU callback.
    #[cfg_attr(
        target_arch = "arm",
        expect(
            clippy::inline_always,
            reason = "Avoid spilling both PID evaluations on the 640-byte IMU callback stack"
        )
    )]
    #[cfg_attr(target_arch = "arm", inline(always))]
    pub(super) fn evaluate_pid_trail(
        self,
        config: &LoopConfig,
        input: &LoopInput,
        elapsed: VescSeconds,
        gains: GainScheduleOutput,
        gains_enable: bool,
    ) -> TrailPidEval {
        let error = input.setpoint - input.balance_pitch;
        let (m_p, m_r, m_i) = if gains_enable {
            (gains.m_p, gains.m_r, gains.m_i)
        } else {
            (1.0, 1.0, 1.0)
        };

        let (prev_integral, raw_increment, integral) = if config.ki.is_positive() {
            let inc_curr = (error * config.ki).scaled_by(compat_integral_tick_scale(elapsed));
            let raw_inc = REFLOAT_COMPAT_TORQUE_CONSTANT
                .torque_from_motor_current(inc_curr)
                .scaled_by(m_i);
            let tentative =
                clamp_ki_torque(self.pid.integral_torque.plus(raw_inc), config.ki_limit);
            (self.pid.integral_torque, raw_inc, tentative)
        } else {
            (MotorTorque::ZERO, MotorTorque::ZERO, MotorTorque::ZERO)
        };

        let next_state = Self {
            pid: PidState {
                integral_torque: integral,
            },
            ..self
        };

        let angle_proportional = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(error * config.kp)
            .scaled_by(m_p);

        let rate_damping = REFLOAT_COMPAT_TORQUE_CONSTANT
            .torque_from_motor_current(input.pitch_rate * -config.kp2)
            .scaled_by(m_r);

        TrailPidEval {
            torques: Torques {
                angle_proportional,
                rate_damping,
                integral,
            },
            raw_increment,
            prev_integral,
            next_state,
        }
    }

    pub(super) fn commit_trail_anti_windup(
        mut self,
        config: &LoopConfig,
        motor_torque_constant: vescpkg_rs::MotorTorqueConstant,
        eval: TrailPidEval,
        i_fb_clip_pid: RideCurrent,
        (anti_windup_gain, traction_control): (f32, bool),
        elapsed: VescSeconds,
    ) -> Self {
        if !config.ki.is_positive() {
            self.pid.integral_torque = MotorTorque::ZERO;
            return self;
        }
        let inc_nm = eval.raw_increment.as_newton_meters();
        let prev_nm = eval.prev_integral.as_newton_meters();
        let clip_a = i_fb_clip_pid.as_amps();
        let freeze_inc = traction_control || (clip_a * inc_nm < 0.0);
        let eff_inc_nm = if freeze_inc { 0.0 } else { inc_nm };

        let clip_torque_nm = motor_torque_constant
            .torque_from_current(i_fb_clip_pid.current())
            .as_newton_meters();
        let aw_delta_nm = clip_torque_nm * anti_windup_gain.max(0.0) * elapsed.as_seconds();
        let aw_nm = if aw_delta_nm * prev_nm < 0.0 {
            aw_delta_nm
        } else {
            0.0
        };
        // Stop only the back-calculation term at zero so an admitted increment can reverse sign.
        let aw_limited_nm = if (prev_nm + aw_nm) * prev_nm < 0.0 {
            -prev_nm
        } else {
            aw_nm
        };
        let next_nm = prev_nm + eff_inc_nm + aw_limited_nm;
        self.pid.integral_torque =
            clamp_ki_torque(MotorTorque::from_newton_meters(next_nm), config.ki_limit);
        self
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
