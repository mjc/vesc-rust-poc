//! Package-owned, no-allocation Mahony and Madgwick attitude estimation.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::{
    Acceleration, AccelerationG, Angle, AngularVelocity, ImuAcceleration, ImuAngularRate,
    ImuMagneticField, ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX,
    ImuQuaternionY, ImuQuaternionZ, ImuReadSample, MahonyPitchGain, MahonyRollGain, Ratio, Speed,
    VescSeconds,
};

const KEEL_GRAVITY: f32 = 9.81;

/// Attitude and motion projections produced by one successful update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeEstimate {
    /// Nose-down positive pitch in radians.
    pub pitch_rad: f32,
    /// Right-wing-down positive roll in radians.
    pub roll_rad: f32,
    /// World vertical acceleration with gravity removed, in m/s².
    pub vertical_mps2: f32,
    /// Exact Euler pitch derivative, in radians per second.
    pub pitch_rate_rad_s: f32,
}

/// Outcome of one attitude estimator step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AttitudeStep {
    /// The estimator accepted the sample and returned its projections.
    Updated(AttitudeEstimate),
    /// The sample or firmware quaternion was invalid.
    Rejected,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum CentripetalState {
    Uninitialized,
    Active {
        quaternion: [f32; 4],
        last_speed_mps: f32,
    },
}

/// Keel attitude estimator with centripetal and longitudinal acceleration compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CentripetalAttitude {
    state: CentripetalState,
    kp: f32,
}

impl Default for CentripetalAttitude {
    fn default() -> Self {
        Self {
            state: CentripetalState::Uninitialized,
            kp: 0.3,
        }
    }
}

#[allow(
    clippy::many_single_char_names,
    reason = "quaternion components use conventional wxyz notation"
)]
fn keel_up(quaternion: [f32; 4]) -> [f32; 3] {
    let [scalar, body_x, body_y, body_z] = quaternion;
    [
        2.0 * (body_x * body_z - scalar * body_y),
        2.0 * (scalar * body_x + body_y * body_z),
        scalar * scalar - body_x * body_x - body_y * body_y + body_z * body_z,
    ]
}
fn keel_dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn keel_cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn keel_normalize(q: [f32; 4]) -> Option<[f32; 4]> {
    if !q.iter().all(|v| v.is_finite()) {
        return None;
    }
    let norm = crate::sqrt(q.iter().map(|v| v * v).sum());
    (norm > 0.5 && norm <= 1.5).then(|| q.map(|v| v / norm))
}

impl CentripetalAttitude {
    /// Update once and return the resulting attitude and projections together.
    #[allow(clippy::many_single_char_names, reason = "matches the raw update API")]
    pub fn step(
        &mut self,
        gyro_rad_s: [f32; 3],
        accel_g: [f32; 3],
        speed_mps: f32,
        dt_s: f32,
        fw_quat: [f32; 4],
    ) -> AttitudeStep {
        if !gyro_rad_s
            .iter()
            .chain(accel_g.iter())
            .all(|v| v.is_finite())
            || !speed_mps.is_finite()
            || !dt_s.is_finite()
            || dt_s <= 0.0
            || dt_s > 0.02
            || keel_normalize(fw_quat).is_none()
        {
            return AttitudeStep::Rejected;
        }
        if !self.update(gyro_rad_s, accel_g, speed_mps, dt_s, fw_quat) {
            return AttitudeStep::Rejected;
        }
        let u = keel_up(self.quaternion());
        let yz = u[1] * u[1] + u[2] * u[2];
        let pitch_rate_rad_s = if yz <= 0.0 {
            0.0
        } else {
            -(gyro_rad_s[1] * u[2] - gyro_rad_s[2] * u[1]) / crate::sqrt(yz)
        };
        AttitudeStep::Updated(AttitudeEstimate {
            pitch_rad: crate::asin(u[0].clamp(-1.0, 1.0)),
            roll_rad: crate::atan2(u[1], u[2]),
            vertical_mps2: KEEL_GRAVITY * (keel_dot(u, accel_g) - 1.0),
            pitch_rate_rad_s,
        })
    }

    /// Synchronize from a validated firmware quaternion and current speed.
    pub fn sync(&mut self, q: [f32; 4], speed_mps: f32) -> bool {
        let Some(q) = keel_normalize(q) else {
            return false;
        };
        if !speed_mps.is_finite() {
            return false;
        }
        self.state = CentripetalState::Active {
            quaternion: q,
            last_speed_mps: speed_mps,
        };
        true
    }
    /// Synchronize from typed firmware orientation and speed.
    pub fn sync_orientation(&mut self, orientation: ImuOrientation, speed: Speed) -> bool {
        let q = orientation.quaternion();
        self.sync(
            [
                q.w().as_f32(),
                q.x().as_f32(),
                q.y().as_f32(),
                q.z().as_f32(),
            ],
            speed.as_meters_per_second(),
        )
    }
    /// Whether a valid initial quaternion has been received.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        match self.state {
            CentripetalState::Uninitialized => false,
            CentripetalState::Active { .. } => true,
        }
    }
    /// Current normalized quaternion.
    #[must_use]
    pub const fn quaternion(&self) -> [f32; 4] {
        match self.state {
            CentripetalState::Uninitialized => [1.0, 0.0, 0.0, 0.0],
            CentripetalState::Active { quaternion, .. } => quaternion,
        }
    }
    /// Current orientation as a typed firmware quaternion.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        orientation_from_quaternion(self.quaternion())
    }
    /// Configure the proportional correction gain.
    pub fn set_kp(&mut self, kp: f32) {
        let _ = self.try_set_kp(kp);
    }
    /// Validate and configure the proportional correction gain.
    pub fn try_set_kp(&mut self, kp: f32) -> Result<(), AhrsParameterError> {
        validate_nonnegative(kp)?;
        self.kp = kp;
        Ok(())
    }
    /// Update from raw gyro (rad/s), acceleration (g), speed (m/s), elapsed seconds, and firmware quaternion.
    #[allow(
        clippy::many_single_char_names,
        clippy::indexing_slicing,
        reason = "fixed-size quaternion and vector algebra uses bounded component indices"
    )]
    pub fn update(
        &mut self,
        gyro: [f32; 3],
        accel_g: [f32; 3],
        speed_mps: f32,
        dt: f32,
        firmware_q: [f32; 4],
    ) -> bool {
        if !gyro.iter().chain(accel_g.iter()).all(|v| v.is_finite())
            || !speed_mps.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || dt > 0.02
        {
            return false;
        }
        let (quaternion, last_speed_mps) = match &mut self.state {
            CentripetalState::Uninitialized => return self.sync(firmware_q, speed_mps),
            CentripetalState::Active {
                quaternion,
                last_speed_mps,
            } => (quaternion, last_speed_mps),
        };
        let gyro_norm = crate::sqrt(keel_dot(gyro, gyro));
        if speed_mps.abs() < 0.2
            && gyro_norm < 0.2
            && let Some(target) = keel_normalize(firmware_q)
        {
            let [w, x, y, z] = *quaternion;
            let [gx, gy, gz] = gyro;
            let integrated = [
                w + 0.5 * dt * (-x * gx - y * gy - z * gz),
                x + 0.5 * dt * (w * gx + y * gz - z * gy),
                y + 0.5 * dt * (w * gy - x * gz + z * gx),
                z + 0.5 * dt * (w * gz + x * gy - y * gx),
            ];
            let norm = crate::sqrt(integrated.iter().map(|v| v * v).sum());
            if !norm.is_finite() || norm <= 0.0 {
                return false;
            }
            let integrated = integrated.map(|v| v / norm);
            let blend = (self.kp * dt).clamp(0.0, 1.0);
            let alignment: f32 = integrated.iter().zip(target).map(|(a, b)| a * b).sum();
            let target = if alignment < 0.0 {
                target.map(|v| -v)
            } else {
                target
            };
            let mixed =
                core::array::from_fn(|i| integrated[i] + blend * (target[i] - integrated[i]));
            let norm = crate::sqrt(mixed.iter().map(|v| v * v).sum());
            if !norm.is_finite() || norm <= 0.0 {
                return false;
            }
            *quaternion = mixed.map(|v| v / norm);
            *last_speed_mps = speed_mps;
            return true;
        }
        let u = keel_up(*quaternion);
        let yz = u[1] * u[1] + u[2] * u[2];
        let omega_z = keel_dot(gyro, u);
        let dv_dt = ((speed_mps - *last_speed_mps) / dt).clamp(-12.0, 12.0);
        let mut rates = gyro;
        if yz >= 0.01 {
            let inv_h = 1.0 / crate::sqrt(yz);
            let y_h = [0.0, u[2] * inv_h, -u[1] * inv_h];
            let x_h = keel_cross(y_h, u);
            let mut grav = accel_g;
            for i in 0..3 {
                grav[i] -=
                    speed_mps * omega_z / KEEL_GRAVITY * y_h[i] + dv_dt / KEEL_GRAVITY * x_h[i];
            }
            let grav_norm = crate::sqrt(keel_dot(grav, grav));
            if grav_norm > 0.25 {
                let err = keel_cross(grav.map(|v| v / grav_norm), u);
                let conf_mag = (1.0 - 2.0 * (grav_norm - 1.0).abs()).clamp(0.0, 1.0);
                let conf_roll = (1.0 - (gyro[0].abs() - 0.5).max(0.0) / 1.5).clamp(0.15, 1.0);
                let gain = self.kp * conf_mag * conf_roll;
                for i in 0..3 {
                    rates[i] += gain * err[i];
                }
            }
        }
        let [w, x, y, z] = *quaternion;
        let [gx, gy, gz] = rates;
        let next = [
            w + 0.5 * dt * (-x * gx - y * gy - z * gz),
            x + 0.5 * dt * (w * gx + y * gz - z * gy),
            y + 0.5 * dt * (w * gy - x * gz + z * gx),
            z + 0.5 * dt * (w * gz + x * gy - y * gx),
        ];
        let norm = crate::sqrt(next.iter().map(|v| v * v).sum());
        if !norm.is_finite() || norm <= 0.0 {
            return false;
        }
        *quaternion = next.map(|v| v / norm);
        *last_speed_mps = speed_mps;
        true
    }
    /// Integrate one typed IMU sample.
    pub fn update_sample(
        &mut self,
        gyro: ImuAngularRate,
        acceleration: ImuAcceleration,
        speed: Speed,
        dt: VescSeconds,
        firmware: ImuOrientation,
    ) -> bool {
        let gyro = gyro.map_axes(|x, y, z| {
            [
                x.angular_velocity().as_radians_per_second(),
                y.angular_velocity().as_radians_per_second(),
                z.angular_velocity().as_radians_per_second(),
            ]
        });
        let accel = acceleration.map_axes(|x, y, z| {
            [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]
        });
        let q = firmware.quaternion();
        self.update(
            gyro,
            accel,
            speed.as_meters_per_second(),
            dt.as_seconds(),
            [
                q.w().as_f32(),
                q.x().as_f32(),
                q.y().as_f32(),
                q.z().as_f32(),
            ],
        )
    }
    /// Nose-down positive Keel pitch in radians.
    #[must_use]
    pub fn pitch_rad(&self) -> f32 {
        crate::asin(keel_up(self.quaternion())[0].clamp(-1.0, 1.0))
    }
    /// Nose-down positive typed pitch angle.
    #[must_use]
    pub fn pitch(&self) -> Angle {
        Angle::from_radians(self.pitch_rad())
    }
    /// Right-wing-down positive roll in radians.
    #[must_use]
    pub fn roll_rad(&self) -> f32 {
        let u = keel_up(self.quaternion());
        crate::atan2(u[1], u[2])
    }
    /// Right-wing-down positive typed roll angle.
    #[must_use]
    pub fn roll(&self) -> Angle {
        Angle::from_radians(self.roll_rad())
    }
    /// Exact Euler pitch derivative for raw body gyro in rad/s.
    #[must_use]
    pub fn pitch_rate_rad_s(&self, gyro: [f32; 3]) -> f32 {
        let u = keel_up(self.quaternion());
        let yz = u[1] * u[1] + u[2] * u[2];
        if yz <= 0.0 {
            0.0
        } else {
            -(gyro[1] * u[2] - gyro[2] * u[1]) / crate::sqrt(yz)
        }
    }
    /// Exact Euler pitch derivative for typed body gyro.
    #[must_use]
    pub fn pitch_rate(&self, gyro: ImuAngularRate) -> AngularVelocity {
        let values = gyro.map_axes(|x, y, z| {
            [
                x.angular_velocity().as_radians_per_second(),
                y.angular_velocity().as_radians_per_second(),
                z.angular_velocity().as_radians_per_second(),
            ]
        });
        AngularVelocity::from_radians_per_second(self.pitch_rate_rad_s(values))
    }
    /// World vertical acceleration with gravity removed, in m/s².
    #[must_use]
    pub fn vertical_mps2(&self, accel_g: [f32; 3]) -> f32 {
        KEEL_GRAVITY * (keel_dot(keel_up(self.quaternion()), accel_g) - 1.0)
    }
    /// World vertical acceleration with gravity removed.
    #[must_use]
    pub fn vertical_acceleration(&self, accel: ImuAcceleration) -> Acceleration {
        let values = accel.map_axes(|x, y, z| {
            [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]
        });
        Acceleration::from_meters_per_second_squared(self.vertical_mps2(values))
    }
    /// Stateless exact vertical acceleration and pitch-rate projection.
    #[must_use]
    pub fn project_exact(q: [f32; 4], accel_g: [f32; 3], gy: f32, gz: f32) -> (f32, f32) {
        let u = keel_up(q);
        let yz = u[1] * u[1] + u[2] * u[2];
        (
            KEEL_GRAVITY * (keel_dot(u, accel_g) - 1.0),
            if yz <= 0.0 {
                0.0
            } else {
                -(gy * u[2] - gz * u[1]) / crate::sqrt(yz)
            },
        )
    }
}

#[cfg(test)]
mod centripetal_tests {
    use super::{AttitudeStep, CentripetalAttitude};

    #[test]
    fn step_returns_projection_or_rejected_without_getter_followups() {
        let mut attitude = CentripetalAttitude::default();
        let result = attitude.step([0.0; 3], [0.0, 0.0, 1.0], 0.0, 0.01, [1.0, 0.0, 0.0, 0.0]);
        match result {
            AttitudeStep::Updated(estimate) => {
                assert!(estimate.pitch_rad.abs() < f32::EPSILON);
                assert!(estimate.roll_rad.abs() < f32::EPSILON);
                assert!(estimate.vertical_mps2.abs() < 1.0e-5);
                assert!(estimate.pitch_rate_rad_s.abs() < f32::EPSILON);
            }
            AttitudeStep::Rejected => panic!("valid sample was rejected"),
        }
        let rejected = attitude.step(
            [0.0; 3],
            [0.0, 0.0, 1.0],
            0.0,
            f32::NAN,
            [1.0, 0.0, 0.0, 0.0],
        );
        assert_eq!(rejected, AttitudeStep::Rejected);
    }

    #[test]
    fn bad_dt_preserves_state_and_returns_false_and_try_set_kp_validates() {
        let mut attitude = CentripetalAttitude::default();
        assert_eq!(
            attitude.try_set_kp(f32::NAN),
            Err(super::AhrsParameterError::NonFinite)
        );
        assert_eq!(
            attitude.try_set_kp(-0.1),
            Err(super::AhrsParameterError::Negative)
        );
        assert_eq!(attitude.try_set_kp(0.5), Ok(()));

        let synced = quat(12.0_f32.to_radians(), -8.0_f32.to_radians(), 0.1);
        assert!(attitude.sync(synced, 2.5));
        let expected_q = attitude.quaternion();
        for bad_dt in [0.0, -0.01, 0.03, f32::NAN, f32::INFINITY] {
            assert!(!attitude.update(
                [0.2, 0.3, -0.1],
                [0.0, 0.0, 1.0],
                3.0,
                bad_dt,
                [1.0, 0.0, 0.0, 0.0],
            ));
            assert_eq!(attitude.quaternion(), expected_q);
            assert!(attitude.is_initialized());
        }
    }

    fn quat(pitch: f32, roll: f32, yaw: f32) -> [f32; 4] {
        let (sp, cp) = (pitch * 0.5).sin_cos();
        let (sr, cr) = (roll * 0.5).sin_cos();
        let (sy, cy) = (yaw * 0.5).sin_cos();
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    }

    #[test]
    fn keel_sign_and_exact_pitch_rate() {
        let q = quat(-10_f32.to_radians(), 35_f32.to_radians(), 0.2);
        let mut a = CentripetalAttitude::default();
        assert!(a.sync(q, 0.0));
        assert!((a.pitch_rad() - 10_f32.to_radians()).abs() < 1e-4);
        assert!((a.roll_rad() - 35_f32.to_radians()).abs() < 1e-4);
        let u = super::keel_up(q);
        let rate = 20_f32.to_radians();
        let gyro = [
            0.4,
            (1.2 * u[1] - rate * crate::sqrt(u[1] * u[1] + u[2] * u[2])) / u[2],
            1.2,
        ];
        assert!((a.pitch_rate_rad_s(gyro) - rate).abs() < 1e-4);
    }

    #[test]
    fn vertical_pitch_still_integrates_gyro_toward_level() {
        let mut attitude = CentripetalAttitude::default();
        let initial_pitch = 88.0_f32.to_radians();
        assert!(attitude.sync(quat(-initial_pitch, 0.0, 0.0), 3.0));
        let before = attitude.pitch_rad();
        assert!(attitude.update(
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 1.0],
            3.0,
            0.01,
            attitude.quaternion()
        ));
        assert!(attitude.pitch_rad() < before);
        assert!(attitude.pitch_rad() > 0.0);
    }

    #[test]
    fn stationary_blend_integrates_slow_gyro_before_firmware_correction() {
        let mut attitude = CentripetalAttitude::default();
        attitude.set_kp(0.0);
        assert!(attitude.sync([1.0, 0.0, 0.0, 0.0], 0.0));
        for _ in 0..10 {
            assert!(attitude.update(
                [0.0, 0.1, 0.0],
                [0.0, 0.0, 1.0],
                0.0,
                0.01,
                [1.0, 0.0, 0.0, 0.0]
            ));
        }
        assert!((attitude.pitch_rad() + 0.01).abs() < 1.0e-4);
    }

    #[test]
    fn coordinated_turns_compensate_all_eight_directions() {
        for bank_deg in [-35.0_f32, -25.0, 25.0, 35.0] {
            for direction in [-1.0_f32, 1.0] {
                let bank = bank_deg.to_radians();
                let true_q = quat(0.0, bank, 0.0);
                let speed = 6.0 * direction;
                let yaw_rate = 9.81 * bank.tan() / speed;
                let gyro = [0.0, yaw_rate * bank.sin(), yaw_rate * bank.cos()];
                let u = super::keel_up(true_q);
                let left = [0.0, bank.cos(), -bank.sin()];
                let accel = [
                    u[0] + speed * yaw_rate / 9.81 * left[0],
                    u[1] + speed * yaw_rate / 9.81 * left[1],
                    u[2] + speed * yaw_rate / 9.81 * left[2],
                ];
                let mut compensated = CentripetalAttitude::default();
                let mut plain = CentripetalAttitude::default();
                assert!(compensated.sync(true_q, speed));
                assert!(plain.sync(true_q, 0.0));
                let mut max_pitch = 0.0_f32;
                let mut max_vertical = 0.0_f32;
                for _ in 0..1000 {
                    assert!(compensated.update(gyro, accel, speed, 0.002, true_q));
                    assert!(plain.update(gyro, accel, 0.0, 0.002, true_q));
                    max_pitch = max_pitch.max(compensated.pitch_rad().abs());
                    max_vertical = max_vertical.max(compensated.vertical_mps2(accel).abs());
                }
                assert!(
                    max_pitch < 0.15_f32.to_radians(),
                    "bank={bank_deg} speed={speed}: {} deg",
                    max_pitch.to_degrees()
                );
                assert!(max_vertical < 0.05, "vertical {max_vertical} m/s2");
                assert!(
                    plain.pitch_rad().abs() > 3.0_f32.to_radians(),
                    "uncompensated pitch {} deg",
                    plain.pitch_rad().to_degrees()
                );
            }
        }
    }

    #[test]
    fn longitudinal_acceleration_compensates_pitch() {
        let mut a = CentripetalAttitude::default();
        assert!(a.sync([1.0, 0.0, 0.0, 0.0], 0.0));
        let mut speed = 0.0;
        for _ in 0..750 {
            speed += 2.5 * 0.002;
            assert!(a.update(
                [0.0; 3],
                [2.5 / 9.81, 0.0, 1.0],
                speed,
                0.002,
                [1.0, 0.0, 0.0, 0.0]
            ));
        }
        assert!(a.pitch_rad().abs() < 0.2_f32.to_radians());
    }

    #[test]
    fn typed_wrappers_sync_update_and_project_units() {
        use crate::{
            Acceleration, AccelerationG, AngularVelocity, ImuAcceleration, ImuAccelerationX,
            ImuAccelerationY, ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch,
            ImuAngularRateRoll, ImuAngularRateYaw, ImuOrientation, ImuQuaternion, ImuQuaternionW,
            ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, Speed, VescSeconds,
        };
        let identity = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(1.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        ));
        let gyro = ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(0.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(0.0)),
        );
        let acceleration = ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        );
        let mut attitude = CentripetalAttitude::default();
        assert!(attitude.sync_orientation(identity, Speed::from_meters_per_second(0.0)));
        assert!(attitude.update_sample(
            gyro,
            acceleration,
            Speed::from_meters_per_second(0.0),
            VescSeconds::from_seconds(0.002),
            identity
        ));
        assert!(attitude.pitch().as_radians().abs() < f32::EPSILON);
        assert!(attitude.roll().as_radians().abs() < f32::EPSILON);
        assert_eq!(
            attitude.pitch_rate(gyro),
            AngularVelocity::from_radians_per_second(0.0)
        );
        assert!(
            (attitude
                .vertical_acceleration(acceleration)
                .as_meters_per_second_squared())
            .abs()
                < 1e-5
        );
        assert!(attitude.orientation().quaternion().w().as_f32() > 0.999);
        let _typed_acceleration: Acceleration = attitude.vertical_acceleration(acceleration);
    }
}

fn initial_quaternion(
    acceleration: ImuAcceleration,
    magnetic: ImuMagneticField,
) -> Option<[f32; 4]> {
    let (ax, ay, az) = acceleration.map_axes(|x, y, z| {
        (
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        )
    });
    let (mx, my, mz) = magnetic.map_axes(|x, y, z| {
        (
            x.magnetic_flux_density().as_microteslas(),
            y.magnetic_flux_density().as_microteslas(),
            z.magnetic_flux_density().as_microteslas(),
        )
    });
    let accel_norm = crate::sqrt(ax * ax + ay * ay + az * az);
    let mag_norm = crate::sqrt(mx * mx + my * my + mz * mz);
    if !accel_norm.is_finite()
        || !mag_norm.is_finite()
        || accel_norm <= f32::EPSILON
        || mag_norm <= f32::EPSILON
    {
        return None;
    }
    let roll = crate::atan2(ay, az);
    let pitch = crate::atan2(-ax, crate::sqrt(ay * ay + az * az));
    let (sr, cr) = (crate::sin(roll), crate::cos(roll));
    let (sp, cp) = (crate::sin(pitch), crate::cos(pitch));
    let horizontal_x = mx * cp + mz * sp;
    let horizontal_y = mx * sr * sp + my * cr - mz * sr * cp;
    if crate::sqrt(horizontal_x * horizontal_x + horizontal_y * horizontal_y) <= f32::EPSILON {
        return None;
    }
    let yaw = crate::atan2(-horizontal_y, horizontal_x);
    let (sr, cr) = (crate::sin(roll * 0.5), crate::cos(roll * 0.5));
    let (sp, cp) = (crate::sin(pitch * 0.5), crate::cos(pitch * 0.5));
    let (sy, cy) = (crate::sin(yaw * 0.5), crate::cos(yaw * 0.5));
    Some([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])
}

fn orientation_from_quaternion(quaternion: [f32; 4]) -> ImuOrientation {
    ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(quaternion[0]),
        ImuQuaternionX::new(quaternion[1]),
        ImuQuaternionY::new(quaternion[2]),
        ImuQuaternionZ::new(quaternion[3]),
    ))
}

/// Fixed-state Mahony filter with independent pitch and roll feedback gains.
///
/// Callers select their acceleration-magnitude smoothing and confidence falloff
/// on each update, keeping product policy outside the reusable filter state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisMahony {
    orientation: [f32; 4],
    accel_magnitude: AccelerationG,
    feedback: [f32; 3],
}

impl Default for AxisMahony {
    fn default() -> Self {
        Self {
            orientation: [1.0, 0.0, 0.0, 0.0],
            accel_magnitude: AccelerationG::from_g(1.0),
            feedback: [2.0, 1.4, 1.7],
        }
    }
}

impl AxisMahony {
    /// Build the filter from an existing firmware orientation.
    #[must_use]
    pub fn from_orientation(orientation: ImuOrientation) -> Self {
        let quaternion = orientation.quaternion();
        Self {
            orientation: [
                quaternion.w().as_f32(),
                quaternion.x().as_f32(),
                quaternion.y().as_f32(),
                quaternion.z().as_f32(),
            ],
            ..Self::default()
        }
    }

    /// Configure pitch and roll feedback; yaw uses their midpoint.
    pub fn configure(&mut self, pitch: MahonyPitchGain, roll: MahonyRollGain) {
        self.feedback = [
            pitch.value(),
            roll.value(),
            f32::midpoint(pitch.value(), roll.value()),
        ];
    }

    /// Return the configured pitch and roll feedback gains.
    #[must_use]
    pub const fn configured_gains(&self) -> (MahonyPitchGain, MahonyRollGain) {
        (
            MahonyPitchGain::new(self.feedback[0]),
            MahonyRollGain::new(self.feedback[1]),
        )
    }

    /// Return the current normalized orientation.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        orientation_from_quaternion(self.orientation)
    }

    /// Return pitch from the current quaternion with a bounded projection.
    #[must_use]
    pub fn pitch(&self) -> Angle {
        let [scalar, body_x, body_y, body_z] = self.orientation;
        let projection = -2.0 * (body_x * body_z - scalar * body_y);
        Angle::from_radians(crate::asin(projection.clamp(-1.0, 1.0)))
    }

    /// Integrate one IMU sample with caller-owned acceleration confidence policy.
    pub fn update(
        &mut self,
        sample: ImuReadSample,
        acceleration_smoothing: Ratio,
        confidence_falloff: f32,
    ) {
        let dt = sample.period().as_seconds();
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let gyro_axes = sample.angular_rate().map_axes(|roll, pitch, yaw| {
            [
                roll.angular_velocity().as_radians_per_second(),
                pitch.angular_velocity().as_radians_per_second(),
                yaw.angular_velocity().as_radians_per_second(),
            ]
        });
        if !gyro_axes.into_iter().all(f32::is_finite) {
            return;
        }
        let gyro = self.gyro_with_accel_correction(
            sample.angular_rate(),
            sample.acceleration(),
            acceleration_smoothing,
            confidence_falloff,
        );
        self.integrate_gyro(gyro, sample.period());
        self.normalize_quaternion();
    }

    fn gyro_with_accel_correction(
        &mut self,
        gyro: ImuAngularRate,
        acceleration: ImuAcceleration,
        acceleration_smoothing: Ratio,
        confidence_falloff: f32,
    ) -> [AngularVelocity; 3] {
        let gyro = gyro.map_axes(|roll, pitch, yaw| {
            [
                roll.angular_velocity(),
                pitch.angular_velocity(),
                yaw.angular_velocity(),
            ]
        });
        Self::measured_gravity(acceleration).map_or_else(
            || gyro,
            |(accel_norm, measured_gravity)| {
                let confidence =
                    self.accel_confidence(accel_norm, acceleration_smoothing, confidence_falloff);
                let [gx, gy, gz] = gyro;
                let [ex, ey, ez] = self.accel_error(measured_gravity);
                let [kx, ky, kz] = self.feedback_gains(confidence);
                [
                    gx + AngularVelocity::from_radians_per_second(kx * ex),
                    gy + AngularVelocity::from_radians_per_second(ky * ey),
                    gz + AngularVelocity::from_radians_per_second(kz * ez),
                ]
            },
        )
    }

    fn measured_gravity(acceleration: ImuAcceleration) -> Option<(AccelerationG, [f32; 3])> {
        acceleration.map_axes(|x, y, z| {
            let measured = [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ];
            let norm = crate::sqrt(
                measured[0] * measured[0] + measured[1] * measured[1] + measured[2] * measured[2],
            );
            (norm.is_finite() && norm > 0.01).then(|| {
                let reciprocal = 1.0 / norm;
                (
                    AccelerationG::from_g(norm),
                    measured.map(|axis| axis * reciprocal),
                )
            })
        })
    }

    fn accel_error(&self, measured: [f32; 3]) -> [f32; 3] {
        let [scalar, body_x, body_y, body_z] = self.orientation;
        let estimated = [
            body_x * body_z - scalar * body_y,
            scalar * body_x + body_y * body_z,
            scalar * scalar - 0.5 + body_z * body_z,
        ];
        [
            measured[1] * estimated[2] - measured[2] * estimated[1],
            measured[2] * estimated[0] - measured[0] * estimated[2],
            measured[0] * estimated[1] - measured[1] * estimated[0],
        ]
    }

    fn integrate_gyro(&mut self, gyro: [AngularVelocity; 3], dt: crate::VescSeconds) {
        let half_dt = (dt * 0.5).as_seconds();
        let rotation = [
            gyro[0].as_radians_per_second() * half_dt,
            gyro[1].as_radians_per_second() * half_dt,
            gyro[2].as_radians_per_second() * half_dt,
        ];
        let [scalar, body_x, body_y, body_z] = self.orientation;
        let [roll, pitch, yaw] = rotation;
        let dot = body_x * roll + body_y * pitch + body_z * yaw;
        let cross = [
            body_y * yaw - body_z * pitch,
            body_z * roll - body_x * yaw,
            body_x * pitch - body_y * roll,
        ];
        self.orientation[0] += -dot;
        self.orientation[1] += scalar * roll + cross[0];
        self.orientation[2] += scalar * pitch + cross[1];
        self.orientation[3] += scalar * yaw + cross[2];
    }

    fn normalize_quaternion(&mut self) {
        let norm = crate::sqrt(self.orientation.iter().map(|value| value * value).sum());
        if norm.is_finite() && norm > f32::EPSILON {
            for value in &mut self.orientation {
                *value /= norm;
            }
        } else {
            self.orientation = [1.0, 0.0, 0.0, 0.0];
        }
    }

    fn accel_confidence(
        &mut self,
        magnitude: AccelerationG,
        smoothing: Ratio,
        falloff: f32,
    ) -> f32 {
        if !magnitude.as_g().is_finite()
            || !smoothing.as_ratio().is_finite()
            || !falloff.is_finite()
            || falloff < 0.0
        {
            return 0.0;
        }
        self.accel_magnitude =
            self.accel_magnitude * smoothing.complement() + magnitude * smoothing;
        (1.0 - falloff * crate::sqrt((self.accel_magnitude.as_g() - 1.0).abs())).max(0.0)
    }

    fn feedback_gains(&self, confidence: f32) -> [f32; 3] {
        let [pitch, roll, yaw] = self.feedback;
        [
            2.0 * roll * confidence,
            2.0 * pitch * confidence,
            2.0 * yaw * confidence,
        ]
    }
}

/// Invalid parameter returned by a package-owned AHRS configuration change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AhrsParameterError {
    /// The parameter was NaN or infinite.
    NonFinite,
    /// The parameter was finite but negative.
    Negative,
}

impl_error!(AhrsParameterError {
    NonFinite => "AHRS parameter must be finite",
    Negative => "AHRS parameter must not be negative",
});

fn validate_nonnegative(value: f32) -> Result<(), AhrsParameterError> {
    if !value.is_finite() {
        Err(AhrsParameterError::NonFinite)
    } else if value < 0.0 {
        Err(AhrsParameterError::Negative)
    } else {
        Ok(())
    }
}

/// Package-owned attitude estimator state.
#[derive(Debug, Clone, Copy)]
pub struct Ahrs {
    quaternion: [f32; 4],
    integral: [f32; 3],
    proportional_gain: f32,
    integral_gain: f32,
}

impl Default for Ahrs {
    fn default() -> Self {
        Self::new()
    }
}

impl Ahrs {
    /// Construct a Mahony estimator with conservative default gains.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            quaternion: [1.0, 0.0, 0.0, 0.0],
            integral: [0.0; 3],
            proportional_gain: 2.0,
            integral_gain: 0.05,
        }
    }

    /// Construct an estimator with explicit proportional and integral gains.
    pub fn with_gains(
        proportional_gain: f32,
        integral_gain: f32,
    ) -> Result<Self, AhrsParameterError> {
        let mut estimator = Self::new();
        estimator.set_gains(proportional_gain, integral_gain)?;
        Ok(estimator)
    }

    /// Replace the estimator gains after validating both values.
    pub fn set_gains(
        &mut self,
        proportional_gain: f32,
        integral_gain: f32,
    ) -> Result<(), AhrsParameterError> {
        validate_nonnegative(proportional_gain)?;
        validate_nonnegative(integral_gain)?;
        self.proportional_gain = proportional_gain;
        self.integral_gain = integral_gain;
        Ok(())
    }

    /// Reset the orientation and accumulated integral correction.
    pub fn reset(&mut self) {
        self.quaternion = [1.0, 0.0, 0.0, 0.0];
        self.integral = [0.0; 3];
    }

    /// Return the current normalized attitude quaternion.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        orientation_from_quaternion(self.quaternion)
    }

    /// Initialize package-owned attitude from gravity and magnetic north.
    pub fn update_initial_orientation(
        &mut self,
        acceleration: ImuAcceleration,
        magnetic: ImuMagneticField,
    ) -> ImuOrientation {
        if let Some(quaternion) = initial_quaternion(acceleration, magnetic) {
            self.quaternion = quaternion;
            self.integral = [0.0; 3];
        } else {
            self.reset();
        }
        self.orientation()
    }

    /// Integrate one copied firmware IMU sample.
    pub fn update(&mut self, sample: ImuReadSample) -> ImuOrientation {
        let dt = sample.period().as_seconds();
        if !dt.is_finite() || dt <= 0.0 {
            return self.orientation();
        }

        let (ax, ay, az) = sample.acceleration().map_axes(|x, y, z| {
            (
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            )
        });
        let (mut gx, mut gy, mut gz) = (
            sample.angular_rate().roll().as_radians_per_second(),
            sample.angular_rate().pitch().as_radians_per_second(),
            sample.angular_rate().yaw().as_radians_per_second(),
        );
        if !gx.is_finite() || !gy.is_finite() || !gz.is_finite() {
            return self.orientation();
        }
        let (q0, q1, q2, q3) = (
            self.quaternion[0],
            self.quaternion[1],
            self.quaternion[2],
            self.quaternion[3],
        );

        let accel_norm = crate::sqrt(ax * ax + ay * ay + az * az);
        if accel_norm.is_finite() && accel_norm > f32::EPSILON {
            let ax = ax / accel_norm;
            let ay = ay / accel_norm;
            let az = az / accel_norm;
            let vx = 2.0 * (q1 * q3 - q0 * q2);
            let vy = 2.0 * (q0 * q1 + q2 * q3);
            let vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
            let error = [ay * vz - az * vy, az * vx - ax * vz, ax * vy - ay * vx];
            for (integral, error) in self.integral.iter_mut().zip(error) {
                *integral += self.integral_gain * error * dt;
            }
            gx += self.proportional_gain * error[0] + self.integral[0];
            gy += self.proportional_gain * error[1] + self.integral[1];
            gz += self.proportional_gain * error[2] + self.integral[2];
        }

        let half_dt = 0.5 * dt;
        self.quaternion[0] += (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
        self.quaternion[1] += (q0 * gx + q2 * gz - q3 * gy) * half_dt;
        self.quaternion[2] += (q0 * gy - q1 * gz + q3 * gx) * half_dt;
        self.quaternion[3] += (q0 * gz + q1 * gy - q2 * gx) * half_dt;
        let norm = crate::sqrt(self.quaternion.iter().map(|value| value * value).sum());
        if norm.is_finite() && norm > f32::EPSILON {
            for value in &mut self.quaternion {
                *value /= norm;
            }
        } else {
            self.reset();
        }
        self.orientation()
    }
}

/// Package-owned six-degree-of-freedom Madgwick attitude estimator.
///
/// This estimator uses the copied accelerometer and gyroscope sample. The
/// magnetometer is intentionally ignored because the firmware sample does not
/// provide a calibrated magnetic reference for this package API.
#[derive(Debug, Clone, Copy)]
pub struct Madgwick {
    quaternion: [f32; 4],
    beta: f32,
}

impl Default for Madgwick {
    fn default() -> Self {
        Self::new()
    }
}

impl Madgwick {
    /// Construct an estimator with the conventional beta gain of `0.1`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            quaternion: [1.0, 0.0, 0.0, 0.0],
            beta: 0.1,
        }
    }

    /// Construct an estimator with an explicit non-negative beta gain.
    pub fn with_beta(beta: f32) -> Result<Self, AhrsParameterError> {
        let mut estimator = Self::new();
        estimator.set_beta(beta)?;
        Ok(estimator)
    }

    /// Replace the beta gain after validating it is finite and non-negative.
    pub fn set_beta(&mut self, beta: f32) -> Result<(), AhrsParameterError> {
        validate_nonnegative(beta)?;
        self.beta = beta;
        Ok(())
    }

    /// Reset the estimator to the identity orientation.
    pub fn reset(&mut self) {
        self.quaternion = [1.0, 0.0, 0.0, 0.0];
    }

    /// Return the current normalized attitude quaternion.
    #[must_use]
    pub fn orientation(&self) -> ImuOrientation {
        orientation_from_quaternion(self.quaternion)
    }

    /// Initialize package-owned attitude from gravity and magnetic north.
    pub fn update_initial_orientation(
        &mut self,
        acceleration: ImuAcceleration,
        magnetic: ImuMagneticField,
    ) -> ImuOrientation {
        self.quaternion =
            initial_quaternion(acceleration, magnetic).unwrap_or([1.0, 0.0, 0.0, 0.0]);
        self.orientation()
    }

    /// Integrate one copied firmware IMU sample.
    pub fn update(&mut self, sample: ImuReadSample) -> ImuOrientation {
        let dt = sample.period().as_seconds();
        if !dt.is_finite() || dt <= 0.0 {
            return self.orientation();
        }

        let (mut ax, mut ay, mut az) = sample.acceleration().map_axes(|x, y, z| {
            (
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            )
        });
        let (gx, gy, gz) = (
            sample.angular_rate().roll().as_radians_per_second(),
            sample.angular_rate().pitch().as_radians_per_second(),
            sample.angular_rate().yaw().as_radians_per_second(),
        );
        if !gx.is_finite() || !gy.is_finite() || !gz.is_finite() {
            return self.orientation();
        }
        let (q0, q1, q2, q3) = (
            self.quaternion[0],
            self.quaternion[1],
            self.quaternion[2],
            self.quaternion[3],
        );

        let accel_norm = crate::sqrt(ax * ax + ay * ay + az * az);
        let mut s = [0.0; 4];
        if accel_norm.is_finite() && accel_norm > f32::EPSILON {
            ax /= accel_norm;
            ay /= accel_norm;
            az /= accel_norm;
            let f1 = 2.0 * (q1 * q3 - q0 * q2) - ax;
            let f2 = 2.0 * (q0 * q1 + q2 * q3) - ay;
            let f3 = 2.0 * (0.5 - q1 * q1 - q2 * q2) - az;
            s = [
                -2.0 * q2 * f1 + 2.0 * q1 * f2,
                2.0 * q3 * f1 + 2.0 * q0 * f2 - 4.0 * q1 * f3,
                -2.0 * q0 * f1 + 2.0 * q3 * f2 - 4.0 * q2 * f3,
                2.0 * q1 * f1 + 2.0 * q2 * f2,
            ];
            let gradient_norm = crate::sqrt(s.iter().map(|value| value * value).sum());
            if gradient_norm.is_finite() && gradient_norm > f32::EPSILON {
                for value in &mut s {
                    *value /= gradient_norm;
                }
            } else {
                s = [0.0; 4];
            }
        }

        let half = 0.5;
        let qdot = [
            half * (-q1 * gx - q2 * gy - q3 * gz) - self.beta * s[0],
            half * (q0 * gx + q2 * gz - q3 * gy) - self.beta * s[1],
            half * (q0 * gy - q1 * gz + q3 * gx) - self.beta * s[2],
            half * (q0 * gz + q1 * gy - q2 * gx) - self.beta * s[3],
        ];
        for (value, derivative) in self.quaternion.iter_mut().zip(qdot) {
            *value += derivative * dt;
        }
        let norm = crate::sqrt(self.quaternion.iter().map(|value| value * value).sum());
        if norm.is_finite() && norm > f32::EPSILON {
            for value in &mut self.quaternion {
                *value /= norm;
            }
        } else {
            self.reset();
        }
        self.orientation()
    }
}
