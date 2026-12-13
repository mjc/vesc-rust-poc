//! A small, allocation-free Mahony attitude estimator for Keel's body frame.
#![forbid(unsafe_code)]

const G: f32 = 9.81;

/// Square root using six Newton iterations, suitable for positive finite inputs.
#[must_use]
pub fn sqrt_f32(x: f32) -> f32 {
    if x == 0.0 {
        return 0.0;
    }
    if !x.is_finite() || x < 0.0 {
        return f32::NAN;
    }
    // Scale into a stable range so six iterations cover tiny subnormals and
    // large accelerometer intermediates as well as ordinary unit magnitudes.
    let (scaled, factor) = if x < 1.0e-12 {
        (x * 1.0e24, 1.0e-12)
    } else if x > 1.0e12 {
        (x * 1.0e-24, 1.0e12)
    } else {
        (x, 1.0)
    };
    let mut y = f32::from_bits((scaled.to_bits() >> 1) + 0x1fc0_0000);
    for _ in 0..6 {
        y = 0.5 * (y + scaled / y);
    }
    y * factor
}

fn atan_unit(x: f32) -> f32 {
    let (invert, x) = if x > 1.0 { (true, 1.0 / x) } else { (false, x) };
    let (z, offset) = if x > 0.414_213_57 {
        ((x - 1.0) / (x + 1.0), core::f32::consts::FRAC_PI_4)
    } else {
        (x, 0.0)
    };
    let z2 = z * z;
    let mut term = z;
    let mut sum = z;
    for n in 1_u16..=9 {
        term *= -z2;
        sum += term / f32::from(2 * n + 1);
    }
    let result = offset + sum;
    if invert {
        core::f32::consts::FRAC_PI_2 - result
    } else {
        result
    }
}

/// Arctangent with full-circle quadrant handling.
#[must_use]
pub fn atan2_f32(y: f32, x: f32) -> f32 {
    if x > 0.0 {
        atan_unit((y / x).abs()).copysign(y)
    } else if x < 0.0 {
        (core::f32::consts::PI - atan_unit((y / x).abs())).copysign(y)
    } else if y > 0.0 {
        core::f32::consts::FRAC_PI_2
    } else if y < 0.0 {
        -core::f32::consts::FRAC_PI_2
    } else {
        0.0
    }
}

/// Arcsine on the closed unit interval.
#[must_use]
pub fn asin_f32(x: f32) -> f32 {
    atan2_f32(x, sqrt_f32((1.0 - x * x).max(0.0)))
}

/// Quaternion attitude estimate, stored as `[w, x, y, z]`.
#[derive(Clone, Copy, Debug)]
pub struct Attitude {
    q: [f32; 4],
    initialized: bool,
    last_speed: f32,
    kp: f32,
}

impl Default for Attitude {
    fn default() -> Self {
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            initialized: false,
            last_speed: 0.0,
            kp: 0.3,
        }
    }
}

fn finite3(v: [f32; 3]) -> bool {
    v.iter().all(|x| x.is_finite())
}
fn norm4(q: [f32; 4]) -> f32 {
    sqrt_f32(q.iter().map(|x| x * x).sum())
}
fn normalize(q: [f32; 4]) -> Option<[f32; 4]> {
    if !q.iter().all(|x| x.is_finite()) {
        return None;
    }
    let n = norm4(q);
    (n > 0.5 && n <= 1.5).then(|| q.map(|x| x / n))
}
fn up(quat: [f32; 4]) -> [f32; 3] {
    let [qw, qx, qy, qz] = quat;
    [
        2.0 * (qx * qz - qw * qy),
        2.0 * (qw * qx + qy * qz),
        qw * qw - qx * qx - qy * qy + qz * qz,
    ]
}
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

impl Attitude {
    /// Synchronize from a validated firmware quaternion and current speed.
    pub fn sync(&mut self, q: [f32; 4], speed_mps: f32) -> bool {
        let Some(q) = normalize(q) else {
            return false;
        };
        if !speed_mps.is_finite() {
            return false;
        }
        self.q = q;
        self.last_speed = speed_mps;
        self.initialized = true;
        true
    }
    /// Whether a valid initial quaternion has been received.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.initialized
    }
    /// Current normalized quaternion.
    #[must_use]
    pub const fn quaternion(&self) -> [f32; 4] {
        self.q
    }
    /// Configure the proportional Mahony gain.
    pub fn set_kp(&mut self, kp: f32) {
        if kp.is_finite() && kp >= 0.0 {
            self.kp = kp;
        }
    }

    /// Update from gyro, accelerometer, speed and a firmware quaternion fallback.
    pub fn update(
        &mut self,
        gyro_rad_s: [f32; 3],
        accel_g: [f32; 3],
        speed_mps: f32,
        dt: f32,
        firmware_q: [f32; 4],
    ) -> bool {
        if !self.initialized
            || !finite3(gyro_rad_s)
            || !finite3(accel_g)
            || !speed_mps.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || dt > 0.02
        {
            return self.sync(firmware_q, speed_mps);
        }
        let gyro_norm = sqrt_f32(dot(gyro_rad_s, gyro_rad_s));
        if speed_mps.abs() < 0.2
            && gyro_norm < 0.2
            && let Some(target) = normalize(firmware_q)
        {
            let blend = (self.kp * dt).clamp(0.0, 1.0);
            let alignment = self.q.iter().zip(target).map(|(a, b)| a * b).sum::<f32>();
            let target = if alignment < 0.0 {
                target.map(|v| -v)
            } else {
                target
            };
            let mixed = core::array::from_fn(|i| self.q[i] + blend * (target[i] - self.q[i]));
            let n = norm4(mixed);
            self.q = mixed.map(|v| v / n);
            self.last_speed = speed_mps;
            return true;
        }
        let up_vec = up(self.q);
        let yz = up_vec[1] * up_vec[1] + up_vec[2] * up_vec[2];
        if yz < 0.01 {
            return false;
        }
        let inv_h = 1.0 / sqrt_f32(yz);
        let y_h = [0.0, up_vec[2] * inv_h, -up_vec[1] * inv_h];
        let x_h = cross(y_h, up_vec);
        let omega_z = dot(gyro_rad_s, up_vec);
        let dv_dt = ((speed_mps - self.last_speed) / dt).clamp(-12.0, 12.0);
        self.last_speed = speed_mps;
        let mut grav = accel_g;
        for i in 0..3 {
            grav[i] -= speed_mps * omega_z / G * y_h[i] + dv_dt / G * x_h[i];
        }
        let grav_norm = sqrt_f32(dot(grav, grav));
        let mut rates = gyro_rad_s;
        if grav_norm > 0.25 {
            let err = cross(grav.map(|v| v / grav_norm), up_vec);
            let conf_mag = (1.0 - 2.0 * (grav_norm - 1.0).abs()).clamp(0.0, 1.0);
            let conf_roll = (1.0 - (gyro_rad_s[0].abs() - 0.5).max(0.0) / 1.5).clamp(0.15, 1.0);
            let gain = self.kp * conf_mag * conf_roll;
            for i in 0..3 {
                rates[i] += gain * err[i];
            }
        }
        let [qw, qx, qy, qz] = self.q;
        let [gx, gy, gz] = rates;
        let next = [
            qw + 0.5 * dt * (-qx * gx - qy * gy - qz * gz),
            qx + 0.5 * dt * (qw * gx + qy * gz - qz * gy),
            qy + 0.5 * dt * (qw * gy - qx * gz + qz * gx),
            qz + 0.5 * dt * (qw * gz + qx * gy - qy * gx),
        ];
        let n = norm4(next);
        if !n.is_finite() || n <= 0.0 {
            return false;
        }
        self.q = next.map(|v| v / n);
        true
    }
    /// Nose-down positive Keel pitch in radians.
    #[must_use]
    pub fn pitch_rad(&self) -> f32 {
        asin_f32(up(self.q)[0].clamp(-1.0, 1.0))
    }
    /// Right-wing-down positive roll in radians.
    #[must_use]
    pub fn roll_rad(&self) -> f32 {
        let u = up(self.q);
        atan2_f32(u[1], u[2])
    }
    /// Exact Euler pitch derivative for the supplied body gyro.
    #[must_use]
    pub fn pitch_rate_rad_s(&self, gyro_rad_s: [f32; 3]) -> f32 {
        let u = up(self.q);
        let yz = u[1] * u[1] + u[2] * u[2];
        if yz <= 0.0 {
            0.0
        } else {
            -(gyro_rad_s[1] * u[2] - gyro_rad_s[2] * u[1]) / sqrt_f32(yz)
        }
    }
    /// World vertical acceleration with gravity removed, in m/s².
    #[must_use]
    pub fn vertical_mps2(&self, accel_g: [f32; 3]) -> f32 {
        9.81 * (dot(up(self.q), accel_g) - 1.0)
    }
    /// Stateless exact vertical acceleration and pitch-rate projection.
    #[must_use]
    pub fn project_exact(q: [f32; 4], accel_g: [f32; 3], gy: f32, gz: f32) -> (f32, f32) {
        let u = up(q);
        let yz = u[1] * u[1] + u[2] * u[2];
        (
            9.81 * (dot(u, accel_g) - 1.0),
            if yz <= 0.0 {
                0.0
            } else {
                -(gy * u[2] - gz * u[1]) / sqrt_f32(yz)
            },
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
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
    fn no_std_math_helpers_match_std() {
        for i in 1_u16..10000 {
            let x = f32::from(i) / 10000.0;
            assert!((sqrt_f32(x) - x.sqrt()).abs() < 1e-6);
            let a = 2.0 * x - 1.0;
            assert!(
                (asin_f32(a) - a.asin()).abs() < 1e-4,
                "asin {a}: {} vs {}",
                asin_f32(a),
                a.asin()
            );
        }
        for exponent in -30..=30 {
            let x = 10.0_f32.powi(exponent);
            assert!(
                (sqrt_f32(x) - x.sqrt()).abs() / x.sqrt() < 1e-6,
                "sqrt {x}: {} vs {}",
                sqrt_f32(x),
                x.sqrt()
            );
        }
        for i in 0_u16..3600 {
            let a = f32::from(i) * core::f32::consts::TAU / 3600.0;
            let expected = if a > core::f32::consts::PI {
                a - core::f32::consts::TAU
            } else {
                a
            };
            assert!((atan2_f32(a.sin(), a.cos()) - expected).abs() < 1e-4);
        }
    }
    #[test]
    fn readouts_follow_keel_zyx_sign_and_exact_rate() {
        let q = quat(-10_f32.to_radians(), 35_f32.to_radians(), 0.2);
        let mut a = Attitude::default();
        assert!(a.sync(q, 0.0));
        assert!((a.pitch_rad() - 10_f32.to_radians()).abs() < 1e-4);
        assert!((a.roll_rad() - 35_f32.to_radians()).abs() < 1e-4);
        let rate = 20_f32.to_radians();
        let u = up(q);
        let gyro = [
            0.4,
            (1.2 * u[1] - rate * sqrt_f32(u[1] * u[1] + u[2] * u[2])) / u[2],
            1.2,
        ];
        assert!((a.pitch_rate_rad_s(gyro) - rate).abs() < 1e-4);
    }

    #[test]
    fn coordinated_turn_compensation_holds_pitch_in_all_directions() {
        for bank_deg in [-35.0_f32, -25.0, 25.0, 35.0] {
            for direction in [-1.0_f32, 1.0] {
                let bank = bank_deg.to_radians();
                let true_q = quat(0.0, bank, 0.0);
                let speed = 6.0 * direction;
                let yaw_rate = 9.81 * bank.tan() / speed;
                let gyro = [0.0, yaw_rate * bank.sin(), yaw_rate * bank.cos()];
                let u = up(true_q);
                let left = [0.0, bank.cos(), -bank.sin()];
                let accel = [
                    u[0] + speed * yaw_rate / 9.81 * left[0],
                    u[1] + speed * yaw_rate / 9.81 * left[1],
                    u[2] + speed * yaw_rate / 9.81 * left[2],
                ];
                let mut compensated = Attitude::default();
                let mut plain = Attitude::default();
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
                std::println!(
                    "turn bank={bank_deg} deg direction={direction}: compensated max pitch={:.6} deg, max vertical={max_vertical:.6} m/s2, uncompensated final pitch={:.6} deg",
                    max_pitch.to_degrees(),
                    plain.pitch_rad().to_degrees()
                );
            }
        }
    }

    #[test]
    fn longitudinal_acceleration_does_not_corrupt_pitch() {
        let mut attitude = Attitude::default();
        assert!(attitude.sync([1.0, 0.0, 0.0, 0.0], 0.0));
        let mut speed = 0.0;
        for _ in 0..750 {
            speed += 2.5 * 0.002;
            assert!(attitude.update(
                [0.0; 3],
                [2.5 / 9.81, 0.0, 1.0],
                speed,
                0.002,
                [1.0, 0.0, 0.0, 0.0]
            ));
        }
        assert!(attitude.pitch_rad().abs() < 0.2_f32.to_radians());
    }
}
