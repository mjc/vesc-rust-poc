//! Mid-air free-fall detection and touchdown pitch-rate (`kp2`) damping boost.
//!
//! Uses 620 Hz/latched accelerometer norm `||f_b||` and world vertical specific force
//! `f_z_world` without requiring extra VESC firmware ABI slots. Any touchdown damping boost
//! decays smoothly back to unity over ~200 ms and resets cleanly on mode or fault gates.

use crate::trail::experiments_imu::GRAVITY_M_S2;

/// Minimum `||f_b||` threshold in `g` below which the board is considered unloaded/airborne.
pub const DEFAULT_AIR_ACCEL_NORM_THRESH_G: f32 = 0.35;
/// Sustained free-fall dwell required before arming [`LandingPhase::InAir`].
pub const DEFAULT_AIR_DWELL_S: f32 = 0.04;
/// Minimum world-vertical excess above `1 g` in `g` (`> 1.8 g` total) signaling impact.
pub const DEFAULT_LANDING_EXCESS_G: f32 = 0.80;
/// Peak fractional `kp2` boost (`m_land_r = 1.0 + 0.35 = 1.35`) applied at touchdown.
pub const DEFAULT_LANDING_BOOST_DELTA_R: f32 = 0.35;
/// First-order decay time constant in seconds (~90% decayed by 250 ms).
pub const DEFAULT_LANDING_DECAY_TAU_S: f32 = 0.12;
/// Hard ceiling on combined `m_sched_r * m_land_r` damping multiplier.
pub const MAX_COMBINED_RATE_MULTIPLIER: f32 = 1.60;

/// Sustained re-loaded acceleration (`||f_b|| > 0.75 g`) timeout to exit `InAir` after gentle drops.
const SOFT_GROUND_RECOVER_THRESH_G: f32 = 0.75;
const SOFT_GROUND_RECOVER_DWELL_S: f32 = 0.15;
const BOOST_CLEAR_EPS: f32 = 0.01;

/// Discrete landing state machine phase.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum LandingPhase {
    /// Normal loaded ground contact.
    #[default]
    Grounded,
    /// Latched airborne state after sustained `< 0.35 g` free-fall dwell.
    InAir,
    /// Active decaying touchdown damping boost following an impact spike.
    TouchdownBoost,
}

/// Per-tick inputs supplied to [`TrailLandingDetector::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingInput {
    /// Control tick step duration in seconds (`> 0.0`).
    pub dt_s: f32,
    /// True when `TrailFeel`, `gains_enable`, upright `Normal` mode, and protection gates allow boost.
    pub active: bool,
    /// Interval minimum body-frame specific force norm `||f_b||` in `g`.
    pub accel_norm_min_g: f32,
    /// Interval maximum world vertical specific force `f_z_world` in `m/s^2`.
    pub f_z_world_max_mps2: f32,
    /// True when IMU readings are valid and finite on this cycle.
    pub imu_valid: bool,
}

/// Touchdown damping state snapshot emitted by [`TrailLandingDetector::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingOutput {
    /// Active phase of the touchdown state machine.
    pub phase: LandingPhase,
    /// Pitch-rate damping (`kp2`) multiplier (`>= 1.0`, capped at `1.35`).
    pub m_land_r: f32,
}

impl Default for LandingOutput {
    fn default() -> Self {
        Self {
            phase: LandingPhase::Grounded,
            m_land_r: 1.0,
        }
    }
}

/// Free-fall detector and exponentially decaying touchdown `kp2` boost state.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailLandingDetector {
    phase: LandingPhase,
    air_dwell_s: f32,
    soft_recover_s: f32,
    boost_excess: f32,
}

impl TrailLandingDetector {
    /// Construct a fresh grounded detector with unity damping (`m_land_r = 1.0`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            phase: LandingPhase::Grounded,
            air_dwell_s: 0.0,
            soft_recover_s: 0.0,
            boost_excess: 0.0,
        }
    }

    /// Clear air dwell and active touchdown boost immediately back to [`LandingPhase::Grounded`].
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Return the latest phase and damping multiplier without advancing time.
    #[must_use]
    pub const fn current_output(&self) -> LandingOutput {
        LandingOutput {
            phase: self.phase,
            m_land_r: 1.0 + self.boost_excess,
        }
    }

    /// Advance free-fall dwell and touchdown impact boost state for one control tick.
    #[must_use]
    pub fn step(&mut self, input: LandingInput) -> LandingOutput {
        if !input.active
            || !input.imu_valid
            || !input.dt_s.is_finite()
            || input.dt_s <= 0.0
            || !input.accel_norm_min_g.is_finite()
            || !input.f_z_world_max_mps2.is_finite()
        {
            self.reset();
            return LandingOutput::default();
        }

        let dt = input.dt_s.clamp(1.0e-4, 0.2);
        let impact_excess_g = (input.f_z_world_max_mps2 - GRAVITY_M_S2) / GRAVITY_M_S2;

        match self.phase {
            LandingPhase::Grounded => {
                self.decay_boost(dt);
                if input.accel_norm_min_g < DEFAULT_AIR_ACCEL_NORM_THRESH_G {
                    self.air_dwell_s += dt;
                    if self.air_dwell_s >= DEFAULT_AIR_DWELL_S {
                        self.phase = LandingPhase::InAir;
                        self.soft_recover_s = 0.0;
                    }
                } else {
                    self.air_dwell_s = 0.0;
                }
            }
            LandingPhase::InAir => {
                if impact_excess_g > DEFAULT_LANDING_EXCESS_G {
                    self.phase = LandingPhase::TouchdownBoost;
                    self.boost_excess = DEFAULT_LANDING_BOOST_DELTA_R;
                    self.air_dwell_s = 0.0;
                    self.soft_recover_s = 0.0;
                } else if input.accel_norm_min_g >= SOFT_GROUND_RECOVER_THRESH_G {
                    self.soft_recover_s += dt;
                    if self.soft_recover_s >= SOFT_GROUND_RECOVER_DWELL_S {
                        self.phase = LandingPhase::Grounded;
                        self.air_dwell_s = 0.0;
                        self.soft_recover_s = 0.0;
                    }
                } else {
                    self.soft_recover_s = 0.0;
                }
            }
            LandingPhase::TouchdownBoost => {
                self.decay_boost(dt);
                if input.accel_norm_min_g < DEFAULT_AIR_ACCEL_NORM_THRESH_G {
                    self.air_dwell_s += dt;
                    if self.air_dwell_s >= DEFAULT_AIR_DWELL_S {
                        self.phase = LandingPhase::InAir;
                        self.soft_recover_s = 0.0;
                    }
                } else {
                    self.air_dwell_s = 0.0;
                    if self.boost_excess < BOOST_CLEAR_EPS {
                        self.boost_excess = 0.0;
                        self.phase = LandingPhase::Grounded;
                    }
                }
            }
        }

        let m_land_r = (1.0 + self.boost_excess).clamp(1.0, 1.0 + DEFAULT_LANDING_BOOST_DELTA_R);
        LandingOutput {
            phase: self.phase,
            m_land_r,
        }
    }

    fn decay_boost(&mut self, dt_s: f32) {
        if self.boost_excess > 0.0 {
            let decay_factor = DEFAULT_LANDING_DECAY_TAU_S / (DEFAULT_LANDING_DECAY_TAU_S + dt_s);
            self.boost_excess *= decay_factor;
            if self.boost_excess < BOOST_CLEAR_EPS {
                self.boost_excess = 0.0;
            }
        }
    }
}

/// Combine scheduled rate multiplier `m_sched_r` and touchdown boost `m_land_r` within a hard ceiling.
#[must_use]
pub fn compose_rate_multiplier(m_sched_r: f32, m_land_r: f32) -> f32 {
    let sched = if m_sched_r.is_finite() {
        m_sched_r.max(1.0)
    } else {
        1.0
    };
    let land = if m_land_r.is_finite() {
        m_land_r.max(1.0)
    } else {
        1.0
    };
    (sched * land).clamp(1.0, MAX_COMBINED_RATE_MULTIPLIER)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brief_unloading_spike_below_dwell_does_not_latch_in_air() {
        let mut detector = TrailLandingDetector::new();
        for _ in 0..15 {
            let out = detector.step(LandingInput {
                dt_s: 0.002,
                active: true,
                accel_norm_min_g: 0.2,
                f_z_world_max_mps2: GRAVITY_M_S2,
                imu_valid: true,
            });
            assert_eq!(out.phase, LandingPhase::Grounded);
            assert!((out.m_land_r - 1.0).abs() < 1e-6);
        }
    }

    #[test]
    fn sustained_free_fall_followed_by_impact_boosts_kp2_and_decays_smoothly() {
        let mut detector = TrailLandingDetector::new();
        for _ in 0..25 {
            let out = detector.step(LandingInput {
                dt_s: 0.002,
                active: true,
                accel_norm_min_g: 0.15,
                f_z_world_max_mps2: 1.5,
                imu_valid: true,
            });
            assert!((out.m_land_r - 1.0).abs() < 1e-6);
        }
        assert_eq!(detector.current_output().phase, LandingPhase::InAir);

        // Landing excess > 0.8g (total > 1.8g).
        let impact = detector.step(LandingInput {
            dt_s: 0.002,
            active: true,
            accel_norm_min_g: 1.4,
            f_z_world_max_mps2: 2.1 * GRAVITY_M_S2,
            imu_valid: true,
        });
        assert_eq!(impact.phase, LandingPhase::TouchdownBoost);
        assert!(impact.m_land_r > 1.3);

        // Smooth decay over ~250 ms stays bounded and drops toward 1.0.
        let mut prev = impact.m_land_r;
        for _ in 0..125 {
            let out = detector.step(LandingInput {
                dt_s: 0.002,
                active: true,
                accel_norm_min_g: 1.0,
                f_z_world_max_mps2: GRAVITY_M_S2,
                imu_valid: true,
            });
            assert!(out.m_land_r <= prev + 1e-6);
            assert!(out.m_land_r >= 1.0);
            prev = out.m_land_r;
        }
        assert!(prev < 1.12);
    }

    #[test]
    fn gentle_landing_exits_in_air_cleanly_and_fault_or_mode_gate_resets() {
        let mut detector = TrailLandingDetector::new();
        for _ in 0..25 {
            let _ = detector.step(LandingInput {
                dt_s: 0.002,
                active: true,
                accel_norm_min_g: 0.2,
                f_z_world_max_mps2: 2.0,
                imu_valid: true,
            });
        }
        assert_eq!(detector.current_output().phase, LandingPhase::InAir);

        for _ in 0..85 {
            let _ = detector.step(LandingInput {
                dt_s: 0.002,
                active: true,
                accel_norm_min_g: 1.0,
                f_z_world_max_mps2: 1.1 * GRAVITY_M_S2,
                imu_valid: true,
            });
        }
        assert_eq!(detector.current_output().phase, LandingPhase::Grounded);

        // Trigger impact, then gate off cleanly on inactive/fault/IMU loss.
        for _ in 0..25 {
            let _ = detector.step(LandingInput {
                dt_s: 0.002,
                active: true,
                accel_norm_min_g: 0.1,
                f_z_world_max_mps2: 1.0,
                imu_valid: true,
            });
        }
        let boosted = detector.step(LandingInput {
            dt_s: 0.002,
            active: true,
            accel_norm_min_g: 1.5,
            f_z_world_max_mps2: 2.2 * GRAVITY_M_S2,
            imu_valid: true,
        });
        assert!(boosted.m_land_r > 1.3);

        let gated = detector.step(LandingInput {
            dt_s: 0.002,
            active: false,
            accel_norm_min_g: 1.0,
            f_z_world_max_mps2: GRAVITY_M_S2,
            imu_valid: true,
        });
        assert_eq!(gated.phase, LandingPhase::Grounded);
        assert!((gated.m_land_r - 1.0).abs() < 1e-6);
    }

    #[test]
    fn combined_rate_multiplier_composes_and_respects_ceiling() {
        assert!((compose_rate_multiplier(1.0, 1.0) - 1.0).abs() < 1e-6);
        assert!((compose_rate_multiplier(1.1, 1.2) - 1.32).abs() < 1e-5);
        assert!((compose_rate_multiplier(1.25, 1.35) - MAX_COMBINED_RATE_MULTIPLIER).abs() < 1e-6);
        assert!((compose_rate_multiplier(f32::NAN, 1.2) - 1.2).abs() < 1e-6);
    }
}
