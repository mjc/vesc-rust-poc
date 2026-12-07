//! Mid-air free-fall detection and touchdown pitch-rate (`kp2`) damping boost.
//!
//! Uses 620 Hz/latched accelerometer norm `||f_b||` and world vertical specific force
//! `f_z_world` without requiring extra VESC firmware ABI slots. Any touchdown damping boost
//! decays smoothly back to unity over ~200 ms and resets cleanly on mode or fault gates.

use crate::trail::experiments_imu::LatchedLandingInterval;
use crate::trail::{Acceleration, AccelerationG, VescSeconds};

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
const SOFT_GROUND_RECOVER_MAX_CONTIGUOUS_DT_S: f32 = 0.025;
/// Maximum duration `InAir` may persist across continuous invalid IMU samples before resetting to `Grounded`.
const MAX_INVALID_AIR_HOLD_S: f32 = 0.25;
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

/// Validated IMU acceleration sample supplied to [`TrailLandingDetector`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingSample {
    /// Interval minimum body-frame specific force norm `||f_b||` in `g`.
    accel_norm_min: AccelerationG,
    /// Interval maximum world vertical specific force `f_z_world` in `m/s^2`.
    f_z_world_max: Acceleration,
}

impl LandingSample {
    /// Construct a validated finite landing IMU sample.
    #[must_use]
    pub const fn try_new(
        accel_norm_min: AccelerationG,
        f_z_world_max: Acceleration,
    ) -> Option<Self> {
        if accel_norm_min.is_finite() && f_z_world_max.is_finite() {
            Some(Self {
                accel_norm_min,
                f_z_world_max,
            })
        } else {
            None
        }
    }

    /// Return the interval minimum body-frame specific force norm in `g`.
    #[must_use]
    pub const fn accel_norm_min(self) -> AccelerationG {
        self.accel_norm_min
    }

    /// Return the interval maximum world vertical specific force in `m/s^2`.
    #[must_use]
    pub const fn f_z_world_max(self) -> Acceleration {
        self.f_z_world_max
    }
}

/// Per-tick inputs supplied to [`TrailLandingDetector::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingInput {
    /// Control tick step duration (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when `TrailFeel`, `gains_enable`, upright `Normal` mode, and protection gates allow boost.
    pub active: bool,
    /// Validated IMU acceleration sample when finite on this cycle, or `None` when IMU is invalid.
    pub sample: Option<LandingSample>,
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

#[derive(Debug, Clone, Copy, PartialEq)]
enum LandingState {
    Grounded {
        air_dwell_s: f32,
        boost_excess: f32,
    },
    InAir {
        soft_recover_s: Option<f32>,
        invalid_hold_s: f32,
    },
    TouchdownBoost {
        boost_excess: f32,
        air_dwell_s: f32,
    },
}

impl Default for LandingState {
    fn default() -> Self {
        Self::Grounded {
            air_dwell_s: 0.0,
            boost_excess: 0.0,
        }
    }
}

impl LandingState {
    const fn in_air() -> Self {
        Self::InAir {
            soft_recover_s: None,
            invalid_hold_s: 0.0,
        }
    }

    const fn output(self) -> LandingOutput {
        let (phase, boost_excess) = match self {
            Self::Grounded { boost_excess, .. } => (LandingPhase::Grounded, boost_excess),
            Self::InAir { .. } => (LandingPhase::InAir, 0.0),
            Self::TouchdownBoost { boost_excess, .. } => {
                (LandingPhase::TouchdownBoost, boost_excess)
            }
        };
        let m_land_r = (1.0 + boost_excess).clamp(1.0, 1.0 + DEFAULT_LANDING_BOOST_DELTA_R);
        LandingOutput { phase, m_land_r }
    }
}

/// Free-fall detector and exponentially decaying touchdown `kp2` boost state.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailLandingDetector {
    state: LandingState,
}

impl TrailLandingDetector {
    /// Construct a fresh grounded detector with unity damping (`m_land_r = 1.0`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: LandingState::Grounded {
                air_dwell_s: 0.0,
                boost_excess: 0.0,
            },
        }
    }

    /// Clear air dwell and active touchdown boost immediately back to [`LandingPhase::Grounded`].
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Return the latest phase and damping multiplier without advancing time.
    #[must_use]
    pub const fn current_output(&self) -> LandingOutput {
        self.state.output()
    }

    /// Advance free-fall dwell and touchdown impact boost state for one control tick.
    #[must_use]
    pub fn step(&mut self, input: LandingInput) -> LandingOutput {
        self.step_with_interval(input, None)
    }

    /// Advance free-fall dwell and touchdown impact boost state using an ordered 620 Hz interval summary.
    #[must_use]
    pub fn step_with_interval(
        &mut self,
        input: LandingInput,
        interval: Option<LatchedLandingInterval>,
    ) -> LandingOutput {
        if !input.active {
            self.reset();
            return LandingOutput::default();
        }
        let dt_s = input.dt.as_seconds();
        let finite_dt = (dt_s.is_finite() && dt_s > 0.0).then_some(dt_s);
        let valid_dt = finite_dt.map(|dt| dt.clamp(1.0e-4, 0.2));
        let (Some(dt), Some(sample)) = (valid_dt, input.sample) else {
            return self.handle_invalid_sample(finite_dt);
        };

        self.state = match self.state {
            LandingState::Grounded {
                air_dwell_s,
                boost_excess,
            } => step_non_airborne(air_dwell_s, boost_excess, true, sample, interval, dt),
            LandingState::InAir { soft_recover_s, .. } => {
                step_in_air(soft_recover_s, sample, interval, dt)
            }
            LandingState::TouchdownBoost {
                boost_excess,
                air_dwell_s,
            } => step_non_airborne(air_dwell_s, boost_excess, false, sample, interval, dt),
        };

        self.state.output()
    }

    fn handle_invalid_sample(&mut self, finite_dt: Option<f32>) -> LandingOutput {
        // Hold `InAir` briefly across transient invalid IMU samples, but bound the
        // hold so a persistent IMU/quaternion failure cannot pin airborne drive caps forever.
        if let LandingState::InAir { invalid_hold_s, .. } = self.state {
            let hold_dt = finite_dt.unwrap_or(0.002);
            let next_invalid_hold = invalid_hold_s + hold_dt;
            if next_invalid_hold >= MAX_INVALID_AIR_HOLD_S {
                self.reset();
                return LandingOutput::default();
            }
            self.state = LandingState::InAir {
                soft_recover_s: None,
                invalid_hold_s: next_invalid_hold,
            };
            return self.state.output();
        }
        self.reset();
        LandingOutput::default()
    }
}

fn step_non_airborne(
    air_dwell_s: f32,
    boost_excess: f32,
    is_grounded: bool,
    sample: LandingSample,
    interval: Option<LatchedLandingInterval>,
    dt: f32,
) -> LandingState {
    let next_boost = decay_boost_excess(boost_excess, dt);
    if let Some(latched) = interval {
        return step_armed_or_grounded(air_dwell_s, next_boost, latched, is_grounded);
    }
    if sample.accel_norm_min.as_g() < DEFAULT_AIR_ACCEL_NORM_THRESH_G {
        let next_dwell = air_dwell_s + dt;
        if next_dwell >= DEFAULT_AIR_DWELL_S {
            LandingState::in_air()
        } else if is_grounded {
            LandingState::Grounded {
                air_dwell_s: next_dwell,
                boost_excess: next_boost,
            }
        } else {
            LandingState::TouchdownBoost {
                boost_excess: next_boost,
                air_dwell_s: next_dwell,
            }
        }
    } else if is_grounded || next_boost < BOOST_CLEAR_EPS {
        LandingState::Grounded {
            air_dwell_s: 0.0,
            boost_excess: if is_grounded { next_boost } else { 0.0 },
        }
    } else {
        LandingState::TouchdownBoost {
            boost_excess: next_boost,
            air_dwell_s: 0.0,
        }
    }
}

fn step_in_air(
    soft_recover_s: Option<f32>,
    sample: LandingSample,
    interval: Option<LatchedLandingInterval>,
    dt: f32,
) -> LandingState {
    if sample.f_z_world_max.excess_over_gravity_g() > DEFAULT_LANDING_EXCESS_G {
        let trailing_dwell = interval.map_or(0.0, |latched| latched.trailing_low_g_s);
        LandingState::TouchdownBoost {
            boost_excess: DEFAULT_LANDING_BOOST_DELTA_R,
            air_dwell_s: trailing_dwell,
        }
    } else if sample.accel_norm_min.as_g() >= SOFT_GROUND_RECOVER_THRESH_G {
        if dt > SOFT_GROUND_RECOVER_MAX_CONTIGUOUS_DT_S {
            // Unsampled loop gap / overrun: re-arm dwell from 0 instead of crediting the gap.
            return LandingState::InAir {
                soft_recover_s: Some(0.0),
                invalid_hold_s: 0.0,
            };
        }
        let next_recover = match soft_recover_s {
            None => 0.0,
            Some(elapsed_s) => elapsed_s + dt,
        };
        if next_recover >= SOFT_GROUND_RECOVER_DWELL_S {
            LandingState::Grounded {
                air_dwell_s: 0.0,
                boost_excess: 0.0,
            }
        } else {
            LandingState::InAir {
                soft_recover_s: Some(next_recover),
                invalid_hold_s: 0.0,
            }
        }
    } else {
        LandingState::in_air()
    }
}

fn step_armed_or_grounded(
    prev_dwell_s: f32,
    next_boost: f32,
    latched: LatchedLandingInterval,
    was_grounded: bool,
) -> LandingState {
    let armed_from_leading = prev_dwell_s + latched.leading_low_g_s >= DEFAULT_AIR_DWELL_S;
    let armed_inside_interval = latched.max_contiguous_low_g_s >= DEFAULT_AIR_DWELL_S;

    if armed_from_leading && latched.had_non_low_g {
        if latched.post_leading_f_z_max.excess_over_gravity_g() > DEFAULT_LANDING_EXCESS_G {
            return LandingState::TouchdownBoost {
                boost_excess: DEFAULT_LANDING_BOOST_DELTA_R,
                air_dwell_s: latched.trailing_low_g_s,
            };
        }
        return LandingState::in_air();
    }

    if armed_inside_interval {
        if latched.post_self_arm_f_z_max.excess_over_gravity_g() > DEFAULT_LANDING_EXCESS_G {
            return LandingState::TouchdownBoost {
                boost_excess: DEFAULT_LANDING_BOOST_DELTA_R,
                air_dwell_s: latched.trailing_low_g_s,
            };
        }
        return LandingState::in_air();
    }

    let next_dwell = if latched.had_non_low_g {
        latched.trailing_low_g_s
    } else {
        prev_dwell_s + latched.leading_low_g_s
    };
    if next_dwell >= DEFAULT_AIR_DWELL_S {
        return LandingState::in_air();
    }

    if was_grounded || next_boost < BOOST_CLEAR_EPS {
        LandingState::Grounded {
            air_dwell_s: next_dwell,
            boost_excess: if was_grounded { next_boost } else { 0.0 },
        }
    } else {
        LandingState::TouchdownBoost {
            boost_excess: next_boost,
            air_dwell_s: next_dwell,
        }
    }
}

fn decay_boost_excess(mut boost_excess: f32, dt_s: f32) -> f32 {
    if boost_excess > 0.0 {
        let decay_factor = DEFAULT_LANDING_DECAY_TAU_S / (DEFAULT_LANDING_DECAY_TAU_S + dt_s);
        boost_excess *= decay_factor;
        if boost_excess < BOOST_CLEAR_EPS {
            boost_excess = 0.0;
        }
    }
    boost_excess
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

    use crate::trail::physics::GRAVITY_M_S2;

    fn sample(accel_norm_min_g: f32, f_z_world_max_mps2: f32) -> Option<LandingSample> {
        LandingSample::try_new(
            AccelerationG::from_g(accel_norm_min_g),
            Acceleration::from_meters_per_second_squared(f_z_world_max_mps2),
        )
    }

    #[test]
    fn brief_unloading_spike_below_dwell_does_not_latch_in_air() {
        let mut detector = TrailLandingDetector::new();
        for _ in 0..15 {
            let out = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(0.2, GRAVITY_M_S2),
            });
            assert_eq!(out.phase, LandingPhase::Grounded);
            assert_f32_eq!(out.m_land_r, 1.0);
        }
    }

    #[test]
    fn sustained_free_fall_followed_by_impact_boosts_kp2_and_decays_smoothly() {
        let mut detector = TrailLandingDetector::new();
        for _ in 0..25 {
            let out = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(0.15, 1.5),
            });
            assert_f32_eq!(out.m_land_r, 1.0);
        }
        assert_eq!(detector.current_output().phase, LandingPhase::InAir);

        // Landing excess > 0.8g (total > 1.8g).
        let impact = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.002),
            active: true,
            sample: sample(1.4, 2.1 * GRAVITY_M_S2),
        });
        assert_eq!(impact.phase, LandingPhase::TouchdownBoost);
        assert!(impact.m_land_r > 1.3);

        // Smooth decay over ~250 ms stays bounded and drops toward 1.0.
        let mut prev = impact.m_land_r;
        for _ in 0..125 {
            let out = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(1.0, GRAVITY_M_S2),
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
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(0.2, 2.0),
            });
        }
        assert_eq!(detector.current_output().phase, LandingPhase::InAir);

        for _ in 0..85 {
            let _ = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(1.0, 1.1 * GRAVITY_M_S2),
            });
        }
        assert_eq!(detector.current_output().phase, LandingPhase::Grounded);

        // Trigger impact, then gate off cleanly on inactive/fault/IMU loss.
        for _ in 0..25 {
            let _ = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(0.1, 1.0),
            });
        }
        let boosted = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.002),
            active: true,
            sample: sample(1.5, 2.2 * GRAVITY_M_S2),
        });
        assert!(boosted.m_land_r > 1.3);

        let gated = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.002),
            active: false,
            sample: sample(1.0, GRAVITY_M_S2),
        });
        assert_eq!(gated.phase, LandingPhase::Grounded);
        assert_f32_eq!(gated.m_land_r, 1.0);
    }

    #[test]
    fn combined_rate_multiplier_composes_and_respects_ceiling() {
        assert_f32_eq!(compose_rate_multiplier(1.0, 1.0), 1.0);
        assert!((compose_rate_multiplier(1.1, 1.2) - 1.32).abs() < 1e-5);
        assert_f32_eq!(
            compose_rate_multiplier(1.25, 1.35),
            MAX_COMBINED_RATE_MULTIPLIER
        );
        assert_f32_eq!(compose_rate_multiplier(f32::NAN, 1.2), 1.2);
    }

    #[test]
    fn fast_latch_requires_consecutive_low_g_and_preserves_same_interval_touchdown_order() {
        use crate::trail::TrailImuFastLatch;
        use vescpkg_rs::prelude::*;

        let make_sample = |az_g: f32, dt_s: f32| {
            ImuReadSample::from_parts(
                ImuAcceleration::from_axes(
                    ImuAccelerationX::new(AccelerationG::ZERO),
                    ImuAccelerationY::new(AccelerationG::ZERO),
                    ImuAccelerationZ::new(AccelerationG::from_g(az_g)),
                ),
                ImuAngularRate::from_axes(
                    ImuAngularRateRoll::new(AngularVelocity::ZERO),
                    ImuAngularRatePitch::new(AngularVelocity::ZERO),
                    ImuAngularRateYaw::new(AngularVelocity::ZERO),
                ),
                ImuMagneticField::from_axes(
                    ImuMagneticFieldX::new(MagneticFluxDensity::ZERO),
                    ImuMagneticFieldY::new(MagneticFluxDensity::ZERO),
                    ImuMagneticFieldZ::new(MagneticFluxDensity::ZERO),
                ),
                VescSeconds::from_seconds(dt_s),
            )
        };

        let orientation = ImuOrientation::identity();
        // 1) One 0.2 g sample amidst 1.0 g samples over 50 ms must NOT arm InAir.
        let mut detector = TrailLandingDetector::new();
        let mut latch = TrailImuFastLatch::new();
        latch.record_sample(make_sample(0.2, 0.002), orientation);
        for _ in 0..24 {
            latch.record_sample(make_sample(1.0, 0.002), orientation);
        }
        let interval = latch.peek_landing_interval().expect("interval");
        let out = detector.step_with_interval(
            LandingInput {
                dt: VescSeconds::from_seconds(0.050),
                active: true,
                sample: LandingSample::try_new(interval.accel_norm_min, interval.f_z_world_max),
            },
            Some(interval),
        );
        assert_eq!(out.phase, LandingPhase::Grounded);

        // 2) An impact BEFORE free-fall in the same interval must NOT trigger TouchdownBoost.
        latch.reset();
        detector.reset();
        latch.record_sample(make_sample(2.4, 0.002), orientation);
        for _ in 0..25 {
            latch.record_sample(make_sample(0.15, 0.002), orientation);
        }
        let interval_pre_impact = latch.peek_landing_interval().expect("interval");
        let out_pre = detector.step_with_interval(
            LandingInput {
                dt: VescSeconds::from_seconds(0.052),
                active: true,
                sample: LandingSample::try_new(
                    interval_pre_impact.accel_norm_min,
                    interval_pre_impact.f_z_world_max,
                ),
            },
            Some(interval_pre_impact),
        );
        assert_eq!(out_pre.phase, LandingPhase::InAir);

        // 3) Reaching dwell threshold AND receiving touchdown shock in the same interval DOES boost.
        latch.reset();
        detector.reset();
        for _ in 0..21 {
            latch.record_sample(make_sample(0.15, 0.002), orientation);
        }
        latch.record_sample(make_sample(2.4, 0.002), orientation);
        let interval_same = latch.peek_landing_interval().expect("interval");
        let out_same = detector.step_with_interval(
            LandingInput {
                dt: VescSeconds::from_seconds(0.044),
                active: true,
                sample: LandingSample::try_new(
                    interval_same.accel_norm_min,
                    interval_same.f_z_world_max,
                ),
            },
            Some(interval_same),
        );
        assert_eq!(out_same.phase, LandingPhase::TouchdownBoost);
        assert!(out_same.m_land_r > 1.3);
    }

    fn arm_in_air(det: &mut TrailLandingDetector) {
        let mut out = LandingOutput::default();
        for _ in 0..25 {
            out = det.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(0.15, 0.0),
            });
        }
        assert_eq!(out.phase, LandingPhase::InAir);
    }

    #[test]
    fn invalid_imu_sample_holds_in_air_briefly_then_releases_while_inactive_resets_immediately() {
        let mut detector = TrailLandingDetector::new();
        arm_in_air(&mut detector);

        assert!(
            LandingSample::try_new(AccelerationG::from_g(f32::NAN), Acceleration::ZERO).is_none()
        );
        assert!(
            LandingSample::try_new(
                AccelerationG::ONE,
                Acceleration::from_meters_per_second_squared(f32::INFINITY),
            )
            .is_none()
        );

        // Brief invalid IMU samples preserve InAir across transient glitches.
        for bad in [
            LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: None,
            },
            LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: LandingSample::try_new(AccelerationG::from_g(f32::NAN), Acceleration::ZERO),
            },
            LandingInput {
                dt: VescSeconds::from_seconds(f32::NAN),
                active: true,
                sample: sample(0.15, 0.0),
            },
        ] {
            assert_eq!(detector.step(bad).phase, LandingPhase::InAir);
        }

        // Persistent invalid IMU (> 0.25 s) must fail open back to Grounded so airborne drive caps release.
        let mut out = LandingOutput::default();
        for _ in 0..130 {
            out = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: None,
            });
        }
        assert_eq!(out.phase, LandingPhase::Grounded);

        // Re-arm InAir, then confirm becoming inactive still resets immediately to Grounded.
        arm_in_air(&mut detector);
        let out_inactive = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.002),
            active: false,
            sample: sample(0.15, 0.0),
        });
        assert_eq!(out_inactive.phase, LandingPhase::Grounded);
    }

    #[test]
    fn long_overrun_releases_invalid_hold_while_unsampled_gap_requires_contiguous_recovery() {
        let mut detector = TrailLandingDetector::new();

        // Long loop overrun (> MAX_INVALID_AIR_HOLD_S) with missing sample must release immediately
        // instead of capping hold credit at 0.20 s.
        arm_in_air(&mut detector);
        let overrun = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.30),
            active: true,
            sample: None,
        });
        assert_eq!(overrun.phase, LandingPhase::Grounded);

        // Unsampled gap / overrun with a single ordinary 1.0 g sample must NOT satisfy the
        // 150 ms soft-ground recovery dwell without contiguous grounded samples afterwards.
        arm_in_air(&mut detector);
        let gap_sample = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.20),
            active: true,
            sample: sample(1.0, 9.81),
        });
        assert_eq!(gap_sample.phase, LandingPhase::InAir);
        for _ in 0..75 {
            let out = detector.step(LandingInput {
                dt: VescSeconds::from_seconds(0.002),
                active: true,
                sample: sample(1.0, 9.81),
            });
            assert_eq!(out.phase, LandingPhase::InAir);
        }
        let recovered = detector.step(LandingInput {
            dt: VescSeconds::from_seconds(0.002),
            active: true,
            sample: sample(1.0, 9.81),
        });
        assert_eq!(recovered.phase, LandingPhase::Grounded);
    }
}
