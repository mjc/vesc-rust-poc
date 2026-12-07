//! Downhill braking feel, continuous descent attenuation, and hysteretic intent detection.
//!
//! Computes `theta_brake` from rider braking lean past the brake-free setpoint and
//! travel-frame PID braking current, attenuates smoothly on steep descents without
//! legacy step cutoffs, and bounds closed-loop nose-pumping DC gain below `0.5`.

use crate::trail::physics::RideCurrent;
use crate::trail::{Acceleration, Angle, TrailConfigV1, VescSeconds};
use vescpkg_rs::prelude::AngleCurrentGain;

const BRAKE_ENTER_THRESH: f32 = 0.20;
const BRAKE_EXIT_THRESH: f32 = 0.08;
const BRAKE_DWELL_S: f32 = 0.08;
const BRAKE_TAU_ENTER_S: f32 = 0.08;
const BRAKE_TAU_EXIT_S: f32 = 0.16;
const BRAKE_RATE_ENTER_DEG_PER_S: f32 = 8.0;
const BRAKE_RATE_EXIT_DEG_PER_S: f32 = 12.0;
const BRAKE_LEAN_MIN_DEG: f32 = 0.25;
const BRAKE_LOOP_GAIN_CEIL: f32 = 0.45;

/// Single-tick input to [`TrailBrakeState::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeInput {
    /// Main-thread step period (`> 0.0 s`).
    pub dt: VescSeconds,
    /// True when `TrailMode::TrailFeel` is running upright in Normal mode without wheelslip.
    pub mode_enabled: bool,
    /// True when `Pushback*`, `Centering`, or `ReverseStop` is active (fades `theta_brake` to 0).
    pub protection_active: bool,
    /// Smooth observer speed confidence weight in `[0.0, 1.0]`.
    pub s_v: f32,
    /// Held direction polarity (`+1.0` forward, `-1.0` reverse).
    pub held_dir: f32,
    /// Dynamic observer confidence in `[0.0, 1.0]`.
    pub confidence: f32,
    /// Sustained slow longitudinal load acceleration (negative = downhill).
    pub r_slow: Acceleration,
    /// Filtered board balance pitch (`+` nose up).
    pub balance_pitch: Angle,
    /// Explicit brake-free setpoint (`setpoint_final - prev_theta_brake`, includes `theta_load`).
    pub setpoint_brake_free: Angle,
    /// Ride-frame filtered PID feedback current.
    pub i_fb_filtered: RideCurrent,
    /// Effective proportional feedback gain for the closed-loop gain ceiling.
    pub kp_eff: AngleCurrentGain,
}

/// Output from [`TrailBrakeState::step`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct BrakeOutput {
    /// Smoothed normalized braking demand in `[0.0, 1.0]`.
    pub brake_demand: f32,
    /// Continuous downhill attenuation factor in `[brake_descent_floor, 1.0]`.
    pub descent_modifier: f32,
    /// Bounded, rate-limited brake nose-up setpoint offset.
    pub theta_brake: Angle,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
enum BrakeLatchState {
    #[default]
    Released,
    Engaged {
        dwell_remaining_s: f32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TravelSign {
    Forward,
    Reverse,
}

impl TravelSign {
    const fn from_held_dir(held_dir: f32) -> Self {
        if held_dir >= 0.0 {
            Self::Forward
        } else {
            Self::Reverse
        }
    }

    const fn as_f32(self) -> f32 {
        match self {
            Self::Forward => 1.0,
            Self::Reverse => -1.0,
        }
    }
}

/// Stateful hysteretic downhill brake tilt controller.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailBrakeState {
    latch: BrakeLatchState,
    prev_dir: Option<TravelSign>,
    b_filt: f32,
    theta_brake_deg: f32,
}

impl TrailBrakeState {
    /// Construct a zeroed brake-feel state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            latch: BrakeLatchState::Released,
            prev_dir: None,
            b_filt: 0.0,
            theta_brake_deg: 0.0,
        }
    }

    /// Clear hysteretic latch and filtered brake tilt immediately.
    pub fn reset(&mut self) {
        self.latch = BrakeLatchState::Released;
        self.prev_dir = None;
        self.b_filt = 0.0;
        self.theta_brake_deg = 0.0;
    }

    /// Return the currently applied rate-limited brake offset.
    #[must_use]
    pub const fn current_theta_brake(&self) -> Angle {
        Angle::from_degrees(self.theta_brake_deg)
    }

    /// Advance braking-intent hysteresis and emit rate-limited `theta_brake`.
    #[must_use]
    pub fn step(&mut self, config: &TrailConfigV1, input: BrakeInput) -> BrakeOutput {
        let dt_s = input.dt.as_seconds();
        if !input.mode_enabled
            || dt_s <= 0.0
            || !crate::trail::all_finite(&[
                dt_s,
                input.held_dir,
                input.balance_pitch.as_degrees(),
                input.setpoint_brake_free.as_degrees(),
                input.i_fb_filtered.as_amps(),
            ])
        {
            self.reset();
            return BrakeOutput::default();
        }

        let travel_sign = TravelSign::from_held_dir(input.held_dir);
        if let Some(prev) = self.prev_dir
            && prev != travel_sign
        {
            self.latch = BrakeLatchState::Released;
            self.b_filt = 0.0;
        }
        self.prev_dir = Some(travel_sign);
        let dir = travel_sign.as_f32();

        let braking_amps = (-dir * input.i_fb_filtered.as_amps()).max(0.0);
        let i_ref = config.brake_i_ref_a.max(1.0);
        let b_curr = ((braking_amps - config.brake_i_deadband_a.max(0.0)) / i_ref).clamp(0.0, 1.0);

        let lean_back_deg = dir * (input.balance_pitch - input.setpoint_brake_free).as_degrees();
        let b_raw = if !input.protection_active && lean_back_deg > BRAKE_LEAN_MIN_DEG {
            b_curr
        } else {
            0.0
        };

        let b_target = self.update_latch(dt_s, input.protection_active, b_raw, lean_back_deg);
        let tau = if b_target >= self.b_filt {
            BRAKE_TAU_ENTER_S
        } else {
            BRAKE_TAU_EXIT_S
        };
        let alpha = crate::trail::lpf_alpha(dt_s, tau);
        self.b_filt = (self.b_filt + alpha * (b_target - self.b_filt)).clamp(0.0, 1.0);

        let descent = (-dir * input.r_slow.as_meters_per_second_squared()).max(0.0);
        let descent_modifier = (1.0 / (1.0 + config.brake_k_descent.max(0.0) * descent))
            .clamp(config.brake_descent_floor.clamp(0.0, 1.0), 1.0);

        // Enforce dimensionless DC feedback loop gain `kp_eff * 1.5 * theta / i_brake_ref < 0.5`
        // to eliminate brake nose-pumping oscillations even with stiff proportional gains.
        let kp_eff = input.kp_eff.effective_amps_per_degree().max(0.0);
        let loop_cap_deg = if kp_eff > 1.0e-3 {
            ((BRAKE_LOOP_GAIN_CEIL * i_ref) / (1.5 * kp_eff)).max(0.0)
        } else {
            config.theta_brake_max_deg.max(0.0)
        };
        let theta_max = config.theta_brake_max_deg.max(0.0).min(loop_cap_deg);

        let raw_target = if input.protection_active {
            0.0
        } else {
            dir * input.s_v.clamp(0.0, 1.0)
                * input.confidence.clamp(0.0, 1.0)
                * theta_max
                * crate::trail::smoothstep_unit(self.b_filt)
                * descent_modifier
        };

        let releasing = raw_target.abs() < self.theta_brake_deg.abs() || input.protection_active;
        let max_rate = if releasing {
            BRAKE_RATE_EXIT_DEG_PER_S
        } else {
            BRAKE_RATE_ENTER_DEG_PER_S
        };
        self.theta_brake_deg =
            crate::trail::slew_towards_rate(self.theta_brake_deg, raw_target, max_rate, dt_s)
                .clamp(-loop_cap_deg, loop_cap_deg);

        BrakeOutput {
            brake_demand: self.b_filt,
            descent_modifier,
            theta_brake: Angle::from_degrees(self.theta_brake_deg),
        }
    }

    fn update_latch(
        &mut self,
        dt_s: f32,
        protection_active: bool,
        b_raw: f32,
        lean_back_deg: f32,
    ) -> f32 {
        if protection_active {
            self.latch = BrakeLatchState::Released;
            return 0.0;
        }

        match &mut self.latch {
            BrakeLatchState::Released => {
                if b_raw >= BRAKE_ENTER_THRESH {
                    self.latch = BrakeLatchState::Engaged {
                        dwell_remaining_s: BRAKE_DWELL_S,
                    };
                    b_raw
                } else {
                    0.0
                }
            }
            BrakeLatchState::Engaged { dwell_remaining_s } => {
                if b_raw >= BRAKE_EXIT_THRESH {
                    *dwell_remaining_s = BRAKE_DWELL_S;
                    b_raw
                } else if *dwell_remaining_s > 0.0 && lean_back_deg > 0.0 {
                    *dwell_remaining_s = (*dwell_remaining_s - dt_s).max(0.0);
                    BRAKE_EXIT_THRESH
                } else {
                    self.latch = BrakeLatchState::Released;
                    0.0
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_brake_input(balance_pitch_deg: f32, i_fb_filtered_a: f32) -> BrakeInput {
        BrakeInput {
            dt: VescSeconds::from_seconds(0.002),
            mode_enabled: true,
            protection_active: false,
            s_v: 1.0,
            held_dir: 1.0,
            confidence: 1.0,
            r_slow: Acceleration::ZERO,
            balance_pitch: Angle::from_degrees(balance_pitch_deg),
            setpoint_brake_free: Angle::ZERO,
            i_fb_filtered: RideCurrent::from_amps(i_fb_filtered_a),
            kp_eff: AngleCurrentGain::new(12.0),
        }
    }

    #[test]
    fn b1_hysteretic_entry_dwell_and_continuous_descent_attenuation() {
        let mut st = TrailBrakeState::new();
        let cfg = TrailConfigV1::DEFAULT;

        // Leaning forward must never activate braking even with brief negative current noise.
        let fwd_out = st.step(&cfg, flat_brake_input(-1.0, -25.0));
        assert_f32_eq!(fwd_out.theta_brake.as_degrees(), 0.0);

        // Engage genuine braking while leaning back (+2.5 deg relative to brake-free setpoint).
        let mut flat_theta = 0.0_f32;
        for _ in 0..400 {
            flat_theta = st
                .step(&cfg, flat_brake_input(2.5, -35.0))
                .theta_brake
                .as_degrees();
        }
        assert!(flat_theta > 0.4 && flat_theta <= cfg.theta_brake_max_deg + 1.0e-4);

        // Brief 40 ms zero-current crossing while still leaning back bridges without dropping latch.
        let mut after_dip = BrakeOutput::default();
        for _ in 0..20 {
            after_dip = st.step(&cfg, flat_brake_input(2.5, 0.0));
        }
        assert!(after_dip.brake_demand > 0.05);

        // Sweep downhill severity continuously across r_slow = 0..-6 m/s^2 (no step discontinuity).
        let mut prev_mod = 2.0_f32;
        let mut prev_theta = f32::INFINITY;
        for step_idx in 0_u16..=12 {
            let r_slow = -0.5 * f32::from(step_idx);
            let mut local = TrailBrakeState::new();
            let mut out = BrakeOutput::default();
            for _ in 0..500 {
                let mut inp = flat_brake_input(2.5, -35.0);
                let setpoint_brake_free_deg = r_slow * 0.5;
                inp.setpoint_brake_free = Angle::from_degrees(setpoint_brake_free_deg);
                inp.balance_pitch = Angle::from_degrees(setpoint_brake_free_deg + 2.5);
                inp.r_slow = Acceleration::from_meters_per_second_squared(r_slow);
                out = local.step(&cfg, inp);
            }
            assert!(out.descent_modifier <= prev_mod + 1.0e-5);
            assert!(out.descent_modifier >= cfg.brake_descent_floor - 1.0e-5);
            assert!(out.theta_brake.as_degrees() <= prev_theta + 1.0e-4);
            prev_mod = out.descent_modifier;
            prev_theta = out.theta_brake.as_degrees();
        }
        assert!(prev_mod < 0.4);
    }

    #[test]
    fn closed_loop_stiff_kp_settles_without_nose_pumping_and_hv_fades_to_zero() {
        let mut st = TrailBrakeState::new();
        let cfg = TrailConfigV1 {
            theta_brake_max_deg: 2.0,
            ..TrailConfigV1::DEFAULT
        };
        // Simulate stiff closed-loop kp = 20 A/deg with rider holding fixed 3 deg lean.
        let mut theta_brake = 0.0_f32;
        let mut min_tail = f32::INFINITY;
        let mut max_tail = f32::NEG_INFINITY;
        for tick in 0..1000 {
            let err_deg = 3.0 - theta_brake;
            let i_fb = -20.0 * err_deg;
            let out = st.step(
                &cfg,
                BrakeInput {
                    kp_eff: AngleCurrentGain::new(20.0),
                    ..flat_brake_input(3.0, i_fb)
                },
            );
            theta_brake = out.theta_brake.as_degrees();
            if tick > 700 {
                min_tail = min_tail.min(theta_brake);
                max_tail = max_tail.max(theta_brake);
            }
        }
        // Loop-gain bound caps steady oscillation cleanly below 1 mdeg ripple.
        assert!(
            (max_tail - min_tail) < 0.01,
            "ripple={}",
            max_tail - min_tail
        );

        // Protection (e.g. PushbackHighVoltage) forces target immediately to zero & slews cleanly down.
        let prot = st.step(
            &cfg,
            BrakeInput {
                protection_active: true,
                kp_eff: AngleCurrentGain::new(20.0),
                ..flat_brake_input(3.0, -40.0)
            },
        );
        assert!(prot.theta_brake.as_degrees() < theta_brake);
        for _ in 0..200 {
            theta_brake = st
                .step(
                    &cfg,
                    BrakeInput {
                        protection_active: true,
                        kp_eff: AngleCurrentGain::new(20.0),
                        ..flat_brake_input(3.0, -40.0)
                    },
                )
                .theta_brake
                .as_degrees();
        }
        assert_f32_eq!(theta_brake, 0.0);
    }

    #[test]
    fn reverse_descent_attenuates_while_reverse_climb_stays_unattenuated() {
        let cfg = TrailConfigV1 {
            brake_k_descent: 1.0,
            brake_descent_floor: 0.3,
            theta_brake_max_deg: 2.0,
            ..TrailConfigV1::DEFAULT
        };
        let step_reverse = |r_slow_m_s2: f32| {
            let mut st = TrailBrakeState::new();
            let mut out = BrakeOutput::default();
            for _ in 0..400 {
                out = st.step(
                    &cfg,
                    BrakeInput {
                        dt: VescSeconds::from_seconds(0.002),
                        mode_enabled: true,
                        protection_active: false,
                        s_v: 0.9,
                        held_dir: -1.0,
                        confidence: 1.0,
                        r_slow: Acceleration::from_meters_per_second_squared(r_slow_m_s2),
                        balance_pitch: Angle::from_degrees(-3.0),
                        setpoint_brake_free: Angle::ZERO,
                        i_fb_filtered: RideCurrent::from_amps(40.0),
                        kp_eff: AngleCurrentGain::new(2.0),
                    },
                );
            }
            out.theta_brake.as_degrees()
        };

        // In reverse (`held_dir = -1.0`), `r_slow < 0` is a reverse climb (no descent attenuation)
        // while `r_slow > 0` is a reverse descent (attenuates nose-down reverse brake tilt).
        let climb = step_reverse(-3.0);
        let descent = step_reverse(3.0);
        assert!(climb < -0.5);
        assert!(descent < 0.0);
        assert!(descent.abs() < climb.abs() * 0.5);
    }

    #[test]
    fn b3_direction_reversal_slews_theta_brake_down_instead_of_snapping() {
        let mut st = TrailBrakeState::new();
        let cfg = TrailConfigV1 {
            theta_brake_max_deg: 2.0,
            ..TrailConfigV1::DEFAULT
        };
        let mut fwd_input = flat_brake_input(2.5, -35.0);
        fwd_input.kp_eff = AngleCurrentGain::new(2.0);
        let mut prev_theta = 0.0_f32;
        for _ in 0..400 {
            prev_theta = st.step(&cfg, fwd_input).theta_brake.as_degrees();
        }
        assert!(prev_theta > 1.0);

        let reverse_input = BrakeInput {
            held_dir: -1.0,
            ..fwd_input
        };
        let next = st.step(&cfg, reverse_input);
        assert_f32_eq!(next.brake_demand, 0.0);
        assert!(next.theta_brake.as_degrees() > 0.45);
        assert!(next.theta_brake.as_degrees() < prev_theta);
        assert!(
            (prev_theta - next.theta_brake.as_degrees() - BRAKE_RATE_EXIT_DEG_PER_S * 0.002).abs()
                < 1e-4
        );
    }

    #[test]
    fn tightened_kp_eff_enforces_loop_gain_ceiling_on_same_tick() {
        let mut st = TrailBrakeState::new();
        let cfg = TrailConfigV1 {
            theta_brake_max_deg: 2.0,
            ..TrailConfigV1::DEFAULT
        };
        let mut low_kp = flat_brake_input(2.5, -35.0);
        low_kp.kp_eff = AngleCurrentGain::new(2.0);
        let mut settled = 0.0_f32;
        for _ in 0..400 {
            settled = st.step(&cfg, low_kp).theta_brake.as_degrees();
        }
        assert!(settled > 1.5);

        let mut high_kp = low_kp;
        high_kp.kp_eff = AngleCurrentGain::new(20.0);
        let bounded = st.step(&cfg, high_kp).theta_brake.as_degrees();
        // `loop_cap_deg = (0.5 * 30.0) / (1.5 * 20.0) = 0.5` deg.
        assert!(bounded <= 0.5 + 1.0e-5, "bounded={bounded}");
    }
}
