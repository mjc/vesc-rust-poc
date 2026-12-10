use crate::{Angle, AngularVelocity, SampleRate, VescSeconds};

#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(transparent)]
/// Per-update multiplier for filter response and speed limits.
pub struct FilteredSlewMultiplier(f32);

impl Default for FilteredSlewMultiplier {
    fn default() -> Self {
        Self::ONE
    }
}

impl FilteredSlewMultiplier {
    /// An unscaled update.
    pub const ONE: Self = Self(1.0);

    /// Build a multiplier from a finite, non-negative raw factor.
    #[must_use]
    pub const fn from_factor(factor: f32) -> Option<Self> {
        if factor.is_finite() && factor >= 0.0 {
            Some(Self(factor))
        } else {
            None
        }
    }

    /// Return the raw multiplier factor.
    #[must_use]
    pub const fn factor(self) -> f32 {
        self.0
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
#[repr(transparent)]
struct FilterAlpha(f32);

impl FilterAlpha {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn from_time_constant(time_constant: VescSeconds, frequency: SampleRate) -> Self {
        if !time_constant.is_finite()
            || !time_constant.is_positive()
            || !frequency.is_finite()
            || !frequency.is_positive()
        {
            return Self(0.0);
        }
        let product = time_constant * frequency;
        if !product.is_finite() || product <= 0.0 {
            return Self(0.0);
        }
        let omega = (1.0 / product).min(0.5);
        Self(omega - 0.5 * omega * omega)
    }

    const fn scaled(self, factor: f32) -> Self {
        Self(self.0 * factor)
    }

    const fn factor(self, multiplier: FilteredSlewMultiplier) -> f32 {
        self.0 * multiplier.factor()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
/// Time constants for [`FilteredSlew`].
pub struct FilteredSlewConfig {
    /// Target low-pass time constant.
    pub time_constant: VescSeconds,
    /// Engaging-step filter time constant.
    pub engaging_time_constant: VescSeconds,
    /// Disengaging-step filter time constant.
    pub disengaging_time_constant: VescSeconds,
    /// Exponential wind-down time constant.
    pub winddown_time_constant: VescSeconds,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum SetpointMotion {
    Tracking { filtered_target: Angle, step: Angle },
    WindDown,
}

impl Default for SetpointMotion {
    fn default() -> Self {
        Self::Tracking {
            filtered_target: Angle::ZERO,
            step: Angle::ZERO,
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
/// Fixed-state, second-order filtered and rate-limited angle setpoint.
pub struct FilteredSlew {
    target_alpha: FilterAlpha,
    engaging_alpha: FilterAlpha,
    disengaging_alpha: FilterAlpha,
    winddown_alpha: FilterAlpha,
    motion: SetpointMotion,
    value: Angle,
}

fn same_source_sign(lhs: Angle, rhs: Angle) -> bool {
    lhs.is_negative() == rhs.is_negative()
}

impl FilteredSlew {
    /// Update filter coefficients without resetting live motion.
    pub fn configure(&mut self, config: FilteredSlewConfig, frequency: SampleRate) {
        // The second-order step response uses this scale for the target filter.
        self.target_alpha =
            FilterAlpha::from_time_constant(config.time_constant, frequency).scaled(2.146);
        self.engaging_alpha =
            FilterAlpha::from_time_constant(config.engaging_time_constant, frequency);
        self.disengaging_alpha =
            FilterAlpha::from_time_constant(config.disengaging_time_constant, frequency);
        self.winddown_alpha =
            FilterAlpha::from_time_constant(config.winddown_time_constant, frequency);
    }

    /// Clear live filter motion while retaining the current configuration.
    pub fn reset(&mut self) {
        self.motion = SetpointMotion::default();
        self.value = Angle::ZERO;
    }

    /// Advance the setpoint by one measured control-loop interval using the supplied speed limit.
    pub fn update(
        &mut self,
        target: Angle,
        max_speed: AngularVelocity,
        multiplier: FilteredSlewMultiplier,
        elapsed: VescSeconds,
    ) {
        let seconds = elapsed.as_seconds();
        if !seconds.is_finite() || seconds <= 0.0 {
            return;
        }
        let (mut filtered_target, mut step) = match self.motion {
            SetpointMotion::Tracking {
                filtered_target,
                step,
            } => (filtered_target, step),
            SetpointMotion::WindDown => (self.value, Angle::ZERO),
        };

        let target_factor = self.target_alpha.factor(multiplier);
        filtered_target = filtered_target + (target - filtered_target) * target_factor;
        let delta = (filtered_target - self.value) * target_factor;
        if delta.abs() > step.abs() || !same_source_sign(delta, step) {
            let alpha = if same_source_sign(self.value, delta) {
                self.engaging_alpha
            } else {
                self.disengaging_alpha
            };
            step = step + (delta - step) * alpha.factor(multiplier);
        } else {
            step = delta;
        }
        self.motion = SetpointMotion::Tracking {
            filtered_target,
            step,
        };

        let limited_step = step.abs().min(max_speed * elapsed * multiplier.factor());
        self.value += limited_step * step.signum();
    }

    /// Exponentially decay the current value using the scaled wind-down coefficient.
    pub fn wind_down(&mut self, multiplier: FilteredSlewMultiplier) {
        self.motion = SetpointMotion::WindDown;
        let retention = (1.0 - self.winddown_alpha.factor(multiplier)).max(0.0);
        self.value *= retention;
    }

    /// Return the current rate-limited value.
    #[must_use]
    pub const fn value(self) -> Angle {
        self.value
    }

    /// Replace the live value without changing filter configuration.
    #[cfg(any(test, feature = "test-support"))]
    #[doc(hidden)]
    pub fn set_value_for_test(&mut self, value: Angle) {
        self.value = value;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPSILON: f32 = 0.000_001;

    fn filter_config() -> FilteredSlewConfig {
        FilteredSlewConfig {
            time_constant: VescSeconds::from_seconds(0.2),
            engaging_time_constant: VescSeconds::from_seconds(0.08),
            disengaging_time_constant: VescSeconds::from_seconds(0.16),
            winddown_time_constant: VescSeconds::from_seconds(0.2),
        }
    }

    fn configured() -> FilteredSlew {
        let mut setpoint = FilteredSlew::default();
        setpoint.configure(filter_config(), SampleRate::from_hertz(500.0));
        setpoint
    }

    fn assert_angle_close(actual: Angle, expected: f32) {
        assert!((actual.as_degrees() - expected).abs() < EPSILON);
    }

    #[test]
    fn first_update_matches_second_order_filter() {
        let mut setpoint = configured();

        setpoint.update(
            Angle::from_degrees(10.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            VescSeconds::from_seconds(0.002),
        );

        assert_angle_close(setpoint.value(), 0.000_112_55);
        assert!(matches!(
            setpoint.motion,
            SetpointMotion::Tracking { filtered_target, .. }
                if (filtered_target.as_degrees() - 0.213_527).abs() < EPSILON
        ));
    }

    #[test]
    fn time_constant_alpha_uses_half_omega_cap() {
        let alpha = FilterAlpha::from_time_constant(
            VescSeconds::from_seconds(0.000_1),
            SampleRate::from_hertz(500.0),
        );

        assert!((alpha.0 - 0.375).abs() < f32::EPSILON);
        assert!((alpha.scaled(2.146).0 - 0.804_75).abs() < f32::EPSILON);
    }

    #[test]
    fn speed_limit_caps_a_large_internal_step() {
        let mut setpoint = configured();
        setpoint.motion = SetpointMotion::Tracking {
            filtered_target: Angle::from_degrees(100.0),
            step: Angle::from_degrees(100.0),
        };

        setpoint.update(
            Angle::from_degrees(100.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            VescSeconds::from_seconds(0.002),
        );

        assert_angle_close(setpoint.value(), 24.0 / 500.0);
    }

    #[test]
    fn multiplier_scales_filter_and_speed_limit() {
        let elapsed = VescSeconds::from_seconds(0.002);
        let mut normal_filter = configured();
        let mut boosted_filter = normal_filter;

        normal_filter.update(
            Angle::from_degrees(10.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            elapsed,
        );
        boosted_filter.update(
            Angle::from_degrees(10.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::from_factor(2.0).expect("finite multiplier"),
            elapsed,
        );

        let (
            SetpointMotion::Tracking {
                filtered_target: boosted_target,
                ..
            },
            SetpointMotion::Tracking {
                filtered_target: normal_target,
                ..
            },
        ) = (boosted_filter.motion, normal_filter.motion)
        else {
            panic!("expected tracking motion");
        };
        assert!(boosted_target > normal_target);

        let mut normal_limit = configured();
        normal_limit.motion = SetpointMotion::Tracking {
            filtered_target: Angle::from_degrees(100.0),
            step: Angle::from_degrees(100.0),
        };
        let mut boosted_limit = normal_limit;
        normal_limit.update(
            Angle::from_degrees(100.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            elapsed,
        );
        boosted_limit.update(
            Angle::from_degrees(100.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::from_factor(2.0).expect("finite multiplier"),
            elapsed,
        );

        assert_angle_close(
            boosted_limit.value(),
            normal_limit.value().as_degrees() * 2.0,
        );
    }

    #[test]
    fn repeated_winddown_matches_exponential_decay() {
        let mut setpoint = configured();
        setpoint.value = Angle::from_degrees(10.0);

        setpoint.wind_down(FilteredSlewMultiplier::ONE);
        setpoint.wind_down(FilteredSlewMultiplier::ONE);

        assert_angle_close(setpoint.value(), 10.0 * 0.990_05 * 0.990_05);
        assert_eq!(setpoint.motion, SetpointMotion::WindDown);
    }

    #[test]
    fn multiplier_scales_winddown_coefficient() {
        let mut setpoint = configured();
        setpoint.set_value_for_test(Angle::from_degrees(10.0));

        setpoint.wind_down(FilteredSlewMultiplier::from_factor(2.0).expect("finite multiplier"));

        assert_angle_close(setpoint.value(), 10.0 * 0.980_1);
    }

    #[test]
    fn multiplier_rejects_non_finite_and_negative_factors() {
        assert_eq!(FilteredSlewMultiplier::from_factor(-1.0), None);
        assert_eq!(FilteredSlewMultiplier::from_factor(f32::NAN), None);
        assert_eq!(FilteredSlewMultiplier::from_factor(f32::INFINITY), None);
        assert_eq!(
            FilteredSlewMultiplier::from_factor(0.0).map(FilteredSlewMultiplier::factor),
            Some(0.0)
        );
    }

    #[test]
    fn first_update_after_winddown_restarts_from_the_decayed_value() {
        let mut setpoint = configured();
        setpoint.value = Angle::from_degrees(10.0);
        setpoint.motion = SetpointMotion::Tracking {
            filtered_target: Angle::from_degrees(-20.0),
            step: Angle::from_degrees(-5.0),
        };
        setpoint.wind_down(FilteredSlewMultiplier::ONE);
        let decayed = setpoint.value;

        setpoint.update(
            decayed,
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            VescSeconds::from_seconds(0.002),
        );

        assert_eq!(setpoint.value, decayed);
        assert_eq!(
            setpoint.motion,
            SetpointMotion::Tracking {
                filtered_target: decayed,
                step: Angle::ZERO,
            }
        );
    }

    #[test]
    fn reset_clears_motion_but_retains_configuration() {
        let mut setpoint = configured();
        let configured_alphas = (
            setpoint.target_alpha,
            setpoint.engaging_alpha,
            setpoint.disengaging_alpha,
            setpoint.winddown_alpha,
        );
        setpoint.value = Angle::from_degrees(3.0);
        setpoint.motion = SetpointMotion::WindDown;

        setpoint.reset();

        assert_eq!(setpoint.value, Angle::ZERO);
        assert_eq!(setpoint.motion, SetpointMotion::default());
        assert_eq!(
            configured_alphas,
            (
                setpoint.target_alpha,
                setpoint.engaging_alpha,
                setpoint.disengaging_alpha,
                setpoint.winddown_alpha,
            )
        );
    }

    #[test]
    fn configure_does_not_reset_live_motion() {
        let mut setpoint = configured();
        let motion = SetpointMotion::Tracking {
            filtered_target: Angle::from_degrees(4.0),
            step: Angle::from_degrees(0.5),
        };
        setpoint.value = Angle::from_degrees(3.0);
        setpoint.motion = motion;

        setpoint.configure(filter_config(), SampleRate::from_hertz(250.0));

        assert_eq!(setpoint.value, Angle::from_degrees(3.0));
        assert_eq!(setpoint.motion, motion);
    }

    #[test]
    fn positive_and_negative_zero_share_nonnegative_sign() {
        assert!(same_source_sign(
            Angle::from_degrees(0.0),
            Angle::from_degrees(-0.0)
        ));
    }

    #[test]
    fn filter_alpha_guards_non_positive_and_non_finite_time_constants_and_rates() {
        for tc in [0.0, -0.1, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                FilterAlpha::from_time_constant(
                    VescSeconds::from_seconds(tc),
                    SampleRate::from_hertz(500.0)
                ),
                FilterAlpha(0.0),
            );
        }
        for rate in [0.0, -500.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                FilterAlpha::from_time_constant(
                    VescSeconds::from_seconds(0.2),
                    SampleRate::from_hertz(rate)
                ),
                FilterAlpha(0.0),
            );
        }
    }

    #[test]
    fn filtered_slew_update_ignores_non_positive_and_non_finite_elapsed() {
        let mut setpoint = configured();
        setpoint.update(
            Angle::from_degrees(10.0),
            AngularVelocity::from_degrees_per_second(24.0),
            FilteredSlewMultiplier::ONE,
            VescSeconds::from_seconds(0.002),
        );
        let snapshot = setpoint;

        for bad_elapsed in [0.0, -0.002, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            setpoint.update(
                Angle::from_degrees(10.0),
                AngularVelocity::from_degrees_per_second(24.0),
                FilteredSlewMultiplier::ONE,
                VescSeconds::from_seconds(bad_elapsed),
            );
            assert_eq!(setpoint, snapshot);
        }
    }

    #[test]
    fn filtered_slew_wind_down_clamps_retention_factor_for_large_multipliers() {
        let mut setpoint = FilteredSlew::default();
        setpoint.configure(
            FilteredSlewConfig {
                time_constant: VescSeconds::from_seconds(0.004),
                engaging_time_constant: VescSeconds::from_seconds(0.004),
                disengaging_time_constant: VescSeconds::from_seconds(0.004),
                winddown_time_constant: VescSeconds::from_seconds(0.004),
            },
            SampleRate::from_hertz(500.0),
        );
        setpoint.set_value_for_test(Angle::from_degrees(6.0));

        // Product = 2.0 -> omega = 0.5 -> alpha = 0.375; with factor 4.0, un-clamped (1 - 1.5)
        // would flip sign and diverge. Clamping clamps retention cleanly to 0.0.
        let large = FilteredSlewMultiplier::from_factor(4.0).expect("finite factor");
        setpoint.wind_down(large);
        assert_eq!(setpoint.value(), Angle::ZERO);

        setpoint.set_value_for_test(Angle::from_degrees(-3.5));
        let moderate = FilteredSlewMultiplier::from_factor(3.0).expect("finite factor");
        setpoint.wind_down(moderate);
        assert_eq!(setpoint.value(), Angle::ZERO);
    }
}
