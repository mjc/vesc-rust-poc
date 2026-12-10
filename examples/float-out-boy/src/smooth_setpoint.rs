#[cfg(test)]
use vescpkg_rs::prelude::Rpm;
use vescpkg_rs::prelude::{Angle, AngularVelocity, SampleRate, VescSeconds};
use vescpkg_rs::{FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier};

pub(crate) type SmoothSetpointMultiplier = FilteredSlewMultiplier;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
/// Travel direction used to select directional setpoint slew limits.
pub(crate) enum SmoothSetpointDirection {
    /// Forward travel.
    Forward,
    /// Reverse travel.
    #[cfg(test)]
    Reverse,
}

impl SmoothSetpointDirection {
    /// Select a direction from a forward flag.
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn from_forward(forward: bool) -> Self {
        if forward {
            Self::Forward
        } else {
            Self::Reverse
        }
    }

    /// Select forward for non-negative electrical RPM and reverse otherwise.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn from_erpm(erpm: Rpm) -> Self {
        Self::from_forward(!erpm.is_negative())
    }

    /// Return whether this is forward travel.
    #[must_use]
    pub(crate) const fn is_forward(self) -> bool {
        match self {
            Self::Forward => true,
            #[cfg(test)]
            Self::Reverse => false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SmoothSetpointConfig {
    filter: FilteredSlewConfig,
    on_speed_up: AngularVelocity,
    pub(crate) off_speed_up: AngularVelocity,
    on_speed_down: AngularVelocity,
    off_speed_down: AngularVelocity,
}

impl SmoothSetpointConfig {
    /// Build a configuration with the same slew limits in both travel directions.
    #[must_use]
    pub(crate) const fn symmetric(
        time_constant: VescSeconds,
        on_speed_time_constant: VescSeconds,
        off_speed_time_constant: VescSeconds,
        winddown_time_constant: VescSeconds,
        on_speed: AngularVelocity,
        off_speed: AngularVelocity,
    ) -> Self {
        Self {
            filter: FilteredSlewConfig {
                time_constant,
                engaging_time_constant: on_speed_time_constant,
                disengaging_time_constant: off_speed_time_constant,
                winddown_time_constant,
            },
            on_speed_up: on_speed,
            off_speed_up: off_speed,
            on_speed_down: on_speed,
            off_speed_down: off_speed,
        }
    }

    /// Replace the shared forward and reverse disengaging slew limit.
    #[cfg(test)]
    #[must_use]
    pub(crate) const fn with_off_speed(mut self, off_speed: AngularVelocity) -> Self {
        self.off_speed_up = off_speed;
        self.off_speed_down = off_speed;
        self
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SetpointPhase {
    Engaging,
    Disengaging,
    Crossing,
}

impl SetpointPhase {
    fn from_angles(value: Angle, target: Angle) -> Self {
        if value.as_degrees() * target.as_degrees() < 0.0 {
            Self::Crossing
        } else if value.abs() > target.abs() {
            Self::Disengaging
        } else {
            Self::Engaging
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(crate) struct SmoothSetpoint {
    filter: FilteredSlew,
    on_speed_up: AngularVelocity,
    off_speed_up: AngularVelocity,
    on_speed_down: AngularVelocity,
    off_speed_down: AngularVelocity,
}

impl SmoothSetpoint {
    pub(crate) fn configure(&mut self, config: SmoothSetpointConfig, frequency: SampleRate) {
        self.on_speed_up = config.on_speed_up;
        self.off_speed_up = config.off_speed_up;
        self.on_speed_down = config.on_speed_down;
        self.off_speed_down = config.off_speed_down;
        self.filter.configure(config.filter, frequency);
    }

    pub(crate) fn reset(&mut self) {
        self.filter.reset();
    }

    pub(crate) fn update(
        &mut self,
        target: Angle,
        direction: SmoothSetpointDirection,
        multiplier: SmoothSetpointMultiplier,
        elapsed: VescSeconds,
    ) {
        let max_speed = self.speed_limit(direction, target);
        self.filter.update(target, max_speed, multiplier, elapsed);
    }

    fn speed_limit(&self, direction: SmoothSetpointDirection, target: Angle) -> AngularVelocity {
        let value = self.filter.value();
        let is_up = value.is_negative() != direction.is_forward();
        let (on_speed, off_speed) = if is_up {
            (self.on_speed_up, self.off_speed_up)
        } else {
            (self.on_speed_down, self.off_speed_down)
        };
        match SetpointPhase::from_angles(value, target) {
            SetpointPhase::Engaging => on_speed,
            SetpointPhase::Disengaging => off_speed,
            SetpointPhase::Crossing => on_speed.max(off_speed),
        }
    }

    #[must_use]
    pub(crate) const fn value(self) -> Angle {
        self.filter.value()
    }

    #[cfg(test)]
    pub(crate) fn set_value_for_test(&mut self, value: Angle) {
        self.filter.set_value_for_test(value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn configured() -> SmoothSetpoint {
        let mut setpoint = SmoothSetpoint::default();
        setpoint.configure(
            SmoothSetpointConfig {
                filter: FilteredSlewConfig {
                    time_constant: VescSeconds::from_seconds(0.2),
                    engaging_time_constant: VescSeconds::from_seconds(0.08),
                    disengaging_time_constant: VescSeconds::from_seconds(0.16),
                    winddown_time_constant: VescSeconds::from_seconds(0.2),
                },
                on_speed_up: AngularVelocity::from_degrees_per_second(24.0),
                off_speed_up: AngularVelocity::from_degrees_per_second(12.0),
                on_speed_down: AngularVelocity::from_degrees_per_second(20.0),
                off_speed_down: AngularVelocity::from_degrees_per_second(10.0),
            },
            SampleRate::from_hertz(500.0),
        );
        setpoint
    }

    #[test]
    fn symmetric_config_pairs_forward_and_reverse_speed_limits() {
        let on_speed = AngularVelocity::from_degrees_per_second(24.0);
        let off_speed = AngularVelocity::from_degrees_per_second(12.0);
        let replacement_off_speed = AngularVelocity::from_degrees_per_second(8.0);
        let config = SmoothSetpointConfig::symmetric(
            VescSeconds::from_seconds(0.2),
            VescSeconds::from_seconds(0.08),
            VescSeconds::from_seconds(0.16),
            VescSeconds::from_seconds(0.2),
            on_speed,
            off_speed,
        )
        .with_off_speed(replacement_off_speed);

        assert_eq!(
            (
                config.on_speed_up,
                config.on_speed_down,
                config.off_speed_up,
                config.off_speed_down,
            ),
            (
                on_speed,
                on_speed,
                replacement_off_speed,
                replacement_off_speed,
            )
        );
    }

    #[test]
    fn speed_limit_selects_directional_on_and_off_speeds() {
        let mut setpoint = configured();
        setpoint.set_value_for_test(Angle::from_degrees(2.0));

        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Forward, Angle::from_degrees(3.0)),
            AngularVelocity::from_degrees_per_second(24.0)
        );
        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Forward, Angle::from_degrees(1.0)),
            AngularVelocity::from_degrees_per_second(12.0)
        );
        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Reverse, Angle::from_degrees(3.0)),
            AngularVelocity::from_degrees_per_second(20.0)
        );
        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Reverse, Angle::from_degrees(1.0)),
            AngularVelocity::from_degrees_per_second(10.0)
        );
    }

    #[test]
    fn sign_crossing_uses_the_faster_directional_limit() {
        let mut setpoint = configured();
        setpoint.off_speed_up = AngularVelocity::from_degrees_per_second(30.0);
        setpoint.set_value_for_test(Angle::from_degrees(2.0));

        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Forward, Angle::from_degrees(-3.0)),
            AngularVelocity::from_degrees_per_second(30.0)
        );
        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Reverse, Angle::from_degrees(-3.0)),
            AngularVelocity::from_degrees_per_second(20.0)
        );

        setpoint.set_value_for_test(Angle::from_degrees(-2.0));
        assert_eq!(
            setpoint.speed_limit(SmoothSetpointDirection::Reverse, Angle::from_degrees(3.0)),
            AngularVelocity::from_degrees_per_second(30.0)
        );
    }

    #[test]
    fn direction_from_erpm_treats_zero_as_forward_like_refloat() {
        assert_eq!(
            SmoothSetpointDirection::from_erpm(Rpm::ZERO),
            SmoothSetpointDirection::Forward
        );
        assert_eq!(
            SmoothSetpointDirection::from_erpm(Rpm::from_revolutions_per_minute(-1.0)),
            SmoothSetpointDirection::Reverse
        );
    }
}
