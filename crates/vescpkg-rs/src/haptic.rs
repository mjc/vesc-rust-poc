//! Allocation-free haptic pulse sequencing shared by VESC packages.

use core::num::NonZeroU32;
use core::{error::Error, fmt};

use crate::{Ratio, Speed, SystemInstant};

/// Nonzero duration of one haptic on/off beat in VESC system ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(transparent)]
pub struct HapticBeatDuration(NonZeroU32);

impl HapticBeatDuration {
    /// Build a beat duration from a nonzero number of VESC system ticks.
    #[must_use]
    pub const fn from_ticks(ticks: u32) -> Option<Self> {
        match NonZeroU32::new(ticks) {
            Some(ticks) => Some(Self(ticks)),
            None => None,
        }
    }

    const fn as_ticks(self) -> u32 {
        self.0.get()
    }
}

/// Timing pattern for one haptic feedback kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HapticPulsePattern {
    /// Play without gaps until the requested feedback kind changes.
    Continuous,
    /// Alternate on/off beats in a repeating cycle.
    Repeating {
        /// Duration of each on or off beat.
        beat: HapticBeatDuration,
        /// Total number of beats in the cycle.
        beats: NonZeroU32,
    },
}

impl HapticPulsePattern {
    /// Build one repeating on/off pattern.
    #[must_use]
    pub const fn repeating(beat: HapticBeatDuration, beats: NonZeroU32) -> Self {
        Self::Repeating { beat, beats }
    }
}

/// Output requested by one haptic player update.
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HapticPlayback<T> {
    /// No output transition is needed.
    Silent,
    /// Stop the output that was active on the preceding update.
    Stop,
    /// Play or continue playing this feedback kind.
    Play(T),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HapticPlaybackMode {
    PlayingChangeable,
    PlayingLocked,
    SilentLocked,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HapticPlayerState<T> {
    Idle,
    Active {
        kind: T,
        started_at: SystemInstant,
        mode: HapticPlaybackMode,
    },
}

/// Fixed-state pulse sequencer for one package-defined haptic feedback kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HapticPulsePlayer<T> {
    state: HapticPlayerState<T>,
}

impl<T> Default for HapticPulsePlayer<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> HapticPulsePlayer<T> {
    /// Build an idle haptic pulse player.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: HapticPlayerState::Idle,
        }
    }
}

impl<T: Copy + Eq> HapticPulsePlayer<T> {
    /// Advance the selected feedback kind and return its required output state.
    pub fn update(
        &mut self,
        requested: Option<T>,
        now: SystemInstant,
        pattern_for: impl FnOnce(T) -> HapticPulsePattern,
    ) -> HapticPlayback<T> {
        let (active_kind, started_at, was_playing, can_change_pattern) = match self.state {
            HapticPlayerState::Idle => (None, now, false, true),
            HapticPlayerState::Active {
                kind,
                started_at,
                mode,
            } => match mode {
                HapticPlaybackMode::PlayingChangeable => (Some(kind), started_at, true, true),
                HapticPlaybackMode::PlayingLocked => (Some(kind), started_at, true, false),
                HapticPlaybackMode::SilentLocked => (Some(kind), started_at, false, false),
            },
        };

        let (selected_kind, selected_started_at) = if requested != active_kind && can_change_pattern
        {
            (requested, now)
        } else {
            (active_kind, started_at)
        };

        let Some(active) = selected_kind else {
            self.state = HapticPlayerState::Idle;
            return if was_playing {
                HapticPlayback::Stop
            } else {
                HapticPlayback::Silent
            };
        };

        match pattern_for(active) {
            HapticPulsePattern::Continuous => {
                self.state = HapticPlayerState::Active {
                    kind: active,
                    started_at: selected_started_at,
                    mode: HapticPlaybackMode::PlayingChangeable,
                };
                HapticPlayback::Play(active)
            }
            HapticPulsePattern::Repeating { beat, beats } => {
                let beat_ticks = beat.as_ticks();
                let cycle_ticks = beat_ticks.saturating_mul(beats.get());
                let tone_ticks = now
                    .wrapping_duration_since(selected_started_at)
                    .as_ticks()
                    .checked_rem(cycle_ticks)
                    .unwrap_or_default();
                let current_beat = tone_ticks / beat_ticks;
                let omitted_off_beat = beats.get().saturating_sub(2);
                let boundary_changeable = !was_playing && current_beat == 0;
                let is_on = current_beat.is_multiple_of(2)
                    && (omitted_off_beat == 0 || current_beat != omitted_off_beat);
                if is_on {
                    let mode = if boundary_changeable {
                        HapticPlaybackMode::PlayingChangeable
                    } else {
                        HapticPlaybackMode::PlayingLocked
                    };
                    self.state = HapticPlayerState::Active {
                        kind: active,
                        started_at: selected_started_at,
                        mode,
                    };
                    HapticPlayback::Play(active)
                } else {
                    self.state = HapticPlayerState::Active {
                        kind: active,
                        started_at: selected_started_at,
                        mode: HapticPlaybackMode::SilentLocked,
                    };
                    if was_playing {
                        HapticPlayback::Stop
                    } else {
                        HapticPlayback::Silent
                    }
                }
            }
        }
    }
}

/// Invalid parameter in a haptic strength curve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HapticStrengthCurveError {
    /// The maximum speed must be finite and positive.
    InvalidMaximumSpeed,
}

impl fmt::Display for HapticStrengthCurveError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMaximumSpeed => {
                formatter.write_str("maximum speed must be finite and positive")
            }
        }
    }
}

impl Error for HapticStrengthCurveError {}

fn parse_maximum_speed(speed: Speed) -> Result<Speed, HapticStrengthCurveError> {
    let kilometers_per_hour = speed.as_kilometers_per_hour();
    if !kilometers_per_hour.is_finite() || kilometers_per_hour <= 0.0 {
        return Err(HapticStrengthCurveError::InvalidMaximumSpeed);
    }
    Ok(speed)
}

/// Validated quadratic haptic strength response from a minimum to full strength.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HapticStrengthCurve {
    minimum: Ratio,
    maximum_speed: Speed,
    curvature: Ratio,
}

impl HapticStrengthCurve {
    /// Default curve used by the standard VESC feedback policy.
    pub const DEFAULT: Self = Self {
        minimum: Ratio::from_ratio_const(0.35),
        maximum_speed: Speed::from_meters_per_second(8.0),
        curvature: Ratio::from_ratio_const(0.5),
    };

    /// Validate the minimum strength, full-strength speed, and quadratic curvature.
    ///
    /// # Errors
    ///
    /// Returns [`HapticStrengthCurveError`] if `maximum_speed` is invalid.
    pub fn try_new(
        minimum: Ratio,
        maximum_speed: Speed,
        curvature: Ratio,
    ) -> Result<Self, HapticStrengthCurveError> {
        Ok(Self {
            minimum,
            maximum_speed: parse_maximum_speed(maximum_speed)?,
            curvature,
        })
    }

    /// Scale speed magnitude along this curve, independent of travel direction.
    #[must_use]
    pub fn scale(self, speed: Speed) -> Ratio {
        let maximum = self.maximum_speed.as_kilometers_per_hour();
        let speed = speed.as_kilometers_per_hour().abs();
        if speed.is_nan() {
            return self.minimum;
        }
        let minimum = self.minimum.as_ratio();
        let curvature = self.curvature.as_ratio();
        let linear = (1.0 - curvature) * (1.0 - minimum) / maximum;
        let quadratic = curvature * (1.0 - minimum) / (maximum * maximum);
        Ratio::clamped(minimum + linear * speed + quadratic * speed * speed)
    }

    /// Return the minimum strength at zero speed.
    #[must_use]
    pub const fn minimum(self) -> Ratio {
        self.minimum
    }

    /// Return the speed at which the curve reaches full strength.
    #[must_use]
    pub const fn maximum_speed(self) -> Speed {
        self.maximum_speed
    }

    /// Return the fraction of the ramp assigned to its quadratic component.
    #[must_use]
    pub const fn curvature(self) -> Ratio {
        self.curvature
    }
}

/// Scale haptic strength using a validated curve.
#[must_use]
pub fn haptic_strength_scale(speed: Speed, curve: HapticStrengthCurve) -> Ratio {
    curve.scale(speed)
}

#[cfg(test)]
mod tests {
    use super::{
        HapticBeatDuration, HapticPlayback, HapticPulsePattern, HapticPulsePlayer,
        HapticStrengthCurve, HapticStrengthCurveError, haptic_strength_scale,
    };
    use crate::{Ratio, Speed, SystemInstant};
    use core::num::NonZeroU32;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Tone {
        Warning,
        Error,
    }

    const BEAT: HapticBeatDuration = HapticBeatDuration::from_ticks(1_000).unwrap();
    const TWO_BEATS: HapticPulsePattern =
        HapticPulsePattern::repeating(BEAT, NonZeroU32::new(2).unwrap());

    #[test]
    fn pulse_player_preserves_repeating_continuous_and_stop_transitions() {
        let mut player = HapticPulsePlayer::new();

        assert_eq!(
            player.update(Some(Tone::Warning), SystemInstant::from_ticks(0), |_| {
                TWO_BEATS
            }),
            HapticPlayback::Play(Tone::Warning)
        );
        assert_eq!(
            player.update(
                Some(Tone::Warning),
                SystemInstant::from_ticks(1_000),
                |_| TWO_BEATS,
            ),
            HapticPlayback::Stop
        );
        assert_eq!(
            player.update(
                Some(Tone::Warning),
                SystemInstant::from_ticks(2_000),
                |_| TWO_BEATS,
            ),
            HapticPlayback::Play(Tone::Warning)
        );
        assert_eq!(
            player.update(Some(Tone::Error), SystemInstant::from_ticks(3_000), |_| {
                HapticPulsePattern::Continuous
            },),
            HapticPlayback::Play(Tone::Error)
        );
        assert_eq!(
            player.update(None, SystemInstant::from_ticks(3_001), |_| TWO_BEATS),
            HapticPlayback::Stop
        );
        assert_eq!(
            player.update(None, SystemInstant::from_ticks(3_002), |_| TWO_BEATS),
            HapticPlayback::Silent
        );
    }

    #[test]
    fn pulse_player_changes_pattern_only_at_the_source_compatible_boundary() {
        let mut player = HapticPulsePlayer::new();
        assert_eq!(
            player.update(Some(Tone::Warning), SystemInstant::from_ticks(0), |_| {
                TWO_BEATS
            }),
            HapticPlayback::Play(Tone::Warning)
        );
        assert_eq!(
            player.update(
                Some(Tone::Warning),
                SystemInstant::from_ticks(1_000),
                |_| TWO_BEATS,
            ),
            HapticPlayback::Stop
        );
        assert_eq!(
            player.update(
                Some(Tone::Error),
                SystemInstant::from_ticks(2_000),
                |tone| match tone {
                    Tone::Warning => TWO_BEATS,
                    Tone::Error => HapticPulsePattern::Continuous,
                },
            ),
            HapticPlayback::Play(Tone::Warning)
        );
        assert_eq!(
            player.update(Some(Tone::Error), SystemInstant::from_ticks(2_001), |_| {
                HapticPulsePattern::Continuous
            },),
            HapticPlayback::Play(Tone::Error)
        );
    }

    #[test]
    fn haptic_strength_curve_is_direction_independent_and_bounded() {
        let minimum = Ratio::from_ratio_const(0.2);
        let curve = HapticStrengthCurve::try_new(
            minimum,
            Speed::from_kilometers_per_hour(30.0),
            Ratio::from_ratio_const(0.6),
        )
        .unwrap();
        let forward = haptic_strength_scale(Speed::from_kilometers_per_hour(18.0), curve);
        let reverse = haptic_strength_scale(Speed::from_kilometers_per_hour(-18.0), curve);

        assert_eq!(forward, reverse);
        assert_eq!(haptic_strength_scale(Speed::ZERO, curve), minimum);
        assert_eq!(
            haptic_strength_scale(Speed::from_kilometers_per_hour(60.0), curve),
            Ratio::FULL
        );
    }

    #[test]
    fn haptic_curve_rejects_nonpositive_or_nonfinite_maximum_speed() {
        for speed in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                HapticStrengthCurve::try_new(
                    Ratio::ZERO,
                    Speed::from_meters_per_second(speed),
                    Ratio::ZERO,
                ),
                Err(HapticStrengthCurveError::InvalidMaximumSpeed),
            );
        }
        assert_eq!(
            HapticStrengthCurve::DEFAULT.scale(Speed::ZERO),
            Ratio::from_ratio_const(0.35)
        );
        assert_eq!(
            HapticStrengthCurve::DEFAULT.scale(Speed::from_meters_per_second(f32::NAN)),
            HapticStrengthCurve::DEFAULT.minimum(),
        );
        assert_eq!(
            HapticStrengthCurve::DEFAULT.scale(Speed::from_meters_per_second(f32::INFINITY)),
            Ratio::FULL,
        );
    }
}
