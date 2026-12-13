use super::super::{AppInputs, AppReadings};
use std::{string::String, vec::Vec};

/// A deliberate failure injected at a scenario timestamp.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SimulatedFailure {
    /// Emulate a sensor interface returning an error for the frame.
    SensorUnavailable,
    /// Emulate a controller communication error.
    ControllerCommunication,
    /// Emulate application storage being unavailable.
    SettingsStorage,
}

/// One timestamped sensor sample in a deterministic scenario.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScenarioFrame {
    /// Time from scenario start.
    pub timestamp_ms: u64,
    /// Readings supplied to the application.
    pub inputs: AppInputs,
    /// Optional synthetic error associated with this frame.
    pub failure: Option<SimulatedFailure>,
}

/// A bounded deterministic collection of timestamped samples.
#[derive(Clone, Debug, PartialEq)]
pub struct SimulationScenario {
    name: String,
    frames: Vec<ScenarioFrame>,
    readings: Vec<Option<AppReadings>>,
}

impl SimulationScenario {
    /// Create the standard uphill load scenario.
    ///
    /// # Errors
    /// Returns an error when the interval is invalid or the frame bound exceeds
    /// 100,000 samples.
    pub fn hill_climb(sample_count: usize, interval_ms: u64) -> Result<Self, ScenarioError> {
        let mut builder = ScenarioBuilder::new("hill-climb", sample_count, interval_ms)?;
        let count = sample_count;
        for index in 0..count {
            let progress = if count <= 1 {
                0.0
            } else {
                index_as_f32(index) / index_as_f32(count - 1)
            };
            builder.push(
                AppInputs {
                    erpm: Some(2_500.0 - progress * 1_000.0),
                    input_voltage: Some(48.0 - progress * 0.6),
                    pitch_radians: Some(0.04 + progress * 0.22),
                },
                None,
            )?;
        }
        builder.build()
    }

    /// Create a scenario with a steadily falling battery voltage.
    ///
    /// # Errors
    /// Returns an error when the interval is invalid or the frame bound exceeds
    /// 100,000 samples.
    pub fn low_battery(sample_count: usize, interval_ms: u64) -> Result<Self, ScenarioError> {
        let mut builder = ScenarioBuilder::new("low-battery", sample_count, interval_ms)?;
        for index in 0..sample_count {
            builder.push(
                AppInputs {
                    erpm: Some(1_800.0),
                    input_voltage: Some(42.0 - index_as_f32(index) * 0.08),
                    pitch_radians: Some(0.0),
                },
                None,
            )?;
        }
        builder.build()
    }

    /// Create a ride with unavailable pitch, voltage, and ERPM sensor values.
    ///
    /// # Errors
    /// Returns an error when the interval is invalid or the frame bound exceeds
    /// 100,000 samples.
    pub fn missing_sensors(sample_count: usize, interval_ms: u64) -> Result<Self, ScenarioError> {
        let mut builder = ScenarioBuilder::new("missing-sensors", sample_count, interval_ms)?;
        for _ in 0..sample_count {
            builder.push(
                AppInputs::default(),
                Some(SimulatedFailure::SensorUnavailable),
            )?;
        }
        builder.build()
    }

    /// Sustained climb with rising motor load and temperatures.
    ///
    /// # Errors
    /// Returns an error when the interval is invalid or the frame bound exceeds
    /// 100,000 samples.
    pub fn thermal_throttle(sample_count: usize, interval_ms: u64) -> Result<Self, ScenarioError> {
        let scenario = Self::generated(
            "thermal-throttle",
            sample_count,
            interval_ms,
            |p| AppInputs {
                erpm: Some(3200.0),
                input_voltage: Some(49.5 - 2.5 * p),
                pitch_radians: Some(0.12),
            },
            |p| AppReadings {
                motor_current: Some(crate::TotalMotorCurrent::from_amps(45.0 + 30.0 * p)),
                battery_current: Some(crate::InputCurrent::from_amps(28.0 + 14.0 * p)),
                duty_cycle: Some(crate::DutyCycle::from_ratio_const(0.65 + 0.23 * p)),
                mosfet_temperature: Some(crate::MosfetTemperature::from_degrees_celsius(
                    45.0 + 43.0 * p,
                )),
                motor_temperature: Some(crate::MotorTemperature::from_degrees_celsius(
                    50.0 + 48.0 * p,
                )),
                ..AppReadings::default()
            },
        )?;
        Ok(scenario)
    }

    /// Downhill regenerative braking with negative current and falling speed.
    ///
    /// # Errors
    /// Returns an error when the interval is invalid or the frame bound exceeds
    /// 100,000 samples.
    pub fn regen_braking(sample_count: usize, interval_ms: u64) -> Result<Self, ScenarioError> {
        Self::generated(
            "regen-braking",
            sample_count,
            interval_ms,
            |p| AppInputs {
                erpm: Some(3500.0 - 2900.0 * p),
                input_voltage: Some(48.0 + 2.8 * p),
                pitch_radians: Some(-0.18),
            },
            |p| AppReadings {
                motor_current: Some(crate::TotalMotorCurrent::from_amps(-10.0 - 35.0 * p)),
                battery_current: Some(crate::InputCurrent::from_amps(-4.0 - 18.0 * p)),
                duty_cycle: Some(crate::DutyCycle::from_ratio_const(0.65 - 0.53 * p)),
                mosfet_temperature: Some(crate::MosfetTemperature::from_degrees_celsius(42.0)),
                motor_temperature: Some(crate::MotorTemperature::from_degrees_celsius(48.0)),
                ..AppReadings::default()
            },
        )
    }

    fn generated(
        name: &str,
        count: usize,
        interval: u64,
        inputs: impl Fn(f32) -> AppInputs,
        rich: impl Fn(f32) -> AppReadings,
    ) -> Result<Self, ScenarioError> {
        let mut builder = ScenarioBuilder::new(name, count, interval)?;
        for i in 0..count {
            let p = if count <= 1 {
                0.0
            } else {
                index_as_f32(i) / index_as_f32(count - 1)
            };
            builder.push(inputs(p), None)?;
            if let Some(slot) = builder.readings.last_mut() {
                *slot = Some(rich(p));
            }
        }
        builder.build()
    }

    /// Names and descriptions of the built-in deterministic scenarios.
    #[must_use]
    pub const fn builtin_descriptions() -> &'static [(&'static str, &'static str)] {
        &[
            ("hill-climb", "Uphill load with falling speed and voltage"),
            ("low-battery", "Steadily falling battery voltage"),
            ("missing-sensors", "Unavailable sensor readings"),
            (
                "thermal-throttle",
                "Sustained climb with rising motor temperatures",
            ),
            ("regen-braking", "Downhill regenerative braking"),
        ]
    }

    /// Rich typed readings associated with a frame.
    #[must_use]
    pub fn frame_readings(&self, index: usize) -> Option<AppReadings> {
        self.readings.get(index).copied().flatten()
    }

    /// Scenario name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Timestamped frames in order.
    #[must_use]
    pub fn frames(&self) -> &[ScenarioFrame] {
        &self.frames
    }
}

/// Scenario construction with explicit count and interval bounds.
pub struct ScenarioBuilder {
    name: String,
    interval_ms: u64,
    max_frames: usize,
    frames: Vec<ScenarioFrame>,
    readings: Vec<Option<AppReadings>>,
}

/// Invalid scenario construction parameters.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ScenarioError {
    /// The sample interval is zero or exceeds 60,000 ms.
    InvalidInterval,
    /// Scenario frame count exceeds the configured maximum.
    TooManyFrames {
        /// Maximum number of frames this scenario accepts.
        max_frames: usize,
    },
    /// Multiplying the interval by the sample index overflowed.
    TimestampOverflow,
}

impl ScenarioBuilder {
    /// Start building a scenario. Frame count is capped at 100,000.
    ///
    /// # Errors
    /// Returns an error for an invalid interval or a frame count above the cap.
    pub fn new(
        name: impl Into<String>,
        max_frames: usize,
        interval_ms: u64,
    ) -> Result<Self, ScenarioError> {
        if interval_ms == 0 || interval_ms > 60_000 {
            return Err(ScenarioError::InvalidInterval);
        }
        if max_frames > 100_000 {
            return Err(ScenarioError::TooManyFrames {
                max_frames: 100_000,
            });
        }
        Ok(Self {
            name: name.into(),
            interval_ms,
            max_frames,
            frames: Vec::with_capacity(max_frames),
            readings: Vec::with_capacity(max_frames),
        })
    }

    /// Append the next timestamped sample.
    ///
    /// # Errors
    /// Returns an error when the configured frame limit is reached or the next
    /// timestamp cannot be represented.
    pub fn push(
        &mut self,
        inputs: AppInputs,
        failure: Option<SimulatedFailure>,
    ) -> Result<(), ScenarioError> {
        if self.frames.len() == self.max_frames {
            return Err(ScenarioError::TooManyFrames {
                max_frames: self.max_frames,
            });
        }
        let timestamp_ms = self
            .interval_ms
            .checked_mul(self.frames.len() as u64)
            .ok_or(ScenarioError::TimestampOverflow)?;
        self.frames.push(ScenarioFrame {
            timestamp_ms,
            inputs: inputs.finite(),
            failure,
        });
        self.readings.push(None);
        Ok(())
    }

    /// Finish construction.
    ///
    /// # Errors
    /// Currently returns no additional errors; retained for the checked builder
    /// interface and future construction constraints.
    pub fn build(self) -> Result<SimulationScenario, ScenarioError> {
        Ok(SimulationScenario {
            name: self.name,
            frames: self.frames,
            readings: self.readings,
        })
    }
}

#[allow(
    clippy::cast_precision_loss,
    reason = "scenario frame count is capped below 2^23, so these integer indices are exactly representable as f32"
)]
fn index_as_f32(index: usize) -> f32 {
    index as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn built_in_scenarios_are_repeatable_and_have_bounded_monotonic_frames() {
        for sample_count in 0..64 {
            let left = SimulationScenario::hill_climb(sample_count, 10).unwrap();
            let right = SimulationScenario::hill_climb(sample_count, 10).unwrap();
            assert_eq!(left, right);
            assert!(
                left.frames()
                    .windows(2)
                    .all(|pair| pair[0].timestamp_ms < pair[1].timestamp_ms)
            );
            assert!(left.frames().len() <= sample_count);
            assert_eq!(
                SimulationScenario::low_battery(sample_count, 10)
                    .unwrap()
                    .frames()
                    .len(),
                sample_count
            );
            assert_eq!(
                SimulationScenario::missing_sensors(sample_count, 10)
                    .unwrap()
                    .frames()
                    .len(),
                sample_count
            );
        }
    }

    #[test]
    fn builder_caps_samples_and_carries_configured_failures() {
        assert_eq!(
            ScenarioBuilder::new("bad", 1, 0).err(),
            Some(ScenarioError::InvalidInterval)
        );
        assert_eq!(
            ScenarioBuilder::new("large", 100_001, 10).err(),
            Some(ScenarioError::TooManyFrames {
                max_frames: 100_000
            })
        );
        let mut builder = ScenarioBuilder::new("errors", 1, 10).unwrap();
        builder
            .push(
                AppInputs::default(),
                Some(SimulatedFailure::ControllerCommunication),
            )
            .unwrap();
        assert_eq!(
            builder.build().unwrap().frames()[0].failure,
            Some(SimulatedFailure::ControllerCommunication)
        );
    }
}
