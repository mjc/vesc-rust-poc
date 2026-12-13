use super::super::{AppInputs, AppReadings};
use crate::{
    AngularVelocity, Current, DutyCycle, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll,
    ImuAngularRateYaw, ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX,
    ImuQuaternionY, ImuQuaternionZ, InputCurrent, MosfetTemperature, MotorTemperature,
};
use std::{
    string::{String, ToString},
    vec::Vec,
};

/// One validated sample from a host-side ride recording.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayFrame {
    /// Monotonic time from the start of the recording.
    pub timestamp_ms: u64,
    /// Sensor values supplied to the app at this timestamp.
    pub inputs: AppInputs,
}

/// Bounds and gap policy for parsing ride CSV files.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReplayOptions {
    /// Maximum accepted difference between adjacent sample timestamps.
    pub max_gap_ms: u64,
    /// Maximum number of sample rows retained by the replay.
    pub max_samples: usize,
}

impl Default for ReplayOptions {
    fn default() -> Self {
        Self {
            max_gap_ms: 60_000,
            max_samples: 100_000,
        }
    }
}

/// Invalid input or a violated replay bound.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ReplayError {
    /// Input has no nonblank header row.
    MissingHeader,
    /// A required sensor column is absent.
    MissingColumn(&'static str),
    /// The row does not have the same number of cells as the header.
    RowWidth {
        /// One-based source line number.
        line: usize,
        /// Number of header columns.
        expected: usize,
        /// Number of row cells.
        actual: usize,
    },
    /// The timestamp is not an unsigned integer.
    InvalidTimestamp {
        /// One-based source line number.
        line: usize,
    },
    /// Timestamps do not strictly increase.
    NonMonotonicTimestamp {
        /// One-based source line number.
        line: usize,
    },
    /// Adjacent timestamps exceed the configured gap bound.
    GapTooLong {
        /// One-based source line number.
        line: usize,
        /// Measured time between samples.
        gap_ms: u64,
        /// Configured maximum time between samples.
        max_gap_ms: u64,
    },
    /// A sensor cell is malformed or nonfinite.
    InvalidReading {
        /// One-based source line number.
        line: usize,
        /// Sensor column name.
        column: &'static str,
    },
    /// The CSV syntax is malformed.
    MalformedCsv {
        /// One-based source line number.
        line: usize,
    },
    /// The configured retained-row limit was exceeded.
    TooManySamples {
        /// Maximum rows allowed by parser options.
        max_samples: usize,
    },
}

/// A bounded, validated collection of CSV ride samples.
#[derive(Clone, Debug, PartialEq)]
pub struct CsvRideReplay {
    frames: Vec<ReplayFrame>,
    readings: Vec<Option<AppReadings>>,
}

impl CsvRideReplay {
    /// Parse CSV containing `timestamp_ms,erpm,input_voltage,pitch_radians`.
    ///
    /// Sensor cells may be empty to represent unavailable readings. Numeric
    /// values must be finite and timestamps must increase without exceeding
    /// the default 60 second gap bound.
    ///
    /// # Errors
    /// Returns a typed error for malformed rows, invalid sensor values,
    /// nonmonotonic time, excessive gaps, or sample bounds.
    pub fn parse(csv: &str) -> Result<Self, ReplayError> {
        Self::parse_with_options(csv, ReplayOptions::default())
    }

    /// Parse CSV using caller-selected sample and time-gap bounds.
    ///
    /// # Errors
    /// Returns a typed error for malformed rows, invalid sensor values,
    /// nonmonotonic time, excessive gaps, or sample bounds.
    pub fn parse_with_options(csv: &str, options: ReplayOptions) -> Result<Self, ReplayError> {
        if options.max_samples > 100_000 {
            return Err(ReplayError::TooManySamples {
                max_samples: 100_000,
            });
        }
        let mut lines = csv
            .lines()
            .enumerate()
            .filter(|(_, line)| !line.trim().is_empty());
        let Some((_, header)) = lines.next() else {
            return Err(ReplayError::MissingHeader);
        };
        let header = header.strip_prefix('\u{feff}').unwrap_or(header);
        let headers = parse_record(header).ok_or(ReplayError::MalformedCsv { line: 1 })?;
        let timestamp = column(&headers, "timestamp_ms")?;
        let erpm = column(&headers, "erpm")?;
        let voltage = column(&headers, "input_voltage")?;
        let pitch = column(&headers, "pitch_radians")?;
        let optional_columns = [
            "motor_current",
            "battery_current",
            "duty_cycle",
            "mosfet_temp_c",
            "motor_temp_c",
            "battery_level",
            "imu_roll_rad",
            "imu_yaw_rad",
            "gyro_roll_rps",
            "gyro_pitch_rps",
            "gyro_yaw_rps",
        ];
        let mut optional = [None; 11];
        for (index, name) in optional_columns.iter().enumerate() {
            if let Some(slot) = optional.get_mut(index) {
                *slot = headers.iter().position(|header| header == name);
            }
        }
        let mut frames = Vec::new();
        let mut readings = Vec::new();
        let mut previous_timestamp = None;
        for (zero_line, row) in lines {
            let line = zero_line + 1;
            let cells = parse_record(row).ok_or(ReplayError::MalformedCsv { line })?;
            if cells.len() != headers.len() {
                return Err(ReplayError::RowWidth {
                    line,
                    expected: headers.len(),
                    actual: cells.len(),
                });
            }
            if frames.len() >= options.max_samples {
                return Err(ReplayError::TooManySamples {
                    max_samples: options.max_samples,
                });
            }
            let timestamp_cell = cells.get(timestamp).ok_or(ReplayError::RowWidth {
                line,
                expected: headers.len(),
                actual: cells.len(),
            })?;
            let timestamp_ms = timestamp_cell
                .parse::<u64>()
                .map_err(|_| ReplayError::InvalidTimestamp { line })?;
            if let Some(previous) = previous_timestamp {
                if timestamp_ms <= previous {
                    return Err(ReplayError::NonMonotonicTimestamp { line });
                }
                let gap_ms = timestamp_ms - previous;
                if gap_ms > options.max_gap_ms {
                    return Err(ReplayError::GapTooLong {
                        line,
                        gap_ms,
                        max_gap_ms: options.max_gap_ms,
                    });
                }
            }
            let inputs = AppInputs {
                erpm: reading(&cells, erpm, line, "erpm")?,
                input_voltage: reading(&cells, voltage, line, "input_voltage")?,
                pitch_radians: reading(&cells, pitch, line, "pitch_radians")?,
            };
            let rich = parse_rich_readings(&cells, optional, line, inputs)?;
            let any_rich = optional.iter().any(Option::is_some);
            readings.push(any_rich.then_some(rich));
            frames.push(ReplayFrame {
                timestamp_ms,
                inputs,
            });
            previous_timestamp = Some(timestamp_ms);
        }
        Ok(Self { frames, readings })
    }

    /// Parsed samples in source order.
    #[must_use]
    pub fn frames(&self) -> &[ReplayFrame] {
        &self.frames
    }

    /// Rich typed readings associated with a sample, when optional columns were supplied.
    #[must_use]
    pub fn frame_readings(&self, index: usize) -> Option<AppReadings> {
        self.readings.get(index).copied().flatten()
    }

    /// Consume the replay and return its samples.
    #[must_use]
    pub fn into_frames(self) -> Vec<ReplayFrame> {
        self.frames
    }
}

fn parse_rich_readings(
    cells: &[String],
    optional: [Option<usize>; 11],
    line: usize,
    inputs: AppInputs,
) -> Result<AppReadings, ReplayError> {
    let mut rich = AppReadings::from_inputs(inputs, crate::AppSettings::default());
    rich.motor_current = optional_reading(cells, optional[0], line, "motor_current")?
        .map(|v| crate::TotalMotorCurrent::new(Current::from_amps(v)));
    rich.battery_current = optional_reading(cells, optional[1], line, "battery_current")?
        .map(|v| InputCurrent::new(Current::from_amps(v)));
    rich.duty_cycle = optional_reading(cells, optional[2], line, "duty_cycle")?
        .map(|v| {
            DutyCycle::from_ratio(v).map_err(|_| ReplayError::InvalidReading {
                line,
                column: "duty_cycle",
            })
        })
        .transpose()?;
    rich.mosfet_temperature = optional_reading(cells, optional[3], line, "mosfet_temp_c")?
        .map(MosfetTemperature::from_degrees_celsius);
    rich.motor_temperature = optional_reading(cells, optional[4], line, "motor_temp_c")?
        .map(MotorTemperature::from_degrees_celsius);
    rich.battery_level = optional_reading(cells, optional[5], line, "battery_level")?
        .map(|v| {
            (0.0..=1.0)
                .contains(&v)
                .then_some(crate::BatteryLevel::from_fraction(v))
                .ok_or(ReplayError::InvalidReading {
                    line,
                    column: "battery_level",
                })
        })
        .transpose()?;
    if let (Some(roll), Some(pitch), Some(yaw)) = (
        optional_reading(cells, optional[6], line, "imu_roll_rad")?,
        inputs.pitch_radians,
        optional_reading(cells, optional[7], line, "imu_yaw_rad")?,
    ) {
        rich.imu_orientation = Some(orientation_from_euler(roll, pitch, yaw));
    }
    if let (Some(roll), Some(pitch), Some(yaw)) = (
        optional_reading(cells, optional[8], line, "gyro_roll_rps")?,
        optional_reading(cells, optional[9], line, "gyro_pitch_rps")?,
        optional_reading(cells, optional[10], line, "gyro_yaw_rps")?,
    ) {
        rich.imu_gyro = Some(ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(roll)),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(pitch)),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(yaw)),
        ));
    }
    Ok(rich)
}

fn orientation_from_euler(roll: f32, pitch: f32, yaw: f32) -> ImuOrientation {
    let (sr, cr) = half_sin_cos(roll);
    let (sp, cp) = half_sin_cos(pitch);
    let (sy, cy) = half_sin_cos(yaw);
    ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(cr * cp * cy + sr * sp * sy),
        ImuQuaternionX::new(sr * cp * cy - cr * sp * sy),
        ImuQuaternionY::new(cr * sp * cy + sr * cp * sy),
        ImuQuaternionZ::new(cr * cp * sy - sr * sp * cy),
    ))
}

fn half_sin_cos(radians: f32) -> (f32, f32) {
    let x = radians * 0.5;
    let x2 = x * x;
    (
        x * (1.0 - x2 / 6.0 + x2 * x2 / 120.0 - x2 * x2 * x2 / 5040.0),
        1.0 - x2 / 2.0 + x2 * x2 / 24.0 - x2 * x2 * x2 / 720.0,
    )
}

fn optional_reading(
    cells: &[String],
    column: Option<usize>,
    line: usize,
    name: &'static str,
) -> Result<Option<f32>, ReplayError> {
    column.map_or(Ok(None), |index| reading(cells, index, line, name))
}

fn column(headers: &[String], name: &'static str) -> Result<usize, ReplayError> {
    headers
        .iter()
        .position(|header| header == name)
        .ok_or(ReplayError::MissingColumn(name))
}

fn reading(
    cells: &[String],
    column: usize,
    line: usize,
    name: &'static str,
) -> Result<Option<f32>, ReplayError> {
    let value = cells
        .get(column)
        .ok_or(ReplayError::RowWidth {
            line,
            expected: column.saturating_add(1),
            actual: cells.len(),
        })?
        .as_str();
    if value.is_empty() {
        return Ok(None);
    }
    let value = value
        .parse::<f32>()
        .map_err(|_| ReplayError::InvalidReading { line, column: name })?;
    if !value.is_finite() {
        return Err(ReplayError::InvalidReading { line, column: name });
    }
    Ok(Some(value))
}

fn parse_record(line: &str) -> Option<Vec<String>> {
    let bytes = line.as_bytes();
    let mut fields = Vec::new();
    let mut cursor = 0;
    loop {
        let mut value = String::new();
        if bytes.get(cursor) == Some(&b'"') {
            cursor += 1;
            loop {
                match bytes.get(cursor).copied()? {
                    b'"' if bytes.get(cursor + 1) == Some(&b'"') => {
                        value.push('"');
                        cursor += 2;
                    }
                    b'"' => {
                        cursor += 1;
                        break;
                    }
                    byte => {
                        value.push(char::from(byte));
                        cursor += 1;
                    }
                }
            }
            if !matches!(bytes.get(cursor), None | Some(b',')) {
                return None;
            }
        } else {
            while let Some(byte) = bytes.get(cursor).copied() {
                if byte == b',' {
                    break;
                }
                if byte == b'"' {
                    return None;
                }
                value.push(char::from(byte));
                cursor += 1;
            }
            value = value.trim().to_string();
        }
        fields.push(value);
        if cursor == bytes.len() {
            break;
        }
        cursor += 1;
        if cursor == bytes.len() {
            fields.push(String::new());
            break;
        }
    }
    Some(fields)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;

    const CSV: &str = "timestamp_ms,erpm,input_voltage,pitch_radians\n0,100,48,0.1\n10,200,47.5,\n";

    #[test]
    fn parses_ordered_samples_and_empty_sensor_values() {
        let replay = CsvRideReplay::parse(CSV).unwrap();
        assert_eq!(
            replay.frames(),
            &[
                ReplayFrame {
                    timestamp_ms: 0,
                    inputs: AppInputs {
                        erpm: Some(100.0),
                        input_voltage: Some(48.0),
                        pitch_radians: Some(0.1)
                    }
                },
                ReplayFrame {
                    timestamp_ms: 10,
                    inputs: AppInputs {
                        erpm: Some(200.0),
                        input_voltage: Some(47.5),
                        pitch_radians: None
                    }
                },
            ]
        );
    }

    #[test]
    fn rejects_missing_required_columns_and_wrong_width() {
        assert_eq!(
            CsvRideReplay::parse("timestamp_ms,erpm\n0,1\n"),
            Err(ReplayError::MissingColumn("input_voltage"))
        );
        assert_eq!(
            CsvRideReplay::parse("timestamp_ms,erpm,input_voltage,pitch_radians\n0,1,2\n"),
            Err(ReplayError::RowWidth {
                line: 2,
                expected: 4,
                actual: 3
            })
        );
    }

    #[test]
    fn rejects_bad_nonfinite_or_nonmonotonic_samples() {
        for value in ["NaN", "inf", "-inf", "wat"] {
            let csv = format!("timestamp_ms,erpm,input_voltage,pitch_radians\n0,{value},48,0\n");
            assert_eq!(
                CsvRideReplay::parse(&csv),
                Err(ReplayError::InvalidReading {
                    line: 2,
                    column: "erpm"
                })
            );
        }
        let csv = "timestamp_ms,erpm,input_voltage,pitch_radians\n2,1,48,0\n2,1,48,0\n";
        assert_eq!(
            CsvRideReplay::parse(csv),
            Err(ReplayError::NonMonotonicTimestamp { line: 3 })
        );
    }

    #[test]
    fn enforces_gap_and_sample_bounds() {
        let csv = "timestamp_ms,erpm,input_voltage,pitch_radians\n0,1,48,0\n100,1,48,0\n";
        assert_eq!(
            CsvRideReplay::parse_with_options(
                csv,
                ReplayOptions {
                    max_gap_ms: 50,
                    max_samples: 4
                }
            ),
            Err(ReplayError::GapTooLong {
                line: 3,
                gap_ms: 100,
                max_gap_ms: 50
            })
        );
        assert_eq!(
            CsvRideReplay::parse_with_options(
                CSV,
                ReplayOptions {
                    max_gap_ms: 50,
                    max_samples: 1
                }
            ),
            Err(ReplayError::TooManySamples { max_samples: 1 })
        );
    }

    #[test]
    fn accepts_quoted_csv_cells_and_rejects_malformed_quoting() {
        let replay = CsvRideReplay::parse(
            "\u{feff}\"timestamp_ms\",erpm,input_voltage,pitch_radians\n\"0\",\"1.5\",48,\n",
        )
        .unwrap();
        assert_eq!(replay.frames()[0].inputs.erpm, Some(1.5));
        assert_eq!(
            CsvRideReplay::parse("timestamp_ms,erpm,input_voltage,pitch_radians\n0,\"1,48,0\n"),
            Err(ReplayError::MalformedCsv { line: 2 })
        );
    }
}
