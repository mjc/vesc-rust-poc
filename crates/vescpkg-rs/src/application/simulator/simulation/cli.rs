use super::{CsvRideReplay, ReplayError, SimulationScenario};
use crate::{AppSimulator, SIMULATOR_SNAPSHOT_CAPACITY, SimulationSnapshot, VescApp};
use std::{
    borrow::ToOwned,
    env,
    error::Error,
    fmt, format, fs,
    path::PathBuf,
    println,
    string::{String, ToString},
    vec::Vec,
};

/// Host simulator argument or replay failure.
#[derive(Debug)]
pub enum SimulationCliError {
    /// An argument or value was invalid.
    Arguments(String),
    /// Ride input could not be parsed.
    Replay(ReplayError),
    /// A file could not be read.
    Io(std::io::Error),
}

impl fmt::Display for SimulationCliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Arguments(message) => f.write_str(message),
            Self::Replay(error) => write!(f, "invalid replay: {error:?}"),
            Self::Io(error) => write!(f, "simulator I/O failed: {error}"),
        }
    }
}

impl Error for SimulationCliError {}

/// Run the generated host simulation CLI when the program receives `simulate`.
///
/// Call this from a host-only `main` before the application's normal command
/// handling. It prints JSON containing inputs and outputs at every replay
/// timestamp. Returns `Ok(false)` when the first argument is not `simulate`.
///
/// # Errors
/// Returns an error for unsupported options, invalid scenarios, unreadable
/// replay files, or malformed ride data.
pub fn run_simulation_cli<A: VescApp>() -> Result<bool, SimulationCliError> {
    let mut args: Vec<String> = env::args().skip(1).collect();
    if args.first().is_none_or(|arg| arg != "simulate") {
        return Ok(false);
    }
    args.remove(0);
    let request = Request::parse(&args)?;
    let mut simulator = AppSimulator::<A>::new();
    if let Some(path) = request.replay {
        let csv = fs::read_to_string(path).map_err(SimulationCliError::Io)?;
        let replay = CsvRideReplay::parse(&csv).map_err(SimulationCliError::Replay)?;
        validate_replay(&replay)?;
        simulator.run_replay(&replay);
    } else {
        validate_sample_count(request.samples)?;
        let scenario = match request.scenario.as_str() {
            "hill-climb" => SimulationScenario::hill_climb(request.samples, request.interval_ms),
            "low-battery" => SimulationScenario::low_battery(request.samples, request.interval_ms),
            "missing-sensors" => {
                SimulationScenario::missing_sensors(request.samples, request.interval_ms)
            }
            name => {
                return Err(SimulationCliError::Arguments(format!(
                    "unknown scenario {name:?}; use hill-climb, low-battery, or missing-sensors"
                )));
            }
        }
        .map_err(|error| SimulationCliError::Arguments(format!("invalid scenario: {error:?}")))?;
        simulator.run_scenario(&scenario);
    }
    println!("{}", snapshots_json(simulator.snapshots()));
    Ok(true)
}

fn validate_replay(replay: &CsvRideReplay) -> Result<(), SimulationCliError> {
    validate_sample_count(replay.frames().len())?;
    if replay.frames().is_empty() {
        return Err(SimulationCliError::Arguments(
            "replay must contain at least one sample".to_owned(),
        ));
    }
    Ok(())
}

fn validate_sample_count(count: usize) -> Result<(), SimulationCliError> {
    if count == 0 {
        return Err(SimulationCliError::Arguments(
            "sample count must be greater than zero".to_owned(),
        ));
    }
    if count > SIMULATOR_SNAPSHOT_CAPACITY {
        return Err(SimulationCliError::Arguments(format!(
            "sample count exceeds {SIMULATOR_SNAPSHOT_CAPACITY}"
        )));
    }
    Ok(())
}

struct Request {
    scenario: String,
    replay: Option<PathBuf>,
    samples: usize,
    interval_ms: u64,
}

impl Request {
    fn parse(args: &[String]) -> Result<Self, SimulationCliError> {
        let mut request = Self {
            scenario: "hill-climb".to_owned(),
            replay: None,
            samples: 100,
            interval_ms: 100,
        };
        let mut cursor = 0;
        while cursor < args.len() {
            let flag = args.get(cursor).map(String::as_str).ok_or_else(|| {
                SimulationCliError::Arguments("missing simulator option".to_owned())
            })?;
            cursor += 1;
            let value = args
                .get(cursor)
                .ok_or_else(|| SimulationCliError::Arguments(format!("{flag} needs a value")))?;
            cursor += 1;
            match flag {
                "--scenario" => request.scenario.clone_from(value),
                "--replay" => request.replay = Some(PathBuf::from(value)),
                "--samples" => request.samples = parse_number(flag, value)?,
                "--interval-ms" => request.interval_ms = parse_number(flag, value)?,
                _ => {
                    return Err(SimulationCliError::Arguments(format!(
                        "unknown simulator option {flag:?}"
                    )));
                }
            }
        }
        if request.replay.is_some()
            && args
                .iter()
                .any(|arg| arg == "--scenario" || arg == "--samples" || arg == "--interval-ms")
        {
            return Err(SimulationCliError::Arguments(
                "--replay cannot be combined with scenario options".to_owned(),
            ));
        }
        Ok(request)
    }
}

fn parse_number<T: core::str::FromStr>(flag: &str, value: &str) -> Result<T, SimulationCliError> {
    value
        .parse()
        .map_err(|_| SimulationCliError::Arguments(format!("invalid value {value:?} for {flag}")))
}

fn snapshots_json(snapshots: &[SimulationSnapshot]) -> String {
    let mut out = String::from("[");
    for (index, snapshot) in snapshots.iter().enumerate() {
        if index != 0 {
            out.push(',');
        }
        let _ = fmt::Write::write_fmt(
            &mut out,
            format_args!(
                "{{\"timestamp_ms\":{},\"tick\":{},\"inputs\":{{\"erpm\":{},\"input_voltage\":{},\"pitch_radians\":{}}},\"events\":[",
                snapshot.clock.elapsed.as_millis(),
                snapshot.clock.tick,
                optional(snapshot.inputs.erpm),
                optional(snapshot.inputs.input_voltage),
                optional(snapshot.inputs.pitch_radians),
            ),
        );
        for (event_index, event) in snapshot.outputs.events().iter().enumerate() {
            if event_index != 0 {
                out.push(',');
            }
            let _ = fmt::Write::write_fmt(
                &mut out,
                format_args!("{{\"code\":{},\"value\":{}}}", event.code, event.value),
            );
        }
        out.push_str("],\"telemetry\":[");
        for (point_index, point) in snapshot.outputs.telemetry().iter().enumerate() {
            if point_index != 0 {
                out.push(',');
            }
            let _ = fmt::Write::write_fmt(
                &mut out,
                format_args!("{{\"key\":{},\"value\":{}}}", point.key, point.value),
            );
        }
        out.push_str("]}");
    }
    out.push(']');
    out
}

fn optional(value: Option<f32>) -> String {
    value.map_or_else(|| "null".to_owned(), |value| value.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_parser_rejects_mixed_replay_and_scenario_inputs() {
        let args = [
            "--replay".to_owned(),
            "ride.csv".to_owned(),
            "--samples".to_owned(),
            "10".to_owned(),
        ];
        assert!(matches!(
            Request::parse(&args),
            Err(SimulationCliError::Arguments(_))
        ));
    }

    #[test]
    fn cli_parser_requires_samples_and_replay_input_is_nonempty() {
        let args = ["--samples".to_owned(), "0".to_owned()];
        assert_eq!(Request::parse(&args).unwrap().samples, 0);
        let empty =
            CsvRideReplay::parse("timestamp_ms,erpm,input_voltage,pitch_radians\n").unwrap();
        assert!(empty.frames().is_empty());
        assert!(matches!(
            validate_replay(&empty),
            Err(SimulationCliError::Arguments(_))
        ));
        assert!(matches!(
            validate_sample_count(0),
            Err(SimulationCliError::Arguments(_))
        ));
        assert!(matches!(
            validate_sample_count(SIMULATOR_SNAPSHOT_CAPACITY + 1),
            Err(SimulationCliError::Arguments(_))
        ));
    }
}
