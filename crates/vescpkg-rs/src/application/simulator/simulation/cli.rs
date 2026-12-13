use super::{CsvRideReplay, ReplayError, SimulationScenario};
use crate::{
    AppSimulator, ConfigurableApp, SIMULATOR_SNAPSHOT_CAPACITY, SimulationSnapshot, VescApp,
    VescConfig,
};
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
    run_cli::<A>(|request| {
        if !request.overrides.is_empty() {
            return Err(SimulationCliError::Arguments(
                "--set requires an app using run_simulation_cli_with_config".to_owned(),
            ));
        }
        Ok(AppSimulator::<A>::new())
    })
}

/// Run the simulation CLI with validated overrides for a configurable app.
///
/// # Errors
/// Returns an error for invalid arguments, configuration values, scenarios,
/// replay files or ride data.
pub fn run_simulation_cli_with_config<A: ConfigurableApp>() -> Result<bool, SimulationCliError> {
    run_cli::<A>(|request| {
        let mut config = A::Config::default();
        for (field, value) in &request.overrides {
            config
                .set_field_str(field, value)
                .map_err(|error| SimulationCliError::Arguments(error.to_string()))?;
        }
        AppSimulator::<A>::with_settings(config)
            .map_err(|error| SimulationCliError::Arguments(error.to_string()))
    })
}

fn run_cli<A: VescApp>(
    make_simulator: impl FnOnce(&Request) -> Result<AppSimulator<A>, SimulationCliError>,
) -> Result<bool, SimulationCliError> {
    let mut args: Vec<String> = env::args().skip(1).collect();
    if args.first().is_none_or(|arg| arg != "simulate") {
        return Ok(false);
    }
    args.remove(0);
    if args.len() == 1 && args.first().is_some_and(|arg| arg == "--list-scenarios") {
        for (name, description) in SimulationScenario::builtin_descriptions() {
            println!("{name}\t{description}");
        }
        return Ok(true);
    }
    let request = Request::parse(&args)?;
    let mut simulator = make_simulator(&request)?;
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
            "thermal-throttle" => SimulationScenario::thermal_throttle(request.samples, request.interval_ms),
            "regen-braking" => SimulationScenario::regen_braking(request.samples, request.interval_ms),
            name => {
                return Err(SimulationCliError::Arguments(format!(
                    "unknown scenario {name:?}; use hill-climb, low-battery, missing-sensors, thermal-throttle, or regen-braking"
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
    overrides: Vec<(String, String)>,
}

impl Request {
    fn parse(args: &[String]) -> Result<Self, SimulationCliError> {
        let mut request = Self {
            scenario: "hill-climb".to_owned(),
            replay: None,
            samples: 100,
            interval_ms: 100,
            overrides: Vec::new(),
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
                "--set" => {
                    let (field, value) = value.split_once('=').ok_or_else(|| {
                        SimulationCliError::Arguments("--set value must be field=value".to_owned())
                    })?;
                    if field.is_empty() {
                        return Err(SimulationCliError::Arguments(
                            "--set field name cannot be empty".to_owned(),
                        ));
                    }
                    request.overrides.push((field.to_owned(), value.to_owned()));
                }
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
                "{{\"timestamp_ms\":{},\"delta_ms\":{},\"tick\":{},\"inputs\":{{\"erpm\":{},\"input_voltage\":{},\"pitch_radians\":{}}},\"events\":[",
                snapshot.clock.elapsed.as_millis(),
                snapshot.clock.delta.as_millis(),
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
            let _ =
                fmt::Write::write_fmt(
                    &mut out,
                    format_args!(
                        "{{\"code\":{},{}\"value\":{}}}",
                        event.code,
                        snapshot.outputs.event_name(event_index).map_or(
                            String::new(),
                            |name| format!("\"name\":{},", json_string(name))
                        ),
                        event.value
                    ),
                );
        }
        out.push_str("],\"telemetry\":[");
        for (point_index, point) in snapshot.outputs.telemetry().iter().enumerate() {
            if point_index != 0 {
                out.push(',');
            }
            let _ = fmt::Write::write_fmt(
                &mut out,
                format_args!(
                    "{{\"key\":{},{}\"value\":{}}}",
                    point.key,
                    snapshot.outputs.telemetry_name(point_index).map_or(
                        String::new(),
                        |name| format!("\"name\":{},", json_string(name))
                    ),
                    point.value
                ),
            );
        }
        out.push_str("]}");
    }
    out.push(']');
    out
}

fn json_string(value: &str) -> String {
    let mut out = String::from("\"");
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c.is_control() => {
                let _ = fmt::Write::write_fmt(&mut out, format_args!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn optional(value: Option<f32>) -> String {
    value.map_or_else(|| "null".to_owned(), |value| value.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snapshots_json_contains_delta_and_named_outputs_with_escaping() {
        let mut outputs = crate::AppOutputs::new();
        outputs.publish_named(1, "metric\\\"name", 2.0);
        outputs.notify_named(2, "event\\\\name", 3.0);
        let snapshots = [SimulationSnapshot {
            clock: crate::AppClock::with_delta(
                std::time::Duration::from_millis(10),
                std::time::Duration::from_millis(10),
                1,
            ),
            inputs: crate::AppInputs::default(),
            readings: crate::AppReadings::default(),
            outputs,
        }];
        let json = snapshots_json(&snapshots);
        assert!(json.contains("\"delta_ms\":10"));
        assert!(json.contains("metric\\\\\\\"name"));
        assert!(json.contains("event\\\\\\\\name"));
    }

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

    #[test]
    fn cli_parser_accepts_repeated_field_overrides_and_rejects_malformed_values() {
        let args = [
            "--set".to_owned(),
            "enabled=false".to_owned(),
            "--set".to_owned(),
            "gain=1.25".to_owned(),
        ];
        let request = Request::parse(&args).unwrap();
        assert_eq!(
            request.overrides,
            [
                ("enabled".to_owned(), "false".to_owned()),
                ("gain".to_owned(), "1.25".to_owned())
            ]
        );

        for value in ["missing-equals", "=value"] {
            let args = ["--set".to_owned(), value.to_owned()];
            assert!(matches!(
                Request::parse(&args),
                Err(SimulationCliError::Arguments(_))
            ));
        }
    }
}
