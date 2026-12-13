use std::{
    path::Path,
    process::{Command, ExitCode},
};

use serde_json::{Value, json};

use super::SimulateArgs;

pub(super) fn run(args: &SimulateArgs) -> ExitCode {
    if args.list_scenarios {
        for (name, description) in [
            ("hill-climb", "Uphill load with falling speed and voltage"),
            ("low-battery", "Steadily falling battery voltage"),
            ("missing-sensors", "Unavailable sensor readings"),
            (
                "thermal-throttle",
                "Sustained climb with rising motor temperatures",
            ),
            ("regen-braking", "Downhill regenerative braking"),
        ] {
            println!("{name}\t{description}");
        }
        return ExitCode::SUCCESS;
    }
    match run_checked(args) {
        Ok(report) => {
            println!("{report}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("simulation failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run_checked(args: &SimulateArgs) -> Result<String, String> {
    validate_overrides(&args.set, "--set")?;
    validate_overrides(&args.compare_set, "--compare-set")?;
    let manifest = args
        .manifest_path
        .as_deref()
        .unwrap_or_else(|| Path::new("Cargo.toml"));
    let manifest = manifest
        .canonicalize()
        .map_err(|error| format!("cannot resolve {}: {error}", manifest.display()))?;
    let replay = args
        .replay
        .as_ref()
        .map(|path| {
            path.canonicalize()
                .map_err(|error| format!("cannot resolve replay {}: {error}", path.display()))
        })
        .transpose()?;
    let mut app_args = Vec::new();
    if let Some(scenario) = &args.scenario {
        app_args.extend(["--scenario".to_owned(), scenario.clone()]);
    }
    if let Some(replay) = &replay {
        app_args.extend(["--replay".to_owned(), replay.display().to_string()]);
    }
    if args.samples != 100 {
        app_args.extend(["--samples".to_owned(), args.samples.to_string()]);
    }
    if args.interval_ms != 100 {
        app_args.extend(["--interval-ms".to_owned(), args.interval_ms.to_string()]);
    }
    append_overrides(&mut app_args, &args.set);

    let current = run_app(&manifest, args.package.as_deref(), &app_args)?;
    let current_value = parse_snapshots(&current)?;
    let report = if args.compare.is_some() || !args.compare_set.is_empty() {
        let compare_manifest = args.compare.as_ref().unwrap_or(&manifest);
        let compare_manifest = compare_manifest.canonicalize().map_err(|error| {
            format!(
                "cannot resolve comparison manifest {}: {error}",
                compare_manifest.display()
            )
        })?;
        let mut baseline_args = app_args.clone();
        baseline_args.retain(|arg| arg != "--set");
        // Rebuild to preserve common simulator inputs while applying baseline-only config.
        baseline_args = simulator_args(args, replay.as_deref());
        append_overrides(&mut baseline_args, &args.compare_set);
        let baseline = run_app(&compare_manifest, args.package.as_deref(), &baseline_args)?;
        let baseline_value = parse_snapshots(&baseline)?;
        let inputs_match = same_inputs(&current_value, &baseline_value);
        if !inputs_match {
            return Err("comparison apps did not receive identical timestamped inputs".to_owned());
        }
        comparison_report(&current_value, &baseline_value)
    } else {
        current_value
    };
    if let Some(path) = args.html.as_ref() {
        let html = report_html(&report);
        std::fs::write(path, html)
            .map_err(|error| format!("cannot write HTML report {}: {error}", path.display()))?;
    }
    serde_json::to_string(&report)
        .map_err(|error| format!("cannot serialize simulator report: {error}"))
}

fn validate_overrides(values: &[String], flag: &str) -> Result<(), String> {
    for value in values {
        let Some((key, _)) = value.split_once('=') else {
            return Err(format!("{flag} value {value:?} must use KEY=VALUE"));
        };
        if key.is_empty() {
            return Err(format!("{flag} value {value:?} must have a non-empty key"));
        }
    }
    Ok(())
}

fn append_overrides(args: &mut Vec<String>, values: &[String]) {
    for value in values {
        args.extend(["--set".to_owned(), value.clone()]);
    }
}

fn simulator_args(args: &SimulateArgs, replay: Option<&Path>) -> Vec<String> {
    let mut app_args = Vec::new();
    if let Some(scenario) = &args.scenario {
        app_args.extend(["--scenario".to_owned(), scenario.clone()]);
    }
    if let Some(replay) = replay {
        app_args.extend(["--replay".to_owned(), replay.display().to_string()]);
    }
    if args.samples != 100 {
        app_args.extend(["--samples".to_owned(), args.samples.to_string()]);
    }
    if args.interval_ms != 100 {
        app_args.extend(["--interval-ms".to_owned(), args.interval_ms.to_string()]);
    }
    app_args
}

fn run_app(manifest: &Path, package: Option<&str>, args: &[String]) -> Result<Vec<u8>, String> {
    let mut command = Command::new("cargo");
    command
        .args(["run", "--quiet", "--manifest-path"])
        .arg(manifest);
    if let Some(package) = package {
        command.args(["--package", package]);
    }
    command.arg("--").arg("simulate").args(args);
    let output = command
        .output()
        .map_err(|error| format!("could not start cargo run: {error}"))?;
    if !output.status.success() {
        return Err(format!(
            "{} failed: {}",
            manifest.display(),
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    Ok(output.stdout)
}

fn parse_snapshots(output: &[u8]) -> Result<Value, String> {
    let value: Value = serde_json::from_slice(output).map_err(|error| {
        format!("app did not produce simulator JSON (it may not call run_simulation_cli): {error}")
    })?;
    let snapshots = value
        .as_array()
        .ok_or_else(|| "app simulator output must be a JSON array".to_owned())?;
    if snapshots.is_empty() {
        return Err("app simulator output contained no samples".to_owned());
    }
    for sample in snapshots {
        if !sample.get("timestamp_ms").is_some_and(Value::is_u64) {
            return Err("app simulator timestamps must be unsigned integers".to_owned());
        }
        let Some(inputs) = sample.get("inputs").and_then(Value::as_object) else {
            return Err(
                "app simulator JSON must include an inputs object in every sample".to_owned(),
            );
        };
        for field in ["erpm", "input_voltage", "pitch_radians"] {
            if !inputs.get(field).is_some_and(valid_optional_number) {
                return Err(format!(
                    "app simulator input {field:?} must be finite numeric data or null"
                ));
            }
        }
        if let Some(readings) = sample.get("readings") {
            let Some(readings) = readings.as_object() else {
                return Err("app simulator readings must be a JSON object".to_owned());
            };
            for (field, value) in readings {
                if !valid_optional_number(value) {
                    return Err(format!(
                        "app simulator reading {field:?} must be finite numeric data or null"
                    ));
                }
            }
        }
        for field in ["events", "telemetry"] {
            let Some(records) = sample.get(field).and_then(Value::as_array) else {
                return Err(format!("app simulator {field} must be an array"));
            };
            for record in records {
                let value = record.get("value").and_then(Value::as_f64);
                if !record
                    .get("code")
                    .or_else(|| record.get("key"))
                    .is_some_and(Value::is_u64)
                    || !value.is_some_and(f64::is_finite)
                {
                    return Err(format!(
                        "app simulator {field} records must contain an integer code/key and finite value"
                    ));
                }
                if record.get("name").is_some_and(|name| !name.is_string()) {
                    return Err(format!(
                        "app simulator {field} record names must be strings"
                    ));
                }
            }
        }
        if sample.get("delta_ms").is_some_and(|delta| !delta.is_u64()) {
            return Err("app simulator delta_ms must be an unsigned integer".to_owned());
        }
    }
    Ok(value)
}

fn valid_optional_number(value: &Value) -> bool {
    value.is_null() || value.as_f64().is_some_and(f64::is_finite)
}

fn same_inputs(current: &Value, baseline: &Value) -> bool {
    let Some(current) = current.as_array() else {
        return false;
    };
    let Some(baseline) = baseline.as_array() else {
        return false;
    };
    current.len() == baseline.len()
        && current.iter().zip(baseline).all(|(left, right)| {
            left.get("timestamp_ms") == right.get("timestamp_ms")
                && left.get("inputs") == right.get("inputs")
                && left.get("readings") == right.get("readings")
        })
}

fn comparison_report(current: &Value, baseline: &Value) -> Value {
    let mut differences = Vec::new();
    if let (Some(current_rows), Some(baseline_rows)) = (current.as_array(), baseline.as_array()) {
        for (current_row, baseline_row) in current_rows.iter().zip(baseline_rows) {
            if current_row.get("events") != baseline_row.get("events")
                || current_row.get("telemetry") != baseline_row.get("telemetry")
            {
                differences.push(json!({
                    "timestamp_ms": current_row.get("timestamp_ms"),
                    "current": { "events": current_row.get("events"), "telemetry": current_row.get("telemetry") },
                    "baseline": { "events": baseline_row.get("events"), "telemetry": baseline_row.get("telemetry") },
                }));
            }
        }
    }
    json!({ "same": differences.is_empty(), "differences": differences, "current": current, "baseline": baseline })
}

fn report_html(report: &Value) -> String {
    let data = serde_json::to_string(report)
        .unwrap_or_else(|_| "null".to_owned())
        .replace('<', "\\u003c");
    format!(
        r#"<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Ride simulation</title><style>body{{margin:0;background:#f2f5f7;color:#17242c;font:15px/1.5 system-ui,sans-serif}}main{{max-width:1100px;margin:2.5rem auto;padding:0 1.25rem}}.panel{{background:#fff;border:1px solid #d9e1e5;border-radius:12px;padding:1rem;margin:1rem 0}}canvas{{width:100%;height:280px}}table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}}th,td{{padding:.6rem;text-align:left;border-bottom:1px solid #e8edef}}.legend{{display:flex;gap:.8rem;flex-wrap:wrap}}.legend button{{border:0;background:none;cursor:pointer;font:inherit}}.dot{{display:inline-block;width:.65rem;height:.65rem;border-radius:50%;margin-right:.35rem}}@media(max-width:600px){{main{{margin:1rem auto}}}}</style><main><h1>Ride simulation</h1><p id="summary"></p><section class="panel"><div class="legend" id="legend"></div><canvas id="plot" aria-label="Telemetry value by recorded time"></canvas></section><section class="panel"><table><thead><tr><th>Time (ms)</th><th>ERPM</th><th>Voltage (V)</th><th>Events and telemetry</th></tr></thead><tbody id="rows"></tbody></table></section></main><script>const report={data},current=Array.isArray(report)?report:report.current,baseline=Array.isArray(report)?[]:report.baseline;document.querySelector('#summary').textContent=Array.isArray(report)?`${{current.length}} recorded samples`:`${{report.same?'No output differences':'Output differences'}} across ${{current.length}} samples; ${{report.differences.length}} differ.`;const colors=['#00796f','#df8e32','#5967c7','#ca4b62','#548b36','#9654a6','#247eae'];const seriesMap=new Map();function addSeries(rows,prefix){{for(const sample of rows||[])for(const t of sample.telemetry||[]){{const name=t.name||('key '+t.key),id=prefix+name;if(!seriesMap.has(id))seriesMap.set(id,{{name:prefix?name+' (baseline)':name,color:colors[seriesMap.size%colors.length],points:[],baseline:!!prefix}});seriesMap.get(id).points.push({{time:sample.timestamp_ms,value:t.value}})}}}}addSeries(current,'');addSeries(baseline,'baseline:');const series=[...seriesMap.values()];const enabled=new Set(series);document.querySelector('#legend').innerHTML=series.map((s,i)=>`<button data-i="${{i}}"><i class="dot" style="background:${{s.color}}"></i>${{s.name}}</button>`).join('');document.querySelector('#legend').addEventListener('click',e=>{{const i=Number(e.target.closest('button')?.dataset.i);if(!Number.isInteger(i))return;enabled.has(series[i])?enabled.delete(series[i]):enabled.add(series[i]);draw()}});const canvas=document.querySelector('#plot'),ctx=canvas.getContext('2d');function draw(){{const r=devicePixelRatio||1;canvas.width=canvas.clientWidth*r;canvas.height=canvas.clientHeight*r;ctx.setTransform(r,0,0,r,0,0);const w=canvas.clientWidth,h=canvas.clientHeight,p=28,all=[...enabled].flatMap(s=>s.points),vals=all.map(p=>p.value).filter(Number.isFinite);if(!vals.length){{ctx.fillStyle='#52636d';ctx.fillText('No telemetry recorded',p,32);return}}const min=Math.min(...vals),max=Math.max(...vals),span=max-min||1,times=all.map(p=>p.time),t0=Math.min(...times),ts=Math.max(1,Math.max(...times)-t0);ctx.strokeStyle='#d9e1e5';ctx.beginPath();ctx.moveTo(p,p);ctx.lineTo(p,h-p);ctx.lineTo(w-p,h-p);ctx.stroke();for(const s of enabled){{ctx.strokeStyle=s.color;ctx.setLineDash(s.baseline?[5,4]:[]);ctx.lineWidth=2;ctx.beginPath();s.points.forEach((v,i)=>{{const x=p+(w-2*p)*(v.time-t0)/ts,y=h-p-(h-2*p)*(v.value-min)/span;i?ctx.lineTo(x,y):ctx.moveTo(x,y)}});ctx.stroke()}}ctx.setLineDash([]);for(const sample of current)if((sample.events||[]).length){{const x=p+(w-2*p)*(sample.timestamp_ms-t0)/ts;ctx.fillStyle='#bf3948';ctx.fillRect(x-2,p,4,7)}}}}draw();addEventListener('resize',draw);document.querySelector('#rows').innerHTML=current.map((s,i)=>{{const records=[...(s.events||[]).map(e=>`${{e.name||('event '+e.code)}}: ${{e.value}}`),...(s.telemetry||[]).map(t=>`${{t.name||('key '+t.key)}}: ${{t.value}}`)];const baselineText=(baseline[i]?.telemetry||[]).map(t=>`${{t.name||('key '+t.key)}}: ${{t.value}}`).join(', ');return `<tr><td>${{s.timestamp_ms}}</td><td>${{s.inputs.erpm??'—'}}</td><td>${{s.inputs.input_voltage??'—'}}</td><td>${{records.join('; ')}}${{baselineText?' | baseline: '+baselineText:''}}</td></tr>`}}).join('');</script></html>"#
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compare_requires_identical_inputs_and_reports_output_differences() {
        let samples = serde_json::json!([
            {"timestamp_ms": 0, "inputs": {"erpm": 100}, "events": [], "telemetry": [{"key": 1, "value": 2}]}
        ]);
        let mut baseline = samples.clone();
        baseline[0]["telemetry"][0]["value"] = json!(3);
        assert!(same_inputs(&samples, &baseline));
        let report = comparison_report(&samples, &baseline);
        assert_eq!(report["same"], false);
        assert_eq!(report["differences"].as_array().map(Vec::len), Some(1));
        assert!(report_html(&report).contains("<canvas"));
    }

    #[test]
    fn comparison_rejects_different_recorded_inputs() {
        let left = serde_json::json!([{"timestamp_ms": 0, "inputs": {"erpm": 1}}]);
        let right = serde_json::json!([{"timestamp_ms": 10, "inputs": {"erpm": 1}}]);
        assert!(!same_inputs(&left, &right));
    }

    #[test]
    fn comparison_rejects_different_rich_readings() {
        let left = serde_json::json!([{
            "timestamp_ms": 0,
            "inputs": {"erpm": 1},
            "readings": {"mosfet_temp_c": 55.0}
        }]);
        let right = serde_json::json!([{
            "timestamp_ms": 0,
            "inputs": {"erpm": 1},
            "readings": {"mosfet_temp_c": 75.0}
        }]);
        assert!(!same_inputs(&left, &right));
    }

    #[test]
    fn parses_valid_rich_readings_and_rejects_malformed_values() {
        let valid = br#"[{"timestamp_ms":0,"inputs":{"erpm":null,"input_voltage":null,"pitch_radians":null},"readings":{"mosfet_temp_c":55.0,"motor_current":null},"events":[],"telemetry":[]}]"#;
        assert!(parse_snapshots(valid).is_ok());

        let string_value = br#"[{"timestamp_ms":0,"inputs":{"erpm":null,"input_voltage":null,"pitch_radians":null},"readings":{"mosfet_temp_c":"hot"},"events":[],"telemetry":[]}]"#;
        let error = parse_snapshots(string_value).unwrap_err();
        assert!(error.contains("reading \"mosfet_temp_c\""));
        assert!(parse_snapshots(br#"[{"timestamp_ms":0,"inputs":{"erpm":null,"input_voltage":null,"pitch_radians":null},"readings":[],"events":[],"telemetry":[]}]"#).is_err());
        assert!(parse_snapshots(br#"[{"timestamp_ms":0,"inputs":{"erpm":null,"input_voltage":null,"pitch_radians":null},"readings":{"mosfet_temp_c":1e999},"events":[],"telemetry":[]}]"#).is_err());
    }

    #[test]
    fn rejects_plain_or_non_numeric_app_output() {
        assert!(parse_snapshots(b"ERPM: above\n").is_err());
        assert!(parse_snapshots(br#"[{"timestamp_ms":0,"inputs":{"erpm":"<script>","input_voltage":null,"pitch_radians":null},"events":[],"telemetry":[]}]"#).is_err());
    }

    #[test]
    fn parses_named_records_delta_and_renders_multiple_series_with_baseline() {
        let samples = br#"[{"timestamp_ms":0,"delta_ms":0,"inputs":{"erpm":1,"input_voltage":50,"pitch_radians":0},"events":[{"code":7,"name":"thermal warning","value":1}],"telemetry":[{"key":1,"name":"motor.erpm","value":2500},{"key":2,"name":"battery.voltage","value":50}]}]"#;
        let parsed = parse_snapshots(samples).expect("named simulator output parses");
        assert_eq!(parsed[0]["events"][0]["name"], "thermal warning");
        let html = report_html(&comparison_report(&parsed, &parsed));
        assert!(html.contains("motor.erpm"));
        assert!(html.contains("battery.voltage"));
        assert!(html.contains("thermal warning"));
        assert!(html.contains("baseline:"));
        assert!(html.contains("<canvas"));
        assert!(parse_snapshots(br#"[{"timestamp_ms":0,"delta_ms":-1,"inputs":{"erpm":null,"input_voltage":null,"pitch_radians":null},"events":[],"telemetry":[]}]"#).is_err());
        assert!(parse_snapshots(br#"[{"timestamp_ms":0,"inputs":{"erpm":null,"input_voltage":null,"pitch_radians":null},"events":[{"code":1,"name":3,"value":0}],"telemetry":[]}]"#).is_err());
    }
}
