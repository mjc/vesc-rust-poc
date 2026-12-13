use std::{
    path::Path,
    process::{Command, ExitCode},
};

use serde_json::{Value, json};

use super::SimulateArgs;

pub(super) fn run(args: SimulateArgs) -> ExitCode {
    match run_checked(&args) {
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

    let current = run_app(&manifest, args.package.as_deref(), &app_args)?;
    let current_value = parse_snapshots(&current)?;
    let report = if let Some(compare_manifest) = args.compare.as_ref() {
        let compare_manifest = compare_manifest.canonicalize().map_err(|error| {
            format!(
                "cannot resolve comparison manifest {}: {error}",
                compare_manifest.display()
            )
        })?;
        let baseline = run_app(&compare_manifest, args.package.as_deref(), &app_args)?;
        let baseline_value = parse_snapshots(&baseline)?;
        let inputs_match = same_inputs(&current_value, &baseline_value);
        if !inputs_match {
            return Err("comparison apps did not receive identical timestamped inputs".to_owned());
        }
        comparison_report(current_value, baseline_value)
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
            }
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
        })
}

fn comparison_report(current: Value, baseline: Value) -> Value {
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
        r#"<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Ride simulation</title><style>
body{{margin:0;background:#f2f5f7;color:#17242c;font:15px/1.5 system-ui,sans-serif}}main{{max-width:1100px;margin:2.5rem auto;padding:0 1.25rem}}h1{{font-size:1.8rem;margin:0}}p{{color:#52636d;margin:.4rem 0 1.25rem}}.panel{{background:#fff;border:1px solid #d9e1e5;border-radius:12px;padding:1rem;margin:1rem 0}}canvas{{width:100%;height:280px}}table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}}th,td{{padding:.6rem .7rem;text-align:left;border-bottom:1px solid #e8edef}}th{{color:#52636d;font-size:.8rem;text-transform:uppercase;letter-spacing:.04em}}.legend{{display:flex;gap:1rem;color:#52636d}}.dot{{display:inline-block;width:.65rem;height:.65rem;border-radius:50%;background:#00796f;margin-right:.35rem}}.baseline{{background:#df8e32}}@media(max-width:600px){{main{{margin:1.25rem auto}}th,td{{padding:.45rem .3rem}}}}
</style><main><h1>Ride simulation</h1><p id="summary"></p><section class="panel"><div class="legend"><span><i class="dot"></i>Current</span><span id="baseline-label"><i class="dot baseline"></i>Comparison</span></div><canvas id="plot" aria-label="Telemetry value by recorded time"></canvas></section><section class="panel"><table><thead><tr><th>Time (ms)</th><th>ERPM</th><th>Voltage (V)</th><th>Current telemetry</th><th>Comparison telemetry</th></tr></thead><tbody id="rows"></tbody></table></section></main><script>
const report={data};const current=Array.isArray(report)?report:report.current;const baseline=Array.isArray(report)?[]:report.baseline;document.querySelector('#baseline-label').hidden=!baseline.length;document.querySelector('#summary').textContent=Array.isArray(report)?`${{current.length}} recorded samples`:`${{report.same?'No output differences':'Output differences'}} across ${{current.length}} timestamped samples; ${{report.differences.length}} samples differ.`;const value=s=>s.telemetry?.[0]?.value??null;const canvas=document.querySelector('#plot'),ctx=canvas.getContext('2d');function draw(){{const ratio=devicePixelRatio||1;canvas.width=canvas.clientWidth*ratio;canvas.height=canvas.clientHeight*ratio;ctx.scale(ratio,ratio);const w=canvas.clientWidth,h=canvas.clientHeight,pad=28,series=[current.map(value),baseline.map(value)].filter(a=>a.length);const vals=series.flat().filter(Number.isFinite);if(!vals.length){{ctx.fillStyle='#52636d';ctx.fillText('No telemetry recorded',pad,32);return}}const min=Math.min(...vals),max=Math.max(...vals),span=max-min||1;ctx.strokeStyle='#d9e1e5';ctx.beginPath();ctx.moveTo(pad,pad);ctx.lineTo(pad,h-pad);ctx.lineTo(w-pad,h-pad);ctx.stroke();for(const [si,rows] of [current,baseline].entries()){{if(!rows.length)continue;ctx.strokeStyle=si?'#df8e32':'#00796f';ctx.lineWidth=2;ctx.beginPath();rows.forEach((row,i)=>{{const v=value(row);if(!Number.isFinite(v))return;const x=pad+(w-2*pad)*i/Math.max(rows.length-1,1),y=h-pad-(h-2*pad)*(v-min)/span;i?ctx.lineTo(x,y):ctx.moveTo(x,y)}});ctx.stroke()}}}}draw();addEventListener('resize',draw);document.querySelector('#rows').innerHTML=current.map((s,i)=>`<tr><td>${{s.timestamp_ms}}</td><td>${{s.inputs.erpm??'—'}}</td><td>${{s.inputs.input_voltage??'—'}}</td><td>${{JSON.stringify(s.telemetry??[])}}</td><td>${{JSON.stringify(baseline[i]?.telemetry??[])}}</td></tr>`).join('');
</script></html>"#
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
        let report = comparison_report(samples, baseline);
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
    fn rejects_plain_or_non_numeric_app_output() {
        assert!(parse_snapshots(b"ERPM: above\n").is_err());
        assert!(parse_snapshots(br#"[{"timestamp_ms":0,"inputs":{"erpm":"<script>","input_voltage":null,"pitch_radians":null},"events":[],"telemetry":[]}]"#).is_err());
    }
}
