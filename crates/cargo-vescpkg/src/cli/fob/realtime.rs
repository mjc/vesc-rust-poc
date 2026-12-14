use std::path::Path;
use std::process::ExitCode;
use std::time::Duration;

use crate::cli::FobLogArgs;
use crate::deploy;

pub(in crate::cli) fn run_fob_log(command: FobLogArgs) -> ExitCode {
    let target = match command.device.try_into_loopback_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("FOB log failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    let report = match deploy::run_fob_log_probe(
        target,
        usize::from(command.samples.get()),
        Duration::from_millis(u64::from(command.interval_ms.get())),
    ) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("FOB log failed: {error}");
            return ExitCode::from(1);
        }
    };

    let stdout = std::io::stdout();
    let mut stdout = std::io::BufWriter::new(stdout.lock());
    let version = report.firmware_version();
    if let Err(error) = write_fob_log_output(
        command.output.as_deref(),
        (version.major(), version.minor()),
        report.samples(),
        &mut stdout,
    ) {
        eprintln!("{error}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

fn write_fob_log_output(
    output_path: Option<&Path>,
    firmware_version: (i8, i8),
    samples: &[deploy::FobLogSample],
    stdout: &mut impl std::io::Write,
) -> Result<(), String> {
    use std::io::Write as _;

    if let Some(path) = output_path {
        let file = std::fs::File::create(path)
            .map_err(|error| format!("FOB log failed to create {}: {error}", path.display()))?;
        let mut output = std::io::BufWriter::new(file);
        write_fob_log_csv(&mut output, samples)
            .and_then(|()| output.flush())
            .map_err(|error| format!("FOB log failed to write {}: {error}", path.display()))?;

        let (major, minor) = firmware_version;
        writeln!(
            stdout,
            "FOB log: firmware={major}.{minor} samples={} output={}",
            samples.len(),
            path.display(),
        )
        .and_then(|()| stdout.flush())
        .map_err(|error| format!("FOB log failed to write stdout: {error}"))
    } else {
        write_fob_log_csv(stdout, samples)
            .and_then(|()| stdout.flush())
            .map_err(|error| format!("FOB log failed to write stdout: {error}"))
    }
}

fn write_fob_log_csv(
    output: &mut impl std::io::Write,
    samples: &[deploy::FobLogSample],
) -> std::io::Result<()> {
    use std::fmt::Write as _;

    writeln!(output, "host_elapsed_ms,response_len,response_hex")?;
    for sample in samples {
        let mut hex = String::with_capacity(sample.response().len() * 2);
        for byte in sample.response() {
            write!(hex, "{byte:02x}").expect("writing to a String cannot fail");
        }
        writeln!(
            output,
            "{},{},{}",
            sample.elapsed().as_millis(),
            sample.response().len(),
            hex,
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests;
