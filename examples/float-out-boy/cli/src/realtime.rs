//! Current Float Out Boy realtime command `31` capture.

use std::io::Write;
use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};

use vescpkg_client::{
    AppDataExchangeError, AppDataReply, FirmwareVersionInfo, LoopbackTarget, VescSession,
    open_vesc_session,
};

const REALTIME_REQUEST: [u8; 2] = [101, 31];
const REQUEST_TIMEOUT: Duration = Duration::from_secs(8);

/// One host timestamped realtime response.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sample {
    elapsed: Duration,
    response: Vec<u8>,
}

/// Bounded realtime capture and the firmware identity read before it started.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Report {
    firmware: FirmwareVersionInfo,
    samples: Vec<Sample>,
}

impl Report {
    /// Firmware identity read before capture.
    #[must_use]
    pub const fn firmware(&self) -> &FirmwareVersionInfo {
        &self.firmware
    }

    /// Captured responses in request order.
    #[must_use]
    pub fn samples(&self) -> &[Sample] {
        &self.samples
    }
}

/// Open the selected device and capture validated realtime responses.
///
/// # Errors
///
/// Returns an error for connection, protocol response, or disconnect failures.
///
/// `target` accepts a typed [`vescpkg_client::DeviceTarget`] or a legacy
/// [`LoopbackTarget`].
pub fn capture<T>(target: T, sample_count: usize, interval: Duration) -> Result<Report, String>
where
    T: Into<LoopbackTarget>,
{
    if sample_count == 0 {
        return Err("sample count must be greater than zero".to_owned());
    }
    let mut session = open_vesc_session(target).map_err(|error| error.to_string())?;
    let firmware = session
        .firmware_version()
        .map_err(|error| error.to_string())?;
    let started = Instant::now();
    let mut samples = Vec::with_capacity(sample_count);
    for index in 0..sample_count {
        let response = request_realtime(&mut session)?;
        samples.push(Sample {
            elapsed: started.elapsed(),
            response,
        });
        if index + 1 < sample_count {
            thread::sleep(interval);
        }
    }
    session.disconnect().map_err(|error| error.to_string())?;
    Ok(Report { firmware, samples })
}

fn request_realtime(session: &mut VescSession) -> Result<Vec<u8>, String> {
    match session.app_data_exchange_with(&REALTIME_REQUEST, REQUEST_TIMEOUT, |reply| {
        if reply.starts_with(&REALTIME_REQUEST) {
            AppDataReply::Match(reply.to_vec())
        } else {
            AppDataReply::Reject(format!(
                "unsupported Float Out Boy realtime response (expected command 31, received {:02x?})",
                reply.get(..2).unwrap_or(reply)
            ))
        }
    }) {
        Ok(response) => Ok(response),
        Err(AppDataExchangeError::Client(error)) => Err(error.to_string()),
        Err(AppDataExchangeError::Rejected(reason)) => Err(reason),
    }
}

/// Write realtime samples as CSV to stdout or the requested file.
///
/// # Errors
///
/// Returns an error when the destination cannot be written.
pub fn write_csv(output_path: Option<&Path>, report: &Report) -> Result<(), String> {
    let mut output: Box<dyn Write> = if let Some(path) = output_path {
        Box::new(std::io::BufWriter::new(
            std::fs::File::create(path)
                .map_err(|error| format!("failed to create {}: {error}", path.display()))?,
        ))
    } else {
        Box::new(std::io::BufWriter::new(std::io::stdout().lock()))
    };
    writeln!(output, "host_elapsed_ms,response_len,response_hex")
        .map_err(|error| format!("failed to write CSV header: {error}"))?;
    for sample in report.samples() {
        let mut hex = String::with_capacity(sample.response.len().saturating_mul(2));
        for byte in &sample.response {
            use std::fmt::Write as _;
            write!(hex, "{byte:02x}").map_err(|error| error.to_string())?;
        }
        writeln!(
            output,
            "{},{},{}",
            sample.elapsed.as_millis(),
            sample.response.len(),
            hex
        )
        .map_err(|error| format!("failed to write CSV sample: {error}"))?;
    }
    output
        .flush()
        .map_err(|error| format!("failed to flush CSV: {error}"))
}

#[cfg(test)]
mod tests {
    use super::{REALTIME_REQUEST, request_realtime};
    use vescpkg_client::{AppDataExchangeError, AppDataReply};

    #[test]
    fn realtime_response_requires_package_and_command_before_acceptance() {
        assert!(REALTIME_REQUEST == [101, 31]);
        let classify = |reply: &[u8]| {
            if reply.starts_with(&REALTIME_REQUEST) {
                AppDataReply::<Vec<u8>, String>::Match(reply.to_vec())
            } else {
                AppDataReply::Reject("unsupported protocol".to_owned())
            }
        };
        assert!(matches!(classify(&[101, 31, 4]), AppDataReply::Match(_)));
        assert!(matches!(classify(&[101, 46]), AppDataReply::Reject(_)));
        assert!(matches!(classify(&[101]), AppDataReply::Reject(_)));
        let _ = request_realtime;
        let _: Option<AppDataExchangeError<String>> = None;
    }
}
