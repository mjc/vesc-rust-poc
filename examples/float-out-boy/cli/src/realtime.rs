//! Current Float Out Boy realtime command `31` capture.

use std::fmt;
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

/// Error returned when a device reply does not match Float Out Boy realtime command `31`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RealtimeReplyError {
    received_prefix: Vec<u8>,
}

impl RealtimeReplyError {
    /// Return the leading bytes received from the device.
    #[must_use]
    pub fn received_prefix(&self) -> &[u8] {
        &self.received_prefix
    }
}

impl fmt::Display for RealtimeReplyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "unsupported Float Out Boy realtime response (expected command 31, received {:02x?})",
            self.received_prefix
        )
    }
}

impl std::error::Error for RealtimeReplyError {}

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
pub fn capture<T>(
    target: T,
    sample_count: usize,
    interval: Duration,
) -> Result<Report, crate::FobError>
where
    T: Into<LoopbackTarget>,
{
    if sample_count == 0 {
        return Err(crate::FobError::invalid_input(
            "sample count must be greater than zero",
        ));
    }
    let mut session = open_vesc_session(target)?;
    let firmware = session.firmware_version()?;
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
    session.disconnect()?;
    Ok(Report { firmware, samples })
}

fn request_realtime(session: &mut VescSession) -> Result<Vec<u8>, crate::FobError> {
    match session.app_data_exchange_with(
        &REALTIME_REQUEST,
        REQUEST_TIMEOUT,
        classify_realtime_reply,
    ) {
        Ok(response) => Ok(response),
        Err(AppDataExchangeError::Client(error)) => Err(crate::FobError::Client(error)),
        Err(AppDataExchangeError::Rejected(error)) => Err(crate::FobError::RealtimeReply(error)),
    }
}

fn classify_realtime_reply(reply: &[u8]) -> AppDataReply<Vec<u8>, RealtimeReplyError> {
    if reply.starts_with(&REALTIME_REQUEST) {
        AppDataReply::Match(reply.to_vec())
    } else {
        AppDataReply::Reject(RealtimeReplyError {
            received_prefix: reply.get(..2).unwrap_or(reply).to_vec(),
        })
    }
}

/// Write realtime samples as CSV to stdout or the requested file.
///
/// # Errors
///
/// Returns an error when the destination cannot be written.
pub fn write_csv(output_path: Option<&Path>, report: &Report) -> Result<(), crate::FobError> {
    let mut output: Box<dyn Write> = if let Some(path) = output_path {
        Box::new(std::io::BufWriter::new(
            std::fs::File::create(path).map_err(|error| {
                crate::FobError::io(format!("failed to create {}", path.display()), error)
            })?,
        ))
    } else {
        Box::new(std::io::BufWriter::new(std::io::stdout().lock()))
    };
    writeln!(output, "host_elapsed_ms,response_len,response_hex")
        .map_err(|error| crate::FobError::io("failed to write CSV header", error))?;
    for sample in report.samples() {
        write!(
            output,
            "{},{},",
            sample.elapsed.as_millis(),
            sample.response.len()
        )
        .map_err(|error| crate::FobError::io("failed to write CSV sample", error))?;
        for byte in &sample.response {
            write!(output, "{byte:02x}")
                .map_err(|error| crate::FobError::io("failed to write CSV sample", error))?;
        }
        writeln!(output)
            .map_err(|error| crate::FobError::io("failed to write CSV sample", error))?;
    }
    output
        .flush()
        .map_err(|error| crate::FobError::io("failed to flush CSV", error))
}

#[cfg(test)]
mod tests {
    use super::{REALTIME_REQUEST, RealtimeReplyError, classify_realtime_reply};
    use vescpkg_client::AppDataReply;

    #[test]
    fn realtime_response_requires_package_and_command_before_acceptance() {
        assert_eq!(REALTIME_REQUEST, [101, 31]);
        assert!(matches!(
            classify_realtime_reply(&[101, 31, 4]),
            AppDataReply::Match(_)
        ));
        assert_eq!(
            classify_realtime_reply(&[101, 46]),
            AppDataReply::Reject(RealtimeReplyError {
                received_prefix: vec![101, 46],
            })
        );
        assert_eq!(
            classify_realtime_reply(&[101]),
            AppDataReply::Reject(RealtimeReplyError {
                received_prefix: vec![101],
            })
        );
    }
}
