use std::time::{Duration, Instant};

use float_out_boy_protocol::trail_telemetry::{
    TrailContactTelemetryV1, TrailSessionInfoV1, encode_trail_contact_telemetry_request,
};

use super::super::{DeployError, probes::CUSTOM_APP_DATA_RESPONSE_TIMEOUT};
use super::session::read_trail_session_preflight;
use crate::loopback::LoopbackTarget;
use crate::package_install::PackageInstallError;
use crate::package_transport::{BtlePackageInstallTransport, FirmwareVersion};

/// One decoded command `48` contact telemetry sample with its host capture timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FobContactLogSample {
    elapsed: Duration,
    telemetry: TrailContactTelemetryV1,
}

impl FobContactLogSample {
    /// Construct one decoded contact telemetry sample entry.
    #[must_use]
    pub const fn new(elapsed: Duration, telemetry: TrailContactTelemetryV1) -> Self {
        Self { elapsed, telemetry }
    }

    /// Host elapsed time since the logging session opened.
    #[must_use]
    pub const fn elapsed(&self) -> Duration {
        self.elapsed
    }

    /// Decoded command `48` contact telemetry payload.
    #[must_use]
    pub const fn telemetry(&self) -> TrailContactTelemetryV1 {
        self.telemetry
    }
}

/// Complete command `48` contact telemetry logging capture with firmware and session metadata.
#[derive(Debug, Clone, PartialEq)]
pub struct FobContactLogReport {
    firmware_version: FirmwareVersion,
    session_info: TrailSessionInfoV1,
    samples: Vec<FobContactLogSample>,
}

impl FobContactLogReport {
    /// Construct a contact log report from decoded session metadata and samples.
    #[must_use]
    pub fn new(
        firmware_version: FirmwareVersion,
        session_info: TrailSessionInfoV1,
        samples: Vec<FobContactLogSample>,
    ) -> Self {
        Self {
            firmware_version,
            session_info,
            samples,
        }
    }

    /// Firmware identity captured during preflight.
    #[must_use]
    pub const fn firmware_version(&self) -> FirmwareVersion {
        self.firmware_version
    }

    /// Active Trail Feel session metadata captured before polling samples.
    #[must_use]
    pub const fn session_info(&self) -> TrailSessionInfoV1 {
        self.session_info
    }

    /// Captured decoded command `48` contact telemetry frames in acquisition order.
    #[must_use]
    pub fn samples(&self) -> &[FobContactLogSample] {
        &self.samples
    }
}

/// Outcome metadata returned by [`run_fob_contact_log_stream`], including mid-stream interruption state.
#[derive(Debug, Clone, PartialEq)]
pub struct FobContactLogStreamOutcome {
    /// Firmware identity captured during preflight.
    pub firmware_version: FirmwareVersion,
    /// Active Trail Feel session metadata captured before polling samples.
    pub session_info: TrailSessionInfoV1,
    /// Number of decoded command `48` samples delivered to callbacks before completion or interruption.
    pub polls_captured: usize,
    /// Transport or decode failure that interrupted polling after at least one sample was delivered.
    pub interrupted_by: Option<DeployError>,
}

fn poll_fob_contact_telemetry(
    transport: &BtlePackageInstallTransport,
    request: &[u8; 2],
) -> Result<TrailContactTelemetryV1, DeployError> {
    let response = transport
        .custom_app_data(request, CUSTOM_APP_DATA_RESPONSE_TIMEOUT)
        .map_err(DeployError::Transport)?;
    TrailContactTelemetryV1::decode_response(&response).map_err(|error| {
        DeployError::Transport(PackageInstallError::Device(format!(
            "invalid TrailContactTelemetry response: {error}"
        )))
    })
}

fn format_first_cmd48_failure(error: DeployError) -> DeployError {
    DeployError::Transport(PackageInstallError::Device(format!(
        "installed Float Out Boy package responded to TrailSessionInfo (command 46) but did not respond to command 48 (TrailContactTelemetry); deploy updated Float Out Boy firmware with `cargo xtask deploy` ({error})"
    )))
}

fn run_fob_contact_log_stream_with(
    sample_count: usize,
    interval: Duration,
    mut read_preflight: impl FnMut() -> Result<(FirmwareVersion, TrailSessionInfoV1), DeployError>,
    mut poll_telemetry: impl FnMut() -> Result<TrailContactTelemetryV1, DeployError>,
    mut sleep_interval: impl FnMut(Duration),
    mut on_start: impl FnMut(
        FirmwareVersion,
        TrailSessionInfoV1,
        &FobContactLogSample,
    ) -> Result<(), DeployError>,
    mut on_sample: impl FnMut(&FobContactLogSample) -> Result<(), DeployError>,
) -> Result<FobContactLogStreamOutcome, DeployError> {
    let (firmware_version, session_info) = read_preflight()?;
    if sample_count == 0 {
        return Ok(FobContactLogStreamOutcome {
            firmware_version,
            session_info,
            polls_captured: 0,
            interrupted_by: None,
        });
    }

    let started = Instant::now();
    let first_telemetry = poll_telemetry().map_err(format_first_cmd48_failure)?;
    let first_sample = FobContactLogSample::new(started.elapsed(), first_telemetry);
    on_start(firmware_version, session_info, &first_sample)?;

    let mut polls_captured = 1_usize;
    let mut interrupted_by = None;
    for _ in 1..sample_count {
        sleep_interval(interval);
        match poll_telemetry() {
            Ok(telemetry) => {
                let sample = FobContactLogSample::new(started.elapsed(), telemetry);
                on_sample(&sample)?;
                polls_captured += 1;
            }
            Err(error) => {
                interrupted_by = Some(error);
                break;
            }
        }
    }

    Ok(FobContactLogStreamOutcome {
        firmware_version,
        session_info,
        polls_captured,
        interrupted_by,
    })
}

/// Opens one transport session, reads `TrailSessionInfo`, and streams command `48` contact telemetry frames.
///
/// Sample `0` is polled before `on_start` runs so a package that answers `TrailSessionInfo`
/// (command `46`) without responding to command `48` fails cleanly before any output CSV is
/// created. After at least one sample has been delivered, a transport or decode error on a
/// subsequent poll ends streaming cleanly and returns `interrupted_by: Some(error)` while
/// preserving earlier samples.
///
/// # Errors
///
/// Returns an error when transport open, firmware/`TrailSessionInfo` preflight, the first command
/// `48` poll, or a host callback fails.
pub fn run_fob_contact_log_stream(
    target: LoopbackTarget,
    sample_count: usize,
    interval: Duration,
    on_start: impl FnMut(
        FirmwareVersion,
        TrailSessionInfoV1,
        &FobContactLogSample,
    ) -> Result<(), DeployError>,
    on_sample: impl FnMut(&FobContactLogSample) -> Result<(), DeployError>,
) -> Result<FobContactLogStreamOutcome, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let request = encode_trail_contact_telemetry_request();
    let result = run_fob_contact_log_stream_with(
        sample_count,
        interval,
        || read_trail_session_preflight(&transport),
        || poll_fob_contact_telemetry(&transport, &request),
        std::thread::sleep,
        on_start,
        on_sample,
    );
    transport.close();
    result
}

/// Opens one transport session, reads `TrailSessionInfo`, and polls command `48` contact telemetry frames.
///
/// # Errors
///
/// Returns an error when transport open, firmware preflight, or response decoding fails.
pub fn run_fob_contact_log_probe(
    target: LoopbackTarget,
    sample_count: usize,
    interval: Duration,
) -> Result<FobContactLogReport, DeployError> {
    let samples = std::cell::RefCell::new(Vec::with_capacity(sample_count));
    let outcome = run_fob_contact_log_stream(
        target,
        sample_count,
        interval,
        |_fw, _info, first_sample| {
            samples.borrow_mut().push(*first_sample);
            Ok(())
        },
        |sample| {
            samples.borrow_mut().push(*sample);
            Ok(())
        },
    )?;
    if let Some(error) = outcome.interrupted_by {
        return Err(error);
    }
    Ok(FobContactLogReport {
        firmware_version: outcome.firmware_version,
        session_info: outcome.session_info,
        samples: samples.into_inner(),
    })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    #[test]
    fn fob_contact_log_stream_checks_cmd48_before_start_and_preserves_mid_stream_samples() {
        use float_out_boy_protocol::trail::{TorqueConstant, TrailConfigV1, WheelRadius};
        use float_out_boy_protocol::trail_telemetry::{
            TrailContactTelemetryV1, TrailSessionInfoV1,
        };

        let fw = crate::package_transport::FirmwareVersion::new(7, 0);
        let info = TrailSessionInfoV1::from_resolved_config(
            &TrailConfigV1::DEFAULT,
            WheelRadius::DEFAULT,
            TorqueConstant::DEFAULT,
        );

        // 1. cmd 46 succeeds, sample 0 (cmd 48) fails -> error mentions cmd 48 and deploy; on_start never runs.
        let mut started_called = false;
        let preflight_err = super::run_fob_contact_log_stream_with(
            3,
            Duration::from_millis(100),
            || Ok((fw, info)),
            || {
                Err(super::DeployError::Transport(
                    crate::package_install::PackageInstallError::Device("timed out".to_owned()),
                ))
            },
            |_| {},
            |_fw, _info, _sample| {
                started_called = true;
                Ok(())
            },
            |_sample| Ok(()),
        )
        .expect_err("first cmd 48 failure should return preflight error");
        assert!(!started_called);
        let msg = preflight_err.to_string();
        assert!(msg.contains("command 48"), "unexpected error: {msg}");
        assert!(
            msg.contains("cargo xtask deploy"),
            "unexpected error: {msg}"
        );

        // 2. Sample 0 + 1 succeed, sample 2 fails -> returns Ok with interrupted_by and 2 captured samples.
        let mut poll_idx = 0_usize;
        let captured = std::cell::RefCell::new(Vec::new());
        let outcome = super::run_fob_contact_log_stream_with(
            4,
            Duration::from_millis(50),
            || Ok((fw, info)),
            || {
                let idx = poll_idx;
                poll_idx += 1;
                if idx < 2 {
                    Ok(TrailContactTelemetryV1 {
                        device_time_us: u64::try_from(idx).unwrap_or(0) * 100_000,
                        interval_sample_count: 50,
                        ..TrailContactTelemetryV1::DEFAULT
                    })
                } else {
                    Err(super::DeployError::Transport(
                        crate::package_install::PackageInstallError::Device(
                            "link dropped".to_owned(),
                        ),
                    ))
                }
            },
            |_| {},
            |got_fw, got_info, first| {
                assert_eq!(got_fw, fw);
                assert_eq!(got_info, info);
                captured.borrow_mut().push(*first);
                Ok(())
            },
            |sample| {
                captured.borrow_mut().push(*sample);
                Ok(())
            },
        )
        .expect("mid-stream failure should return partial outcome");
        assert_eq!(outcome.firmware_version, fw);
        assert_eq!(outcome.session_info, info);
        assert_eq!(outcome.polls_captured, 2);
        assert!(outcome.interrupted_by.is_some());
        assert_eq!(captured.borrow().len(), 2);

        // 3. Happy path delivers all samples and interrupted_by is None.
        let mut happy_idx = 0_usize;
        let happy_samples = std::cell::RefCell::new(Vec::new());
        let happy = super::run_fob_contact_log_stream_with(
            3,
            Duration::from_millis(10),
            || Ok((fw, info)),
            || {
                let idx = happy_idx;
                happy_idx += 1;
                Ok(TrailContactTelemetryV1 {
                    device_time_us: u64::try_from(idx).unwrap_or(0) * 10_000,
                    interval_sample_count: 5,
                    ..TrailContactTelemetryV1::DEFAULT
                })
            },
            |_| {},
            |_fw, _info, first| {
                happy_samples.borrow_mut().push(*first);
                Ok(())
            },
            |sample| {
                happy_samples.borrow_mut().push(*sample);
                Ok(())
            },
        )
        .expect("happy stream");
        assert_eq!(happy.polls_captured, 3);
        assert!(happy.interrupted_by.is_none());
        assert_eq!(happy_samples.borrow().len(), 3);
    }
}
