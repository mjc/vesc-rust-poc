//! Install a package and run BLE loopback on the same open session.

mod control_loop;
mod fob;
mod probes;
mod qml;

use crate::loopback::LoopbackTransportError;
use crate::package_install::PackageInstallError;

pub use control_loop::{
    ControlLoopProbeError, ControlLoopProbeReport, ControlLoopTimingStats, run_control_loop_probe,
};
pub use fob::{
    ContactDumpAction, FobContactDumpReport, FobContactLogReport, FobContactLogSample,
    FobContactLogStreamOutcome, FobLogReport, FobLogSample, FobTrailConfigProbeReport,
    FobTrailDumpReport, FobTrailLogReport, FobTrailLogSample, TrailConfigReadReport,
    TrailConfigUpdateReport, TrailDumpAction, decode_trail_contact_data_page,
    decode_trail_tuning_data_page, run_fob_contact_dump_probe, run_fob_contact_log_probe,
    run_fob_contact_log_stream, run_fob_log_probe, run_fob_trail_config_get,
    run_fob_trail_config_update, run_fob_trail_dump_probe, run_fob_trail_log_probe,
};
pub use probes::{
    CustomAppDataProbeReport, FirmwareValuesProbeReport, run_custom_app_data_probe,
    run_custom_config_probe, run_firmware_imu_probe, run_firmware_values_probe,
    run_lisp_stats_probe, run_loopback_probe,
};
pub use qml::{QmlAppPayload, QmlReadProbeReport, extract_qml_tab_title, run_qml_read_probe};

/// Errors returned by the loopback probe.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeployError {
    /// Installing or erasing the package over the transport failed.
    Transport(PackageInstallError),
    /// The post-deploy loopback smoke test failed.
    Loopback(LoopbackTransportError),
    /// The installed control-loop package probe failed.
    ControlLoop(ControlLoopProbeError),
}

impl std::fmt::Display for DeployError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Transport(error) => write!(f, "package install failed: {error}"),
            Self::Loopback(error) => write!(f, "loopback failed: {error}"),
            Self::ControlLoop(error) => write!(f, "control-loop probe failed: {error}"),
        }
    }
}

impl std::error::Error for DeployError {}
