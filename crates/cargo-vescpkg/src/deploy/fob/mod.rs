mod config;
mod contact_log;
mod realtime;
mod recorder;
mod session;
mod telemetry;

pub use config::{
    TrailConfigReadReport, TrailConfigUpdateReport, run_fob_trail_config_get,
    run_fob_trail_config_update,
};
/// Compatibility alias for the Trail Feel configuration read report.
pub type FobTrailConfigProbeReport = TrailConfigReadReport;
pub use contact_log::{
    FobContactLogReport, FobContactLogSample, FobContactLogStreamOutcome,
    run_fob_contact_log_probe, run_fob_contact_log_stream,
};
pub use realtime::{FobLogReport, FobLogSample, run_fob_log_probe};
pub use recorder::{
    ContactDumpAction, FobContactDumpReport, FobTrailDumpReport, TrailDumpAction,
    decode_trail_contact_data_page, decode_trail_tuning_data_page, run_fob_contact_dump_probe,
    run_fob_trail_dump_probe,
};
pub use telemetry::{FobTrailLogReport, FobTrailLogSample, run_fob_trail_log_probe};
