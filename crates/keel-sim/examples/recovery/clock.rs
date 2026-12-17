//! Common-clock telemetry and admission-cause reconstruction for host recovery runs.
//!
//! Aligns base reference, individual pre-slew requested angles, combined post-slew angle,
//! pre- and post-filter feedback, net optional demand, directional headroom, allowed
//! current interval, granted optional current, final command, and measured motor current
//! alongside timestamps, validity flags, and per-channel sample ages.

use std::fmt;

/// Hard-cancellation trigger distinct from normal headroom shedding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CancellationCause {
    /// Optional demand opposed the feedback sign (opposing-torque guard).
    SignChange,
    /// Protection mode (duty/pushback/contact/fault) took ownership of the nose.
    ProtectionEntry,
    /// Sensor sample was marked stale/invalid on this tick.
    StaleMeasurement,
    /// Motor stall/dropout forced zero actuation.
    MotorStall,
}

impl fmt::Display for CancellationCause {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SignChange => f.write_str("sign_change"),
            Self::ProtectionEntry => f.write_str("protection_entry"),
            Self::StaleMeasurement => f.write_str("stale_measurement"),
            Self::MotorStall => f.write_str("motor_stall"),
        }
    }
}

/// Reconstructed disposition of optional current on one common-clock tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AdmissionDisposition {
    /// Full optional demand granted within directional headroom.
    FullGrant,
    /// Optional demand partially trimmed by directional headroom while feedback stayed intact.
    NormalShedding,
    /// Zero directional headroom remained (or feedback itself reached the allowed bound).
    HeadroomClipped,
    /// Optional demand was hard-cancelled due to an explicit safety/validity/sign boundary.
    HardCancellation(CancellationCause),
    /// Controller does not expose an optional-modifier decomposition (do not invent shares).
    Unobserved,
}

impl AdmissionDisposition {
    pub(crate) const fn is_cancelled_or_clipped(self) -> bool {
        match self {
            Self::HardCancellation(_) | Self::HeadroomClipped => true,
            Self::FullGrant | Self::NormalShedding | Self::Unobserved => false,
        }
    }
}

impl fmt::Display for AdmissionDisposition {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FullGrant => f.write_str("full_grant"),
            Self::NormalShedding => f.write_str("normal_shedding"),
            Self::HeadroomClipped => f.write_str("headroom_clipped"),
            Self::HardCancellation(cause) => write!(f, "hard_cancel:{cause}"),
            Self::Unobserved => f.write_str("unobserved"),
        }
    }
}

/// Controller-reported internal signals on the common clock.
///
/// Missing/unmodeled fields stay `None` rather than fabricating a modifier share.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ControllerTelemetry {
    pub(crate) base_reference_deg: f64,
    pub(crate) requested_load_deg: Option<f64>,
    pub(crate) requested_brake_deg: Option<f64>,
    pub(crate) requested_turn_deg: Option<f64>,
    pub(crate) combined_slew_angle_deg: Option<f64>,
    pub(crate) feedback_raw_a: Option<f64>,
    pub(crate) feedback_filtered_a: Option<f64>,
    pub(crate) net_optional_demand_a: Option<f64>,
    pub(crate) directional_headroom_a: Option<f64>,
    pub(crate) granted_optional_a: Option<f64>,
    pub(crate) observer_residual_mps2: Option<f64>,
    pub(crate) launch_guard_active: Option<bool>,
    pub(crate) disposition: AdmissionDisposition,
}

impl ControllerTelemetry {
    pub(crate) const fn unobserved(base_reference_deg: f64) -> Self {
        Self {
            base_reference_deg,
            requested_load_deg: None,
            requested_brake_deg: None,
            requested_turn_deg: None,
            combined_slew_angle_deg: None,
            feedback_raw_a: None,
            feedback_filtered_a: None,
            net_optional_demand_a: None,
            directional_headroom_a: None,
            granted_optional_a: None,
            observer_residual_mps2: None,
            launch_guard_active: None,
            disposition: AdmissionDisposition::Unobserved,
        }
    }
}

/// Complete decision returned by a controller on one tick.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ControlDecision {
    pub(crate) command_a: f64,
    pub(crate) telemetry: ControllerTelemetry,
}

/// Full common-clock row aligning controller internal requests, admission, and plant motion.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CommonClockRow {
    pub(crate) tick: u32,
    pub(crate) time_ms: f64,
    pub(crate) dt_s: f64,
    pub(crate) sample_valid: bool,
    pub(crate) protection_active: bool,
    pub(crate) imu_age_ms: f64,
    pub(crate) encoder_age_ms: f64,
    pub(crate) current_age_ms: f64,
    pub(crate) base_reference_deg: f64,
    pub(crate) requested_load_deg: Option<f64>,
    pub(crate) requested_brake_deg: Option<f64>,
    pub(crate) requested_turn_deg: Option<f64>,
    pub(crate) combined_slew_angle_deg: Option<f64>,
    pub(crate) measured_pitch_deg: f64,
    pub(crate) measured_rate_deg_s: f64,
    pub(crate) feedback_raw_a: Option<f64>,
    pub(crate) feedback_filtered_a: Option<f64>,
    pub(crate) net_optional_demand_a: Option<f64>,
    pub(crate) directional_headroom_a: Option<f64>,
    pub(crate) allowed_min_a: f64,
    pub(crate) allowed_max_a: f64,
    pub(crate) granted_optional_a: Option<f64>,
    pub(crate) final_command_a: f64,
    pub(crate) measured_iq_a: f64,
    pub(crate) observer_residual_mps2: Option<f64>,
    pub(crate) launch_guard_active: Option<bool>,
    pub(crate) disposition: AdmissionDisposition,
}

pub(crate) const COMMON_CLOCK_HEADER: &str = "controller,tick,time_ms,dt_s,sample_valid,protection_active,imu_age_ms,encoder_age_ms,current_age_ms,base_reference_deg,requested_load_deg,requested_brake_deg,requested_turn_deg,combined_slew_angle_deg,measured_pitch_deg,measured_rate_deg_s,feedback_raw_a,feedback_filtered_a,net_optional_demand_a,directional_headroom_a,allowed_min_a,allowed_max_a,granted_optional_a,final_command_a,measured_iq_a,observer_residual_mps2,launch_guard_active,disposition,reconstructed_disposition";

fn fmt_opt_f64(value: Option<f64>) -> String {
    value.map_or_else(String::new, |v| format!("{v:.4}"))
}

fn fmt_opt_bool(value: Option<bool>) -> &'static str {
    match value {
        Some(true) => "true",
        Some(false) => "false",
        None => "",
    }
}

pub(crate) fn format_common_clock_row(controller: &str, row: &CommonClockRow) -> String {
    let reconstructed = reconstruct_disposition(row);
    format!(
        "{controller},{},{:.3},{:.5},{},{},{:.2},{:.2},{:.2},{:.4},{},{},{},{},{:.4},{:.4},{},{},{},{},{:.4},{:.4},{},{:.4},{:.4},{},{},{},{reconstructed}",
        row.tick,
        row.time_ms,
        row.dt_s,
        row.sample_valid,
        row.protection_active,
        row.imu_age_ms,
        row.encoder_age_ms,
        row.current_age_ms,
        row.base_reference_deg,
        fmt_opt_f64(row.requested_load_deg),
        fmt_opt_f64(row.requested_brake_deg),
        fmt_opt_f64(row.requested_turn_deg),
        fmt_opt_f64(row.combined_slew_angle_deg),
        row.measured_pitch_deg,
        row.measured_rate_deg_s,
        fmt_opt_f64(row.feedback_raw_a),
        fmt_opt_f64(row.feedback_filtered_a),
        fmt_opt_f64(row.net_optional_demand_a),
        fmt_opt_f64(row.directional_headroom_a),
        row.allowed_min_a,
        row.allowed_max_a,
        fmt_opt_f64(row.granted_optional_a),
        row.final_command_a,
        row.measured_iq_a,
        fmt_opt_f64(row.observer_residual_mps2),
        fmt_opt_bool(row.launch_guard_active),
        row.disposition,
    )
}

/// Reconstruct admission disposition independently from common-clock observables
/// without inventing per-modifier shares.
pub(crate) fn reconstruct_disposition(row: &CommonClockRow) -> AdmissionDisposition {
    let (Some(demand), Some(granted), Some(headroom), Some(fb)) = (
        row.net_optional_demand_a,
        row.granted_optional_a,
        row.directional_headroom_a,
        row.feedback_filtered_a,
    ) else {
        return AdmissionDisposition::Unobserved;
    };
    if !row.sample_valid {
        return AdmissionDisposition::HardCancellation(CancellationCause::StaleMeasurement);
    }
    if row.protection_active {
        return AdmissionDisposition::HardCancellation(CancellationCause::ProtectionEntry);
    }
    if row.disposition == AdmissionDisposition::HardCancellation(CancellationCause::MotorStall) {
        return AdmissionDisposition::HardCancellation(CancellationCause::MotorStall);
    }
    // Opposing-torque sign change: demand opposes nonzero feedback while granted is zeroed.
    if demand.abs() > 1e-4 && fb.abs() > 1e-2 && demand * fb < 0.0 && granted.abs() <= 1e-4 {
        return AdmissionDisposition::HardCancellation(CancellationCause::SignChange);
    }
    if demand.abs() <= 1e-4 {
        return AdmissionDisposition::FullGrant;
    }
    if headroom <= 1e-4 {
        return AdmissionDisposition::HeadroomClipped;
    }
    if (granted - demand).abs() > 1e-3 {
        return AdmissionDisposition::NormalShedding;
    }
    AdmissionDisposition::FullGrant
}
