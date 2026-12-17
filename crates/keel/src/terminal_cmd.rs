#![forbid(unsafe_code)]
//! Allocation-free terminal reporting for Keel Balance.

use core::ffi::CStr;
use vescpkg_rs::{
    Current, FirmwareFaultWireCode, FirmwareLog, Resistance, StatefulCallbackContext,
    StatefulTerminalHandler, TerminalArgs, VescSeconds, Voltage,
};

const USAGE: &[u8] = b"keel [status|config|plot on|plot off]";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Command {
    Status,
    Config,
    Plot(PlotAction),
    Usage,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PlotAction {
    Query,
    Enable,
    Disable,
}

fn parse_command(arg: Option<&CStr>, subarg: Option<&CStr>, third: Option<&CStr>) -> Command {
    let (arg, subarg, third) = match (arg.map(CStr::to_bytes), subarg.map(CStr::to_bytes)) {
        (Some(b"keel"), subarg) => (subarg, third.map(CStr::to_bytes), None),
        (arg, subarg) => (arg, subarg, third.map(CStr::to_bytes)),
    };
    match (arg, subarg, third) {
        (None, _, _) | (Some(b"status"), None, None) => Command::Status,
        (Some(b"config"), None, None) => Command::Config,
        (Some(b"plot"), None, None) => Command::Plot(PlotAction::Query),
        (Some(b"plot"), Some(b"on"), None) => Command::Plot(PlotAction::Enable),
        (Some(b"plot"), Some(b"off"), None) => Command::Plot(PlotAction::Disable),
        _ => Command::Usage,
    }
}

pub(crate) struct KeelTerminal;

#[derive(Clone, Copy)]
struct Status {
    control: super::ControlState,
    count: u32,
    observed_hz: u32,
    active_fault_code: FirmwareFaultWireCode,
    fault_events: u32,
    persistence: super::ConfigPersistenceStatus,
    config_revision: u32,
    saved_config_revision: Option<u32>,
    max_work: VescSeconds,
    max_callback: VescSeconds,
    last_limit: Option<keel_core::lifecycle::RollingLimit>,
    assist_limit: Option<keel_core::lifecycle::RollingLimit>,
}

#[derive(Clone, Copy)]
struct ConfigSnapshot {
    board: keel_core::ride::BoardParams,
    resistance: Resistance,
    drive: Current,
    brake: Current,
    discharge: Current,
    charge: Current,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

impl StatefulTerminalHandler for KeelTerminal {
    type State = super::Session;

    fn run(ctx: &mut StatefulCallbackContext<'_, Self::State>, mut args: TerminalArgs<'_>) {
        let arg = args.next();
        let subarg = args.next();
        let third = args.next();
        let mut log = FirmwareLog::<320>::new();
        match parse_command(arg, subarg, third) {
            Command::Status => {
                let snapshot = ctx.with_state(|s| Status {
                    control: s.control,
                    count: s.sample_count(),
                    observed_hz: s.observed_hz,
                    active_fault_code: s.active_fault_code,
                    fault_events: s.fault_events,
                    persistence: s.config_persistence_status(),
                    config_revision: s.config_revision,
                    saved_config_revision: s.saved_config_revision,
                    max_work: s.max_work,
                    max_callback: s.timing.max_callback,
                    last_limit: s.last_limit,
                    assist_limit: s.reading().and_then(|reading| reading.assistance_limit()),
                });
                let fw = ctx.firmware();
                let telemetry = fw.telemetry();
                let fault_desc =
                    telemetry.firmware_fault_description_for(snapshot.active_fault_code);
                let abi_rev = fw
                    .capabilities()
                    .revision()
                    .minimum_slot_count()
                    .and_then(|count| u32::try_from(count).ok());
                format_status_line(&mut log, snapshot, fault_desc, abi_rev);
            }
            Command::Config => {
                let snapshot = ctx.with_state(|s| ConfigSnapshot {
                    board: s.settings.board(),
                    resistance: s.settings.resistance(),
                    drive: s.settings.drive_current(),
                    brake: s.settings.brake_current(),
                    discharge: s.settings.discharge_current(),
                    charge: s.settings.charge_current(),
                    min_voltage: s.settings.min_voltage(),
                    max_voltage: s.settings.max_voltage(),
                });
                format_config_line(&mut log, snapshot);
            }
            Command::Plot(action) => {
                let enabled = match action {
                    PlotAction::Enable => {
                        let enabled = true;
                        ctx.with_state_mut(|s| s.plot_enabled = enabled);
                        enabled
                    }
                    PlotAction::Disable => {
                        let enabled = false;
                        ctx.with_state_mut(|s| s.plot_enabled = enabled);
                        enabled
                    }
                    PlotAction::Query => ctx.with_state(|s| s.plot_enabled),
                };
                format_plot_line(&mut log, enabled);
            }
            Command::Usage => log.write_bytes(USAGE),
        }
        ctx.with_effects(|effects| {
            let _ = log.flush(effects);
        });
    }
}

fn format_plot_line<const N: usize>(log: &mut FirmwareLog<N>, enabled: bool) {
    log.write_bytes(b"keel plot: ");
    log.write_bytes(if enabled { b"on" } else { b"off" });
}

fn bool_byte(value: bool) -> u8 {
    u8::from(value)
}

fn write_fixed<const N: usize>(log: &mut FirmwareLog<N>, value: f32) {
    if !value.is_finite() {
        log.write_bytes(b"?");
        return;
    }
    let scaled = vesc_protocol::buffer::saturating_trunc_f32_to_u32(value.abs() * 1000.0 + 0.5);
    if value.is_sign_negative() {
        log.write_bytes(b"-");
    }
    let (whole, fractional) = (scaled / 1000, scaled % 1000);
    log.write_u32(whole);
    log.write_bytes(b".");
    if fractional < 100 {
        log.write_bytes(b"0");
    }
    if fractional < 10 {
        log.write_bytes(b"0");
    }
    log.write_u32(fractional);
}

fn format_status_line<const N: usize>(
    log: &mut FirmwareLog<N>,
    s: Status,
    fault_desc: Option<&str>,
    abi_rev: Option<u32>,
) {
    log.write_bytes(b"mode=");
    log.write_bytes(match s.control.mode() {
        None => b"disarmed",
        Some(super::ArmedMode::Handtest) => b"handtest",
        Some(super::ArmedMode::Ride) => b"ride",
    });
    log.write_bytes(b" stage=");
    log.write_u8_decimal(s.control.stage());
    log.write_bytes(b" armed=");
    log.write_u8_decimal(bool_byte(s.control.mode().is_some()));
    log.write_bytes(b" driving=");
    log.write_u8_decimal(bool_byte(s.control.command().is_some()));
    log.write_bytes(b" count=");
    log.write_u32(s.count);
    log.write_bytes(b" observed_hz=");
    log.write_u32(s.observed_hz);
    log.write_bytes(b" active_fault_code=");
    log.write_u8_decimal(s.active_fault_code.wire_code());
    // Reserve space for the counters even with a long firmware fault name.
    if let Some(description) = fault_desc.filter(|name| name.len() <= 14) {
        log.write_bytes(b"(");
        log.write_bytes(description.as_bytes());
        log.write_bytes(b")");
    }
    if let Some(revision) = abi_rev {
        log.write_bytes(b" abi=");
        log.write_u32(revision);
    }
    log.write_bytes(b" fault_events=");
    log.write_u32(s.fault_events);
    log.write_bytes(b" persistence=");
    match s.persistence {
        super::ConfigPersistenceStatus::Saved => log.write_bytes(b"saved"),
        super::ConfigPersistenceStatus::Pending => log.write_bytes(b"pending"),
        super::ConfigPersistenceStatus::Writing => log.write_bytes(b"writing"),
        super::ConfigPersistenceStatus::WritingWithPending => {
            log.write_bytes(b"writing-with-pending");
        }
        super::ConfigPersistenceStatus::Failed => log.write_bytes(b"failed"),
        super::ConfigPersistenceStatus::Unsaved => log.write_bytes(b"unsaved"),
    }
    log.write_bytes(b" config_revision=");
    log.write_u32(s.config_revision);
    log.write_bytes(b" saved_revision=");
    if let Some(revision) = s.saved_config_revision {
        log.write_u32(revision);
    } else {
        log.write_bytes(b"unknown");
    }
    log.write_bytes(b" max_work_us=");
    log.write_u32(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
        s.max_work.as_seconds() * 1e6,
    ));
    log.write_bytes(b" max_callback_us=");
    log.write_u32(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
        s.max_callback.as_seconds() * 1e6,
    ));
    log.write_bytes(b" last_limit=");
    if let Some(limit) = s.last_limit {
        log.write_bytes(limit.name());
    } else {
        log.write_bytes(b"none");
    }
    log.write_bytes(b" assist_limit=");
    if let Some(limit) = s.assist_limit {
        log.write_bytes(limit.name());
    } else {
        log.write_bytes(b"none");
    }
}

fn format_config_line<const N: usize>(log: &mut FirmwareLog<N>, c: ConfigSnapshot) {
    log.write_bytes(b"radius_m=");
    write_fixed(log, c.board.radius_m());
    log.write_bytes(b" kt_nm_per_a=");
    write_fixed(log, c.board.kt_nm_per_a());
    log.write_bytes(b" mass_kg=");
    write_fixed(log, c.board.mass_kg());
    log.write_bytes(b" pole_pairs=");
    log.write_u32(u32::from(c.board.pole_pairs()));
    log.write_bytes(b" resistance_ohm=");
    write_fixed(log, c.resistance.as_ohms());
    log.write_bytes(b" drive_a=");
    write_fixed(log, c.drive.as_amps());
    log.write_bytes(b" brake_a=");
    write_fixed(log, c.brake.as_amps());
    log.write_bytes(b" discharge_a=");
    write_fixed(log, c.discharge.as_amps());
    log.write_bytes(b" charge_a=");
    write_fixed(log, c.charge.as_amps());
    log.write_bytes(b" min_v=");
    write_fixed(log, c.min_voltage.as_volts());
    log.write_bytes(b" max_v=");
    write_fixed(log, c.max_voltage.as_volts());
}

#[cfg(test)]
mod tests;
