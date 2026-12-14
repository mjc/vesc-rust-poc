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
    Plot(Option<bool>),
    Usage,
}

fn parse_command(arg: Option<&CStr>, subarg: Option<&CStr>) -> Command {
    match (arg.map(CStr::to_bytes), subarg.map(CStr::to_bytes)) {
        (None, _) | (Some(b"status"), None) => Command::Status,
        (Some(b"config"), None) => Command::Config,
        (Some(b"plot"), None) => Command::Plot(None),
        (Some(b"plot"), Some(b"on")) => Command::Plot(Some(true)),
        (Some(b"plot"), Some(b"off")) => Command::Plot(Some(false)),
        _ => Command::Usage,
    }
}

pub(crate) struct KeelTerminal;

#[derive(Clone, Copy)]
struct Status {
    mode: u8,
    stage: u8,
    armed: bool,
    driving: bool,
    count: u32,
    observed_hz: u32,
    active_fault_code: u8,
    fault_events: u32,
    persistence: super::ConfigPersistenceStatus,
    config_revision: u32,
    saved_config_revision: Option<u32>,
    max_work: VescSeconds,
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
        let mut log = FirmwareLog::<192>::new();
        match parse_command(arg, subarg) {
            Command::Status => {
                let snapshot = ctx.with_state(|s| Status {
                    mode: s.mode_code(),
                    stage: s.control.stage(),
                    armed: s.is_armed(),
                    driving: s.is_driving(),
                    count: s.count,
                    observed_hz: s.observed_hz,
                    active_fault_code: s.active_fault_code,
                    fault_events: s.fault_events,
                    persistence: s.config_persistence_status(),
                    config_revision: s.config_revision,
                    saved_config_revision: s.saved_config_revision,
                    max_work: s.max_work,
                });
                let fw = ctx.firmware();
                let telemetry = fw.telemetry();
                let fault_desc = telemetry.firmware_fault_description_for(
                    FirmwareFaultWireCode::from_wire_code(snapshot.active_fault_code),
                );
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
            Command::Plot(setting) => {
                let enabled = if let Some(enabled) = setting {
                    ctx.with_state_mut(|s| s.plot_enabled = enabled);
                    enabled
                } else {
                    ctx.with_state(|s| s.plot_enabled)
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
    log.write_u32(scaled / 1000);
    log.write_bytes(b".");
    let fractional = scaled % 1000;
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
    log.write_bytes(match s.mode {
        0 => b"disarmed",
        1 => b"handtest",
        _ => b"ride",
    });
    log.write_bytes(b" stage=");
    log.write_u8_decimal(s.stage);
    log.write_bytes(b" armed=");
    log.write_u8_decimal(bool_byte(s.armed));
    log.write_bytes(b" driving=");
    log.write_u8_decimal(bool_byte(s.driving));
    log.write_bytes(b" count=");
    log.write_u32(s.count);
    log.write_bytes(b" observed_hz=");
    log.write_u32(s.observed_hz);
    log.write_bytes(b" active_fault_code=");
    log.write_u8_decimal(s.active_fault_code);
    if let Some(description) = fault_desc {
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
mod tests {
    use super::super::ConfigPersistenceStatus;
    use super::{
        Command, ConfigSnapshot, Status, format_config_line, format_plot_line, format_status_line,
        parse_command,
    };
    use vescpkg_rs::{Current, Resistance, VescSeconds, Voltage};

    #[test]
    fn formats_status_fields() {
        let mut log = vescpkg_rs::FirmwareLog::<192>::new();
        format_status_line(
            &mut log,
            Status {
                mode: 2,
                stage: 3,
                armed: true,
                driving: false,
                count: 42,
                observed_hz: 500,
                active_fault_code: 7,
                fault_events: 9,
                persistence: ConfigPersistenceStatus::Saved,
                config_revision: 0,
                saved_config_revision: Some(0),
                max_work: VescSeconds::from_seconds(0.0012),
            },
            None,
            None,
        );
        assert_eq!(log.as_bytes(), b"mode=ride stage=3 armed=1 driving=0 count=42 observed_hz=500 active_fault_code=7 fault_events=9 persistence=saved config_revision=0 saved_revision=0 max_work_us=1200");
    }

    #[test]
    fn formats_named_fault_and_abi_revision() {
        let mut log = vescpkg_rs::FirmwareLog::<192>::new();
        format_status_line(
            &mut log,
            Status {
                mode: 0,
                stage: 0,
                armed: false,
                driving: false,
                count: 0,
                observed_hz: 0,
                active_fault_code: 3,
                fault_events: 0,
                persistence: ConfigPersistenceStatus::Pending,
                config_revision: 0,
                saved_config_revision: None,
                max_work: VescSeconds::ZERO,
            },
            Some("OVER_VOLTAGE"),
            Some(123),
        );
        let named_fault = b"active_fault_code=3(OVER_VOLTAGE)";
        assert!(
            log.as_bytes()
                .windows(named_fault.len())
                .any(|w| w == named_fault)
        );
        assert!(log.as_bytes().windows(8).any(|w| w == b" abi=123"));
    }

    #[test]
    fn formats_config_fields() {
        let mut log = vescpkg_rs::FirmwareLog::<192>::new();
        format_config_line(
            &mut log,
            ConfigSnapshot {
                board: keel_core::ride::BoardParams::pint(),
                resistance: Resistance::from_ohms(0.05),
                drive: Current::from_amps(55.),
                brake: Current::from_amps(35.),
                discharge: Current::from_amps(22.),
                charge: Current::from_amps(6.),
                min_voltage: Voltage::from_volts(45.),
                max_voltage: Voltage::from_volts(66.),
            },
        );
        assert!(log.as_bytes().starts_with(b"radius_m="));
        assert!(log.as_bytes().windows(9).any(|w| w == b" drive_a="));
        assert!(log.as_bytes().windows(7).any(|w| w == b" max_v="));
    }

    #[test]
    fn usage_for_help_or_unknown_argument() {
        assert_eq!(super::USAGE, b"keel [status|config|plot on|plot off]");
        assert_eq!(parse_command(None, None), Command::Status);
        assert_eq!(parse_command(Some(c"config"), None), Command::Config);
        assert_eq!(parse_command(Some(c"help"), None), Command::Usage);
        assert_eq!(parse_command(Some(c"unknown"), None), Command::Usage);
        assert_eq!(
            parse_command(Some(c"plot"), Some(c"unknown")),
            Command::Usage
        );
    }

    #[test]
    fn parses_plot_toggle_and_query() {
        assert_eq!(parse_command(Some(c"plot"), None), Command::Plot(None));
        assert_eq!(
            parse_command(Some(c"plot"), Some(c"on")),
            Command::Plot(Some(true))
        );
        assert_eq!(
            parse_command(Some(c"plot"), Some(c"off")),
            Command::Plot(Some(false))
        );
    }

    #[test]
    fn formats_plot_state() {
        let mut log = vescpkg_rs::FirmwareLog::<192>::new();
        format_plot_line(&mut log, true);
        assert_eq!(log.as_bytes(), b"keel plot: on");

        let mut log = vescpkg_rs::FirmwareLog::<192>::new();
        format_plot_line(&mut log, false);
        assert_eq!(log.as_bytes(), b"keel plot: off");
    }
}
