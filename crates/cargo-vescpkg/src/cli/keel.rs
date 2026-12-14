use std::{io::Write, process::ExitCode, time::Duration};

use crate::{
    cli::{DeviceArgs, KeelConfigArgs, KeelTraceArgs},
    package_transport::BtlePackageInstallTransport,
};

const PREFIX: &[u8; 5] = b"KEEL\x02";
const TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Clone, Copy, Debug, PartialEq)]
struct Status {
    accepted: bool,
    mode: u8,
    stage: u8,
    time_ticks: u32,
    count: u32,
    processed: u32,
    max_work_us: u32,
    adc0: f32,
    adc1: f32,
    pitch_deg: f32,
    erpm: f32,
    iq_a: f32,
    issued_a: f32,
    battery_v: f32,
    preview_a: f32,
    roll_deg: f32,
    acquired_ticks: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Diagnostics {
    mode: u8,
    stage: u8,
    time_ticks: u32,
    speed_mps: f32,
    equilibrium_a: f32,
    attitude_a: f32,
    pushback_deg: f32,
    margin: f32,
    duty: f32,
    motor_c: f32,
    fet_c: f32,
    load_pct: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Config {
    eq_mode: u8,
    radius_m: f32,
    kt: f32,
    mass_kg: f32,
    wheel_inertia: f32,
    posture_gain: f32,
    drive_a: f32,
    brake_a: f32,
    discharge_a: f32,
    charge_a: f32,
    min_v: f32,
    max_v: f32,
    pole_pairs: u16,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct TraceRow {
    time_ticks: u32,
    dt_s: f32,
    cmd_age_ticks: Option<u16>,
    pitch_rad: f32,
    rate_rad_s: f32,
    speed_mps: f32,
    erpm: f32,
    iq_a: f32,
    cmd_a: f32,
    adc0_v: f32,
    adc1_v: f32,
}

impl Status {
    fn adc0(&self) -> f32 {
        self.adc0
    }
    fn adc1(&self) -> f32 {
        self.adc1
    }
    fn pitch_deg(&self) -> f32 {
        self.pitch_deg
    }
    fn erpm(&self) -> f32 {
        self.erpm
    }
    fn iq_a(&self) -> f32 {
        self.iq_a
    }
    fn issued_a(&self) -> f32 {
        self.issued_a
    }
    fn battery_v(&self) -> f32 {
        self.battery_v
    }
    fn preview_a(&self) -> f32 {
        self.preview_a
    }
    fn roll_deg(&self) -> f32 {
        self.roll_deg
    }
}

impl Diagnostics {
    fn speed_mps(&self) -> f32 {
        self.speed_mps
    }
    fn equilibrium_a(&self) -> f32 {
        self.equilibrium_a
    }
    fn attitude_a(&self) -> f32 {
        self.attitude_a
    }
    fn pushback_deg(&self) -> f32 {
        self.pushback_deg
    }
    fn margin(&self) -> f32 {
        self.margin
    }
    fn duty(&self) -> f32 {
        self.duty
    }
    fn motor_c(&self) -> f32 {
        self.motor_c
    }
    fn fet_c(&self) -> f32 {
        self.fet_c
    }
    fn load_pct(&self) -> f32 {
        self.load_pct
    }
}

fn format_status(status: &Status, diagnostics: &Diagnostics) -> String {
    format!(
        "Keel: accepted={} mode={} stage={} time={}ticks\nfootpads adc0={:.3}V adc1={:.3}V pitch={:.2}° roll={:.2}° speed={:.2}m/s erpm={:.1}\ncurrents iq={:.2}A issued={:.2}A equilibrium={:.2}A preview={:.2}A attitude={:.2}A pushback={:.2}° margin={:.3} duty={:.3}\nbattery={:.2}V motor={:.1}°C FET={:.1}°C load={:.2}%",
        status.accepted,
        status.mode,
        status.stage,
        status.time_ticks,
        status.adc0(),
        status.adc1(),
        status.pitch_deg(),
        status.roll_deg(),
        diagnostics.speed_mps(),
        status.erpm(),
        status.iq_a(),
        status.issued_a(),
        diagnostics.equilibrium_a(),
        status.preview_a(),
        diagnostics.attitude_a(),
        diagnostics.pushback_deg(),
        diagnostics.margin(),
        diagnostics.duty(),
        status.battery_v(),
        diagnostics.motor_c(),
        diagnostics.fet_c(),
        diagnostics.load_pct()
    )
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DecodeError(&'static str);

impl std::fmt::Display for DecodeError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.0)
    }
}

impl From<DecodeError> for String {
    fn from(error: DecodeError) -> Self {
        error.to_string()
    }
}

impl Config {
    #[cfg(test)]
    fn from_values(eq_mode: u8, values: [f32; 11], pole_pairs: u16) -> Self {
        Self {
            eq_mode,
            radius_m: values[0],
            kt: values[1],
            mass_kg: values[2],
            wheel_inertia: values[3],
            posture_gain: values[4],
            drive_a: values[5],
            brake_a: values[6],
            discharge_a: values[7],
            charge_a: values[8],
            min_v: values[9],
            max_v: values[10],
            pole_pairs,
        }
    }

    fn values(&self) -> [f32; 11] {
        [
            self.radius_m,
            self.kt,
            self.mass_kg,
            self.wheel_inertia,
            self.posture_gain,
            self.drive_a,
            self.brake_a,
            self.discharge_a,
            self.charge_a,
            self.min_v,
            self.max_v,
        ]
    }

    fn apply_overrides(&mut self, args: &KeelConfigArgs) -> bool {
        let overrides = [
            args.radius_m,
            args.kt,
            args.mass_kg,
            args.wheel_inertia,
            args.posture_gain,
            args.drive_a,
            args.brake_a,
            args.discharge_a,
            args.charge_a,
            args.min_v,
            args.max_v,
        ];
        let changed = overrides.iter().any(Option::is_some)
            || args.pole_pairs.is_some()
            || args.eq_mode.is_some();
        let fields = [
            &mut self.radius_m,
            &mut self.kt,
            &mut self.mass_kg,
            &mut self.wheel_inertia,
            &mut self.posture_gain,
            &mut self.drive_a,
            &mut self.brake_a,
            &mut self.discharge_a,
            &mut self.charge_a,
            &mut self.min_v,
            &mut self.max_v,
        ];
        for (field, value) in fields.into_iter().zip(overrides) {
            if let Some(value) = value {
                *field = value;
            }
        }
        if let Some(value) = args.pole_pairs {
            self.pole_pairs = value;
        }
        if let Some(value) = args.eq_mode.as_deref() {
            self.eq_mode = u8::from(value == "integral");
        }
        changed
    }
}

fn packet(bytes: &[u8], opcode: u8) -> Result<[u8; 64], DecodeError> {
    let packet: [u8; 64] = bytes
        .try_into()
        .map_err(|_| DecodeError("invalid Keel packet length"))?;
    if packet[..5] != PREFIX[..] || packet[5] != opcode {
        return Err(DecodeError("invalid Keel opcode reply"));
    }
    Ok(packet)
}

fn status_packet(bytes: &[u8]) -> Result<[u8; 64], DecodeError> {
    let packet: [u8; 64] = bytes
        .try_into()
        .map_err(|_| DecodeError("invalid Keel status reply"))?;
    if packet[..5] != PREFIX[..] {
        return Err(DecodeError("invalid Keel status reply"));
    }
    Ok(packet)
}

fn u16_at(bytes: &[u8; 64], offset: usize) -> u16 {
    u16::from_le_bytes([bytes[offset], bytes[offset + 1]])
}

fn u32_at(bytes: &[u8; 64], offset: usize) -> u32 {
    u32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

fn f32_at(bytes: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

fn checked_float(bytes: &[u8; 64], offset: usize) -> Result<f32, DecodeError> {
    let value = f32_at(bytes, offset);
    if value.is_finite() {
        Ok(value)
    } else {
        Err(DecodeError("Keel reply contains non-finite values"))
    }
}

fn decode_status(bytes: &[u8]) -> Result<Status, DecodeError> {
    let bytes = status_packet(bytes)?;
    if bytes[5] > 1 || bytes[6] > 2 || bytes[7] > 12 {
        return Err(DecodeError("invalid Keel status state"));
    }
    Ok(Status {
        accepted: bytes[5] == 1,
        mode: bytes[6],
        stage: bytes[7],
        time_ticks: u32_at(&bytes, 8),
        count: u32_at(&bytes, 12),
        processed: u32_at(&bytes, 16),
        max_work_us: u32_at(&bytes, 20),
        adc0: checked_float(&bytes, 24)?,
        adc1: checked_float(&bytes, 28)?,
        pitch_deg: checked_float(&bytes, 32)?,
        erpm: checked_float(&bytes, 36)?,
        iq_a: checked_float(&bytes, 40)?,
        issued_a: checked_float(&bytes, 44)?,
        battery_v: checked_float(&bytes, 48)?,
        preview_a: checked_float(&bytes, 52)?,
        roll_deg: checked_float(&bytes, 56)?,
        acquired_ticks: u32_at(&bytes, 60),
    })
}

fn decode_diagnostics(bytes: &[u8]) -> Result<Diagnostics, DecodeError> {
    let bytes = packet(bytes, 12)?;
    if bytes[6] > 2 || bytes[7] > 12 {
        return Err(DecodeError("invalid Keel diagnostics state"));
    }
    Ok(Diagnostics {
        mode: bytes[6],
        stage: bytes[7],
        time_ticks: u32_at(&bytes, 8),
        speed_mps: checked_float(&bytes, 12)?,
        equilibrium_a: checked_float(&bytes, 16)?,
        attitude_a: checked_float(&bytes, 20)?,
        pushback_deg: checked_float(&bytes, 24)?,
        margin: checked_float(&bytes, 28)?,
        duty: checked_float(&bytes, 32)?,
        motor_c: checked_float(&bytes, 36)?,
        fet_c: checked_float(&bytes, 40)?,
        load_pct: checked_float(&bytes, 44)?,
    })
}

fn decode_config(bytes: &[u8], opcode: u8) -> Result<(bool, Config), DecodeError> {
    let bytes = packet(bytes, opcode)?;
    if bytes[6] > 1 || bytes[7] > 1 {
        return Err(DecodeError("invalid Keel config flags"));
    }
    Ok((
        bytes[6] == 1,
        Config {
            eq_mode: bytes[7],
            radius_m: checked_float(&bytes, 8)?,
            kt: checked_float(&bytes, 12)?,
            mass_kg: checked_float(&bytes, 16)?,
            wheel_inertia: checked_float(&bytes, 20)?,
            posture_gain: checked_float(&bytes, 24)?,
            drive_a: checked_float(&bytes, 28)?,
            brake_a: checked_float(&bytes, 32)?,
            discharge_a: checked_float(&bytes, 36)?,
            charge_a: checked_float(&bytes, 40)?,
            min_v: checked_float(&bytes, 44)?,
            max_v: checked_float(&bytes, 48)?,
            pole_pairs: u16_at(&bytes, 52),
        },
    ))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct PersistenceStatus {
    name: &'static str,
    generation: u32,
    saved_generation: Option<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PersistenceReadback {
    Known(PersistenceStatus),
    Unavailable,
    Invalid(DecodeError),
}

fn decode_config_persistence(bytes: &[u8]) -> Result<PersistenceStatus, DecodeError> {
    let bytes = packet(bytes, 13)?;
    if bytes[6] > 1 {
        return Err(DecodeError("invalid Keel persistence reply"));
    }
    if bytes[6] == 0 {
        return Err(DecodeError("Keel rejected persistence status request"));
    }
    let state = match bytes[7] {
        0 => "saved",
        1 => "pending",
        2 => "writing",
        3 => "writing-with-pending",
        4 => "failed",
        5 => "unsaved",
        _ => return Err(DecodeError("invalid Keel persistence state")),
    };
    if bytes[12] > 1 || bytes[17..].iter().any(|value| *value != 0) {
        return Err(DecodeError("invalid Keel persistence reserved bytes"));
    }
    let has_saved_revision = bytes[12] != 0;
    let saved_revision = u32_at(&bytes, 13);
    if !has_saved_revision && saved_revision != 0 {
        return Err(DecodeError("invalid Keel saved revision"));
    }
    Ok(PersistenceStatus {
        name: state,
        generation: u32_at(&bytes, 8),
        saved_generation: has_saved_revision.then_some(saved_revision),
    })
}

fn config_persistence_readback(response: Result<Vec<u8>, String>) -> PersistenceReadback {
    match response {
        Ok(reply) => match decode_config_persistence(&reply) {
            Ok(status) => PersistenceReadback::Known(status),
            Err(error) => PersistenceReadback::Invalid(error),
        },
        Err(_) => PersistenceReadback::Unavailable,
    }
}

fn decode_trace_row(bytes: &[u8]) -> Result<TraceRow, DecodeError> {
    let bytes: [u8; 24] = bytes
        .try_into()
        .map_err(|_| DecodeError("invalid Keel trace row length"))?;
    let signed = |offset| i16::from_le_bytes([bytes[offset], bytes[offset + 1]]);
    let age = u16::from_le_bytes([bytes[6], bytes[7]]);
    Ok(TraceRow {
        time_ticks: u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
        dt_s: f32::from(signed(4)) / 1_000_000.0,
        cmd_age_ticks: (age != u16::MAX).then_some(age),
        pitch_rad: f32::from(signed(8)) / 10_000.0,
        rate_rad_s: f32::from(signed(10)) / 1_000.0,
        speed_mps: f32::from(signed(12)) / 1_000.0,
        erpm: f32::from(signed(14)),
        iq_a: f32::from(signed(16)) / 200.0,
        cmd_a: f32::from(signed(18)) / 200.0,
        adc0_v: f32::from(signed(20)) / 1_000.0,
        adc1_v: f32::from(signed(22)) / 1_000.0,
    })
}

trait AppDataTransport {
    fn custom_app_data(&self, request: &[u8], timeout: Duration) -> Result<Vec<u8>, String>;
}

impl AppDataTransport for BtlePackageInstallTransport {
    fn custom_app_data(&self, request: &[u8], timeout: Duration) -> Result<Vec<u8>, String> {
        BtlePackageInstallTransport::custom_app_data(self, request, timeout)
            .map_err(|e| e.to_string())
    }
}

fn exchange(link: &impl AppDataTransport, request: &[u8]) -> Result<Vec<u8>, String> {
    link.custom_app_data(request, TIMEOUT)
}

fn with_link<T>(
    device: DeviceArgs,
    action: impl FnOnce(&BtlePackageInstallTransport) -> Result<T, String>,
) -> Result<T, String> {
    let link = BtlePackageInstallTransport::new().map_err(|e| e.to_string())?;
    let target = device.try_into_target()?.into_loopback_target();
    link.open(target).map_err(|e| e.to_string())?;
    let result = action(&link);
    link.close();
    result
}

pub(super) fn run_status(device: DeviceArgs) -> ExitCode {
    match with_link(device, |link| {
        let status = decode_status(&exchange(link, b"KEEL\x02\x00")?)?;
        let diagnostics = decode_diagnostics(&exchange(link, b"KEEL\x02\x0c")?)?;
        println!("{}", format_status(&status, &diagnostics));
        Ok(())
    }) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("Keel status failed: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn run_config(command: KeelConfigArgs) -> ExitCode {
    let device = command.device.clone();
    match with_link(device, |link| {
        let mut config = read_config(link)?;
        let changed = config.apply_overrides(&command);
        if changed {
            write_and_verify_config(link, config)?;
        }
        let (persistence, generation, saved_generation) = read_persistence(link);
        println!(
            "Keel config: eq_mode={} values={:?} pole_pairs={} persistence={} generation={} saved_generation={}",
            config.eq_mode,
            config.values(),
            config.pole_pairs,
            persistence,
            generation,
            saved_generation
        );
        Ok(())
    }) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("Keel config failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn read_config(link: &impl AppDataTransport) -> Result<Config, String> {
    let read = exchange(link, b"KEEL\x02\x0a")?;
    let (accepted, config) = decode_config(&read, 10)?;
    if !accepted {
        return Err("Keel rejected config read".to_owned());
    }
    Ok(config)
}

fn write_and_verify_config(link: &impl AppDataTransport, config: Config) -> Result<(), String> {
    let request = encode_config(config);
    let reply = exchange(link, &request)?;
    let (accepted, written) = decode_config(&reply, 11)?;
    if !accepted || written != config {
        return Err("Keel config write/readback mismatch".to_owned());
    }
    let readback = exchange(link, b"KEEL\x02\x0a")?;
    let (accepted, verified) = decode_config(&readback, 10)?;
    if !accepted || verified != config {
        return Err("Keel config RAM readback mismatch".to_owned());
    }
    Ok(())
}

fn read_persistence(link: &impl AppDataTransport) -> (&'static str, String, String) {
    // The durability query was added after the original Keel v2 protocol.
    // Keep config read/write useful with older installed packages, while
    // reporting durability as unknown if that additive query is unavailable.
    match config_persistence_readback(exchange(link, b"KEEL\x02\x0d")) {
        PersistenceReadback::Known(status) => (
            status.name,
            status.generation.to_string(),
            status
                .saved_generation
                .map_or_else(|| "unknown".to_owned(), |value| value.to_string()),
        ),
        PersistenceReadback::Unavailable | PersistenceReadback::Invalid(_) => {
            ("unknown", "unknown".to_owned(), "unknown".to_owned())
        }
    }
}

fn encode_config(config: Config) -> [u8; 56] {
    let mut bytes = [0; 56];
    bytes[..6].copy_from_slice(b"KEEL\x02\x0b");
    bytes[6] = config.eq_mode;
    for (i, value) in config.values().iter().enumerate() {
        bytes[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    bytes[52..54].copy_from_slice(&config.pole_pairs.to_le_bytes());
    bytes
}

pub(super) fn run_trace(command: KeelTraceArgs) -> ExitCode {
    match with_link(command.device, |link| {
        download_trace(link, &command.output, command.resume)
    }) {
        Ok(()) => {
            println!("Keel trace saved to {}", command.output.display());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("Keel trace failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn download_trace(
    link: &impl AppDataTransport,
    path: &std::path::Path,
    resume: bool,
) -> Result<(), String> {
    let header = exchange(link, b"KEEL\x02\x06")?;
    let _ = packet(&header, 6).map_err(String::from)?;
    let header = packet(&header, 6).map_err(String::from)?;
    let total = usize::from(u16_at(&header, 12));
    let id = u32_at(&header, 8);
    let stopped = header[6] != 0;
    let stop_reason = header[7];
    eprintln!(
        "Keel trace snapshot_id={id} count={total} stop_stage={stopped} stop_reason={stop_reason}"
    );
    let mut rows = Vec::with_capacity(total);
    for index in (0..total).step_by(2) {
        let page = if index == 0 {
            header.to_vec()
        } else {
            let mut req = [0; 12];
            req[..6].copy_from_slice(b"KEEL\x02\x07");
            req[6..10].copy_from_slice(&id.to_le_bytes());
            req[10..].copy_from_slice(&(index as u16).to_le_bytes());
            exchange(link, &req)?
        };
        let page = packet(&page, 6).map_err(String::from)?;
        if u32_at(&page, 8) != id || u16_at(&page, 14) != index as u16 {
            return Err("stale or out-of-order Keel trace page".to_owned());
        }
        rows.extend(decode_trace_page(
            &page,
            total.saturating_sub(index).min(2),
        )?);
    }
    write_trace_csv(path, id, total, stopped, stop_reason, &rows)?;
    if resume {
        resume_trace(link, id)?;
    }
    Ok(())
}

fn decode_trace_page(page: &[u8; 64], count: usize) -> Result<Vec<TraceRow>, String> {
    page.get(16..)
        .ok_or_else(|| "invalid Keel trace page length".to_owned())?
        .chunks_exact(24)
        .take(count)
        .map(|raw| decode_trace_row(raw).map_err(String::from))
        .collect()
}

fn write_trace_csv(
    path: &std::path::Path,
    id: u32,
    total: usize,
    stopped: bool,
    stop_reason: u8,
    rows: &[TraceRow],
) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut out = std::io::BufWriter::new(file);
    writeln!(
        out,
        "# snapshot_id={id} count={total} stop_stage={stopped} stop_reason={stop_reason}"
    )
    .map_err(|e| e.to_string())?;
    writeln!(
        out,
        "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v"
    )
    .map_err(|e| e.to_string())?;
    for r in rows {
        writeln!(
            out,
            "{},{:.6},{},{:.6},{:.6},{:.6},{:.3},{:.3},{:.3},{:.3},{:.3}",
            r.time_ticks,
            r.dt_s,
            r.cmd_age_ticks.map_or(String::new(), |v| v.to_string()),
            r.pitch_rad,
            r.rate_rad_s,
            r.speed_mps,
            r.erpm,
            r.iq_a,
            r.cmd_a,
            r.adc0_v,
            r.adc1_v
        )
        .map_err(|e| e.to_string())?;
    }
    out.flush().map_err(|e| e.to_string())?;
    Ok(())
}

fn resume_trace(link: &impl AppDataTransport, id: u32) -> Result<(), String> {
    let mut req = *b"KEEL\x02\x08\0\0\0\0";
    req[6..].copy_from_slice(&id.to_le_bytes());
    let ack = exchange(link, &req)?;
    packet(&ack, 8).map_err(String::from)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::package_install::{
        PackageInstallError, PackageInstallOptions, PackageInstallTransport, decode_package,
        install_package_with_options,
    };
    use std::cell::{Cell, RefCell};
    #[test]
    fn status_decoder_rejects_float_out_boy_and_invalid_values() {
        assert!(decode_status(&[101; 64]).is_err());
        let mut packet = [0; 64];
        packet[..5].copy_from_slice(PREFIX);
        packet[5] = 0;
        assert!(decode_status(&packet).is_ok());
        packet[6] = 3;
        assert!(decode_status(&packet).is_err());
        packet[6] = 0;
        packet[24..28].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(decode_status(&packet).is_err());
        assert!(decode_status(&packet[..63]).is_err());
    }
    #[test]
    fn config_write_codec_round_trips_fields() {
        let config = Config {
            eq_mode: 1,
            radius_m: 1.,
            kt: 1.,
            mass_kg: 1.,
            wheel_inertia: 1.,
            posture_gain: 1.,
            drive_a: 1.,
            brake_a: 1.,
            discharge_a: 1.,
            charge_a: 1.,
            min_v: 1.,
            max_v: 1.,
            pole_pairs: 15,
        };
        let request = encode_config(config);
        assert_eq!(&request[..6], b"KEEL\x02\x0b");
        assert_eq!(request.len(), 56);
        let mut response = [0; 64];
        response[..6].copy_from_slice(b"KEEL\x02\x0b");
        response[6] = 1;
        response[7] = config.eq_mode;
        response[8..52].copy_from_slice(&request[8..52]);
        response[52..54].copy_from_slice(&request[52..54]);
        assert_eq!(decode_config(&response, 11), Ok((true, config)));
    }

    #[test]
    fn equal_config_override_still_writes_config() {
        let config = Config::from_values(
            0,
            [
                0.14, 0.62775, 80.3, 0.06, 0.0, 0.0, 0.0, 0.0, 0.0, 45.0, 63.0,
            ],
            15,
        );
        let controller = SimController {
            config: RefCell::new(config),
            installed: Cell::new(InstalledPackage::KeelBalance),
            ..SimController::default()
        };
        let mut overridden = config;
        let args = KeelConfigArgs {
            radius_m: Some(config.radius_m),
            kt: None,
            mass_kg: None,
            wheel_inertia: None,
            posture_gain: None,
            drive_a: None,
            brake_a: None,
            discharge_a: None,
            charge_a: None,
            min_v: None,
            max_v: None,
            pole_pairs: None,
            eq_mode: None,
            device: DeviceArgs {
                device_name: None,
                address: None,
                port: None,
                usb: false,
            },
        };

        assert!(overridden.apply_overrides(&args));
        write_and_verify_config(&controller, overridden).unwrap();
        assert_eq!(controller.config_writes.get(), 1);
        assert_eq!(*controller.config.borrow(), config);
    }
    #[test]
    fn config_persistence_readback_decodes_state_and_revision() {
        let mut response = [0; 64];
        response[..6].copy_from_slice(b"KEEL\x02\x0d");
        response[6] = 1;
        response[7] = 3;
        response[8..12].copy_from_slice(&17_u32.to_le_bytes());
        response[12] = 1;
        response[13..17].copy_from_slice(&16_u32.to_le_bytes());
        assert_eq!(
            decode_config_persistence(&response),
            Ok(PersistenceStatus {
                name: "writing-with-pending",
                generation: 17,
                saved_generation: Some(16)
            })
        );

        response[7] = 9;
        assert!(decode_config_persistence(&response).is_err());
    }

    #[test]
    fn older_keel_without_persistence_query_reports_unknown_durability() {
        let unsupported_reply: Result<Vec<u8>, String> =
            Err("Keel did not answer the persistence query".to_owned());
        let readback = config_persistence_readback(unsupported_reply);

        assert_eq!(readback, PersistenceReadback::Unavailable);
    }
    #[test]
    fn trace_row_uses_signed_high_range_scales() {
        let mut raw = [0; 24];
        raw[4..6].copy_from_slice(&2000i16.to_le_bytes());
        raw[6..8].copy_from_slice(&u16::MAX.to_le_bytes());
        raw[8..10].copy_from_slice(&(-500i16).to_le_bytes());
        raw[10..12].copy_from_slice(&1000i16.to_le_bytes());
        let row = decode_trace_row(&raw).unwrap();
        assert_eq!(row.dt_s, 0.002);
        assert_eq!(row.cmd_age_ticks, None);
        assert_eq!(row.pitch_rad, -0.05);
        assert_eq!(row.rate_rad_s, 1.0);
    }

    struct SimController {
        lisp: RefCell<Vec<u8>>,
        fail_next_upload: Cell<bool>,
        eeprom: RefCell<Vec<u8>>,
        eeprom_writes: Cell<u32>,
        stationary: Cell<bool>,
        identity_checked: Cell<bool>,
        config: RefCell<Config>,
        config_writes: Cell<u32>,
        installed: Cell<InstalledPackage>,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum InstalledPackage {
        FloatOutBoy,
        KeelBalance,
        None,
    }

    impl Default for SimController {
        fn default() -> Self {
            Self {
                lisp: RefCell::new(Vec::new()),
                fail_next_upload: Cell::new(false),
                eeprom: RefCell::new(vec![0; 504]),
                eeprom_writes: Cell::new(0),
                stationary: Cell::new(false),
                identity_checked: Cell::new(false),
                config: RefCell::new(Config {
                    eq_mode: 0,
                    radius_m: 0.,
                    kt: 0.,
                    mass_kg: 0.,
                    wheel_inertia: 0.,
                    posture_gain: 0.,
                    drive_a: 0.,
                    brake_a: 0.,
                    discharge_a: 0.,
                    charge_a: 0.,
                    min_v: 0.,
                    max_v: 0.,
                    pole_pairs: 0,
                }),
                config_writes: Cell::new(0),
                installed: Cell::new(InstalledPackage::None),
            }
        }
    }

    impl SimController {
        fn write_eeprom_word(&self, index: usize, word: u32) {
            let mut eeprom = self.eeprom.borrow_mut();
            let offset = index * 4;
            eeprom[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
            self.eeprom_writes.set(self.eeprom_writes.get() + 1);
        }

        fn preflight_stationary_identity(&self) -> Result<(), &'static str> {
            if !self.stationary.get() {
                return Err("controller is moving");
            }
            self.identity_checked.set(true);
            Ok(())
        }
    }

    impl PackageInstallTransport for SimController {
        fn has_qml_app(&self) -> Result<bool, PackageInstallError> {
            Ok(false)
        }
        fn erase_qml(&self, _: usize) -> Result<(), PackageInstallError> {
            Ok(())
        }
        fn upload_qml(&self, _: &[u8], _: bool) -> Result<(), PackageInstallError> {
            Ok(())
        }
        fn erase_lisp(&self, _: usize) -> Result<(), PackageInstallError> {
            self.lisp.borrow_mut().clear();
            Ok(())
        }
        fn upload_lisp(&self, lisp: &[u8]) -> Result<(), PackageInstallError> {
            if self.fail_next_upload.replace(false) {
                return Err(PackageInstallError::Io(
                    "simulated interrupted upload".into(),
                ));
            }
            *self.lisp.borrow_mut() = lisp.to_vec();
            self.installed.set(if lisp.starts_with(b"Float Out Boy") {
                InstalledPackage::FloatOutBoy
            } else if lisp.starts_with(b"Keel Balance") {
                InstalledPackage::KeelBalance
            } else {
                InstalledPackage::None
            });
            Ok(())
        }
        fn set_running(&self, _: bool) -> Result<(), PackageInstallError> {
            Ok(())
        }
        fn reload_firmware(&self) -> Result<(), PackageInstallError> {
            Ok(())
        }
    }

    impl AppDataTransport for SimController {
        fn custom_app_data(&self, request: &[u8], _: Duration) -> Result<Vec<u8>, String> {
            let keel_request = request.starts_with(b"KEEL\x02");
            let fob_request = request.starts_with(b"FOB");
            match (self.installed.get(), keel_request, fob_request) {
                (InstalledPackage::KeelBalance, true, false)
                | (InstalledPackage::FloatOutBoy, false, true) => {}
                (InstalledPackage::KeelBalance, _, true) => {
                    return Err("FOB request rejected while Keel Balance is installed".into());
                }
                (InstalledPackage::FloatOutBoy, true, _) => {
                    return Err("KEEL request rejected while Float Out Boy is installed".into());
                }
                _ => return Err("no matching simulated package installed".into()),
            }
            if fob_request {
                return Ok(vec![0; 64]);
            }
            let mut response = vec![0; 64];
            match request.get(..6) {
                Some(b"KEEL\x02\x00") => {
                    response[..6].copy_from_slice(b"KEEL\x02\x00");
                    response[5] = 1;
                    response[6] = 1;
                    response[7] = 3;
                    Ok(response)
                }
                Some(b"KEEL\x02\x0c") => {
                    response[..6].copy_from_slice(b"KEEL\x02\x0c");
                    response[6] = 1;
                    Ok(response)
                }
                Some(b"KEEL\x02\x0d") => {
                    response[..6].copy_from_slice(b"KEEL\x02\x0d");
                    response[6] = 1;
                    response[7] = 0;
                    response[8..12].copy_from_slice(&1_u32.to_le_bytes());
                    response[12] = 1;
                    response[13..17].copy_from_slice(&1_u32.to_le_bytes());
                    Ok(response)
                }
                Some(b"KEEL\x02\x0a") => {
                    response[..6].copy_from_slice(b"KEEL\x02\x0a");
                    response[6] = 1;
                    let config = *self.config.borrow();
                    response[7] = config.eq_mode;
                    for (i, value) in config.values().iter().enumerate() {
                        response[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
                    }
                    response[52..54].copy_from_slice(&config.pole_pairs.to_le_bytes());
                    Ok(response)
                }
                Some(b"KEEL\x02\x0b") => {
                    let config = Config::from_values(
                        request[6],
                        std::array::from_fn(|i| f32_at(request, 8 + i * 4)),
                        u16::from_le_bytes([request[52], request[53]]),
                    );
                    let physical = config.values();
                    if !(physical[0].is_finite()
                        && (0.05..=0.50).contains(&physical[0])
                        && physical[1].is_finite()
                        && (0.05..=5.0).contains(&physical[1])
                        && physical[2].is_finite()
                        && (25.0..=250.0).contains(&physical[2])
                        && physical[3].is_finite()
                        && (0.005..=0.50).contains(&physical[3])
                        && physical[4].is_finite()
                        && (-30.0..=30.0).contains(&physical[4])
                        && (1..=128).contains(&config.pole_pairs))
                    {
                        return Err("invalid Keel physical config".into());
                    }
                    *self.config.borrow_mut() = config;
                    self.config_writes.set(self.config_writes.get() + 1);
                    response[..6].copy_from_slice(b"KEEL\x02\x0b");
                    response[6] = 1;
                    response[7] = config.eq_mode;
                    response[8..52].copy_from_slice(&request[8..52]);
                    response[52..54].copy_from_slice(&request[52..54]);
                    Ok(response)
                }
                Some(b"KEEL\x02\x06") => {
                    response[..6].copy_from_slice(b"KEEL\x02\x06");
                    response[8..12].copy_from_slice(&7u32.to_le_bytes());
                    response[12..14].copy_from_slice(&1u16.to_le_bytes());
                    response[14..16].copy_from_slice(&0u16.to_le_bytes());
                    Ok(response)
                }
                Some(b"FOB\x00\x00\x00") | Some(b"FOB") => {
                    Err("Float Out Boy packet is not a Keel request".into())
                }
                _ => Err("unknown simulated app-data request".into()),
            }
        }
    }

    fn archive(name: &str, payload: &[u8]) -> Vec<u8> {
        use flate2::{Compression, write::ZlibEncoder};
        use std::io::Write;
        let mut raw = b"VESC Packet\0".to_vec();
        for (key, value) in [("name", name.as_bytes()), ("lispData", payload)] {
            raw.extend_from_slice(key.as_bytes());
            raw.push(0);
            raw.extend_from_slice(&(value.len() as i32).to_be_bytes());
            raw.extend_from_slice(value);
        }
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(&raw).unwrap();
        let compressed = encoder.finish().unwrap();
        let mut bytes = (raw.len() as u32).to_be_bytes().to_vec();
        bytes.extend_from_slice(&compressed);
        bytes
    }

    #[test]
    fn installer_retry_and_package_dispatch_isolation_preserve_fob_eeprom() {
        let fob_payload = b"Float Out Boy app payload, fixture revision 1";
        let keel_payload = b"Keel Balance app payload, fixture revision 1";
        let fob_digest = crate::digest::sha256_hex(fob_payload);
        assert_eq!(
            fob_digest,
            "303619354e0c8ff1e9fef5fe3fdf288ac8b70fcbc8f96355dd0db5f6ad54c5fd"
        );
        let controller = SimController {
            lisp: RefCell::new(fob_payload.to_vec()),
            eeprom: RefCell::new((0..504).map(|i| (i % 251) as u8).collect()),
            config: RefCell::new(Config::from_values(0, [1.0; 11], 15)),
            ..SimController::default()
        };
        controller.stationary.set(true);
        controller.preflight_stationary_identity().unwrap();
        let custom_words = controller.eeprom.borrow().clone();
        // 126 custom EEPROM words: 320-byte config (words 0..80) and 184-byte
        // Trail config (words 80..126), captured before installing Keel.
        assert!(controller.identity_checked.get());

        let keel = decode_package(&archive("Keel Balance", keel_payload)).unwrap();
        controller.fail_next_upload.set(true);
        assert!(
            install_package_with_options(&keel, &controller, PackageInstallOptions::default())
                .is_err()
        );
        assert_eq!(*controller.eeprom.borrow(), custom_words);
        install_package_with_options(&keel, &controller, PackageInstallOptions::default()).unwrap();
        assert_eq!(
            crate::digest::sha256_hex(&controller.lisp.borrow()),
            crate::digest::sha256_hex(keel_payload)
        );

        let status = decode_status(&exchange(&controller, b"KEEL\x02\x00").unwrap()).unwrap();
        let diagnostics =
            decode_diagnostics(&exchange(&controller, b"KEEL\x02\x0c").unwrap()).unwrap();
        assert!(status.accepted);
        assert_eq!(diagnostics.mode, status.mode);
        let mut config = decode_config(&exchange(&controller, b"KEEL\x02\x0a").unwrap(), 10)
            .unwrap()
            .1;
        let vals = [
            0.14, 0.62775, 80.3, 0.06, 0.0, 0.0, 0.0, 0.0, 0.0, 45.0, 63.0,
        ];
        config = Config::from_values(config.eq_mode, vals, config.pole_pairs);
        let write = encode_config(config);
        let (accepted, written) =
            decode_config(&exchange(&controller, &write).unwrap(), 11).unwrap();
        assert!(accepted);
        assert_eq!(written, config);
        assert_eq!(
            decode_config(&exchange(&controller, b"KEEL\x02\x0a").unwrap(), 10).unwrap(),
            (true, config)
        );
        let mut invalid = config;
        invalid.radius_m = 2.5;
        assert!(exchange(&controller, &encode_config(invalid)).is_err());
        let output = std::env::temp_dir().join(format!("keel-trace-{}.csv", std::process::id()));
        download_trace(&controller, &output, false).unwrap();
        let csv = std::fs::read_to_string(&output).unwrap();
        assert!(csv.starts_with(
            "# snapshot_id=7 count=1 stop_stage=false stop_reason=0\ntime_ticks,dt_s,cmd_age_ticks,"
        ));
        std::fs::remove_file(output).unwrap();
        assert!(exchange(&controller, b"FOB\0\0\0").is_err());

        let fob = decode_package(&archive("Float Out Boy", fob_payload)).unwrap();
        install_package_with_options(&fob, &controller, PackageInstallOptions::default()).unwrap();
        assert_eq!(
            crate::digest::sha256_hex(&controller.lisp.borrow()),
            fob_digest
        );
        assert_eq!(*controller.eeprom.borrow(), custom_words);
        assert_eq!(controller.eeprom_writes.get(), 0);
        assert!(exchange(&controller, b"KEEL\x02\x00").is_err());
        assert!(exchange(&controller, b"FOB\0\0\0").is_ok());
    }

    #[test]
    fn eeprom_isolation_assertion_detects_any_word_mutation() {
        for index in 0..126 {
            let controller = SimController::default();
            let original = controller.eeprom.borrow().clone();
            controller.write_eeprom_word(index, 0x1122_3344);
            let isolated =
                controller.eeprom_writes.get() == 0 && *controller.eeprom.borrow() == original;
            assert!(
                !isolated,
                "EEPROM isolation check passed after mutation at word {index}"
            );
        }
    }

    #[test]
    fn status_format_distinguishes_preview_from_equilibrium_current() {
        let mut packet = [0; 64];
        packet[..5].copy_from_slice(PREFIX);
        let mut status = decode_status(&packet).unwrap();
        let mut diagnostics = Diagnostics {
            mode: 0,
            stage: 0,
            time_ticks: 0,
            speed_mps: 0.,
            equilibrium_a: 0.,
            attitude_a: 0.,
            pushback_deg: 0.,
            margin: 0.,
            duty: 0.,
            motor_c: 0.,
            fet_c: 0.,
            load_pct: 0.,
        };
        status.preview_a = 1.25;
        diagnostics.equilibrium_a = 8.40;
        let formatted = format_status(&status, &diagnostics);
        assert!(formatted.contains("equilibrium=8.40A"));
        assert!(formatted.contains("preview=1.25A"));
    }
}
