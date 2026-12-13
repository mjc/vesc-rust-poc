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
    time_us: u32,
    count: u32,
    processed: u32,
    max_work_us: u32,
    values: [f32; 9],
    acquired_us: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Diagnostics {
    mode: u8,
    stage: u8,
    time_us: u32,
    values: [f32; 9],
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Config {
    eq_mode: u8,
    values: [f32; 11],
    pole_pairs: u16,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct TraceRow {
    time_us: u32,
    dt_s: f32,
    cmd_age_us: Option<u16>,
    values: [f32; 8],
}

impl Status {
    fn adc0(&self) -> f32 {
        self.values[0]
    }
    fn adc1(&self) -> f32 {
        self.values[1]
    }
    fn pitch_deg(&self) -> f32 {
        self.values[2]
    }
    fn erpm(&self) -> f32 {
        self.values[3]
    }
    fn iq_a(&self) -> f32 {
        self.values[4]
    }
    fn issued_a(&self) -> f32 {
        self.values[5]
    }
    fn battery_v(&self) -> f32 {
        self.values[6]
    }
    fn preview_a(&self) -> f32 {
        self.values[7]
    }
    fn roll_deg(&self) -> f32 {
        self.values[8]
    }
}

impl Diagnostics {
    fn speed_mps(&self) -> f32 {
        self.values[0]
    }
    fn equilibrium_a(&self) -> f32 {
        self.values[1]
    }
    fn attitude_a(&self) -> f32 {
        self.values[2]
    }
    fn pushback_deg(&self) -> f32 {
        self.values[3]
    }
    fn margin(&self) -> f32 {
        self.values[4]
    }
    fn duty(&self) -> f32 {
        self.values[5]
    }
    fn motor_c(&self) -> f32 {
        self.values[6]
    }
    fn fet_c(&self) -> f32 {
        self.values[7]
    }
    fn load_pct(&self) -> f32 {
        self.values[8]
    }
}

fn format_status(status: &Status, diagnostics: &Diagnostics) -> String {
    format!(
        "Keel: accepted={} mode={} stage={} time={}us\nfootpads adc0={:.3}V adc1={:.3}V pitch={:.2}° roll={:.2}° speed={:.2}m/s erpm={:.1}\ncurrents iq={:.2}A issued={:.2}A equilibrium={:.2}A preview={:.2}A attitude={:.2}A pushback={:.2}° margin={:.3} duty={:.3}\nbattery={:.2}V motor={:.1}°C FET={:.1}°C load={:.2}%",
        status.accepted,
        status.mode,
        status.stage,
        status.time_us,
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

fn valid_header(bytes: &[u8], opcode: u8, len: usize) -> Result<(), String> {
    if bytes.len() != len || bytes.get(..6) != Some(&[PREFIX.as_slice(), &[opcode]].concat()) {
        return Err(format!("invalid Keel opcode {opcode} reply"));
    }
    Ok(())
}

fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(
        bytes[offset..offset + 4]
            .try_into()
            .expect("checked packet length"),
    )
}

fn f32_at(bytes: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(
        bytes[offset..offset + 4]
            .try_into()
            .expect("checked packet length"),
    )
}

fn floats(bytes: &[u8], offset: usize, count: usize) -> Result<Vec<f32>, String> {
    let values: Vec<_> = (0..count).map(|i| f32_at(bytes, offset + i * 4)).collect();
    if values.iter().any(|value| !value.is_finite()) {
        return Err("Keel reply contains non-finite values".to_owned());
    }
    Ok(values)
}

fn decode_status(bytes: &[u8]) -> Result<Status, String> {
    if bytes.len() != 64 || bytes.get(..5) != Some(PREFIX.as_slice()) {
        return Err("invalid Keel status reply".to_owned());
    }
    if bytes[5] > 1 || bytes[6] > 2 || bytes[7] > 12 {
        return Err("invalid Keel status state".to_owned());
    }
    let values = floats(bytes, 24, 9)?;
    Ok(Status {
        accepted: bytes[5] == 1,
        mode: bytes[6],
        stage: bytes[7],
        time_us: u32_at(bytes, 8),
        count: u32_at(bytes, 12),
        processed: u32_at(bytes, 16),
        max_work_us: u32_at(bytes, 20),
        values: values.try_into().expect("nine values"),
        acquired_us: u32_at(bytes, 60),
    })
}

fn decode_diagnostics(bytes: &[u8]) -> Result<Diagnostics, String> {
    valid_header(bytes, 12, 64)?;
    if bytes[6] > 2 || bytes[7] > 12 {
        return Err("invalid Keel diagnostics state".to_owned());
    }
    Ok(Diagnostics {
        mode: bytes[6],
        stage: bytes[7],
        time_us: u32_at(bytes, 8),
        values: floats(bytes, 12, 9)?.try_into().expect("nine values"),
    })
}

fn decode_config(bytes: &[u8], opcode: u8) -> Result<(bool, Config), String> {
    valid_header(bytes, opcode, 64)?;
    if bytes[6] > 1 || bytes[7] > 1 {
        return Err("invalid Keel config flags".to_owned());
    }
    let values = floats(bytes, 8, 11)?;
    Ok((
        bytes[6] == 1,
        Config {
            eq_mode: bytes[7],
            values: values.try_into().expect("eleven values"),
            pole_pairs: u16::from_le_bytes([bytes[52], bytes[53]]),
        },
    ))
}

fn decode_config_persistence(bytes: &[u8]) -> Result<(&'static str, u32, Option<u32>), String> {
    valid_header(bytes, 13, 64)?;
    if bytes[6] > 1 {
        return Err("invalid Keel persistence reply".to_owned());
    }
    if bytes[6] == 0 {
        return Err("Keel rejected persistence status request".to_owned());
    }
    let state = match bytes[7] {
        0 => "saved",
        1 => "pending",
        2 => "writing",
        3 => "writing-with-pending",
        4 => "failed",
        5 => "unsaved",
        _ => return Err("invalid Keel persistence state".to_owned()),
    };
    if bytes[12] > 1 || bytes[17..].iter().any(|value| *value != 0) {
        return Err("invalid Keel persistence reserved bytes".to_owned());
    }
    let has_saved_revision = bytes[12] != 0;
    let saved_revision = u32_at(bytes, 13);
    if !has_saved_revision && saved_revision != 0 {
        return Err("invalid Keel saved revision".to_owned());
    }
    Ok((
        state,
        u32_at(bytes, 8),
        has_saved_revision.then_some(saved_revision),
    ))
}

fn config_persistence_readback(
    response: Result<Vec<u8>, String>,
) -> (&'static str, Option<u32>, Option<u32>) {
    response
        .ok()
        .and_then(|reply| decode_config_persistence(&reply).ok())
        .map_or(("unknown", None, None), |(status, active, saved)| {
            (status, Some(active), saved)
        })
}

fn decode_trace_row(bytes: &[u8]) -> Result<TraceRow, String> {
    if bytes.len() != 24 {
        return Err("invalid Keel trace row length".to_owned());
    }
    let signed = |offset| i16::from_le_bytes([bytes[offset], bytes[offset + 1]]);
    let age = u16::from_le_bytes([bytes[6], bytes[7]]);
    Ok(TraceRow {
        time_us: u32_at(bytes, 0),
        dt_s: f32::from(signed(4)) / 1_000_000.0,
        cmd_age_us: (age != u16::MAX).then_some(age),
        values: [
            f32::from(signed(8)) / 10_000.0,
            f32::from(signed(10)) / 1_000.0,
            f32::from(signed(12)) / 1_000.0,
            f32::from(signed(14)),
            f32::from(signed(16)) / 200.0,
            f32::from(signed(18)) / 200.0,
            f32::from(signed(20)) / 1_000.0,
            f32::from(signed(22)) / 1_000.0,
        ],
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
    link.open(device.into_target()).map_err(|e| e.to_string())?;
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
    match with_link(command.device, |link| {
        let read = exchange(link, b"KEEL\x02\x0a")?;
        let (accepted, mut config) = decode_config(&read, 10)?;
        if !accepted {
            return Err("Keel rejected config read".to_owned());
        }
        let overrides = [
            command.radius_m,
            command.kt,
            command.mass_kg,
            command.wheel_inertia,
            command.posture_gain,
            command.drive_a,
            command.brake_a,
            command.discharge_a,
            command.charge_a,
            command.min_v,
            command.max_v,
        ];
        let changed = overrides.iter().any(Option::is_some)
            || command.pole_pairs.is_some()
            || command.eq_mode.is_some();
        for (dst, src) in config.values.iter_mut().zip(overrides) {
            if let Some(value) = src {
                *dst = value;
            }
        }
        if let Some(value) = command.pole_pairs {
            config.pole_pairs = value;
        }
        if let Some(value) = command.eq_mode.as_deref() {
            config.eq_mode = u8::from(value == "integral");
        }
        if changed {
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
        }
        // The durability query was added after the original Keel v2 protocol.
        // Keep config read/write useful with older installed packages, while
        // reporting durability as unknown if that additive query is unavailable.
        let (persistence, generation, saved_generation) =
            config_persistence_readback(exchange(link, b"KEEL\x02\x0d"));
        println!(
            "Keel config: eq_mode={} values={:?} pole_pairs={} persistence={} generation={} saved_generation={}",
            config.eq_mode,
            config.values,
            config.pole_pairs,
            persistence,
            generation.map_or_else(|| "unknown".to_owned(), |value| value.to_string()),
            saved_generation.map_or_else(|| "unknown".to_owned(), |value| value.to_string())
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

fn encode_config(config: Config) -> [u8; 56] {
    let mut bytes = [0; 56];
    bytes[..6].copy_from_slice(b"KEEL\x02\x0b");
    bytes[6] = config.eq_mode;
    for (i, value) in config.values.iter().enumerate() {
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
    valid_header(&header, 6, 64)?;
    let total = usize::from(u16::from_le_bytes([header[12], header[13]]));
    let id = u32_at(&header, 8);
    let stopped = header[6] != 0;
    let stop_reason = header[7];
    eprintln!(
        "Keel trace snapshot_id={id} count={total} stop_stage={stopped} stop_reason={stop_reason}"
    );
    let mut rows = Vec::with_capacity(total);
    for index in (0..total).step_by(2) {
        let page = if index == 0 {
            header.clone()
        } else {
            let mut req = [0; 12];
            req[..6].copy_from_slice(b"KEEL\x02\x07");
            req[6..10].copy_from_slice(&id.to_le_bytes());
            req[10..].copy_from_slice(&(index as u16).to_le_bytes());
            exchange(link, &req)?
        };
        valid_header(&page, 6, 64)?;
        if u32_at(&page, 8) != id || u16::from_le_bytes([page[14], page[15]]) != index as u16 {
            return Err("stale or out-of-order Keel trace page".to_owned());
        }
        for raw in page[16..]
            .chunks_exact(24)
            .take(total.saturating_sub(index).min(2))
        {
            rows.push(decode_trace_row(raw)?);
        }
    }
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut out = std::io::BufWriter::new(file);
    writeln!(
        out,
        "# snapshot_id={id} count={total} stop_stage={stopped} stop_reason={stop_reason}"
    )
    .map_err(|e| e.to_string())?;
    writeln!(
        out,
        "time_us,dt_s,cmd_age_us,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v"
    )
    .map_err(|e| e.to_string())?;
    for r in rows {
        writeln!(
            out,
            "{},{:.6},{},{:.6},{:.6},{:.6},{:.3},{:.3},{:.3},{:.3},{:.3}",
            r.time_us,
            r.dt_s,
            r.cmd_age_us.map_or(String::new(), |v| v.to_string()),
            r.values[0],
            r.values[1],
            r.values[2],
            r.values[3],
            r.values[4],
            r.values[5],
            r.values[6],
            r.values[7]
        )
        .map_err(|e| e.to_string())?;
    }
    out.flush().map_err(|e| e.to_string())?;
    if resume {
        let mut req = *b"KEEL\x02\x08\0\0\0\0";
        req[6..].copy_from_slice(&id.to_le_bytes());
        let ack = exchange(link, &req)?;
        valid_header(&ack, 8, 64)?;
    }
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
            values: [1.; 11],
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
            Ok(("writing-with-pending", 17, Some(16)))
        );

        response[7] = 9;
        assert!(decode_config_persistence(&response).is_err());
    }

    #[test]
    fn older_keel_without_persistence_query_reports_unknown_durability() {
        let unsupported_reply: Result<Vec<u8>, String> =
            Err("Keel did not answer the persistence query".to_owned());
        let readback = config_persistence_readback(unsupported_reply);

        assert_eq!(readback, ("unknown", None, None));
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
        assert_eq!(row.cmd_age_us, None);
        assert_eq!(row.values[0], -0.05);
        assert_eq!(row.values[1], 1.0);
    }

    struct SimController {
        lisp: RefCell<Vec<u8>>,
        fail_next_upload: Cell<bool>,
        eeprom: RefCell<Vec<u8>>,
        eeprom_writes: Cell<u32>,
        stationary: Cell<bool>,
        identity_checked: Cell<bool>,
        config: RefCell<Config>,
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
                    values: [0.; 11],
                    pole_pairs: 0,
                }),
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
                    for (i, value) in config.values.iter().enumerate() {
                        response[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
                    }
                    response[52..54].copy_from_slice(&config.pole_pairs.to_le_bytes());
                    Ok(response)
                }
                Some(b"KEEL\x02\x0b") => {
                    let config = Config {
                        eq_mode: request[6],
                        values: std::array::from_fn(|i| f32_at(request, 8 + i * 4)),
                        pole_pairs: u16::from_le_bytes([request[52], request[53]]),
                    };
                    let physical = config.values;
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
            config: RefCell::new(Config {
                eq_mode: 0,
                values: [1.0; 11],
                pole_pairs: 15,
            }),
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
        config.values = [
            0.14, 0.62775, 80.3, 0.06, 0.0, 0.0, 0.0, 0.0, 0.0, 45.0, 63.0,
        ];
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
        invalid.values[0] = 2.5;
        assert!(exchange(&controller, &encode_config(invalid)).is_err());
        let output = std::env::temp_dir().join(format!("keel-trace-{}.csv", std::process::id()));
        download_trace(&controller, &output, false).unwrap();
        let csv = std::fs::read_to_string(&output).unwrap();
        assert!(csv.starts_with(
            "# snapshot_id=7 count=1 stop_stage=false stop_reason=0\ntime_us,dt_s,cmd_age_us,"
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
            time_us: 0,
            values: [0.; 9],
        };
        status.values[7] = 1.25;
        diagnostics.values[1] = 8.40;
        let formatted = format_status(&status, &diagnostics);
        assert!(formatted.contains("equilibrium=8.40A"));
        assert!(formatted.contains("preview=1.25A"));
    }
}
