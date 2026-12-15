use std::io::{IsTerminal, Write};
use std::thread;
use std::time::Duration;

use indicatif::{ProgressBar, ProgressStyle};
use vesc_protocol::{BeReader, BeWriter};

use crate::package_install::PackageInstallError;

mod ble;
pub(crate) mod motion;
#[cfg(test)]
mod tests;

pub use ble::BtlePackageInstallTransport;
pub use vescpkg_client::{
    DiscoveredDevice, DiscoveryTransport, FirmwareVersion, FirmwareVersionInfo, HardwareType,
    LispStatsReport, VescClientError, VescClientFailure, VescSession, discover_devices,
    open_vesc_session,
};

const RECOVERY_SET_RUNNING_TIMEOUT: Duration = Duration::from_secs(15);
// Source: third_party/vesc_tool/codeloader.cpp:1023-1024 installVescPackage()
// sleeps 500 ms, then calls VescInterface::reloadFirmware().
const POST_PACKAGE_INSTALL_SETTLE: Duration = Duration::from_millis(500);
// VESC Tool waits 6 seconds for QML and 8 seconds for Lisp, but the firmware
// acknowledges only after synchronous native shutdown and flash erasure.
const ERASE_RESPONSE_TIMEOUT: Duration = Duration::from_secs(15);
const ERASE_ATTEMPTS: usize = 2;
// Source: third_party/vesc_tool/codeloader.cpp:402-408 and 759-765
// lispUpload()/qmlUpload() wait 1000 ms per chunk write acknowledgement.
const WRITE_RESPONSE_TIMEOUT: Duration = Duration::from_secs(1);
const UPLOAD_RECONNECT_ATTEMPTS: usize = 3;
const BLE_RECONNECT_SETTLE_DELAY: Duration = Duration::from_millis(300);
// Largest chunk that keeps 1 command byte + 4 offset bytes + chunk payload
// (512 B) inside VESC's PACKET_MAX_PL_LEN (512 B).
const CHUNK_SIZE: usize = 507;
const BLE_WRITE_CHUNK_SIZE: usize = 20;
// Source: third_party/vesc_tool/codeloader.cpp:423-432 and 780-789
// writeChunk() retries chunk writes with int tries = 5.
const WRITE_RETRIES: usize = 5;
const QML_UPLOAD_LIMIT: usize = 1024 * 120;
// Source: bldc/flash_helper.c:50 (`#define QMLUI_MAX_SIZE (1024 * 128 - 8)`).
const QML_READ_MAX_SIZE: usize = 1024 * 128 - 8;
const LISP_UPLOAD_LIMIT_ESP32: usize = 1024 * 512 - 6;
const LISP_UPLOAD_LIMIT_VESC: usize = 1024 * 128 - 6;
// Source: third_party/vesc_tool/vescinterface.cpp:4120-4126 reads QML App UI
// in 400-byte chunks (5 retries, 1500 ms). Probe `(len=0, offset=0)` first to
// obtain the exact flash slot length before requesting payload bytes.
const QML_READ_CHUNK_SIZE: usize = 400;
const QML_READ_ATTEMPTS: usize = 5;
const QML_READ_TIMEOUT: Duration = Duration::from_millis(1500);

const COMM_GET_QML_UI_APP: u8 = 118;
const COMM_QMLUI_ERASE: u8 = 120;
const COMM_QMLUI_WRITE: u8 = 121;
const COMM_LISP_WRITE_CODE: u8 = 131;
const COMM_LISP_ERASE_CODE: u8 = 132;
const COMM_LISP_SET_RUNNING: u8 = 133;
const COMM_LISP_GET_STATS: u8 = 134;
const COMM_SET_APPCONF: u8 = 16;
const COMM_GET_APPCONF: u8 = 17;
// VESC Tool `commands.cpp` requests and decodes setup values 20/21 as odometer metres and uptime ms.
const COMM_GET_VALUES_SETUP_SELECTIVE: u8 = 51;
const COMM_GET_CUSTOM_CONFIG: u8 = 93;
const COMM_SET_APPCONF_NO_STORE: u8 = 149;
const FIRMWARE_SETUP_ODOMETER_UPTIME_MASK: u32 = (1 << 20) | (1 << 21);
// Source: bldc/confgenerator.c at release_6_06@94b305ec and firmware 7.0.
const APP_CONFIG_IMU_AHRS_OFFSET_6_06: usize = 226;
const APP_CONFIG_IMU_AHRS_OFFSET_7_0: usize = 232;

/// Runtime statistics returned by VESC's Lisp evaluator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LispStats {
    cpu_usage: f32,
    heap_usage: f32,
    memory_usage: f32,
    stack_usage: f32,
    result: u8,
}

/// Live firmware IMU AHRS settings returned by the app configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirmwareImuSettings {
    acceleration_confidence_decay: f32,
    mahony_kp: f32,
    mahony_ki: f32,
}

/// Read-only VESC setup values needed by device persistence checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareSetupValues {
    odometer_meters: u32,
    uptime_ms: u32,
}

impl FirmwareSetupValues {
    /// Return the firmware odometer in metres.
    #[must_use]
    pub const fn odometer_meters(self) -> u32 {
        self.odometer_meters
    }

    /// Return controller uptime in milliseconds.
    #[must_use]
    pub const fn uptime_ms(self) -> u32 {
        self.uptime_ms
    }
}

impl FirmwareImuSettings {
    /// Construct live firmware IMU AHRS settings.
    #[must_use]
    #[allow(clippy::similar_names)]
    pub const fn new(mahony_kp: f32, mahony_ki: f32, acceleration_confidence_decay: f32) -> Self {
        Self {
            acceleration_confidence_decay,
            mahony_kp,
            mahony_ki,
        }
    }

    /// Return the accelerometer-confidence decay.
    #[must_use]
    pub const fn acceleration_confidence_decay(self) -> f32 {
        self.acceleration_confidence_decay
    }

    /// Return the Mahony proportional gain.
    #[must_use]
    pub const fn mahony_kp(self) -> f32 {
        self.mahony_kp
    }

    /// Return the Mahony integral gain.
    #[must_use]
    pub const fn mahony_ki(self) -> f32 {
        self.mahony_ki
    }
}

impl LispStats {
    /// Return evaluator CPU usage as a percentage.
    #[must_use]
    pub const fn cpu_usage(self) -> f32 {
        self.cpu_usage
    }

    /// Return evaluator heap usage as a percentage.
    #[must_use]
    pub const fn heap_usage(self) -> f32 {
        self.heap_usage
    }

    /// Return evaluator memory usage as a percentage.
    #[must_use]
    pub const fn memory_usage(self) -> f32 {
        self.memory_usage
    }

    /// Return evaluator stack usage as a percentage.
    #[must_use]
    pub const fn stack_usage(self) -> f32 {
        self.stack_usage
    }

    /// Return VESC's evaluator result byte.
    #[must_use]
    pub const fn result(self) -> u8 {
        self.result
    }
}

/// Firmware QML/custom-config identity metadata returned by `COMM_FW_VERSION`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QmlAppMetadata {
    version: FirmwareVersion,
    custom_config_num: u8,
    qml_app_flags: u8,
    hw_conf_crc: Option<u32>,
}

impl QmlAppMetadata {
    /// Return the firmware major/minor version.
    #[must_use]
    pub const fn version(self) -> FirmwareVersion {
        self.version
    }

    /// Return the number of registered custom configs (`conf_custom_cfg_num()`).
    #[must_use]
    pub const fn custom_config_num(self) -> u8 {
        self.custom_config_num
    }

    /// Return the `COMM_FW_VERSION` QML App flag (`0` none, `1` embedded, `2` fullscreen).
    #[must_use]
    pub const fn qml_app_flags(self) -> u8 {
        self.qml_app_flags
    }

    /// Return `main_calc_hw_crc()` when reported by firmware, which VESC Tool uses for `hw_cache`.
    #[must_use]
    pub const fn hw_conf_crc(self) -> Option<u32> {
        self.hw_conf_crc
    }
}

fn map_client_error(error: VescClientError) -> PackageInstallError {
    PackageInstallError::Client {
        stage: error.step(),
        detail: error.detail().to_owned(),
    }
}

fn spinner_style() -> ProgressStyle {
    ProgressStyle::with_template("{spinner:.cyan} {msg} [{elapsed_precise}]")
        .expect("valid spinner template")
        .tick_strings(&["⠋", "⠙", "⠹", "⠸", "⠼", "⠴", "⠦", "⠧", "⠇", "⠏"])
}

fn bar_style() -> ProgressStyle {
    ProgressStyle::with_template(
        "{spinner:.cyan} {msg} [{bar:36.cyan/blue}] {bytes}/{total_bytes} {percent:>3}% {bytes_per_sec} {eta}",
    )
    .expect("valid progress template")
    .progress_chars("=>-")
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RetryOutcome<E> {
    Retryable(E),
    Fatal(E),
}

fn retry_unless_fatal<T, E>(
    attempts: usize,
    retry_delay: Duration,
    mut operation: impl FnMut() -> Result<T, RetryOutcome<E>>,
) -> Result<T, E> {
    debug_assert!(attempts > 0);
    for attempt in 0..attempts {
        match operation() {
            Ok(value) => return Ok(value),
            Err(RetryOutcome::Fatal(error)) => return Err(error),
            Err(RetryOutcome::Retryable(error)) => {
                if attempt + 1 == attempts {
                    return Err(error);
                }
                if !retry_delay.is_zero() {
                    thread::sleep(retry_delay);
                }
            }
        }
    }
    unreachable!("attempts > 0 guaranteed by debug_assert")
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ProgressMode {
    Hidden,
    Tty,
    PlainLog,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct ProgressEnv<'a> {
    stderr_is_tty: bool,
    force_plain: bool,
    term: Option<&'a str>,
    unset_term_is_dumb: bool,
    ci: Option<&'a str>,
    no_color: Option<&'a str>,
}

fn is_truthy_env(value: Option<&str>) -> bool {
    let Some(trimmed) = value.map(str::trim) else {
        return false;
    };
    !trimmed.is_empty()
        && !trimmed.eq_ignore_ascii_case("0")
        && !trimmed.eq_ignore_ascii_case("false")
        && !trimmed.eq_ignore_ascii_case("no")
}

fn is_dumb_term(term: Option<&str>, unset_term_is_dumb: bool) -> bool {
    let Some(trimmed) = term.map(str::trim) else {
        return unset_term_is_dumb;
    };
    trimmed.is_empty()
        || trimmed.eq_ignore_ascii_case("dumb")
        || trimmed.eq_ignore_ascii_case("unknown")
}

impl ProgressMode {
    fn resolve(show_progress: bool, env: ProgressEnv<'_>) -> Self {
        if !show_progress {
            Self::Hidden
        } else if env.force_plain
            || !env.stderr_is_tty
            || is_dumb_term(env.term, env.unset_term_is_dumb)
            || is_truthy_env(env.ci)
            || env.no_color.is_some_and(|value| !value.is_empty())
        {
            Self::PlainLog
        } else {
            Self::Tty
        }
    }

    fn from_process_env(show_progress: bool, force_plain: bool) -> Self {
        let term = std::env::var("TERM").ok();
        let ci = std::env::var("CI").ok();
        let no_color = std::env::var("NO_COLOR").ok();
        let env_plain = ["CARGO_VESCPKG_PLAIN_PROGRESS", "VESCPKG_PLAIN_PROGRESS"]
            .into_iter()
            .any(|name| {
                std::env::var(name)
                    .ok()
                    .is_some_and(|value| is_truthy_env(Some(value.as_str())))
            });
        let resolved = Self::resolve(
            show_progress,
            ProgressEnv {
                stderr_is_tty: std::io::stderr().is_terminal(),
                force_plain: force_plain || env_plain,
                term: term.as_deref(),
                unset_term_is_dumb: cfg!(not(windows)),
                ci: ci.as_deref(),
                no_color: no_color.as_deref(),
            },
        );
        if resolved == Self::Tty && indicatif::ProgressDrawTarget::stderr().is_hidden() {
            Self::PlainLog
        } else {
            resolved
        }
    }
}

struct StageReporter<'a> {
    mode: ProgressMode,
    bar: &'a ProgressBar,
    prefix: Option<&'a str>,
}

impl<'a> StageReporter<'a> {
    const fn new(mode: ProgressMode, bar: &'a ProgressBar, prefix: Option<&'a str>) -> Self {
        Self { mode, bar, prefix }
    }

    fn report(&self, stage: &str) {
        self.report_to(stage, &mut std::io::stderr());
    }

    fn info(&self, message: &str) {
        self.info_to(message, &mut std::io::stderr());
    }

    fn report_to(&self, stage: &str, writer: &mut dyn Write) {
        match self.mode {
            ProgressMode::Hidden => {}
            ProgressMode::Tty => {
                let message = match self.prefix {
                    Some(prefix) => format!("{prefix}: {stage}"),
                    None => stage.to_owned(),
                };
                self.bar.set_message(message);
            }
            ProgressMode::PlainLog => match self.prefix {
                Some(prefix) => {
                    let _ = writeln!(writer, "{prefix}: {stage}...");
                }
                None => {
                    let _ = writeln!(writer, "{stage}...");
                }
            },
        }
    }

    fn info_to(&self, message: &str, writer: &mut dyn Write) {
        match self.mode {
            ProgressMode::Hidden => {}
            ProgressMode::Tty => {
                let formatted = match self.prefix {
                    Some(prefix) => format!("{prefix}: {message}"),
                    None => message.to_owned(),
                };
                self.bar.set_message(formatted);
            }
            ProgressMode::PlainLog => match self.prefix {
                Some(prefix) => {
                    let _ = writeln!(writer, "{prefix}: {message}");
                }
                None => {
                    let _ = writeln!(writer, "{message}");
                }
            },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PlainUploadProgress {
    total_bytes: usize,
    written_bytes: usize,
    next_percent_step: usize,
}

impl PlainUploadProgress {
    const STEP_PERCENT: usize = 10;

    fn new(total_bytes: usize) -> Self {
        Self {
            total_bytes,
            written_bytes: 0,
            next_percent_step: Self::STEP_PERCENT,
        }
    }

    fn advance(&mut self, bytes: usize) -> Option<(usize, usize)> {
        self.written_bytes = self
            .written_bytes
            .saturating_add(bytes)
            .min(self.total_bytes);
        if self.total_bytes == 0 {
            return None;
        }
        let percent = self.written_bytes.saturating_mul(100) / self.total_bytes;
        if percent < self.next_percent_step || percent >= 100 {
            return None;
        }
        while self.next_percent_step <= percent {
            self.next_percent_step += Self::STEP_PERCENT;
        }
        Some((self.written_bytes, percent))
    }
}

fn build_lisp_upload_payload(
    lisp: &[u8],
    hw_type: HardwareType,
) -> Result<Vec<u8>, PackageInstallError> {
    let limit = if hw_type.is_vesc() {
        LISP_UPLOAD_LIMIT_VESC
    } else {
        LISP_UPLOAD_LIMIT_ESP32
    };

    let mut payload = Vec::with_capacity(4 + 2 + lisp.len());
    payload.extend_from_slice(
        &u32::try_from(lisp.len().saturating_sub(2))
            .expect("Lisp payload length fits VESC wire field")
            .to_be_bytes(),
    );
    payload.extend_from_slice(&crate::vesc_uart::crc16(lisp).to_be_bytes());
    payload.extend_from_slice(lisp);

    if payload.len() > limit {
        return Err(PackageInstallError::Device("not enough space".to_owned()));
    }

    Ok(payload)
}

fn parse_qml_app_chunk(
    response: &[u8],
    expected_offset: usize,
) -> Result<(usize, Vec<u8>), PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_GET_QML_UI_APP {
        return Err(malformed_reply("unexpected QML App read reply"));
    }

    let total_len = usize::try_from(read_i32_be(&mut cursor)?)
        .map_err(|_| malformed_reply("negative QML App length"))?;
    let offset = usize::try_from(read_i32_be(&mut cursor)?)
        .map_err(|_| malformed_reply("negative QML App offset"))?;
    if total_len > 0 && offset != expected_offset {
        return Err(malformed_reply("QML App chunk offset mismatch"));
    }

    Ok((total_len, cursor.to_vec()))
}

fn parse_lisp_stats(response: &[u8]) -> Result<LispStats, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_LISP_GET_STATS {
        return Err(malformed_reply("unexpected Lisp stats reply"));
    }

    Ok(LispStats {
        cpu_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        heap_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        memory_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        stack_usage: f32::from(read_i16_be(&mut cursor)?) / 100.0,
        result: read_u8(&mut cursor)?,
    })
}

fn parse_firmware_setup_values(
    response: &[u8],
) -> Result<FirmwareSetupValues, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != COMM_GET_VALUES_SETUP_SELECTIVE
        || read_u32_be(&mut cursor)? != FIRMWARE_SETUP_ODOMETER_UPTIME_MASK
    {
        return Err(malformed_reply("unexpected setup-values reply"));
    }

    let values = FirmwareSetupValues {
        odometer_meters: read_u32_be(&mut cursor)?,
        uptime_ms: read_u32_be(&mut cursor)?,
    };
    if cursor.is_empty() {
        Ok(values)
    } else {
        Err(malformed_reply("unexpected trailing setup values"))
    }
}

fn parse_simple_ack(response: &[u8], expected_command: u8) -> Result<bool, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != expected_command {
        return Err(malformed_reply("unexpected VESC reply"));
    }

    Ok(read_u8(&mut cursor)? > 0)
}

fn parse_write_ack(response: &[u8], expected_command: u8) -> Result<bool, PackageInstallError> {
    let mut cursor = response;
    if read_u8(&mut cursor)? != expected_command {
        return Err(malformed_reply("unexpected VESC reply"));
    }

    let ok = read_u8(&mut cursor)? > 0;
    let _offset = read_u32_be(&mut cursor)?;

    Ok(ok)
}

fn read_u8(cursor: &mut &[u8]) -> Result<u8, PackageInstallError> {
    Ok(take_array::<1>(cursor)?[0])
}

fn read_i16_be(cursor: &mut &[u8]) -> Result<i16, PackageInstallError> {
    Ok(i16::from_be_bytes(take_array::<2>(cursor)?))
}

fn read_u32_be(cursor: &mut &[u8]) -> Result<u32, PackageInstallError> {
    Ok(u32::from_be_bytes(take_array::<4>(cursor)?))
}

fn read_i32_be(cursor: &mut &[u8]) -> Result<i32, PackageInstallError> {
    Ok(i32::from_be_bytes(take_array::<4>(cursor)?))
}

fn take_array<const N: usize>(cursor: &mut &[u8]) -> Result<[u8; N], PackageInstallError> {
    let Some((chunk, rest)) = cursor.split_first_chunk::<N>() else {
        return Err(malformed_reply("truncated VESC reply"));
    };
    *cursor = rest;
    Ok(*chunk)
}

fn malformed_reply(reason: &str) -> PackageInstallError {
    PackageInstallError::Device(reason.to_owned())
}

#[allow(clippy::similar_names)]
fn parse_firmware_imu_settings(
    response: &[u8],
    offset: usize,
) -> Result<FirmwareImuSettings, PackageInstallError> {
    if response.first() != Some(&COMM_GET_APPCONF) {
        return Err(malformed_reply("unexpected app-config reply"));
    }

    let mut reader = BeReader::new(
        response
            .get(1 + offset..)
            .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?,
    );
    let acceleration_confidence_decay = reader
        .read_float32_auto()
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))?;
    let mahony_kp = reader
        .read_float32_auto()
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))?;
    let mahony_ki = reader
        .read_float32_auto()
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))?;

    Ok(FirmwareImuSettings {
        acceleration_confidence_decay,
        mahony_kp,
        mahony_ki,
    })
}

fn app_config_imu_ahrs_offset(version: FirmwareVersion) -> Result<usize, PackageInstallError> {
    match (version.major(), version.minor()) {
        (6, 6) => Ok(APP_CONFIG_IMU_AHRS_OFFSET_6_06),
        (7, 0) => Ok(APP_CONFIG_IMU_AHRS_OFFSET_7_0),
        _ => Err(malformed_reply("unsupported app-config layout")),
    }
}

fn patch_firmware_imu_settings(
    app_config: &mut [u8],
    offset: usize,
    settings: FirmwareImuSettings,
) -> Result<(), PackageInstallError> {
    let tail = app_config
        .get_mut(offset..)
        .ok_or_else(|| malformed_reply("truncated app-config IMU settings"))?;
    let mut writer = BeWriter::new(tail);
    writer
        .write_float32_auto(settings.acceleration_confidence_decay())
        .and_then(|()| writer.write_float32_auto(settings.mahony_kp()))
        .and_then(|()| writer.write_float32_auto(settings.mahony_ki()))
        .map_err(|_| malformed_reply("truncated app-config IMU settings"))
}

fn build_qml_upload_payload(qml: &[u8], fullscreen: bool) -> Result<Vec<u8>, PackageInstallError> {
    let fullscreen_flag = if fullscreen { 2_u16 } else { 1_u16 };
    let mut crc_input = Vec::with_capacity(2 + qml.len());
    crc_input.extend_from_slice(&fullscreen_flag.to_be_bytes());
    crc_input.extend_from_slice(qml);

    let mut payload = Vec::with_capacity(4 + 2 + crc_input.len());
    payload.extend_from_slice(
        &u32::try_from(qml.len())
            .expect("QML payload length fits VESC wire field")
            .to_be_bytes(),
    );
    payload.extend_from_slice(&crate::vesc_uart::crc16(&crc_input).to_be_bytes());
    payload.extend_from_slice(&crc_input);

    if payload.len() > QML_UPLOAD_LIMIT {
        return Err(PackageInstallError::Device("not enough space".to_owned()));
    }

    Ok(payload)
}
