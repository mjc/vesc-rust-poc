//! Host-side VESC package install protocol.
//!
//! Package construction and `.vescpkg` decoding live in this crate.
//! Device install is a CLI concern because it owns transport, firmware state,
//! and operator-facing recovery behavior.

use std::fmt;
use std::io::Read;
use std::path::Path;

use crate::loopback::LoopbackTarget;
use crate::package_transport::BtlePackageInstallTransport;
use flate2::read::ZlibDecoder;

const PACKAGE_ERASE_BYTES: usize = 16;
const MAX_DECOMPRESSED_QML_BYTES: usize = 2 * 1024 * 1024;

pub use crate::package::Package as VescPackage;
pub use crate::package_format::PackageCompression;

/// Steps emitted while installing or erasing a package over the firmware transport.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PackageInstallStep {
    /// Reserve flash space for the package's QML App UI payload.
    EraseQml {
        /// Total QML erase size in bytes.
        bytes: usize,
    },
    /// Write the compressed QML App UI payload.
    UploadQml {
        /// Compressed QML payload size in bytes.
        bytes: usize,
        /// Whether the uploaded QML App UI should run fullscreen.
        fullscreen: bool,
    },
    /// Reserve flash space for the package's Lisp payload.
    EraseLisp {
        /// Total Lisp erase size in bytes.
        bytes: usize,
    },
    /// Write the package's Lisp payload.
    UploadLisp {
        /// Lisp payload size in bytes.
        bytes: usize,
    },
    /// Toggle the installed Lisp package's running state.
    SetRunning {
        /// Desired running state after install.
        running: bool,
    },
    /// Ask the firmware to reload package state after the transfer completes.
    ReloadFirmware,
}

impl PackageInstallStep {
    fn label(&self) -> String {
        match self {
            Self::EraseQml { bytes } => format!("erase QML {bytes} bytes"),
            Self::UploadQml { bytes, .. } => format!("upload QML {bytes} bytes"),
            Self::EraseLisp { bytes } => format!("erase Lisp {bytes} bytes"),
            Self::UploadLisp { bytes } => format!("upload Lisp {bytes} bytes"),
            Self::SetRunning { running } => format!("set Lisp running {running}"),
            Self::ReloadFirmware => "reload firmware".to_owned(),
        }
    }
}

/// Options controlling how a package is installed onto the controller.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PackageInstallOptions {
    /// Skip erasing and uploading QML when the controller already has a QML App UI.
    pub skip_qml: bool,
    /// Compression strategy used for the QML App UI `qCompress` upload payload.
    pub compression: PackageCompression,
    /// Emit newline-delimited plain-text progress instead of terminal spinners and bars.
    pub plain_progress: bool,
}

/// Summary of the package operations issued to the target.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackageInstallReport {
    /// Package name reported by the install or erase flow.
    pub package_name: String,
    /// Ordered transport operations that were performed.
    pub steps: Vec<PackageInstallStep>,
}

/// Errors produced while translating a package into firmware install steps.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PackageInstallError {
    /// Host-side I/O failed while preparing package payloads.
    Io(String),
    /// The device rejected or failed a transport operation.
    Device(String),
    /// A shared VESC client operation failed at a known lifecycle stage.
    Client {
        /// Stage reported by the shared host client.
        stage: crate::package_transport::VescClientFailure,
        /// Diagnostic detail from the failed operation.
        detail: String,
    },
    /// The package bytes failed structural validation before install.
    InvalidPackage(&'static str),
    /// The `.vescpkg` archive wire framing was malformed.
    Wire(crate::package_wire::WireError),
    /// A `.vescpkg` archive field was malformed or duplicated.
    InvalidField(String),
}

impl fmt::Display for PackageInstallError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(reason) => write!(f, "io error: {reason}"),
            Self::Device(reason) => write!(f, "device error: {reason}"),
            Self::Client { stage, detail } => write!(
                f,
                "device {}: {detail}",
                match stage {
                    crate::package_transport::VescClientFailure::Discovery => "discovery",
                    crate::package_transport::VescClientFailure::Connect => "connect",
                    crate::package_transport::VescClientFailure::MtuServiceSetup =>
                        "BLE service setup",
                    crate::package_transport::VescClientFailure::FirmwareHandshake =>
                        "firmware handshake",
                    crate::package_transport::VescClientFailure::Write => "write",
                    crate::package_transport::VescClientFailure::ReplyTimeout => "reply timeout",
                    crate::package_transport::VescClientFailure::ProtocolDecode => "reply decode",
                    crate::package_transport::VescClientFailure::Disconnect => "disconnect",
                }
            ),
            Self::InvalidPackage(reason) => write!(f, "invalid VESC package: {reason}"),
            Self::Wire(error) => error.fmt(f),
            Self::InvalidField(reason) => write!(f, "invalid VESC package field: {reason}"),
        }
    }
}

impl std::error::Error for PackageInstallError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Wire(error) => Some(error),
            Self::Io(_)
            | Self::Device(_)
            | Self::Client { .. }
            | Self::InvalidPackage(_)
            | Self::InvalidField(_) => None,
        }
    }
}

impl From<crate::package::PackageError> for PackageInstallError {
    fn from(error: crate::package::PackageError) -> Self {
        match error {
            crate::package::PackageError::Io(error) => Self::Io(error.to_string()),
            crate::package::PackageError::InvalidPackage(reason) => Self::InvalidPackage(reason),
            crate::package::PackageError::Wire(error) => Self::Wire(error),
            crate::package::PackageError::InvalidField(reason) => Self::InvalidField(reason),
        }
    }
}

/// Firmware-side transport operations needed to install or erase a package.
pub trait PackageInstallTransport {
    /// Returns whether a QML App UI is already present on the target.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the target cannot be queried.
    fn has_qml_app(&self) -> Result<bool, PackageInstallError>;
    /// Erases enough space for a QML App UI payload of `bytes` bytes.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the erase command fails.
    fn erase_qml(&self, bytes: usize) -> Result<(), PackageInstallError>;
    /// Uploads a compressed QML App UI payload and its fullscreen setting.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the upload command fails.
    fn upload_qml(&self, qml: &[u8], fullscreen: bool) -> Result<(), PackageInstallError>;
    /// Erases enough space for a Lisp payload of `bytes` bytes.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the erase command fails.
    fn erase_lisp(&self, bytes: usize) -> Result<(), PackageInstallError>;
    /// Uploads the Lisp payload bytes.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the upload command fails.
    fn upload_lisp(&self, lisp: &[u8]) -> Result<(), PackageInstallError>;
    /// Enables or disables the installed Lisp package.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the target rejects the state change.
    fn set_running(&self, running: bool) -> Result<(), PackageInstallError>;
    /// Requests a firmware reload after package changes complete.
    ///
    /// # Errors
    ///
    /// Returns a transport error when the reload command fails.
    fn reload_firmware(&self) -> Result<(), PackageInstallError>;
}

#[derive(Debug, Clone, Copy)]
enum PackageInstallAction<'a> {
    EraseQml { bytes: usize },
    UploadQml { qml: &'a [u8], fullscreen: bool },
    EraseLisp { bytes: usize },
    UploadLisp { lisp: &'a [u8] },
    SetLispRunning,
}

impl PackageInstallAction<'_> {
    #[must_use]
    fn step(self) -> PackageInstallStep {
        match self {
            Self::EraseQml { bytes } => PackageInstallStep::EraseQml { bytes },
            Self::UploadQml { qml, fullscreen } => PackageInstallStep::UploadQml {
                bytes: qml.len(),
                fullscreen,
            },
            Self::EraseLisp { bytes } => PackageInstallStep::EraseLisp { bytes },
            Self::UploadLisp { lisp } => PackageInstallStep::UploadLisp { bytes: lisp.len() },
            Self::SetLispRunning => PackageInstallStep::SetRunning { running: true },
        }
    }

    fn execute<T: PackageInstallTransport>(self, transport: &T) -> Result<(), PackageInstallError> {
        match self {
            Self::EraseQml { bytes } => transport.erase_qml(bytes),
            Self::UploadQml { qml, fullscreen } => transport.upload_qml(qml, fullscreen),
            Self::EraseLisp { bytes } => transport.erase_lisp(bytes),
            Self::UploadLisp { lisp } => transport.upload_lisp(lisp),
            // VESC Tool treats a device-side rejection as a successful set-running request.
            Self::SetLispRunning => match transport.set_running(true) {
                Ok(()) | Err(PackageInstallError::Device(_)) => Ok(()),
                Err(error) => Err(error),
            },
        }
    }
}

struct PackageInstallAttempt<'a, T> {
    transport: &'a T,
    steps: Vec<PackageInstallStep>,
    first_error: Option<PackageInstallError>,
}

impl<'a, T: PackageInstallTransport> PackageInstallAttempt<'a, T> {
    #[must_use]
    fn new(transport: &'a T) -> Self {
        Self {
            transport,
            steps: Vec::new(),
            first_error: None,
        }
    }

    fn run(mut self, action: PackageInstallAction<'_>) -> Self {
        if self.first_error.is_none() {
            self.run_action(action);
        }
        self
    }

    fn run_always(mut self, action: PackageInstallAction<'_>) -> Self {
        self.run_action(action);
        self
    }

    fn fail(mut self, error: PackageInstallError) -> Self {
        self.first_error.get_or_insert(error);
        self
    }

    fn reload(mut self) -> Self {
        match self.transport.reload_firmware() {
            Ok(()) => self.steps.push(PackageInstallStep::ReloadFirmware),
            Err(error) => {
                self.first_error
                    .get_or_insert_with(|| step_error("reload firmware", error));
            }
        }
        self
    }

    fn require_qml_app(mut self, required: bool) -> Self {
        if required && self.first_error.is_none() {
            match self.transport.has_qml_app() {
                Ok(true) => {}
                Ok(false) => {
                    self.first_error = Some(PackageInstallError::Device(
                        "QML App UI is not present after firmware reload".to_owned(),
                    ));
                }
                Err(error) => self.first_error = Some(step_error("verify QML App UI", error)),
            }
        }
        self
    }

    fn finish(self, package_name: String) -> Result<PackageInstallReport, PackageInstallError> {
        self.first_error.map_or_else(
            || {
                Ok(PackageInstallReport {
                    package_name,
                    steps: self.steps,
                })
            },
            Err,
        )
    }

    fn run_action(&mut self, action: PackageInstallAction<'_>) {
        let step = action.step();
        match action.execute(self.transport) {
            Ok(()) => self.steps.push(step),
            Err(error) => {
                self.first_error
                    .get_or_insert_with(|| step_error(step.label(), error));
            }
        }
    }
}

/// Reads and decodes a package from a filesystem path.
///
/// # Errors
///
/// Returns an error when the file cannot be read or is not a valid package.
pub fn read_package_from_path(path: impl AsRef<Path>) -> Result<VescPackage, PackageInstallError> {
    VescPackage::read(path).map_err(Into::into)
}

/// Decodes raw package bytes into an installable VESC package model.
///
/// # Errors
///
/// Returns an error when the bytes do not contain a valid package.
pub fn decode_package(data: &[u8]) -> Result<VescPackage, PackageInstallError> {
    VescPackage::from_bytes(data).map_err(Into::into)
}

/// Opens BLE, installs a package from disk, and closes the transport.
///
/// # Errors
///
/// Returns an error when package decoding, BLE setup, or installation fails.
pub fn install_over_ble(
    package_path: impl AsRef<Path>,
    target: LoopbackTarget,
) -> Result<PackageInstallReport, PackageInstallError> {
    install_over_ble_with_options(package_path, target, PackageInstallOptions::default())
}

/// Opens BLE, installs a package from disk using `options`, and closes the transport.
///
/// # Errors
///
/// Returns an error when package decoding, BLE setup, or installation fails.
pub fn install_over_ble_with_options(
    package_path: impl AsRef<Path>,
    target: LoopbackTarget,
    options: PackageInstallOptions,
) -> Result<PackageInstallReport, PackageInstallError> {
    let package = read_package_from_path(package_path)?;
    with_open_transport(
        target,
        OpenMode::Preflight,
        options.plain_progress,
        |transport| install_package_with_options(&package, transport, options),
    )
}

/// Opens a preflighted BLE session and starts or stops the installed Lisp package.
pub fn set_lisp_running_over_ble_with_options(
    target: LoopbackTarget,
    running: bool,
    plain_progress: bool,
) -> Result<(), PackageInstallError> {
    with_open_transport(target, OpenMode::Preflight, plain_progress, |transport| {
        transport.set_lisp_running_checked(running)
    })
}

/// Opens BLE, erases the installed package, and closes the transport.
///
/// # Errors
///
/// Returns an error when BLE setup or package erasure fails.
pub fn erase_over_ble(
    target: LoopbackTarget,
    no_preflight: bool,
) -> Result<PackageInstallReport, PackageInstallError> {
    erase_over_ble_with_options(target, no_preflight, false)
}

/// Opens BLE, erases the installed package with explicit progress options, and closes the transport.
///
/// # Errors
///
/// Returns an error when BLE setup or package erasure fails.
pub fn erase_over_ble_with_options(
    target: LoopbackTarget,
    no_preflight: bool,
    plain_progress: bool,
) -> Result<PackageInstallReport, PackageInstallError> {
    let open_mode = if no_preflight {
        OpenMode::NoPreflightRecovery
    } else {
        OpenMode::Preflight
    };

    with_open_transport(target, open_mode, plain_progress, |transport| {
        if no_preflight {
            eprintln!("package erase recovery: best-effort stop before erase");
            if let Err(error) = transport.stop_running_recovery() {
                eprintln!("package erase recovery: stop did not ack: {error}");
            }
        }

        erase_package(transport)
    })
}

/// Installs a validated package using the same operation order as VESC Tool.
///
/// # Errors
///
/// Returns an error when validation or any transport operation fails.
pub fn install_package<T: PackageInstallTransport>(
    package: &VescPackage,
    transport: &T,
) -> Result<PackageInstallReport, PackageInstallError> {
    install_package_with_options(package, transport, PackageInstallOptions::default())
}

/// Installs a validated package with explicit transfer options.
///
/// # Errors
///
/// Returns an error when validation, `--skip-qml` preconditions, or any transport
/// operation fails.
pub fn install_package_with_options<T: PackageInstallTransport>(
    package: &VescPackage,
    transport: &T,
    options: PackageInstallOptions,
) -> Result<PackageInstallReport, PackageInstallError> {
    let package = checked_package(package)?;
    let qml = if options.skip_qml && package.qml_app_ui.is_some() {
        None
    } else {
        package
            .qml_app_ui
            .as_ref()
            .map(|app_ui| {
                qml_compress(&app_ui.source, options.compression)
                    .map(|qml| (qml, app_ui.mode.is_fullscreen()))
            })
            .transpose()?
    };
    let attempt = PackageInstallAttempt::new(transport);

    let (attempt, qml_actions, requires_qml_app) = match qml.as_ref() {
        Some((qml, fullscreen)) => (
            attempt,
            [
                Some(PackageInstallAction::EraseQml {
                    bytes: qml.len() + 100,
                }),
                Some(PackageInstallAction::UploadQml {
                    qml: qml.as_slice(),
                    fullscreen: *fullscreen,
                }),
            ],
            true,
        ),
        None if options.skip_qml => match transport.has_qml_app() {
            Ok(true) => (attempt, [None, None], true),
            Ok(false) => (
                attempt.fail(PackageInstallError::Device(
                    "cannot --skip-qml: target does not currently have a QML App UI installed"
                        .to_owned(),
                )),
                [None, None],
                true,
            ),
            Err(error) => (
                attempt.fail(step_error("read QML App UI state", error)),
                [None, None],
                true,
            ),
        },
        None => match transport.has_qml_app() {
            Ok(true) => (
                attempt,
                [
                    Some(PackageInstallAction::EraseQml {
                        bytes: PACKAGE_ERASE_BYTES,
                    }),
                    None,
                ],
                false,
            ),
            Ok(false) => (attempt, [None, None], false),
            Err(error) => (
                attempt.fail(step_error("read QML App UI state", error)),
                [None, None],
                false,
            ),
        },
    };

    let lisp = (!package.lisp_data.is_empty()).then_some(package.lisp_data.as_slice());
    let lisp_actions = [
        Some(PackageInstallAction::EraseLisp {
            bytes: lisp.map_or(PACKAGE_ERASE_BYTES, |data| data.len() + 100),
        }),
        lisp.map(|lisp| PackageInstallAction::UploadLisp { lisp }),
        lisp.map(|_| PackageInstallAction::SetLispRunning),
    ];

    qml_actions
        .into_iter()
        .chain(lisp_actions)
        .flatten()
        .fold(attempt, PackageInstallAttempt::run)
        .reload()
        .require_qml_app(requires_qml_app)
        .finish(package.name.clone())
}

/// Erases any installed package payloads from the target and reloads firmware state.
///
/// # Errors
///
/// Returns an error when any erase or reload operation fails.
pub fn erase_package<T: PackageInstallTransport>(
    transport: &T,
) -> Result<PackageInstallReport, PackageInstallError> {
    // Source: third_party/vesc_tool/codeloader.cpp:1072-1090.
    // uninstallVescPackage() erases Lisp, then QML, then reloads firmware.
    PackageInstallAttempt::new(transport)
        .run_always(PackageInstallAction::EraseLisp {
            bytes: PACKAGE_ERASE_BYTES,
        })
        .run_always(PackageInstallAction::EraseQml {
            bytes: PACKAGE_ERASE_BYTES,
        })
        .reload()
        .finish("installed package".to_owned())
}

fn checked_package(package: &VescPackage) -> Result<&VescPackage, PackageInstallError> {
    package.validate_for_install()?;
    Ok(package)
}

pub(crate) fn qml_with_vesc_imports(script: &str) -> String {
    // Source: third_party/vesc_tool/codeloader.cpp:750-754.
    format!("import Vedder.vesc.vescinterface 1.0;import \"qrc:/mobile\";{script}")
}

pub(crate) fn qml_compress(
    script: &str,
    compression: PackageCompression,
) -> Result<Vec<u8>, PackageInstallError> {
    let raw = qml_with_vesc_imports(script);
    if raw.len() > MAX_DECOMPRESSED_QML_BYTES {
        return Err(PackageInstallError::Device(format!(
            "QML source length {} exceeds {MAX_DECOMPRESSED_QML_BYTES} bytes",
            raw.len()
        )));
    }
    crate::package_format::q_compress(raw.as_bytes(), compression)
        .map_err(|error| PackageInstallError::Io(error.to_string()))
}

/// Decode a length-prefixed, compressed QML readback, including the VESC imports.
///
/// # Errors
///
/// Returns an error for invalid framing, oversized output, corrupt data or invalid UTF-8.
pub fn qml_uncompress(data: &[u8]) -> Result<String, PackageInstallError> {
    let Some((prefix, compressed)) = data.split_first_chunk::<4>() else {
        return Err(PackageInstallError::Device(
            "QML payload is shorter than the 4-byte qCompress length prefix".to_owned(),
        ));
    };

    let expected_len = u32::from_be_bytes(*prefix) as usize;
    if expected_len > MAX_DECOMPRESSED_QML_BYTES {
        return Err(PackageInstallError::Device(format!(
            "QML decompressed length {expected_len} exceeds {MAX_DECOMPRESSED_QML_BYTES} bytes"
        )));
    }

    let mut decoder = ZlibDecoder::new(compressed).take(expected_len as u64 + 1);
    let mut bytes = Vec::with_capacity(expected_len.min(256 * 1024));
    decoder
        .read_to_end(&mut bytes)
        .map_err(|error| PackageInstallError::Device(format!("QML inflate failed: {error}")))?;
    if bytes.len() != expected_len {
        return Err(PackageInstallError::Device(format!(
            "QML decompressed length mismatch: expected {expected_len}, got {}",
            bytes.len()
        )));
    }

    String::from_utf8(bytes)
        .map_err(|error| PackageInstallError::Device(format!("QML payload is not UTF-8: {error}")))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OpenMode {
    Preflight,
    NoPreflightRecovery,
}

fn with_open_transport<R>(
    target: LoopbackTarget,
    open_mode: OpenMode,
    plain_progress: bool,
    run: impl FnOnce(&BtlePackageInstallTransport) -> Result<R, PackageInstallError>,
) -> Result<R, PackageInstallError> {
    let transport = BtlePackageInstallTransport::new_with_progress_mode(plain_progress)?;
    match open_mode {
        OpenMode::Preflight => transport.open(target)?,
        OpenMode::NoPreflightRecovery => transport.open_without_preflight(target)?,
    }

    let result = run(&transport);
    transport.close();
    result
}

fn step_error(step: impl AsRef<str>, error: PackageInstallError) -> PackageInstallError {
    match error {
        PackageInstallError::Device(reason) => {
            PackageInstallError::Device(format!("{}: {reason}", step.as_ref()))
        }
        PackageInstallError::Io(reason) => {
            PackageInstallError::Io(format!("{}: {reason}", step.as_ref()))
        }
        PackageInstallError::Client { stage, detail } => PackageInstallError::Client {
            stage,
            detail: format!("{}: {detail}", step.as_ref()),
        },
        PackageInstallError::InvalidPackage(reason) => PackageInstallError::InvalidPackage(reason),
        PackageInstallError::Wire(error) => PackageInstallError::Wire(error),
        PackageInstallError::InvalidField(reason) => {
            PackageInstallError::InvalidField(format!("{}: {reason}", step.as_ref()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        PackageCompression, PackageInstallAction, PackageInstallAttempt, PackageInstallError,
        PackageInstallOptions, PackageInstallStep, PackageInstallTransport, decode_package,
        erase_package, install_package, install_package_with_options,
    };
    use flate2::{Compression, write::ZlibEncoder};
    use std::cell::{Cell, RefCell};
    use std::io::Write;

    #[derive(Debug, Default)]
    struct FakePackageInstallTransport {
        reject_erase_lisp: Cell<bool>,
        reject_set_running_true: Cell<bool>,
        fail_set_running_true_io: Cell<bool>,
        fail_has_qml_app: Cell<bool>,
        qml_app_present: Cell<bool>,
        hide_qml_app: Cell<bool>,
        hide_qml_on_reload: Cell<bool>,
        steps: RefCell<Vec<PackageInstallStep>>,
    }

    impl FakePackageInstallTransport {
        fn reject_erase_lisp(&self) {
            self.reject_erase_lisp.set(true);
        }
        fn reject_set_running_true(&self) {
            self.reject_set_running_true.set(true);
        }
        fn fail_set_running_true_io(&self) {
            self.fail_set_running_true_io.set(true);
        }
        fn fail_has_qml_app(&self) {
            self.fail_has_qml_app.set(true);
        }
        fn hide_qml_app(&self) {
            self.hide_qml_app.set(true);
        }
        fn hide_qml_on_reload(&self) {
            self.hide_qml_on_reload.set(true);
        }
    }

    impl PackageInstallTransport for FakePackageInstallTransport {
        fn has_qml_app(&self) -> Result<bool, PackageInstallError> {
            if self.fail_has_qml_app.get() {
                return Err(PackageInstallError::Device(
                    "failed to read firmware state".to_owned(),
                ));
            }
            Ok(self.qml_app_present.get() && !self.hide_qml_app.get())
        }

        fn erase_qml(&self, bytes: usize) -> Result<(), PackageInstallError> {
            self.qml_app_present.set(false);
            self.steps
                .borrow_mut()
                .push(PackageInstallStep::EraseQml { bytes });
            Ok(())
        }

        fn upload_qml(&self, qml: &[u8], fullscreen: bool) -> Result<(), PackageInstallError> {
            self.qml_app_present.set(true);
            self.steps.borrow_mut().push(PackageInstallStep::UploadQml {
                bytes: qml.len(),
                fullscreen,
            });
            Ok(())
        }

        fn erase_lisp(&self, bytes: usize) -> Result<(), PackageInstallError> {
            self.steps
                .borrow_mut()
                .push(PackageInstallStep::EraseLisp { bytes });
            if self.reject_erase_lisp.get() {
                Err(PackageInstallError::Device(
                    "device rejected the package erase".to_owned(),
                ))
            } else {
                Ok(())
            }
        }

        fn upload_lisp(&self, lisp: &[u8]) -> Result<(), PackageInstallError> {
            self.steps
                .borrow_mut()
                .push(PackageInstallStep::UploadLisp { bytes: lisp.len() });
            Ok(())
        }

        fn set_running(&self, running: bool) -> Result<(), PackageInstallError> {
            self.steps
                .borrow_mut()
                .push(PackageInstallStep::SetRunning { running });
            if running && self.reject_set_running_true.get() {
                return Err(PackageInstallError::Device(
                    "device rejected the package write".to_owned(),
                ));
            }
            if running && self.fail_set_running_true_io.get() {
                return Err(PackageInstallError::Io(
                    "failed to write set-running command".to_owned(),
                ));
            }
            Ok(())
        }

        fn reload_firmware(&self) -> Result<(), PackageInstallError> {
            self.steps
                .borrow_mut()
                .push(PackageInstallStep::ReloadFirmware);
            if self.hide_qml_on_reload.get() {
                self.qml_app_present.set(false);
            }
            Ok(())
        }
    }

    fn build_package_bytes() -> Vec<u8> {
        let mut data = Vec::new();
        write_string(&mut data, "VESC Packet");
        write_field(&mut data, "name", b"A minimal package");
        write_field(&mut data, "qmlFile", b"import QtQuick 2.15\nItem {}\n");
        write_field(
            &mut data,
            "lispData",
            b"(load-native-lib \"src/package_lib.bin\")\n",
        );
        write_field(&mut data, "qmlIsFullscreen", &[1]);
        q_compress(&data)
    }

    fn write_string(buf: &mut Vec<u8>, value: &str) {
        buf.extend_from_slice(value.as_bytes());
        buf.push(0);
    }

    fn write_field(buf: &mut Vec<u8>, name: &str, data: &[u8]) {
        write_string(buf, name);
        buf.extend_from_slice(
            &i32::try_from(data.len())
                .expect("test package field length fits VESC wire field")
                .to_be_bytes(),
        );
        buf.extend_from_slice(data);
    }

    fn q_compress(data: &[u8]) -> Vec<u8> {
        let mut encoder = ZlibEncoder::new(Vec::new(), Compression::best());
        encoder.write_all(data).expect("write compressed package");
        let compressed = encoder.finish().expect("finish compressed package");

        u32::try_from(data.len())
            .expect("test package length fits VESC wire field")
            .to_be_bytes()
            .into_iter()
            .chain(compressed)
            .collect()
    }

    #[test]
    fn attempt_stops_after_error_and_still_reloads() {
        let transport = FakePackageInstallTransport::default();
        transport.reject_erase_lisp();

        let error = PackageInstallAttempt::new(&transport)
            .run(PackageInstallAction::EraseLisp {
                bytes: super::PACKAGE_ERASE_BYTES,
            })
            .run(PackageInstallAction::EraseQml {
                bytes: super::PACKAGE_ERASE_BYTES,
            })
            .reload()
            .finish("Float Out Boy".to_owned())
            .expect_err("install should fail");

        assert!(error.to_string().contains("erase Lisp 16 bytes"));
        assert_eq!(
            &*transport.steps.borrow(),
            &[
                PackageInstallStep::EraseLisp {
                    bytes: super::PACKAGE_ERASE_BYTES,
                },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn decodes_a_compressed_vesc_package() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let qml = package.qml_app_ui.as_ref().expect("QML App UI");

        assert_eq!(package.name, "A minimal package");
        assert_eq!(qml.source, "import QtQuick 2.15\nItem {}\n");
        assert_eq!(qml.mode, crate::package::QmlAppUiMode::Fullscreen);
        assert!(package.validate_for_install().is_ok());
    }

    #[test]
    fn installer_runs_install_and_erase() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();

        install_package(&package, &transport).expect("install");
        erase_package(&transport).expect("erase");
        assert_eq!(transport.steps.borrow().len(), 9);
    }

    #[test]
    fn installs_package_in_vesc_tool_order() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        let qml = package.qml_app_ui.as_ref().expect("QML App UI");
        let qml = super::qml_compress(&qml.source, PackageCompression::default()).expect("qml");

        let report = install_package(&package, &transport).expect("report");

        // Source: third_party/vesc_tool/codeloader.cpp:982-1024
        // installVescPackage() runs QML erase/upload, Lisp erase/upload,
        // lispSetRunning(1), then sleep/reload.
        assert_eq!(
            report.steps,
            vec![
                PackageInstallStep::EraseQml {
                    bytes: qml.len() + 100
                },
                PackageInstallStep::UploadQml {
                    bytes: qml.len(),
                    fullscreen: true
                },
                PackageInstallStep::EraseLisp {
                    bytes: package.lisp_data.len() + 100
                },
                PackageInstallStep::UploadLisp {
                    bytes: package.lisp_data.len()
                },
                PackageInstallStep::SetRunning { running: true },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn install_rejects_a_missing_qml_app_after_reload() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.hide_qml_app();

        let error = install_package(&package, &transport).expect_err("missing QML App UI");

        assert!(
            error
                .to_string()
                .contains("not present after firmware reload")
        );
    }

    #[test]
    fn install_ignores_set_running_rejection_like_vesc_tool() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.reject_set_running_true();

        let report = install_package(&package, &transport).expect("report");

        // Source: third_party/vesc_tool/codeloader.cpp:1014-1016 and
        // third_party/vesc_tool/commands.cpp:2234-2240. VESC Tool sends
        // lispSetRunning(1) and does not wait for lispRunningResRx.
        assert!(
            report
                .steps
                .contains(&PackageInstallStep::SetRunning { running: true })
        );
        assert_eq!(
            report.steps.last(),
            Some(&PackageInstallStep::ReloadFirmware)
        );
    }

    #[test]
    fn install_reports_set_running_host_io_failures() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.fail_set_running_true_io();

        let error = install_package(&package, &transport).expect_err("install should fail");

        assert!(matches!(error, PackageInstallError::Io(_)));
        assert!(error.to_string().contains("set Lisp running true"));
        assert!(error.to_string().contains("failed to write set-running"));
    }

    #[test]
    fn install_reloads_after_lisp_erase_failure_like_vesc_tool() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.reject_erase_lisp();
        let qml = package.qml_app_ui.as_ref().expect("QML App UI");
        let qml = super::qml_compress(&qml.source, PackageCompression::default()).expect("qml");

        let error = install_package(&package, &transport).expect_err("install should fail");

        assert!(error.to_string().contains(&format!(
            "erase Lisp {} bytes",
            package.lisp_data.len() + 100
        )));
        // Source: third_party/vesc_tool/codeloader.cpp:982-1024
        // QML writes complete before the later Lisp erase fails; reload still runs.
        assert_eq!(
            &*transport.steps.borrow(),
            &[
                PackageInstallStep::EraseQml {
                    bytes: qml.len() + 100,
                },
                PackageInstallStep::UploadQml {
                    bytes: qml.len(),
                    fullscreen: true,
                },
                PackageInstallStep::EraseLisp {
                    bytes: package.lisp_data.len() + 100,
                },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn erases_package_in_vesc_tool_order() {
        let transport = FakePackageInstallTransport::default();
        let report = erase_package(&transport).expect("report");
        assert_eq!(report.package_name, "installed package");
        // Source: third_party/vesc_tool/codeloader.cpp:1083-1089
        // uninstallVescPackage() erases Lisp, QML, then reloads.
        assert_eq!(
            &*transport.steps.borrow(),
            &[
                PackageInstallStep::EraseLisp {
                    bytes: super::PACKAGE_ERASE_BYTES,
                },
                PackageInstallStep::EraseQml {
                    bytes: super::PACKAGE_ERASE_BYTES,
                },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn erase_package_reloads_after_lisp_erase_failure() {
        let transport = FakePackageInstallTransport::default();
        transport.reject_erase_lisp();

        let error = erase_package(&transport).expect_err("erase should fail");

        assert!(error.to_string().contains("erase Lisp 16 bytes"));
        // Source: third_party/vesc_tool/codeloader.cpp:1083-1089
        // QML erase and reload still run after the Lisp erase reports failure.
        assert_eq!(
            &*transport.steps.borrow(),
            &[
                PackageInstallStep::EraseLisp {
                    bytes: super::PACKAGE_ERASE_BYTES,
                },
                PackageInstallStep::EraseQml {
                    bytes: super::PACKAGE_ERASE_BYTES,
                },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn skips_qml_erase_and_upload_when_target_already_has_qml_app() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.qml_app_present.set(true);

        let report = install_package_with_options(
            &package,
            &transport,
            PackageInstallOptions {
                skip_qml: true,
                ..PackageInstallOptions::default()
            },
        )
        .expect("install with skip_qml");

        assert_eq!(report.package_name, "A minimal package");
        assert_eq!(
            &*transport.steps.borrow(),
            &[
                PackageInstallStep::EraseLisp {
                    bytes: package.lisp_data.len() + 100,
                },
                PackageInstallStep::UploadLisp {
                    bytes: package.lisp_data.len(),
                },
                PackageInstallStep::SetRunning { running: true },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn rejects_skip_qml_before_erasing_lisp_when_target_lacks_qml_app() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();

        let error = install_package_with_options(
            &package,
            &transport,
            PackageInstallOptions {
                skip_qml: true,
                ..PackageInstallOptions::default()
            },
        )
        .expect_err("skip_qml without existing QML must fail");

        assert!(error.to_string().contains("--skip-qml"), "{error}");
        assert_eq!(
            &*transport.steps.borrow(),
            &[PackageInstallStep::ReloadFirmware]
        );
    }

    #[test]
    fn skip_qml_preserves_existing_device_qml_for_lisp_only_package() {
        let mut data = Vec::new();
        write_string(&mut data, "VESC Packet");
        write_field(&mut data, "name", b"Lisp only package");
        write_field(
            &mut data,
            "lispData",
            b"(load-native-lib \"src/package_lib.bin\")\n",
        );
        let package = decode_package(&q_compress(&data)).expect("lisp-only package");
        let transport = FakePackageInstallTransport::default();
        transport.qml_app_present.set(true);

        let report = install_package_with_options(
            &package,
            &transport,
            PackageInstallOptions {
                skip_qml: true,
                ..PackageInstallOptions::default()
            },
        )
        .expect("skip_qml should preserve existing device QML for lisp-only package");

        assert_eq!(
            report.steps,
            vec![
                PackageInstallStep::EraseLisp {
                    bytes: package.lisp_data.len() + 100,
                },
                PackageInstallStep::UploadLisp {
                    bytes: package.lisp_data.len(),
                },
                PackageInstallStep::SetRunning { running: true },
                PackageInstallStep::ReloadFirmware,
            ]
        );
    }

    #[test]
    fn rejects_skip_qml_before_erasing_lisp_for_lisp_only_package_when_target_lacks_qml_app() {
        let mut data = Vec::new();
        write_string(&mut data, "VESC Packet");
        write_field(&mut data, "name", b"Lisp only package");
        write_field(
            &mut data,
            "lispData",
            b"(load-native-lib \"src/package_lib.bin\")\n",
        );
        let package = decode_package(&q_compress(&data)).expect("lisp-only package");
        let transport = FakePackageInstallTransport::default();

        let error = install_package_with_options(
            &package,
            &transport,
            PackageInstallOptions {
                skip_qml: true,
                ..PackageInstallOptions::default()
            },
        )
        .expect_err("skip_qml without existing QML must fail for lisp-only package too");

        assert!(error.to_string().contains("--skip-qml"), "{error}");
        assert_eq!(
            &*transport.steps.borrow(),
            &[PackageInstallStep::ReloadFirmware]
        );
    }

    #[test]
    fn skip_qml_propagates_has_qml_app_errors_before_erasing_lisp() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.fail_has_qml_app();

        let error = install_package_with_options(
            &package,
            &transport,
            PackageInstallOptions {
                skip_qml: true,
                ..PackageInstallOptions::default()
            },
        )
        .expect_err("has_qml_app error must abort before Lisp erase");

        assert!(
            error.to_string().contains("read QML App UI state"),
            "{error}"
        );
        assert_eq!(
            &*transport.steps.borrow(),
            &[PackageInstallStep::ReloadFirmware]
        );
    }

    #[test]
    fn skip_qml_rejects_when_existing_qml_disappears_after_reload() {
        let package = decode_package(&build_package_bytes()).expect("package");
        let transport = FakePackageInstallTransport::default();
        transport.qml_app_present.set(true);
        transport.hide_qml_on_reload();

        let error = install_package_with_options(
            &package,
            &transport,
            PackageInstallOptions {
                skip_qml: true,
                ..PackageInstallOptions::default()
            },
        )
        .expect_err("missing QML after reload must fail verification");

        assert!(
            error
                .to_string()
                .contains("not present after firmware reload"),
            "{error}"
        );
    }

    #[test]
    fn install_step_errors_keep_the_failed_step_name() {
        let error = super::step_error(
            "erase Lisp 407 bytes",
            PackageInstallError::Device("timed out waiting for a BLE reply".to_owned()),
        );
        assert!(error.to_string().contains("erase Lisp 407 bytes"));
    }
    #[test]
    fn qml_compress_produces_qt_zlib_payload_for_fast_and_zopfli() {
        use std::io::Read;

        let script = "Item {\n    width: 320\n    height: 240\n}\n".repeat(40);
        let expected_raw =
            format!("import Vedder.vesc.vescinterface 1.0;import \"qrc:/mobile\";{script}");

        let fast = super::qml_compress(&script, PackageCompression::Fast).expect("fast qml");
        let zopfli = super::qml_compress(&script, PackageCompression::Zopfli).expect("zopfli qml");

        for encoded in [&fast, &zopfli] {
            assert_eq!(
                u32::from_be_bytes(encoded[..4].try_into().unwrap()) as usize,
                expected_raw.len()
            );
            assert_eq!(encoded[4], 0x78);
            assert_eq!(u16::from_be_bytes([encoded[4], encoded[5]]) % 31, 0);
            let mut decoded = String::new();
            flate2::read::ZlibDecoder::new(&encoded[4..])
                .read_to_string(&mut decoded)
                .expect("valid zlib QML stream");
            assert_eq!(decoded, expected_raw);
        }
        assert!(zopfli.len() <= fast.len());
    }

    #[test]
    fn qml_compress_and_uncompress_round_trip() {
        let script = "import QtQuick 2.15\nItem { property string tabTitle: \"Float Out Boy\" }\n";
        let compressed =
            super::qml_compress(script, PackageCompression::Fast).expect("compress QML");
        let decompressed = super::qml_uncompress(&compressed).expect("uncompress QML");
        assert_eq!(
            decompressed,
            format!("import Vedder.vesc.vescinterface 1.0;import \"qrc:/mobile\";{script}")
        );

        let mut bad_len = compressed.clone();
        bad_len[3] ^= 1;
        assert!(super::qml_uncompress(&bad_len).is_err());
        assert!(super::qml_uncompress(&[0, 0, 0]).is_err());

        let oversized = "a".repeat(super::MAX_DECOMPRESSED_QML_BYTES);
        assert!(super::qml_compress(&oversized, PackageCompression::Fast).is_err());
    }

    mod proptests {
        use proptest::prelude::{ProptestConfig, any, prop_assert_eq, proptest};

        use super::super::{
            PackageCompression, qml_compress, qml_uncompress, qml_with_vesc_imports,
        };

        proptest! {
            #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

            #[test]
            fn qml_compress_and_uncompress_round_trip_arbitrary_utf8(
                script in any::<String>(),
                use_zopfli in any::<bool>(),
            ) {
                let compression = if use_zopfli {
                    PackageCompression::Zopfli
                } else {
                    PackageCompression::Fast
                };
                let compressed = qml_compress(&script, compression).expect("compress valid QML");
                let restored = qml_uncompress(&compressed).expect("uncompress valid QML");
                prop_assert_eq!(restored, qml_with_vesc_imports(&script));
            }
        }
    }
}
