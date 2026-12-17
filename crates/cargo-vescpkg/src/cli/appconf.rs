//! Generic firmware `app_configuration` export, inspection, patching, import, and post-reboot
//! persistence verification commands.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, Subcommand, ValueEnum};
use vesc_protocol::appconf::AppConfWireType;
use vescpkg_client::{
    AppConfClientError, AppConfExportDocument, AppConfFieldValue, AppConfImage,
    AppConfNoWriteReason, AppConfProvenance, AppConfSchemaVersion, AppConfTransport,
    AppConfWriteOutcome, AppConfWritePolicy, AppConfWriteReport, COMM_REBOOT, CanRoute, DeviceArgs,
    VescClientError, detect_appconf_schema, export_appconf, open_vesc_session,
    patch_appconf_fields, read_appconf_default, verify_durable_persistence_after_reboot,
    write_appconf_image,
};

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct DeviceAppConfArgs {
    #[command(subcommand)]
    pub(super) command: DeviceAppConfCommand,
}

#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
pub(super) enum DeviceAppConfCommand {
    /// Export the live (or firmware default) `app_configuration` as lossless schema-v1 JSON.
    Export(AppConfExportArgs),
    /// Inspect an exported `app_configuration` JSON document offline without touching hardware.
    Inspect(AppConfInspectArgs),
    /// Patch specific fields in live `app_configuration`, preserving all untouched bytes verbatim.
    Patch(AppConfPatchArgs),
    /// Import a validated `app_configuration` JSON document onto a matching firmware target.
    Import(AppConfImportArgs),
    /// Verify durable EEPROM/flash persistence via an independent post-reboot readback.
    VerifyPersistence(AppConfVerifyArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct AppConfExportArgs {
    #[command(flatten)]
    pub(super) device: DeviceArgs,
    /// Write exported JSON to a file instead of stdout.
    #[arg(short = 'o', long, value_name = "PATH")]
    pub(super) output: Option<PathBuf>,
    /// Read firmware default `app_configuration` (`COMM_GET_APPCONF_DEFAULT`) instead of live RAM.
    #[arg(long = "default", name = "default")]
    pub(super) default_config: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct AppConfInspectArgs {
    /// Path to an exported `app_configuration` JSON document.
    pub(super) file: PathBuf,
    /// Only show fields whose name contains this substring.
    #[arg(long)]
    pub(super) filter: Option<String>,
    /// Emit machine-readable JSON output.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(super) enum CliWriteMode {
    /// Volatile RAM-only update (`COMM_SET_APPCONF_NO_STORE`); lost on controller reboot.
    #[default]
    LiveOnly,
    /// Request persistent write (`COMM_SET_APPCONF`); ACK alone does NOT prove durable storage.
    StoreRequested,
}

impl CliWriteMode {
    const fn policy(self, dry_run: bool) -> AppConfWritePolicy {
        if dry_run {
            AppConfWritePolicy::DryRun
        } else {
            match self {
                Self::LiveOnly => AppConfWritePolicy::LiveOnly {
                    verify_readback: true,
                },
                Self::StoreRequested => AppConfWritePolicy::StoreRequested {
                    verify_live_readback: true,
                },
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct AppConfPatchArgs {
    #[command(flatten)]
    pub(super) device: DeviceArgs,
    /// Field update in `FIELD=VALUE` format (repeatable).
    #[arg(long = "set", value_name = "FIELD=VALUE", required = true)]
    pub(super) assignments: Vec<String>,
    /// Compute the patched image and diff byte count without sending any write command.
    #[arg(long)]
    pub(super) dry_run: bool,
    /// Write mode when not running with `--dry-run`.
    #[arg(long, value_enum, default_value_t)]
    pub(super) mode: CliWriteMode,
    /// Save the candidate/applied `app_configuration` JSON document for later `verify-persistence`.
    #[arg(long, value_name = "PATH")]
    pub(super) save_expected: Option<PathBuf>,
    /// Emit machine-readable JSON output.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct AppConfImportArgs {
    /// Path to an exported `app_configuration` JSON document.
    pub(super) file: PathBuf,
    #[command(flatten)]
    pub(super) device: DeviceArgs,
    /// Validate against the target controller and compute diff byte count without writing.
    #[arg(long)]
    pub(super) dry_run: bool,
    /// Write mode when not running with `--dry-run`.
    #[arg(long, value_enum, default_value_t)]
    pub(super) mode: CliWriteMode,
    /// Emit machine-readable JSON output.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct AppConfVerifyArgs {
    /// Path to the expected `app_configuration` JSON document to compare after reboot.
    #[arg(long = "expected", value_name = "PATH")]
    pub(super) expected_file: PathBuf,
    #[command(flatten)]
    pub(super) device: DeviceArgs,
    /// Attest that the target controller has already completed an independent reboot since writing.
    #[arg(long)]
    pub(super) post_reboot: bool,
    /// Send `COMM_REBOOT`, disconnect, wait `--reconnect-delay-ms`, reconnect, and verify readback.
    #[arg(long, conflicts_with = "post_reboot")]
    pub(super) reboot: bool,
    /// Delay in milliseconds between `COMM_REBOOT` disconnect and post-reboot reconnect (200–30000).
    #[arg(
        long,
        default_value_t = 2500,
        value_parser = clap::value_parser!(u64).range(200..=30000)
    )]
    pub(super) reconnect_delay_ms: u64,
    /// Emit machine-readable JSON output.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug)]
pub(super) enum AppConfCommandError {
    Client(AppConfClientError),
    Session(VescClientError),
    Io(std::io::Error),
    Json(serde_json::Error),
    InvalidAssignment(String),
    Usage(String),
}

impl std::fmt::Display for AppConfCommandError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Client(error) => write!(formatter, "{error}"),
            Self::Session(error) => write!(formatter, "{error}"),
            Self::Io(error) => write!(formatter, "{error}"),
            Self::Json(error) => write!(formatter, "{error}"),
            Self::InvalidAssignment(error) => formatter.write_str(error),
            Self::Usage(error) => formatter.write_str(error),
        }
    }
}

impl std::error::Error for AppConfCommandError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Client(error) => Some(error),
            Self::Session(error) => Some(error),
            Self::Io(error) => Some(error),
            Self::Json(error) => Some(error),
            Self::InvalidAssignment(_) | Self::Usage(_) => None,
        }
    }
}

pub(super) fn run_device_appconf(args: DeviceAppConfArgs) -> ExitCode {
    let result = match args.command {
        DeviceAppConfCommand::Export(args) => run_export(args),
        DeviceAppConfCommand::Inspect(args) => {
            execute_inspect(&args.file, args.filter.as_deref(), args.json).map(|out| {
                print!("{out}");
            })
        }
        DeviceAppConfCommand::Patch(args) => run_patch(args),
        DeviceAppConfCommand::Import(args) => run_import(args),
        DeviceAppConfCommand::VerifyPersistence(args) => run_verify_persistence(args),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("device config appconf failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn can_node_u8(route: CanRoute) -> Option<u8> {
    match route {
        CanRoute::Local => None,
        CanRoute::Forwarded(node) => Some(node.as_u8()),
    }
}

fn run_export(args: AppConfExportArgs) -> Result<(), AppConfCommandError> {
    let target = args
        .device
        .try_into_target()
        .map_err(AppConfCommandError::Usage)?;
    let can_node = can_node_u8(target.can_route());
    let mut session = open_vesc_session(&target).map_err(AppConfCommandError::Session)?;
    let doc_result = execute_export_with(&mut session, args.default_config, can_node);
    let disconnect_result = session.disconnect();
    let document = doc_result.map_err(AppConfCommandError::Client)?;
    disconnect_result.map_err(AppConfCommandError::Session)?;
    let mut output = document
        .to_json_pretty()
        .map_err(AppConfCommandError::Client)?;
    output.push('\n');
    if let Some(path) = args.output {
        std::fs::write(path, output).map_err(AppConfCommandError::Io)?;
    } else {
        print!("{output}");
    }
    Ok(())
}

fn run_patch(args: AppConfPatchArgs) -> Result<(), AppConfCommandError> {
    let target = args
        .device
        .try_into_target()
        .map_err(AppConfCommandError::Usage)?;
    let can_node = can_node_u8(target.can_route());
    let policy = args.mode.policy(args.dry_run);
    let mut session = open_vesc_session(&target).map_err(AppConfCommandError::Session)?;
    let patch_result = execute_patch_with(&mut session, &args.assignments, policy, can_node);
    let disconnect_result = session.disconnect();
    let (report, expected_doc) = patch_result?;
    disconnect_result.map_err(AppConfCommandError::Session)?;

    if let Some(path) = args.save_expected {
        let mut encoded = expected_doc
            .to_json_pretty()
            .map_err(AppConfCommandError::Client)?;
        encoded.push('\n');
        std::fs::write(path, encoded).map_err(AppConfCommandError::Io)?;
    }
    let output = format_write_report(&report, args.json)?;
    print!("{output}");
    Ok(())
}

fn run_import(args: AppConfImportArgs) -> Result<(), AppConfCommandError> {
    let input = std::fs::read_to_string(&args.file).map_err(AppConfCommandError::Io)?;
    let target = args
        .device
        .try_into_target()
        .map_err(AppConfCommandError::Usage)?;
    let policy = args.mode.policy(args.dry_run);
    let mut session = open_vesc_session(&target).map_err(AppConfCommandError::Session)?;
    let import_result = execute_import_with(&mut session, &input, policy);
    let disconnect_result = session.disconnect();
    let report = import_result?;
    disconnect_result.map_err(AppConfCommandError::Session)?;

    let output = format_write_report(&report, args.json)?;
    print!("{output}");
    Ok(())
}

fn run_verify_persistence(args: AppConfVerifyArgs) -> Result<(), AppConfCommandError> {
    if !args.reboot && !args.post_reboot {
        return Err(AppConfCommandError::Usage(
            "durable persistence verification requires --reboot or --post-reboot; pre-reboot readback cannot prove durable storage".to_owned(),
        ));
    }
    let input = std::fs::read_to_string(&args.expected_file).map_err(AppConfCommandError::Io)?;
    let doc = AppConfExportDocument::from_json_str(&input).map_err(AppConfCommandError::Client)?;
    let expected = doc
        .into_verified_image(doc.firmware_schema)
        .map_err(AppConfCommandError::Client)?;
    let target = args
        .device
        .try_into_target()
        .map_err(AppConfCommandError::Usage)?;

    if args.reboot {
        let mut session = open_vesc_session(&target).map_err(AppConfCommandError::Session)?;
        let send_result = session.send_command_bytes(COMM_REBOOT, &[]);
        let _ = session.disconnect();
        send_result.map_err(AppConfCommandError::Session)?;
        std::thread::sleep(Duration::from_millis(args.reconnect_delay_ms));
    }

    let mut session = open_vesc_session(&target).map_err(AppConfCommandError::Session)?;
    let verify_result = execute_verify_persistence_with(&mut session, &expected, true);
    let disconnect_result = session.disconnect();
    let outcome = verify_result?;
    disconnect_result.map_err(AppConfCommandError::Session)?;

    let output = format_verify_outcome(expected.schema(), &outcome, args.json)?;
    print!("{output}");
    Ok(())
}

pub(super) fn execute_export_with(
    transport: &mut impl AppConfTransport,
    default_config: bool,
    can_node: Option<u8>,
) -> Result<AppConfExportDocument, AppConfClientError> {
    if default_config {
        let info = transport.firmware_version()?;
        let schema = detect_appconf_schema(&info)?;
        let image = read_appconf_default(transport, Some(schema))?;
        AppConfExportDocument::from_image(
            &image,
            AppConfProvenance::from_firmware_info(&info, can_node),
        )
    } else {
        export_appconf(transport, can_node)
    }
}

pub(super) fn execute_inspect(
    file: &Path,
    filter: Option<&str>,
    json: bool,
) -> Result<String, AppConfCommandError> {
    let input = std::fs::read_to_string(file).map_err(AppConfCommandError::Io)?;
    let doc = AppConfExportDocument::from_json_str(&input).map_err(AppConfCommandError::Client)?;
    let _verified = doc
        .into_verified_image(doc.firmware_schema)
        .map_err(AppConfCommandError::Client)?;

    let filtered = doc
        .fields
        .iter()
        .filter(|(key, _)| filter.is_none_or(|needle| key.contains(needle)))
        .map(|(key, value)| (key.clone(), value.clone()))
        .collect::<BTreeMap<_, _>>();

    if json {
        let payload = serde_json::json!({
            "schema_version": doc.schema_version,
            "firmware_schema": doc.firmware_schema.to_string(),
            "signature_hex": doc.signature_hex,
            "byte_len": doc.firmware_schema.byte_len(),
            "matched_fields": filtered.len(),
            "total_fields": doc.fields.len(),
            "fields": filtered,
        });
        let mut encoded =
            serde_json::to_string_pretty(&payload).map_err(AppConfCommandError::Json)?;
        encoded.push('\n');
        return Ok(encoded);
    }

    let mut out = String::new();
    let _ = writeln!(
        out,
        "schema: {} ({}, {} bytes, {}/{} fields shown)",
        doc.firmware_schema,
        doc.signature_hex,
        doc.firmware_schema.byte_len(),
        filtered.len(),
        doc.fields.len()
    );
    for (key, value) in &filtered {
        let _ = writeln!(out, "{key} = {value}");
    }
    Ok(out)
}

pub(super) fn execute_patch_with(
    transport: &mut impl AppConfTransport,
    assignments: &[String],
    policy: AppConfWritePolicy,
    can_node: Option<u8>,
) -> Result<(AppConfWriteReport, AppConfExportDocument), AppConfCommandError> {
    let info = transport
        .firmware_version()
        .map_err(|error| AppConfCommandError::Client(AppConfClientError::Client(error)))?;
    let schema = detect_appconf_schema(&info).map_err(AppConfCommandError::Client)?;
    let values = assignments
        .iter()
        .map(|assignment| parse_field_assignment(schema, assignment))
        .collect::<Result<Vec<_>, _>>()?;
    let report = patch_appconf_fields(
        transport,
        values.iter().map(|(name, value)| (*name, *value)),
        policy,
    )
    .map_err(AppConfCommandError::Client)?;
    let provenance = AppConfProvenance::from_firmware_info(&info, can_node);
    let expected_doc = AppConfExportDocument::from_image(&report.applied_image, provenance)
        .map_err(AppConfCommandError::Client)?;
    Ok((report, expected_doc))
}

pub(super) fn execute_import_with(
    transport: &mut impl AppConfTransport,
    document: &str,
    policy: AppConfWritePolicy,
) -> Result<AppConfWriteReport, AppConfCommandError> {
    let doc =
        AppConfExportDocument::from_json_str(document).map_err(AppConfCommandError::Client)?;
    let candidate = doc
        .into_verified_image(doc.firmware_schema)
        .map_err(AppConfCommandError::Client)?;
    write_appconf_image(transport, &candidate, policy).map_err(AppConfCommandError::Client)
}

pub(super) fn execute_verify_persistence_with(
    transport: &mut impl AppConfTransport,
    expected: &AppConfImage,
    post_reboot: bool,
) -> Result<AppConfWriteOutcome, AppConfCommandError> {
    if !post_reboot {
        return Err(AppConfCommandError::Usage(
            "durable persistence verification requires --reboot or --post-reboot; pre-reboot readback cannot prove durable storage".to_owned(),
        ));
    }
    verify_durable_persistence_after_reboot(transport, expected)
        .map_err(AppConfCommandError::Client)
}

fn outcome_metadata(outcome: &AppConfWriteOutcome) -> (&'static str, bool, Option<bool>, String) {
    match outcome {
        AppConfWriteOutcome::NoWrite { reason } => match reason {
            AppConfNoWriteReason::AlreadyMatches => (
                "no_write_already_matches",
                false,
                None,
                "live app_configuration already matches byte-for-byte; no write was sent"
                    .to_owned(),
            ),
            AppConfNoWriteReason::DryRun => (
                "dry_run",
                false,
                None,
                "dry-run completed; no write command was sent".to_owned(),
            ),
            AppConfNoWriteReason::IncompatibleImage => (
                "no_write_incompatible",
                false,
                None,
                "target firmware schema is incompatible; no write command was sent".to_owned(),
            ),
        },
        AppConfWriteOutcome::LiveAccepted {
            live_readback_verified,
        } => (
            "live_only_volatile",
            false,
            Some(*live_readback_verified),
            "volatile RAM update accepted (COMM_SET_APPCONF_NO_STORE); changes are NOT stored and will be lost on reboot".to_owned(),
        ),
        AppConfWriteOutcome::StoreRequested {
            live_readback_verified,
        } => (
            "store_requested_unverified",
            false,
            Some(*live_readback_verified),
            "store requested (COMM_SET_APPCONF ACK received); this does NOT prove durable EEPROM/flash persistence—run `verify-persistence --reboot` or `--post-reboot` after a reboot".to_owned(),
        ),
        AppConfWriteOutcome::DurableVerified { .. } => (
            "durable_verified",
            true,
            Some(true),
            "post-reboot COMM_GET_APPCONF readback matched the expected image byte-for-byte; durable persistence verified".to_owned(),
        ),
    }
}

fn format_write_report(
    report: &AppConfWriteReport,
    json: bool,
) -> Result<String, AppConfCommandError> {
    let (state, durable_verified, live_readback_verified, detail) =
        outcome_metadata(&report.outcome);
    if json {
        let payload = serde_json::json!({
            "schema": report.schema.to_string(),
            "signature_hex": format!("0x{:08x}", report.schema.signature()),
            "state": state,
            "changed_bytes": report.changed_bytes,
            "durable_verified": durable_verified,
            "live_readback_verified": live_readback_verified,
            "detail": detail,
        });
        let mut encoded =
            serde_json::to_string_pretty(&payload).map_err(AppConfCommandError::Json)?;
        encoded.push('\n');
        return Ok(encoded);
    }

    let mut out = String::new();
    let _ = writeln!(
        out,
        "appconf {}: state={state}, changed_bytes={}, durable_verified={durable_verified}",
        report.schema, report.changed_bytes
    );
    if let Some(live_ok) = live_readback_verified {
        let _ = writeln!(out, "live_readback_verified: {live_ok}");
    }
    let _ = writeln!(out, "{detail}");
    Ok(out)
}

fn format_verify_outcome(
    schema: AppConfSchemaVersion,
    outcome: &AppConfWriteOutcome,
    json: bool,
) -> Result<String, AppConfCommandError> {
    let (state, durable_verified, _live_readback_verified, detail) = outcome_metadata(outcome);
    if json {
        let payload = serde_json::json!({
            "schema": schema.to_string(),
            "signature_hex": format!("0x{:08x}", schema.signature()),
            "state": state,
            "durable_verified": durable_verified,
            "detail": detail,
        });
        let mut encoded =
            serde_json::to_string_pretty(&payload).map_err(AppConfCommandError::Json)?;
        encoded.push('\n');
        return Ok(encoded);
    }

    Ok(format!(
        "appconf {schema}: state={state}, durable_verified={durable_verified}\n{detail}\n"
    ))
}

fn parse_field_assignment(
    schema: AppConfSchemaVersion,
    assignment: &str,
) -> Result<(&'static str, AppConfFieldValue), AppConfCommandError> {
    let (name, raw) = assignment
        .split_once('=')
        .ok_or_else(|| AppConfCommandError::InvalidAssignment("expected FIELD=VALUE".to_owned()))?;
    let spec = schema
        .fields()
        .iter()
        .find(|field| field.name == name)
        .ok_or_else(|| AppConfCommandError::InvalidAssignment(format!("unknown field `{name}`")))?;
    let invalid =
        || AppConfCommandError::InvalidAssignment(format!("invalid value `{raw}` for {name}"));
    let value = match spec.wire_type {
        AppConfWireType::Bool => match raw {
            "true" | "1" => AppConfFieldValue::Bool(true),
            "false" | "0" => AppConfFieldValue::Bool(false),
            _ => return Err(invalid()),
        },
        AppConfWireType::U8 => AppConfFieldValue::U8(raw.parse().map_err(|_| invalid())?),
        AppConfWireType::I8 => AppConfFieldValue::I8(raw.parse().map_err(|_| invalid())?),
        AppConfWireType::U16 => AppConfFieldValue::U16(raw.parse().map_err(|_| invalid())?),
        AppConfWireType::I16 => AppConfFieldValue::I16(raw.parse().map_err(|_| invalid())?),
        AppConfWireType::U32 => AppConfFieldValue::U32(raw.parse().map_err(|_| invalid())?),
        AppConfWireType::I32 => AppConfFieldValue::I32(raw.parse().map_err(|_| invalid())?),
        AppConfWireType::Enum { variants } => {
            if let Ok(index) = raw.parse::<usize>() {
                if index >= variants.len() {
                    return Err(invalid());
                }
                AppConfFieldValue::Enum(u8::try_from(index).map_err(|_| invalid())?)
            } else if let Some(index) = variants
                .iter()
                .position(|variant| variant.eq_ignore_ascii_case(raw))
            {
                AppConfFieldValue::Enum(u8::try_from(index).map_err(|_| invalid())?)
            } else {
                return Err(invalid());
            }
        }
        AppConfWireType::Bitfield { .. } => {
            AppConfFieldValue::Bitfield(raw.parse().map_err(|_| invalid())?)
        }
        AppConfWireType::Double16 { .. }
        | AppConfWireType::Double32 { .. }
        | AppConfWireType::Double32Auto => {
            let number: f32 = raw.parse().map_err(|_| invalid())?;
            if !number.is_finite() {
                return Err(invalid());
            }
            AppConfFieldValue::Float(number)
        }
    };
    Ok((spec.name, value))
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Duration;

    use vesc_protocol::appconf::{
        AppConfError, COMM_GET_APPCONF, COMM_GET_APPCONF_DEFAULT, COMM_SET_APPCONF,
        COMM_SET_APPCONF_NO_STORE,
    };
    use vescpkg_client::{
        AppConfClientError, AppConfExportDocument, AppConfFieldValue, AppConfImage,
        AppConfSchemaVersion, AppConfTransport, AppConfWriteOutcome, AppConfWritePolicy,
        FirmwareVersionInfo, VescClientError, VescClientFailure,
    };

    use super::{
        AppConfCommandError, execute_export_with, execute_import_with, execute_inspect,
        execute_patch_with, execute_verify_persistence_with, format_verify_outcome,
        format_write_report, parse_field_assignment,
    };

    fn fw_info(major: u8, minor: u8) -> FirmwareVersionInfo {
        let mut reply = vec![0_u8, major, minor];
        reply.extend_from_slice(b"MOCK_HW\0");
        reply.extend_from_slice(&[0x12_u8; 12]);
        reply.extend_from_slice(&[0, 0, 0, 0, 1, 0, 0]);
        FirmwareVersionInfo::parse_reply(&reply).expect("valid mock firmware reply")
    }

    fn zeroed_image(schema: AppConfSchemaVersion) -> AppConfImage {
        let mut raw = vec![0_u8; schema.byte_len()];
        raw[..4].copy_from_slice(&schema.signature().to_be_bytes());
        AppConfImage::parse(&raw).expect("valid zeroed appconf image")
    }

    struct MockAppConfTransport {
        fw: FirmwareVersionInfo,
        live: Vec<u8>,
        default: Vec<u8>,
        sent_commands: Vec<u8>,
        overrides: VecDeque<Vec<u8>>,
    }

    impl MockAppConfTransport {
        fn new(major: u8, minor: u8, schema: AppConfSchemaVersion) -> Self {
            let live = zeroed_image(schema).as_bytes().to_vec();
            let mut default_img = zeroed_image(schema);
            default_img
                .set_field("controller_id", AppConfFieldValue::U8(7))
                .expect("set default controller_id");
            Self {
                fw: fw_info(major, minor),
                live,
                default: default_img.as_bytes().to_vec(),
                sent_commands: Vec::new(),
                overrides: VecDeque::new(),
            }
        }
    }

    impl AppConfTransport for MockAppConfTransport {
        fn firmware_version(&mut self) -> Result<FirmwareVersionInfo, VescClientError> {
            Ok(self.fw.clone())
        }

        fn exchange_appconf_command(
            &mut self,
            command: u8,
            payload: &[u8],
            _timeout: Duration,
        ) -> Result<Vec<u8>, VescClientError> {
            self.sent_commands.push(command);
            if let Some(reply) = self.overrides.pop_front() {
                return Ok(reply);
            }
            match command {
                COMM_GET_APPCONF => {
                    let mut reply = Vec::with_capacity(1 + self.live.len());
                    reply.push(COMM_GET_APPCONF);
                    reply.extend_from_slice(&self.live);
                    Ok(reply)
                }
                COMM_GET_APPCONF_DEFAULT => {
                    let mut reply = Vec::with_capacity(1 + self.default.len());
                    reply.push(COMM_GET_APPCONF_DEFAULT);
                    reply.extend_from_slice(&self.default);
                    Ok(reply)
                }
                COMM_SET_APPCONF => {
                    self.live = payload.to_vec();
                    Ok(vec![COMM_SET_APPCONF])
                }
                COMM_SET_APPCONF_NO_STORE => {
                    self.live = payload.to_vec();
                    Ok(vec![COMM_SET_APPCONF_NO_STORE])
                }
                other => Err(VescClientError::new(
                    VescClientFailure::ProtocolDecode,
                    format!("unexpected mock command {other}"),
                )),
            }
        }
    }

    struct TempFileGuard(std::path::PathBuf);

    impl TempFileGuard {
        fn new(suffix: &str) -> Self {
            static COUNTER: AtomicU64 = AtomicU64::new(0);
            let n = COUNTER.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!(
                "vescpkg-appconf-cli-test-{}-{n}-{suffix}",
                std::process::id()
            ));
            Self(path)
        }
    }

    impl Drop for TempFileGuard {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }

    #[test]
    fn export_and_offline_inspect_round_trip() {
        let mut transport = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00);
        let doc = execute_export_with(&mut transport, true, Some(42)).expect("export default");
        assert_eq!(doc.firmware_schema, AppConfSchemaVersion::V7_00);
        assert_eq!(doc.provenance.can_node, Some(42));
        assert_eq!(doc.fields.get("controller_id"), Some(&serde_json::json!(7)));

        let temp = TempFileGuard::new("export.json");
        std::fs::write(&temp.0, doc.to_json_pretty().expect("json")).expect("write temp");

        let human = execute_inspect(&temp.0, Some("controller_id"), false).expect("inspect human");
        assert!(human.contains("schema: 7.00"));
        assert!(human.contains("controller_id = 7"));

        let json_out = execute_inspect(&temp.0, Some("controller_id"), true).expect("inspect json");
        let parsed: serde_json::Value = serde_json::from_str(&json_out).expect("valid json");
        assert_eq!(parsed["matched_fields"], 1);
        assert_eq!(parsed["fields"]["controller_id"], 7);
    }

    #[test]
    fn patch_dry_run_sends_zero_writes_and_reports_changed_bytes() {
        let mut transport = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06);
        let original = transport.live.clone();
        let (report, _doc) = execute_patch_with(
            &mut transport,
            &["controller_id=19".to_owned()],
            AppConfWritePolicy::DryRun,
            None,
        )
        .expect("dry-run patch");

        assert_eq!(transport.live, original);
        assert!(!transport.sent_commands.contains(&COMM_SET_APPCONF));
        assert!(!transport.sent_commands.contains(&COMM_SET_APPCONF_NO_STORE));
        assert_eq!(report.changed_bytes, 1);

        let json_out = format_write_report(&report, true).expect("format json");
        let parsed: serde_json::Value = serde_json::from_str(&json_out).expect("valid json");
        assert_eq!(parsed["state"], "dry_run");
        assert_eq!(parsed["durable_verified"], false);
    }

    #[test]
    fn patch_live_only_and_store_requested_never_claim_durable_proof() {
        let mut transport = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00);
        let (live_report, _) = execute_patch_with(
            &mut transport,
            &["controller_id=11".to_owned()],
            AppConfWritePolicy::LiveOnly {
                verify_readback: true,
            },
            None,
        )
        .expect("live-only patch");
        assert!(transport.sent_commands.contains(&COMM_SET_APPCONF_NO_STORE));
        let live_json: serde_json::Value =
            serde_json::from_str(&format_write_report(&live_report, true).expect("json"))
                .expect("parse");
        assert_eq!(live_json["state"], "live_only_volatile");
        assert_eq!(live_json["durable_verified"], false);

        let (store_report, _) = execute_patch_with(
            &mut transport,
            &["controller_id=12".to_owned()],
            AppConfWritePolicy::StoreRequested {
                verify_live_readback: true,
            },
            None,
        )
        .expect("store-requested patch");
        assert!(transport.sent_commands.contains(&COMM_SET_APPCONF));
        let store_human = format_write_report(&store_report, false).expect("human");
        assert!(store_human.contains("store_requested_unverified"));
        assert!(store_human.contains("does NOT prove durable"));
        let store_json: serde_json::Value =
            serde_json::from_str(&format_write_report(&store_report, true).expect("json"))
                .expect("parse");
        assert_eq!(store_json["state"], "store_requested_unverified");
        assert_eq!(store_json["durable_verified"], false);
    }

    #[test]
    fn import_rejects_mismatched_firmware_schema_before_writing() {
        let mut v6_transport = MockAppConfTransport::new(6, 6, AppConfSchemaVersion::V6_06);
        let v6_doc = execute_export_with(&mut v6_transport, false, None).expect("export v6");
        let v6_json = v6_doc.to_json_pretty().expect("json");

        let mut v7_transport = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00);
        let err = execute_import_with(
            &mut v7_transport,
            &v6_json,
            AppConfWritePolicy::StoreRequested {
                verify_live_readback: true,
            },
        )
        .expect_err("schema mismatch must fail closed");
        assert!(matches!(
            err,
            AppConfCommandError::Client(AppConfClientError::IncompatibleSchema { .. })
        ));
        assert!(!v7_transport.sent_commands.contains(&COMM_SET_APPCONF));
        assert!(
            !v7_transport
                .sent_commands
                .contains(&COMM_SET_APPCONF_NO_STORE)
        );
    }

    #[test]
    fn verify_persistence_requires_reboot_attestation_and_detects_revert() {
        let mut transport = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00);
        let mut expected = zeroed_image(AppConfSchemaVersion::V7_00);
        expected
            .set_field("controller_id", AppConfFieldValue::U8(33))
            .expect("set controller_id");

        let usage_err = execute_verify_persistence_with(&mut transport, &expected, false)
            .expect_err("must refuse pre-reboot readback");
        assert!(matches!(usage_err, AppConfCommandError::Usage(_)));
        assert!(transport.sent_commands.is_empty());

        let mismatch_err = execute_verify_persistence_with(&mut transport, &expected, true)
            .expect_err("reverted bytes after reboot must fail");
        assert!(matches!(
            mismatch_err,
            AppConfCommandError::Client(AppConfClientError::Protocol(
                AppConfError::PostRebootMismatch
            ))
        ));

        transport.live = expected.as_bytes().to_vec();
        let outcome = execute_verify_persistence_with(&mut transport, &expected, true)
            .expect("matching post-reboot bytes prove persistence");
        assert!(matches!(
            outcome,
            AppConfWriteOutcome::DurableVerified { .. }
        ));
        let json_out =
            format_verify_outcome(AppConfSchemaVersion::V7_00, &outcome, true).expect("json");
        let parsed: serde_json::Value = serde_json::from_str(&json_out).expect("parse");
        assert_eq!(parsed["state"], "durable_verified");
        assert_eq!(parsed["durable_verified"], true);
    }

    #[test]
    fn parse_field_assignment_covers_types_and_rejects_bad_inputs() {
        let schema = AppConfSchemaVersion::V7_00;
        assert_eq!(
            parse_field_assignment(schema, "controller_id=42").expect("u8"),
            ("controller_id", AppConfFieldValue::U8(42))
        );
        assert_eq!(
            parse_field_assignment(schema, "can_status_rate_1=100").expect("u16"),
            ("can_status_rate_1", AppConfFieldValue::U16(100))
        );
        assert_eq!(
            parse_field_assignment(schema, "pairing_done=true").expect("bool"),
            ("pairing_done", AppConfFieldValue::Bool(true))
        );
        assert_eq!(
            parse_field_assignment(schema, "can_baud_rate=CAN_BAUD_500K").expect("enum name"),
            ("can_baud_rate", AppConfFieldValue::Enum(2))
        );
        assert_eq!(
            parse_field_assignment(schema, "can_baud_rate=3").expect("enum index"),
            ("can_baud_rate", AppConfFieldValue::Enum(3))
        );
        assert_eq!(
            parse_field_assignment(schema, "can_status_msgs_r1=5").expect("bitfield"),
            ("can_status_msgs_r1", AppConfFieldValue::Bitfield(5))
        );
        assert_eq!(
            parse_field_assignment(schema, "imu_conf.mahony_kp=0.5").expect("f32"),
            ("imu_conf.mahony_kp", AppConfFieldValue::Float(0.5))
        );
        assert!(parse_field_assignment(schema, "can_baud_rate=99").is_err());
        assert!(parse_field_assignment(schema, "pairing_done=maybe").is_err());
        assert!(parse_field_assignment(schema, "missing_equals").is_err());
        assert!(parse_field_assignment(schema, "unknown_field=1").is_err());
        assert!(parse_field_assignment(schema, "controller_id=300").is_err());
        assert!(parse_field_assignment(schema, "imu_conf.mahony_kp=NaN").is_err());
        assert!(parse_field_assignment(schema, "imu_conf.mahony_kp=inf").is_err());
    }

    #[test]
    fn export_document_preserves_unknown_bytes_through_import() {
        let mut transport = MockAppConfTransport::new(7, 0, AppConfSchemaVersion::V7_00);
        let original_doc = execute_export_with(&mut transport, false, None).expect("export");
        let parsed = AppConfExportDocument::from_json_str(
            &original_doc.to_json_pretty().expect("serialize"),
        )
        .expect("parse");
        let report = execute_import_with(
            &mut transport,
            &parsed.to_json_pretty().expect("serialize"),
            AppConfWritePolicy::LiveOnly {
                verify_readback: true,
            },
        )
        .expect("import unchanged");
        assert_eq!(report.changed_bytes, 0);
        assert!(matches!(
            report.outcome,
            AppConfWriteOutcome::NoWrite { .. }
        ));
    }
}
