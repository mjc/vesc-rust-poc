use std::collections::{BTreeSet, HashMap, VecDeque};
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Output};

use serde_json::Value;

use crate::elf_audit::{ElfStackAuditKind, ElfStackAuditRecord, inspect_elf_stack_audit};

use crate::package_format::{
    PackageCompression, VescPackageBuildOptions, VescPackageInput, build_vesc_package_with_options,
    descriptor_bool_property, descriptor_string_property,
};

const DEFAULT_LOADER: &str = concat!(
    "(import \"src/package_lib.bin\" 'package-lib)\n",
    "(print \"vesc-rust-load-v7\")\n",
    "(print (load-native-lib package-lib))\n",
);
// VESC declares the Lisp evaluator with THD_WORKING_AREA(eval_thread_wa, 2048)
// in lispBM/lispif.c. LispBM's eval loop, native-lib loader, and firmware
// callees already occupy roughly half of that stack before calling `init`, so
// the entire package init call chain must stay within the remaining 1024 bytes.
const VESC_EVALUATOR_USABLE_STACK_BYTES: usize = 2048;
const VESC_EVALUATOR_FIRMWARE_STACK_RESERVE_BYTES: usize = 1024;
const LOADER_INIT_STACK_BUDGET: usize =
    VESC_EVALUATOR_USABLE_STACK_BYTES - VESC_EVALUATOR_FIRMWARE_STACK_RESERVE_BYTES;
// VESC bldc 9ff7e2ef runs UART and USB packet processing on 2048-byte threads
// and invokes native app-data and custom-config callbacks synchronously from
// that stack.
const VESC_PACKET_THREAD_STACK_BYTES: usize = 2048;
// This is cargo-vescpkg's safety reserve for the firmware packet parser,
// command dispatcher, and callback caller frames, not a VESC-defined limit.
const VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES: usize = 512;
const APP_DATA_CALLBACK_STACK_BUDGET: usize =
    VESC_PACKET_THREAD_STACK_BYTES - VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES;
const VESC_IMU_THREAD_STACK_BYTES: usize = 1024;
// Firmware keeps its sensor-thread and IMU/AHRS frames live while it invokes
// the package callback. Reserve bounded caller headroom and leave the
// remainder for package code.
const VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES: usize = 384;
const VESC_IMU_CALLBACK_STACK_BUDGET: usize =
    VESC_IMU_THREAD_STACK_BYTES - VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES;
// Spawned package threads share their working area with ChibiOS thread context,
// firmware FFI callees, and Cortex-M4F FPU interrupt frames. `working_area_bytes - 416`
// measures usable thread stack capacity above OS metadata/context/IRQ overhead;
// callers must still leave headroom inside that usable budget for indirect
// `VESC_IF` firmware C callees invoked through function pointers.
const FIRMWARE_THREAD_STACK_BUDGET: usize = 2048;
const F407_THREAD_OVERHEAD_BYTES: usize = 416;
const VESC_TARGET: &str = "thumbv7em-none-eabihf";

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct BuildOptions {
    pub(crate) package: String,
    pub(crate) manifest_path: Option<PathBuf>,
    pub(crate) target: String,
    pub(crate) profile: String,
    pub(crate) features: Option<String>,
    pub(crate) compression: PackageCompression,
}

#[derive(Debug)]
pub(crate) struct BuildError(pub(crate) String);

impl std::fmt::Display for BuildError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl std::error::Error for BuildError {}

impl From<std::io::Error> for BuildError {
    fn from(error: std::io::Error) -> Self {
        Self(error.to_string())
    }
}

#[derive(Debug)]
struct PackageMetadata {
    id: String,
    name: String,
    target_name: String,
    version: String,
    display_name: String,
    payload_kind: PayloadKind,
    qml_fullscreen: bool,
    audit_builtins: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PayloadKind {
    Binary,
    Staticlib,
}

#[derive(Debug)]
struct CargoArtifacts {
    elf: PathBuf,
    out_dir: Option<PathBuf>,
}

#[derive(Debug, Clone)]
struct DisassembledCallee {
    live_stack_bytes: usize,
    entry_address: Option<u64>,
    target_address: Option<u64>,
    name: String,
}

#[derive(Default)]
struct DisassembledFunction {
    address: Option<u64>,
    name: String,
    instructions: Vec<ParsedInstruction>,
    parse_error: Option<String>,
    stack_bytes: usize,
    callees: Vec<DisassembledCallee>,
}

const BUILD_STAMP_FILENAME: &str = ".vescpkg-build-stamp.json";

pub(crate) fn build_package(root: &Path, options: &BuildOptions) -> Result<PathBuf, BuildError> {
    build_package_artifacts(root, options)?
        .vescpkg_path
        .ok_or_else(|| BuildError("package build did not produce a .vescpkg artifact".to_owned()))
}

fn build_package_artifacts(
    root: &Path,
    options: &BuildOptions,
) -> Result<PackageArtifactPaths, BuildError> {
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    let package = select_package(&metadata, &options.package)?;
    let artifacts = cargo_build(root, options, &package)?;
    crate::elf_audit::audit_elf_path(
        &artifacts.elf,
        crate::elf_audit::AuditOptions {
            audit_builtins: package.audit_builtins,
            strict_writable_and_got: package.audit_builtins,
        },
    )?;
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let artifact_root = metadata_target_dir(&metadata)?.join("vescpkg");
    let output_dir = artifact_root.join(&artifact_name);
    if output_dir.parent() != Some(artifact_root.as_path()) {
        return Err(BuildError(
            "package artifact escaped its output root".to_owned(),
        ));
    }

    if output_dir.exists() {
        fs::remove_dir_all(&output_dir)?;
    }
    fs::create_dir_all(output_dir.join("src"))?;
    let flat_bin_path = output_dir.join("src/package_lib.bin");
    write_flattened_elf(&artifacts.elf, &flat_bin_path)?;
    let generated = artifacts.out_dir.as_ref().map(|path| path.join("vescpkg"));
    if let Some(generated) = generated.as_ref() {
        stage_generated_assets(generated, &output_dir)?;
    }
    let bytes = build_package_bytes(&package, &artifact_name, &output_dir, options.compression)?;
    let output = output_dir.join(format!("{artifact_name}.vescpkg"));
    fs::write(&output, bytes)?;
    write_build_stamp(&output_dir, &package.name, options, &artifacts.elf)?;

    Ok(PackageArtifactPaths {
        package_name: package.name,
        display_name: package.display_name,
        elf_path: artifacts.elf,
        flat_bin_path: Some(flat_bin_path),
        vescpkg_path: Some(output),
    })
}

fn build_package_bytes(
    package: &PackageMetadata,
    artifact_name: &str,
    output_dir: &Path,
    compression: PackageCompression,
) -> Result<Vec<u8>, BuildError> {
    let read = |name: &str| {
        let path = output_dir.join(name);
        path.is_file()
            .then_some(path)
            .map(fs::read_to_string)
            .transpose()
    };
    let description_md = read("README.md")?
        .unwrap_or_else(|| format!("{} {}\n", package.display_name, package.version));
    let loader = read("code.lisp")?.unwrap_or_else(|| DEFAULT_LOADER.to_owned());
    let qml = read("ui.qml")?.unwrap_or_default();
    let qml_path = if qml.is_empty() { "" } else { "ui.qml" };
    let descriptor = match read("pkgdesc.qml")? {
        Some(descriptor) => {
            validate_descriptor_artifacts(&descriptor, artifact_name, qml_path, output_dir)?;
            descriptor
        }
        None => format!(
            "import QtQuick 2.15\n\nItem {{\n    property string pkgName: \"{}\"\n    property string pkgDescriptionMd: \"README.md\"\n    property string pkgLisp: \"code.lisp\"\n    property string pkgQml: \"{qml_path}\"\n    property bool pkgQmlIsFullscreen: {}\n    property string pkgOutput: \"{artifact_name}.vescpkg\"\n}}\n",
            package.display_name, package.qml_fullscreen,
        ),
    };
    validate_descriptor_fullscreen(&descriptor, package.qml_fullscreen)?;
    build_vesc_package_with_options(
        &VescPackageInput {
            name: &package.display_name,
            description_md: &description_md,
            lisp_source: &loader,
            lisp_editor_path: output_dir,
            qml_file: &qml,
            pkg_desc_qml: &descriptor,
            qml_is_fullscreen: package.qml_fullscreen,
        },
        VescPackageBuildOptions {
            reduce_lisp: true,
            compression,
        },
    )
    .map_err(BuildError::from)
}

fn validate_descriptor_artifacts(
    descriptor: &str,
    artifact_name: &str,
    qml_path: &str,
    output_dir: &Path,
) -> Result<(), BuildError> {
    let output_name = format!("{artifact_name}.vescpkg");
    for (property, expected) in [
        ("pkgDescriptionMd", "README.md"),
        ("pkgLisp", "code.lisp"),
        ("pkgQml", qml_path),
        ("pkgOutput", output_name.as_str()),
    ] {
        let actual = descriptor_string_property(descriptor, property)
            .map_err(|error| BuildError(error.to_string()))?;
        if actual != expected {
            return Err(BuildError(format!(
                "{property} must be `{expected}` for the staged artifact, found `{actual}`"
            )));
        }
    }
    for (property, path) in [
        ("pkgDescriptionMd", "README.md"),
        ("pkgLisp", "code.lisp"),
        ("pkgQml", qml_path),
    ] {
        if !path.is_empty() && !output_dir.join(path).is_file() {
            return Err(BuildError(format!(
                "{property} names absent staged file `{path}`"
            )));
        }
    }
    Ok(())
}

fn validate_descriptor_fullscreen(descriptor: &str, expected: bool) -> Result<(), BuildError> {
    match descriptor_bool_property(descriptor, "pkgQmlIsFullscreen")
        .map_err(|error| BuildError(error.to_string()))?
    {
        None => Ok(()),
        Some(actual) if actual == expected => Ok(()),
        Some(actual) => Err(BuildError(format!(
            "pkgdesc.qml declares pkgQmlIsFullscreen={actual}, but Cargo metadata declares qml-fullscreen={expected}"
        ))),
    }
}

fn validate_target(target: &str) -> Result<(), BuildError> {
    (target == VESC_TARGET)
        .then_some(())
        .ok_or_else(|| BuildError(format!("unsupported VESC package target `{target}`")))
}

fn stage_generated_assets(generated: &Path, output: &Path) -> Result<(), BuildError> {
    if !generated.exists() {
        return Ok(());
    }
    stage_generated_asset_tree(generated, output, generated)
}

fn stage_generated_asset_tree(
    source_root: &Path,
    output: &Path,
    source_dir: &Path,
) -> Result<(), BuildError> {
    for entry in fs::read_dir(source_dir)? {
        let entry = entry?;
        let source = entry.path();
        let relative = source
            .strip_prefix(source_root)
            .map_err(|error| BuildError(error.to_string()))?;
        if relative == Path::new("src/package_lib.bin") {
            return Err(BuildError(
                "generated asset `src/package_lib.bin` conflicts with the native payload"
                    .to_owned(),
            ));
        }
        let destination = output.join(relative);
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            fs::create_dir_all(&destination)?;
            stage_generated_asset_tree(source_root, output, &source)?;
        } else if file_type.is_file() {
            if let Some(parent) = destination.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::copy(source, destination)?;
        } else {
            return Err(BuildError(format!(
                "generated package asset `{}` must be a regular file or directory",
                source.display()
            )));
        }
    }
    Ok(())
}

fn validate_path_component(label: &str, value: &str) -> Result<(), BuildError> {
    let mut components = Path::new(value).components();
    let is_normal = matches!(components.next(), Some(Component::Normal(_)))
        && components.next().is_none()
        && !value.contains(['/', '\\']);
    is_normal.then_some(()).ok_or_else(|| {
        BuildError(format!(
            "{label} `{value}` must be one normal filesystem path component"
        ))
    })
}

fn command_output(command: &mut Command) -> Result<Output, BuildError> {
    let output = command.output()?;
    if output.status.success() {
        if !output.stderr.is_empty() {
            let _ = std::io::stderr().write_all(&output.stderr);
        }
        Ok(output)
    } else {
        Err(BuildError(command_failure_message(
            &output.stdout,
            &output.stderr,
        )))
    }
}

fn command_failure_message(stdout: &[u8], stderr: &[u8]) -> String {
    let rendered = cargo_rendered_diagnostics(stdout);
    if rendered.is_empty() {
        String::from_utf8_lossy(stderr).into_owned()
    } else {
        rendered
    }
}

fn cargo_rendered_diagnostics(stdout: &[u8]) -> String {
    stdout
        .split(|byte| *byte == b'\n')
        .filter_map(|line| serde_json::from_slice::<Value>(line).ok())
        .filter(|message| message["reason"] == "compiler-message")
        .filter_map(|message| message["message"]["rendered"].as_str().map(str::to_owned))
        .collect()
}

fn cargo_metadata(root: &Path, options: &BuildOptions) -> Result<Value, BuildError> {
    let mut command = Command::new("cargo");
    command
        .current_dir(root)
        .args(["metadata", "--no-deps", "--format-version", "1"]);
    if let Some(path) = &options.manifest_path {
        command.args([
            "--manifest-path",
            path.to_str()
                .ok_or_else(|| BuildError("manifest path is not valid UTF-8".to_owned()))?,
        ]);
    }
    let output = command_output(&mut command)?;
    serde_json::from_slice(&output.stdout)
        .map_err(|error| BuildError(format!("invalid Cargo metadata JSON: {error}")))
}

#[must_use]
fn is_binary_target(target: &Value) -> bool {
    target["kind"]
        .as_array()
        .is_some_and(|kinds| kinds.iter().any(|kind| kind == "bin"))
}

#[must_use]
fn is_staticlib_target(target: &Value) -> bool {
    target["crate_types"]
        .as_array()
        .is_some_and(|types| types.iter().any(|kind| kind == "staticlib"))
}

fn select_package(metadata: &Value, requested: &str) -> Result<PackageMetadata, BuildError> {
    let package = metadata["packages"]
        .as_array()
        .and_then(|packages| {
            packages
                .iter()
                .find(|package| package["name"].as_str() == Some(requested))
        })
        .ok_or_else(|| BuildError(format!("Cargo package `{requested}` was not found")))?;
    let name = package["name"]
        .as_str()
        .ok_or_else(|| BuildError("package has no name".to_owned()))?;
    let id = package["id"]
        .as_str()
        .ok_or_else(|| BuildError(format!("package `{name}` has no package ID")))?;
    let cargo_version = package["version"]
        .as_str()
        .ok_or_else(|| BuildError(format!("package `{name}` has no version")))?;
    let payload_targets = package["targets"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|target| {
            let kind = if is_binary_target(target) {
                PayloadKind::Binary
            } else if is_staticlib_target(target) {
                PayloadKind::Staticlib
            } else {
                return None;
            };
            Some((target["name"].as_str()?, kind))
        })
        .collect::<Vec<_>>();
    let [(target_name, payload_kind)] = payload_targets.as_slice() else {
        return Err(BuildError(format!(
            "package `{name}` must have exactly one binary or staticlib target (found {})",
            payload_targets.len()
        )));
    };
    let display_name = package["metadata"]["vescpkg"]["name"]
        .as_str()
        .unwrap_or(name)
        .to_owned();
    let version = package["metadata"]["vescpkg"]["version"]
        .as_str()
        .unwrap_or(cargo_version)
        .to_owned();
    validate_path_component("package version", &version)?;

    Ok(PackageMetadata {
        id: id.to_owned(),
        name: name.to_owned(),
        target_name: (*target_name).to_owned(),
        version,
        display_name,
        payload_kind: *payload_kind,
        qml_fullscreen: package["metadata"]["vescpkg"]["qml-fullscreen"]
            .as_bool()
            .unwrap_or(false),
        audit_builtins: package["metadata"]["vescpkg"]["audit-builtins"]
            .as_bool()
            .unwrap_or(false),
    })
}

pub(crate) fn audit_built_package_elf(
    root: &Path,
    package_name: &str,
    target: &str,
    profile: &str,
    audit_builtins: Option<bool>,
) -> Result<PathBuf, BuildError> {
    validate_target(target)?;
    let options = BuildOptions {
        package: package_name.to_owned(),
        manifest_path: None,
        target: target.to_owned(),
        profile: profile.to_owned(),
        features: None,
        compression: PackageCompression::Fast,
    };
    let metadata = cargo_metadata(root, &options)?;
    let package = select_package(&metadata, package_name)?;
    let target_dir = metadata_target_dir(&metadata)?;
    let profile_dir = match profile {
        "dev" | "test" => "debug",
        "bench" => "release",
        other => other,
    };
    let elf_name = match package.payload_kind {
        PayloadKind::Binary => package.target_name,
        PayloadKind::Staticlib => format!("lib{}.elf", package.target_name.replace('-', "_")),
    };
    let elf_path = target_dir.join(target).join(profile_dir).join(elf_name);
    let check_builtins = audit_builtins.unwrap_or(package.audit_builtins);
    crate::elf_audit::audit_elf_path(
        &elf_path,
        crate::elf_audit::AuditOptions {
            audit_builtins: check_builtins,
            strict_writable_and_got: package.audit_builtins,
        },
    )?;
    Ok(elf_path)
}

/// Cargo-produced ELF, flat native payload, and `.vescpkg` paths for one package.
#[derive(Debug, Clone)]
pub(crate) struct PackageArtifactPaths {
    pub(crate) package_name: String,
    pub(crate) display_name: String,
    pub(crate) elf_path: PathBuf,
    pub(crate) flat_bin_path: Option<PathBuf>,
    pub(crate) vescpkg_path: Option<PathBuf>,
}

fn normalized_features(features: Option<&str>) -> Vec<String> {
    let mut normalized: Vec<String> = features
        .into_iter()
        .flat_map(|item| item.split(|ch: char| ch == ',' || ch.is_ascii_whitespace()))
        .map(str::trim)
        .filter(|item| !item.is_empty())
        .map(ToOwned::to_owned)
        .collect();
    normalized.sort();
    normalized.dedup();
    normalized
}

fn write_build_stamp(
    output_dir: &Path,
    package_name: &str,
    options: &BuildOptions,
    elf_path: &Path,
) -> Result<(), BuildError> {
    let elf_bytes = fs::read(elf_path)?;
    let stamp = serde_json::json!({
        "package_name": package_name,
        "target": options.target,
        "profile": options.profile,
        "features": normalized_features(options.features.as_deref()),
        "elf_sha256": crate::size_report::sha256_hex(&elf_bytes),
    });
    let encoded = serde_json::to_vec_pretty(&stamp)
        .map_err(|error| BuildError(format!("failed to serialize build stamp: {error}")))?;
    fs::write(output_dir.join(BUILD_STAMP_FILENAME), encoded)?;
    Ok(())
}

fn staged_artifacts_match_stamp(
    output_dir: &Path,
    package_name: &str,
    options: &BuildOptions,
    elf_path: &Path,
) -> bool {
    let Ok(stamp_bytes) = fs::read(output_dir.join(BUILD_STAMP_FILENAME)) else {
        return false;
    };
    let Ok(stamp) = serde_json::from_slice::<Value>(&stamp_bytes) else {
        return false;
    };
    let Ok(elf_bytes) = fs::read(elf_path) else {
        return false;
    };
    let elf_sha256 = crate::size_report::sha256_hex(&elf_bytes);
    let expected_features = normalized_features(options.features.as_deref());
    let stamp_features = stamp["features"].as_array().and_then(|items| {
        items
            .iter()
            .map(|item| item.as_str().map(ToOwned::to_owned))
            .collect::<Option<Vec<String>>>()
    });
    stamp["package_name"].as_str() == Some(package_name)
        && stamp["target"].as_str() == Some(options.target.as_str())
        && stamp["profile"].as_str() == Some(options.profile.as_str())
        && stamp_features.as_deref() == Some(expected_features.as_slice())
        && stamp["elf_sha256"].as_str() == Some(elf_sha256.as_str())
}

pub(crate) fn resolve_package_artifacts(
    root: &Path,
    options: &BuildOptions,
    build_first: bool,
) -> Result<PackageArtifactPaths, BuildError> {
    if build_first {
        return build_package_artifacts(root, options);
    }
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    let package = select_package(&metadata, &options.package)?;
    let target_dir = metadata_target_dir(&metadata)?;
    let profile_dir = match options.profile.as_str() {
        "dev" | "test" => "debug",
        "bench" => "release",
        other => other,
    };
    let elf_name = match package.payload_kind {
        PayloadKind::Binary => package.target_name.clone(),
        PayloadKind::Staticlib => format!("lib{}.elf", package.target_name.replace('-', "_")),
    };
    let elf_path = target_dir
        .join(&options.target)
        .join(profile_dir)
        .join(elf_name);
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let artifact_root = target_dir.join("vescpkg");
    let output_dir = artifact_root.join(&artifact_name);
    if output_dir.parent() != Some(artifact_root.as_path()) {
        return Err(BuildError(
            "package artifact escaped its output root".to_owned(),
        ));
    }
    let staged_matches =
        staged_artifacts_match_stamp(&output_dir, &package.name, options, &elf_path);
    let flat_bin_path = staged_matches.then(|| output_dir.join("src/package_lib.bin"));
    let vescpkg_path = staged_matches.then(|| output_dir.join(format!("{artifact_name}.vescpkg")));
    Ok(PackageArtifactPaths {
        package_name: package.name,
        display_name: package.display_name,
        elf_path,
        flat_bin_path,
        vescpkg_path,
    })
}

fn metadata_target_dir(metadata: &Value) -> Result<PathBuf, BuildError> {
    metadata["target_directory"]
        .as_str()
        .map(PathBuf::from)
        .ok_or_else(|| BuildError("Cargo metadata has no target directory".to_owned()))
}

fn cargo_build(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
) -> Result<CargoArtifacts, BuildError> {
    let mut command = cargo_build_command(root, options, package)?;
    let output = command_output(&mut command)?;
    let (payload, out_dir) = output
        .stdout
        .split(|byte| *byte == b'\n')
        .filter_map(|line| serde_json::from_slice::<Value>(line).ok())
        .fold((None, None), |(elf, out_dir), message| {
            let (message_elf, message_out_dir) = cargo_message_artifacts(&message, package);
            (message_elf.or(elf), message_out_dir.or(out_dir))
        });

    let payload = payload.ok_or_else(|| {
        BuildError(format!(
            "Cargo produced no final payload for `{}`",
            package.name
        ))
    })?;
    let elf = match package.payload_kind {
        PayloadKind::Binary => payload,
        PayloadKind::Staticlib => link_staticlib(&payload, !package.audit_builtins)?,
    };
    Ok(CargoArtifacts { elf, out_dir })
}

fn cargo_build_command(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
) -> Result<Command, BuildError> {
    let mut command = Command::new("cargo");
    command.current_dir(root).args([
        "rustc",
        "--message-format=json-render-diagnostics",
        "--target",
        &options.target,
        "--profile",
        &options.profile,
        "--package",
        &package.name,
    ]);
    match package.payload_kind {
        PayloadKind::Binary => command.args(["--bin", &package.target_name]),
        PayloadKind::Staticlib => command.arg("--lib"),
    };
    if let Some(path) = &options.manifest_path {
        command.args([
            "--manifest-path",
            path.to_str()
                .ok_or_else(|| BuildError("manifest path is not valid UTF-8".to_owned()))?,
        ]);
    }
    if let Some(features) = &options.features {
        command.args(["--features", features]);
    }
    command.args(["--", "-C", "relocation-model=pic"]);
    Ok(command)
}

#[must_use]
fn cargo_message_artifacts(
    message: &Value,
    package: &PackageMetadata,
) -> (Option<PathBuf>, Option<PathBuf>) {
    let out_dir = (message["reason"] == "build-script-executed"
        && message["package_id"].as_str() == Some(package.id.as_str()))
    .then(|| message["out_dir"].as_str())
    .flatten()
    .map(PathBuf::from);
    let payload = (message["reason"] == "compiler-artifact"
        && message["package_id"].as_str() == Some(package.id.as_str())
        && message["target"]["name"].as_str() == Some(package.target_name.as_str()))
    .then(|| match package.payload_kind {
        PayloadKind::Binary => message["executable"].as_str().map(PathBuf::from),
        PayloadKind::Staticlib => message["filenames"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .find(|path| Path::new(path).extension().is_some_and(|ext| ext == "a"))
            .map(PathBuf::from),
    })
    .flatten();
    (payload, out_dir)
}

fn link_staticlib(archive: &Path, allow_marked_got: bool) -> Result<PathBuf, BuildError> {
    let elf = archive.with_extension("elf");
    let linker_script = archive.with_extension("vescpkg-link.ld");
    fs::write(&linker_script, vescpkg_build_support::LINKER_SCRIPT)?;
    let mut command = Command::new("arm-none-eabi-gcc");
    command.args(vescpkg_build_support::ARM_COMPILER_FLAGS);
    command
        .arg(archive)
        .args(vescpkg_build_support::ARM_LD_FLAGS);
    if allow_marked_got {
        // Non-strict staticlibs may emit marked `__vescpkg_image_offset_*` GOT
        // entries validated immediately afterwards by `elf_audit`.
        command.arg("-Wl,--defsym=__vescpkg_allow_got=1");
    }
    command.arg("-T").arg(linker_script).arg("-o").arg(&elf);
    command_output(&mut command)?;
    Ok(elf)
}

fn write_flattened_elf(elf: &Path, output: &Path) -> Result<(), BuildError> {
    let status = Command::new("rust-objcopy")
        .arg(elf)
        .args(["-O", "binary"])
        .arg(output)
        .status()?;
    status.success().then_some(()).ok_or_else(|| {
        BuildError(format!(
            "rust-objcopy failed for {} with {status}",
            elf.display()
        ))
    })
}

pub(crate) fn validate_native_stack(elf: &Path) -> Result<(), BuildError> {
    let elf_bytes = fs::read(elf)?;
    let audit_records = inspect_elf_stack_audit(&elf_bytes).map_err(BuildError)?;
    let output = command_output(
        Command::new("arm-none-eabi-objdump")
            .args(["--disassemble", "--demangle=rust"])
            .arg(elf),
    )?;
    let report = String::from_utf8_lossy(&output.stdout);
    let functions = disassembled_functions(&report);
    let mut cache = StackAuditCache::default();
    validate_loader_init_stack_functions(&functions, &mut cache)?;
    validate_app_data_callback_stack_functions(&functions, &audit_records, &mut cache)?;
    validate_imu_callback_stack_functions(&functions, &audit_records, &mut cache)?;
    validate_firmware_thread_stack_functions(&functions, &audit_records, true, &mut cache)?;
    validate_lbm_extension_stack_functions(&functions, &mut cache)
}

fn strip_thumb_width_suffix(mnemonic: &str) -> &str {
    mnemonic
        .strip_suffix(".w")
        .or_else(|| mnemonic.strip_suffix(".n"))
        .unwrap_or(mnemonic)
}

fn is_branch_mnemonic(mnemonic: &str) -> Option<bool> {
    const COND_CODES: &[&str] = &[
        "eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt",
        "le",
    ];
    let base = strip_thumb_width_suffix(mnemonic);
    if base == "bl"
        || base
            .strip_prefix("bl")
            .is_some_and(|cond| COND_CODES.contains(&cond))
    {
        return Some(false);
    }
    if ["b", "cbz", "cbnz"].contains(&base)
        || base
            .strip_prefix('b')
            .is_some_and(|cond| COND_CODES.contains(&cond))
    {
        return Some(true);
    }
    None
}

fn instruction_mnemonic<'a>(fields: &[&'a str]) -> Option<(usize, &'a str)> {
    let mut index = 1;
    while let Some(field) = fields.get(index) {
        if [2, 4, 8].contains(&field.len()) && field.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            index += 1;
            continue;
        }
        return Some((index, *field));
    }
    None
}

fn numbered_register(register: &str) -> Option<(char, usize)> {
    let mut characters = register.chars();
    let class = characters.next()?;
    matches!(class, 'r' | 's' | 'd' | 'q')
        .then(|| {
            characters
                .as_str()
                .parse()
                .ok()
                .map(|number| (class, number))
        })
        .flatten()
}

fn register_width(class: char) -> usize {
    match class {
        'd' => 8,
        'q' => 16,
        _ => std::mem::size_of::<u32>(),
    }
}

fn saved_register_bytes(registers: &str) -> usize {
    registers
        .split(',')
        .map(str::trim)
        .map(|register| {
            register
                .split_once('-')
                .and_then(|(first, last)| {
                    let (first_class, first) = numbered_register(first)?;
                    let (last_class, last) = numbered_register(last)?;
                    (first_class == last_class && first <= last)
                        .then(|| (last - first + 1) * register_width(first_class))
                })
                .or_else(|| numbered_register(register).map(|(class, _)| register_width(class)))
                .unwrap_or(std::mem::size_of::<u32>())
        })
        .sum()
}

fn is_unconditional_branch(mnemonic: &str) -> bool {
    ["b", "b.w", "b.n"].contains(&mnemonic)
}

fn parse_stack_immediate_digits(raw: &str, digits: &str) -> Result<usize, BuildError> {
    digits
        .strip_prefix("0x")
        .map_or_else(|| digits.parse(), |value| usize::from_str_radix(value, 16))
        .map_err(|_| BuildError(format!("could not read loader stack size `{raw}`")))
}

fn parse_stack_immediate(immediate: &str) -> Result<Option<usize>, BuildError> {
    let Some(immediate) = immediate.strip_prefix('#') else {
        return Ok(None);
    };
    parse_stack_immediate_digits(immediate, immediate).map(Some)
}

enum SignedStackImmediate {
    Push(usize),
    Pop(usize),
}

fn parse_signed_stack_immediate(operand: &str) -> Result<Option<SignedStackImmediate>, BuildError> {
    let operand = operand.trim();
    let Some(raw) = operand.strip_prefix('#') else {
        return Ok(None);
    };
    let (is_negative, digits) = if let Some(rest) = raw.strip_prefix('-') {
        (true, rest)
    } else if let Some(rest) = raw.strip_prefix('+') {
        (false, rest)
    } else {
        (false, raw)
    };
    let bytes = parse_stack_immediate_digits(raw, digits)?;
    Ok(Some(if is_negative {
        SignedStackImmediate::Push(bytes)
    } else {
        SignedStackImmediate::Pop(bytes)
    }))
}

struct ParsedBranch {
    is_tail_branch: bool,
    target_address: Option<u64>,
    raw_target: String,
}

#[derive(Clone, Copy)]
enum TableDispatchKind {
    Byte,
    Halfword,
}

#[derive(Clone, Copy)]
struct ItMask {
    /// `true` = Then slot (base condition holds), `false` = Else slot (inverse condition holds).
    slots: [bool; 4],
    len: usize,
}

fn parse_it_mask(mnemonic: &str) -> Option<ItMask> {
    let suffix = mnemonic.strip_prefix("it")?;
    if suffix.len() > 3 || !suffix.bytes().all(|byte| byte == b't' || byte == b'e') {
        return None;
    }
    let mut slots = [false; 4];
    slots[0] = true;
    for (idx, byte) in suffix.bytes().enumerate() {
        slots[idx + 1] = byte == b't';
    }
    Some(ItMask {
        slots,
        len: 1 + suffix.len(),
    })
}

struct ParsedInstruction {
    address: Option<u64>,
    push_bytes: usize,
    pop_bytes: usize,
    predicated_pop_bytes: usize,
    predicated_terminates: bool,
    terminates_block: bool,
    is_data: bool,
    it_mask: Option<ItMask>,
    branch: Option<ParsedBranch>,
    table_dispatch: Option<TableDispatchKind>,
    data_bytes: Vec<u8>,
}

enum BranchEdge<'a> {
    Intra(Option<usize>),
    External {
        entry_address: Option<u64>,
        target_address: Option<u64>,
        name: &'a str,
    },
}

fn parse_data_directive_bytes(mnemonic: &str, operand: Option<&str>) -> Option<Vec<u8>> {
    let hex = operand?.strip_prefix("0x")?;
    match mnemonic {
        ".byte" => u8::from_str_radix(hex, 16).ok().map(|v| vec![v]),
        ".short" => u16::from_str_radix(hex, 16)
            .ok()
            .map(|v| v.to_le_bytes().to_vec()),
        ".word" => u32::from_str_radix(hex, 16)
            .ok()
            .map(|v| v.to_le_bytes().to_vec()),
        _ => None,
    }
}

const THUMB_COND_CODES: &[&str] = &[
    "eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le",
];

fn matches_thumb_mnemonic_stem(mnemonic: &str, stems: &[&str]) -> bool {
    let base = strip_thumb_width_suffix(mnemonic);
    stems.contains(&base)
        || THUMB_COND_CODES.iter().any(|cond| {
            base.strip_suffix(cond)
                .is_some_and(|stem| stems.contains(&stem))
        })
}

fn is_read_only_sp_mnemonic(mnemonic: &str) -> bool {
    const READ_ONLY_STEMS: &[&str] = &[
        "cmp", "cmn", "tst", "teq", "str", "strb", "strh", "strd", "vstr", "stm", "stmdb", "stmia",
        "vstm", "vstmdb", "vstmia",
    ];
    matches_thumb_mnemonic_stem(mnemonic, READ_ONLY_STEMS)
}

fn parse_instruction_line(
    function_name: &str,
    line: &str,
) -> Result<Option<ParsedInstruction>, BuildError> {
    let fields = line.split_whitespace().collect::<Vec<_>>();
    let Some((mnemonic_index, mnemonic)) = instruction_mnemonic(&fields) else {
        return Ok(None);
    };
    let address = fields
        .first()
        .and_then(|field| field.strip_suffix(':'))
        .and_then(|hex| u64::from_str_radix(hex, 16).ok());

    if [".byte", ".short", ".word"].contains(&mnemonic) {
        let data_bytes =
            parse_data_directive_bytes(mnemonic, fields.get(mnemonic_index + 1).copied())
                .unwrap_or_default();
        return Ok(Some(ParsedInstruction {
            address,
            push_bytes: 0,
            pop_bytes: 0,
            predicated_pop_bytes: 0,
            predicated_terminates: false,
            terminates_block: true,
            is_data: true,
            it_mask: None,
            branch: None,
            table_dispatch: None,
            data_bytes,
        }));
    }

    if let Some(it_mask) = parse_it_mask(mnemonic) {
        return Ok(Some(ParsedInstruction {
            address,
            push_bytes: 0,
            pop_bytes: 0,
            predicated_pop_bytes: 0,
            predicated_terminates: false,
            terminates_block: false,
            is_data: false,
            it_mask: Some(it_mask),
            branch: None,
            table_dispatch: None,
            data_bytes: Vec::new(),
        }));
    }

    let mut push_bytes = 0usize;
    let mut pop_bytes = 0usize;
    let mut predicated_pop_bytes = 0usize;
    let mut predicated_terminates = false;
    let mut modeled_sp_write = false;

    let saves_registers = mnemonic.starts_with("push")
        || mnemonic.starts_with("vpush")
        || (mnemonic.starts_with("stmdb") && fields.get(mnemonic_index + 1) == Some(&"sp!,"));
    if saves_registers
        && let Some(registers) = line
            .split_once('{')
            .and_then(|(_, registers)| registers.split_once('}'))
            .map(|(registers, _)| registers)
    {
        push_bytes += saved_register_bytes(registers);
        modeled_sp_write = true;
    }

    if (mnemonic.starts_with("str")
        || mnemonic.starts_with("vstr")
        || mnemonic.starts_with("ldr")
        || mnemonic.starts_with("vldr"))
        && let Some((_, bracket_rest)) = line.split_once("[sp,")
        && let Some((offset_str, _)) = bracket_rest.split_once("]!")
    {
        modeled_sp_write = true;
        match parse_signed_stack_immediate(offset_str)? {
            Some(SignedStackImmediate::Push(bytes)) => {
                push_bytes += bytes;
            }
            Some(SignedStackImmediate::Pop(bytes)) => {
                if ["ldr", "ldr.w", "ldrd", "str", "str.w", "strd"].contains(&mnemonic) {
                    pop_bytes += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["ldr", "ldrd", "str", "strd"]) {
                    predicated_pop_bytes += bytes;
                }
            }
            None => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack allocation in {function_name}: `{}`",
                    line.trim()
                )));
            }
        }
    }

    if mnemonic.starts_with("sub")
        && let Some(operands) = fields.get(mnemonic_index + 1..)
    {
        match operands {
            ["sp,", "sp,", operand, ..] => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack allocation in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                push_bytes += bytes;
                modeled_sp_write = true;
            }
            ["sp,", operand, ..] if !operand.ends_with(',') => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack allocation in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                push_bytes += bytes;
                modeled_sp_write = true;
            }
            ["sp,", ..] => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack adjustment in {function_name}: `{}`",
                    line.trim()
                )));
            }
            _ => {}
        }
    }

    const SP_ADD_MNEMONICS: &[&str] =
        &["add", "add.n", "add.w", "adds", "adds.n", "adds.w", "addw"];
    if mnemonic.starts_with("add")
        && let Some(operands) = fields.get(mnemonic_index + 1..)
    {
        match operands {
            ["sp,", "sp,", operand, ..] => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack adjustment in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                if SP_ADD_MNEMONICS.contains(&mnemonic) {
                    pop_bytes += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["add", "adds", "addw"]) {
                    predicated_pop_bytes += bytes;
                }
                modeled_sp_write = true;
            }
            ["sp,", operand, ..] if !operand.ends_with(',') => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack adjustment in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                if SP_ADD_MNEMONICS.contains(&mnemonic) {
                    pop_bytes += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["add", "adds", "addw"]) {
                    predicated_pop_bytes += bytes;
                }
                modeled_sp_write = true;
            }
            ["sp,", ..] => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack adjustment in {function_name}: `{}`",
                    line.trim()
                )));
            }
            _ => {}
        }
    }

    const LDM_POP_MNEMONICS: &[&str] =
        &["ldmia", "ldmia.n", "ldmia.w", "ldmfd", "ldmfd.n", "ldmfd.w"];
    let restores_registers = ["pop", "pop.w", "vpop"].contains(&mnemonic)
        || (LDM_POP_MNEMONICS.contains(&mnemonic)
            && fields.get(mnemonic_index + 1) == Some(&"sp!,"));
    let mut pops_pc = false;
    if let Some(registers) = line
        .split_once('{')
        .and_then(|(_, registers)| registers.split_once('}'))
        .map(|(registers, _)| registers)
        && (restores_registers || mnemonic.starts_with("ldm") || mnemonic.starts_with("pop"))
        && registers
            .split(',')
            .map(str::trim)
            .any(|register| register == "sp")
    {
        return Err(BuildError(format!(
            "unsupported unmodeled stack-pointer write in {function_name}: `{}`",
            line.trim()
        )));
    }
    if restores_registers
        && let Some(registers) = line
            .split_once('{')
            .and_then(|(_, registers)| registers.split_once('}'))
            .map(|(registers, _)| registers)
    {
        pop_bytes += saved_register_bytes(registers);
        pops_pc = registers
            .split(',')
            .map(str::trim)
            .any(|register| register == "pc");
        modeled_sp_write = true;
    } else if let Some(registers) = line
        .split_once('{')
        .and_then(|(_, registers)| registers.split_once('}'))
        .map(|(registers, _)| registers)
        && (matches_thumb_mnemonic_stem(mnemonic, &["pop", "vpop"])
            || (fields.get(mnemonic_index + 1) == Some(&"sp!,")
                && matches_thumb_mnemonic_stem(mnemonic, &["ldm", "ldmia", "ldmfd", "vldmia"])))
    {
        // Predicated pop / load-multiple releases SP only on the active IT-block path;
        // its register list already passed the `sp` check above.
        predicated_pop_bytes += saved_register_bytes(registers);
        if registers
            .split(',')
            .map(str::trim)
            .any(|register| register == "pc")
        {
            predicated_terminates = true;
        }
        modeled_sp_write = true;
    }

    if (mnemonic.starts_with("ldr")
        || mnemonic.starts_with("vldr")
        || mnemonic.starts_with("str")
        || mnemonic.starts_with("vstr"))
        && let Some((before_sp, after_sp)) = line.split_once("[sp],")
        && let Some(imm_token) = after_sp.split_whitespace().next()
    {
        modeled_sp_write = true;
        let token = imm_token.trim_end_matches(',');
        match parse_signed_stack_immediate(token)? {
            Some(SignedStackImmediate::Push(bytes)) => {
                push_bytes += bytes;
            }
            Some(SignedStackImmediate::Pop(bytes)) => {
                let loads_pc = mnemonic.starts_with("ldr")
                    && before_sp
                        .split_whitespace()
                        .last()
                        .is_some_and(|tok| tok.trim_end_matches(',') == "pc");
                if ["ldr", "ldr.w", "ldrd", "str", "str.w", "strd"].contains(&mnemonic) {
                    pop_bytes += bytes;
                    if loads_pc {
                        pops_pc = true;
                    }
                } else if matches_thumb_mnemonic_stem(mnemonic, &["ldr", "ldrd", "str", "strd"]) {
                    predicated_pop_bytes += bytes;
                    if loads_pc {
                        predicated_terminates = true;
                    }
                }
            }
            None => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack adjustment in {function_name}: `{}`",
                    line.trim()
                )));
            }
        }
    }

    let first_operand = fields.get(mnemonic_index + 1).copied();
    if !modeled_sp_write
        && (first_operand == Some("sp!,")
            || (first_operand == Some("sp,") && !is_read_only_sp_mnemonic(mnemonic)))
    {
        return Err(BuildError(format!(
            "unsupported unmodeled stack-pointer write in {function_name}: `{}`",
            line.trim()
        )));
    }

    let base_mnemonic = strip_thumb_width_suffix(mnemonic);
    let table_dispatch = match base_mnemonic {
        "tbb" | "tbh" => {
            if !line.contains("[pc,") {
                return Err(BuildError(format!(
                    "unsupported non-PC jump table in {function_name}: `{}`",
                    line.trim()
                )));
            }
            Some(if base_mnemonic == "tbb" {
                TableDispatchKind::Byte
            } else {
                TableDispatchKind::Halfword
            })
        }
        _ => None,
    };

    let branch = if let Some(is_tail_branch) = is_branch_mnemonic(mnemonic)
        && let (Some(start), Some(end)) = (line.find('<'), line.rfind('>'))
        && start < end
    {
        let target_address_index = if ["cbz", "cbnz"].contains(&base_mnemonic) {
            mnemonic_index + 2
        } else {
            mnemonic_index + 1
        };
        let target_address = fields
            .get(target_address_index)
            .and_then(|value| u64::from_str_radix(value, 16).ok());
        Some(ParsedBranch {
            is_tail_branch,
            target_address,
            raw_target: line[start + 1..end].to_owned(),
        })
    } else {
        None
    };

    // Any unconditional `bx` (including indirect tail calls like `bx r3` / `bx ip`)
    // terminates the current basic block; predicated `bxeq`/`bxne` terminate only
    // their active IT-block path.
    let is_unconditional_bx = base_mnemonic == "bx";
    let is_predicated_bx = !is_unconditional_bx && matches_thumb_mnemonic_stem(mnemonic, &["bx"]);
    let is_predicated_tail_branch = branch.as_ref().is_some_and(|b| b.is_tail_branch);
    let terminates_block = pops_pc
        || is_unconditional_bx
        || is_unconditional_branch(mnemonic)
        || table_dispatch.is_some();
    predicated_terminates |= is_predicated_bx || is_predicated_tail_branch;

    Ok(Some(ParsedInstruction {
        address,
        push_bytes,
        pop_bytes,
        predicated_pop_bytes,
        predicated_terminates,
        terminates_block,
        is_data: false,
        it_mask: None,
        branch,
        table_dispatch,
        data_bytes: Vec::new(),
    }))
}

fn resolve_table_dispatch_targets(
    function_name: &str,
    idx: usize,
    instructions: &[ParsedInstruction],
    addr_to_idx: &HashMap<u64, usize>,
    kind: TableDispatchKind,
) -> Result<Vec<usize>, BuildError> {
    let tbb_addr = instructions[idx].address.ok_or_else(|| {
        BuildError(format!(
            "missing instruction address for jump table in `{function_name}`"
        ))
    })?;
    let table_base = tbb_addr + 4;
    let mut table_bytes = Vec::new();
    let mut expected_addr = table_base;
    for insn in instructions.iter().skip(idx + 1) {
        if insn.data_bytes.is_empty() || insn.address != Some(expected_addr) {
            break;
        }
        expected_addr += u64::try_from(insn.data_bytes.len()).unwrap_or(0);
        table_bytes.extend_from_slice(&insn.data_bytes);
    }
    if table_bytes.is_empty() {
        return Err(BuildError(format!(
            "missing jump-table data bytes after dispatch at {tbb_addr:#x} in `{function_name}`"
        )));
    }
    let mut targets = Vec::new();
    match kind {
        TableDispatchKind::Byte => {
            for (pos, &delta) in table_bytes.iter().enumerate() {
                if delta == 0 && pos + 1 == table_bytes.len() {
                    // Odd-length `tbb` tables are zero-padded to maintain 2-byte alignment.
                    continue;
                }
                let target_addr = table_base + 2 * u64::from(delta);
                let target_idx = addr_to_idx.get(&target_addr).copied().ok_or_else(|| {
                    BuildError(format!(
                        "unresolved jump-table target {target_addr:#x} in `{function_name}`"
                    ))
                })?;
                if !targets.contains(&target_idx) {
                    targets.push(target_idx);
                }
            }
        }
        TableDispatchKind::Halfword => {
            if !table_bytes.len().is_multiple_of(2) {
                return Err(BuildError(format!(
                    "misaligned `tbh` jump table at {tbb_addr:#x} in `{function_name}`"
                )));
            }
            for chunk in table_bytes.chunks_exact(2) {
                let delta = u16::from_le_bytes([chunk[0], chunk[1]]);
                let target_addr = table_base + 2 * u64::from(delta);
                let target_idx = addr_to_idx.get(&target_addr).copied().ok_or_else(|| {
                    BuildError(format!(
                        "unresolved jump-table target {target_addr:#x} in `{function_name}`"
                    ))
                })?;
                if !targets.contains(&target_idx) {
                    targets.push(target_idx);
                }
            }
        }
    }
    Ok(targets)
}

fn classify_branch<'a>(
    function_name: &str,
    function_address: Option<u64>,
    addr_to_idx: &HashMap<u64, usize>,
    branch: &'a ParsedBranch,
) -> BranchEdge<'a> {
    let (callee, symbol_offset) = match branch.raw_target.split_once("+0x") {
        Some((name, hex)) => (name, u64::from_str_radix(hex, 16).ok()),
        None => (branch.raw_target.as_str(), None),
    };
    let entry_address = match symbol_offset {
        Some(offset) => branch
            .target_address
            .and_then(|addr| addr.checked_sub(offset)),
        None => branch.target_address,
    };
    if !branch.is_tail_branch {
        return BranchEdge::External {
            entry_address,
            target_address: branch.target_address,
            name: callee,
        };
    }
    if let Some(target_idx) = branch
        .target_address
        .and_then(|addr| addr_to_idx.get(&addr).copied())
    {
        return BranchEdge::Intra(Some(target_idx));
    }
    if callee == function_name
        && symbol_offset.is_some()
        && (entry_address.is_none() || entry_address == function_address)
    {
        return BranchEdge::Intra(None);
    }
    if callee == function_name
        && (branch.target_address.is_none() || branch.target_address == function_address)
    {
        return BranchEdge::Intra(Some(0));
    }
    BranchEdge::External {
        entry_address,
        target_address: branch.target_address,
        name: callee,
    }
}

fn relax_cfg_depth(
    function_name: &str,
    depth_in: &mut [Option<usize>],
    relax_counts: &mut [usize],
    queue: &mut VecDeque<usize>,
    max_relaxations: usize,
    target: usize,
    new_depth: usize,
) -> Result<(), BuildError> {
    let should_update = match depth_in[target] {
        None => true,
        Some(existing) => new_depth > existing,
    };
    if should_update {
        if depth_in[target].is_some() {
            relax_counts[target] += 1;
            if relax_counts[target] > max_relaxations {
                return Err(BuildError(format!(
                    "unbounded intra-function stack growth in `{function_name}`"
                )));
            }
        }
        depth_in[target] = Some(new_depth);
        queue.push_back(target);
    }
    Ok(())
}

fn solve_function_stack_cfg_from(
    function_name: &str,
    function_address: Option<u64>,
    instructions: &[ParsedInstruction],
    start_idx: usize,
) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
    if instructions.is_empty() || start_idx >= instructions.len() {
        return Ok((0, Vec::new()));
    }
    let count = instructions.len();
    let mut addr_to_idx = HashMap::with_capacity(count);
    for (idx, insn) in instructions.iter().enumerate() {
        if let Some(addr) = insn.address {
            addr_to_idx.entry(addr).or_insert(idx);
        }
    }
    let edges: Vec<Option<BranchEdge<'_>>> = instructions
        .iter()
        .map(|insn| {
            insn.branch.as_ref().map(|branch| {
                classify_branch(function_name, function_address, &addr_to_idx, branch)
            })
        })
        .collect();
    let table_edges: Vec<Vec<usize>> = instructions
        .iter()
        .enumerate()
        .map(|(idx, insn)| match insn.table_dispatch {
            Some(kind) => {
                resolve_table_dispatch_targets(function_name, idx, instructions, &addr_to_idx, kind)
            }
            None => Ok(Vec::new()),
        })
        .collect::<Result<Vec<_>, _>>()?;

    let mut depth_in = vec![None; count];
    let mut it_active_depth: Vec<Option<usize>> = vec![None; count];
    let mut it_interior = vec![false; count];
    let mut relax_counts = vec![0usize; count];
    let mut queue = VecDeque::new();
    let max_relaxations = count.saturating_mul(4).max(32);

    depth_in[start_idx] = Some(0);
    queue.push_back(start_idx);
    let mut max_stack = 0usize;

    loop {
        while let Some(idx) = queue.pop_front() {
            let entry_depth = depth_in[idx].unwrap_or(0);
            if let Some(mask) = instructions[idx].it_mask {
                let mut then_depth = Some(entry_depth);
                let mut else_depth = Some(entry_depth);
                let mut end_idx = idx + 1;
                for slot_idx in 0..mask.len {
                    let cur = idx + 1 + slot_idx;
                    if cur >= count || instructions[cur].is_data {
                        break;
                    }
                    it_interior[cur] = true;
                    end_idx = cur + 1;
                    let active = if mask.slots[slot_idx] {
                        &mut then_depth
                    } else {
                        &mut else_depth
                    };
                    if let Some(cur_depth) = *active {
                        let after_push = cur_depth + instructions[cur].push_bytes;
                        max_stack = max_stack.max(after_push);
                        it_active_depth[cur] = Some(
                            it_active_depth[cur].map_or(cur_depth, |prev| prev.max(cur_depth)),
                        );
                        let pop =
                            instructions[cur].pop_bytes + instructions[cur].predicated_pop_bytes;
                        let after_pop = after_push.saturating_sub(pop);
                        if let Some(BranchEdge::Intra(Some(target_idx))) = &edges[cur] {
                            relax_cfg_depth(
                                function_name,
                                &mut depth_in,
                                &mut relax_counts,
                                &mut queue,
                                max_relaxations,
                                *target_idx,
                                after_pop,
                            )?;
                        }
                        for &target_idx in &table_edges[cur] {
                            relax_cfg_depth(
                                function_name,
                                &mut depth_in,
                                &mut relax_counts,
                                &mut queue,
                                max_relaxations,
                                target_idx,
                                after_pop,
                            )?;
                        }
                        if instructions[cur].terminates_block
                            || instructions[cur].predicated_terminates
                        {
                            *active = None;
                        } else {
                            *active = Some(after_pop);
                        }
                    }
                }
                if end_idx < count {
                    if let Some(depth) = then_depth {
                        relax_cfg_depth(
                            function_name,
                            &mut depth_in,
                            &mut relax_counts,
                            &mut queue,
                            max_relaxations,
                            end_idx,
                            depth,
                        )?;
                    }
                    if let Some(depth) = else_depth {
                        relax_cfg_depth(
                            function_name,
                            &mut depth_in,
                            &mut relax_counts,
                            &mut queue,
                            max_relaxations,
                            end_idx,
                            depth,
                        )?;
                    }
                }
                continue;
            }

            let after_push = entry_depth + instructions[idx].push_bytes;
            max_stack = max_stack.max(after_push);
            let depth_out = after_push.saturating_sub(instructions[idx].pop_bytes);

            if let Some(BranchEdge::Intra(Some(target_idx))) = &edges[idx] {
                relax_cfg_depth(
                    function_name,
                    &mut depth_in,
                    &mut relax_counts,
                    &mut queue,
                    max_relaxations,
                    *target_idx,
                    depth_out,
                )?;
            }
            for &target_idx in &table_edges[idx] {
                relax_cfg_depth(
                    function_name,
                    &mut depth_in,
                    &mut relax_counts,
                    &mut queue,
                    max_relaxations,
                    target_idx,
                    depth_out,
                )?;
            }
            if !instructions[idx].terminates_block && idx + 1 < count {
                relax_cfg_depth(
                    function_name,
                    &mut depth_in,
                    &mut relax_counts,
                    &mut queue,
                    max_relaxations,
                    idx + 1,
                    depth_out,
                )?;
            }
        }

        // Preserve conservative accounting for indirect jump-table blocks or detached
        // basic blocks when analyzing a full function entry (`start_idx == 0`).
        // Mid-function cross-symbol entries must not pull in unreachable prologue blocks.
        if start_idx == 0
            && let Some(unreached) = depth_in.iter().enumerate().position(|(idx, depth)| {
                depth.is_none() && !instructions[idx].is_data && !it_interior[idx]
            })
        {
            depth_in[unreached] = Some(max_stack);
            queue.push_back(unreached);
        } else {
            break;
        }
    }

    let mut stack_bytes = 0usize;
    let mut callees = Vec::new();
    for (idx, edge) in edges.into_iter().enumerate() {
        let effective_in = depth_in[idx].into_iter().chain(it_active_depth[idx]).max();
        let Some(entry_depth) = effective_in else {
            continue;
        };
        let live_stack_bytes = entry_depth + instructions[idx].push_bytes;
        stack_bytes = stack_bytes.max(live_stack_bytes);
        if let Some(BranchEdge::External {
            entry_address,
            target_address,
            name,
        }) = edge
        {
            callees.push(DisassembledCallee {
                live_stack_bytes,
                entry_address,
                target_address,
                name: name.to_owned(),
            });
        }
    }

    Ok((stack_bytes, callees))
}

fn finalize_disassembled_function(
    function: &mut DisassembledFunction,
    instructions: Vec<ParsedInstruction>,
) {
    if function.parse_error.is_none() {
        match solve_function_stack_cfg_from(&function.name, function.address, &instructions, 0) {
            Ok((stack_bytes, callees)) => {
                function.stack_bytes = stack_bytes;
                function.callees = callees;
            }
            Err(BuildError(error)) => {
                function.parse_error = Some(error);
            }
        }
    }
    function.instructions = instructions;
}

fn disassembled_functions(report: &str) -> Vec<DisassembledFunction> {
    let mut functions = Vec::new();
    let mut current_instructions = Vec::new();

    for line in report.lines() {
        let line = line.trim_end();
        if let Some((address, name)) = line.split_once(" <")
            && !address.is_empty()
            && address
                .chars()
                .all(|character| character.is_ascii_hexdigit())
            && let Some(name) = name.strip_suffix(">:")
        {
            if let Some(prev) = functions.last_mut() {
                finalize_disassembled_function(prev, std::mem::take(&mut current_instructions));
            }
            functions.push(DisassembledFunction {
                address: u64::from_str_radix(address, 16).ok(),
                name: name.to_owned(),
                ..DisassembledFunction::default()
            });
            continue;
        }

        let Some(function) = functions.last_mut() else {
            continue;
        };
        if function.parse_error.is_some() {
            continue;
        }
        match parse_instruction_line(&function.name, line) {
            Ok(Some(parsed)) => current_instructions.push(parsed),
            Ok(None) => {}
            Err(BuildError(error)) => {
                function.parse_error = Some(error);
            }
        }
    }

    if let Some(last) = functions.last_mut() {
        finalize_disassembled_function(last, current_instructions);
    }

    functions
}

fn strip_rust_symbol_hash(name: &str) -> &str {
    if let Some((stem, hash)) = name.rsplit_once("::h")
        && hash.len() == 16
        && hash.bytes().all(|byte| byte.is_ascii_hexdigit())
    {
        stem
    } else {
        name
    }
}

type CallNode = (usize, usize);

struct NodeSummary {
    stack_bytes: usize,
    callees: Vec<DisassembledCallee>,
}

#[derive(Default)]
struct StackAuditCache {
    memo: HashMap<CallNode, usize>,
    sub_entries: HashMap<CallNode, Result<NodeSummary, String>>,
}

impl StackAuditCache {
    fn node_summary(
        &mut self,
        node: CallNode,
        functions: &[DisassembledFunction],
    ) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
        let Some(function) = functions.get(node.0) else {
            return Ok((0, Vec::new()));
        };
        if let Some(error) = &function.parse_error {
            return Err(BuildError(error.clone()));
        }
        if node.1 == 0 {
            return Ok((function.stack_bytes, function.callees.clone()));
        }
        let cached = self.sub_entries.entry(node).or_insert_with(|| {
            solve_function_stack_cfg_from(
                &function.name,
                function.address,
                &function.instructions,
                node.1,
            )
            .map(|(stack_bytes, callees)| NodeSummary {
                stack_bytes,
                callees,
            })
            .map_err(|BuildError(err)| err)
        });
        match cached {
            Ok(summary) => Ok((summary.stack_bytes, summary.callees.clone())),
            Err(error) => Err(BuildError(error.clone())),
        }
    }

    fn resolve_callee(
        callee: &DisassembledCallee,
        functions: &[DisassembledFunction],
    ) -> Option<CallNode> {
        let target_fn_idx = callee
            .entry_address
            .and_then(|addr| {
                functions
                    .iter()
                    .position(|candidate| candidate.address == Some(addr))
            })
            .or_else(|| {
                callee.target_address.and_then(|addr| {
                    functions.iter().position(|candidate| {
                        candidate
                            .instructions
                            .iter()
                            .any(|insn| insn.address == Some(addr))
                    })
                })
            })
            .or_else(|| {
                functions
                    .iter()
                    .position(|candidate| candidate.name == callee.name)
            })?;
        let target_fn = &functions[target_fn_idx];
        let start_idx = callee
            .target_address
            .filter(|&addr| Some(addr) != target_fn.address)
            .and_then(|addr| {
                target_fn
                    .instructions
                    .iter()
                    .position(|insn| insn.address == Some(addr))
            })
            .unwrap_or(0);
        Some((target_fn_idx, start_idx))
    }

    fn stack_through_index(
        &mut self,
        root_fn: usize,
        functions: &[DisassembledFunction],
    ) -> Result<usize, BuildError> {
        let root = (root_fn, 0);
        if let Some(&cached) = self.memo.get(&root) {
            return Ok(cached);
        }

        struct TarjanState {
            next_index: usize,
            indices: HashMap<CallNode, usize>,
            lowlink: HashMap<CallNode, usize>,
            stack: Vec<CallNode>,
            on_stack: std::collections::HashSet<CallNode>,
            summaries: HashMap<CallNode, (usize, Vec<(usize, CallNode)>)>,
        }

        fn strongconnect(
            v: CallNode,
            functions: &[DisassembledFunction],
            cache: &mut StackAuditCache,
            state: &mut TarjanState,
        ) -> Result<(), BuildError> {
            let idx = state.next_index;
            state.next_index += 1;
            state.indices.insert(v, idx);
            state.lowlink.insert(v, idx);
            state.stack.push(v);
            state.on_stack.insert(v);

            let (local_stack, raw_callees) = cache.node_summary(v, functions)?;
            let mut resolved_edges = Vec::with_capacity(raw_callees.len());
            for callee in &raw_callees {
                if let Some(target) = StackAuditCache::resolve_callee(callee, functions) {
                    resolved_edges.push((callee.live_stack_bytes, target));
                }
            }

            for &(_, target) in &resolved_edges {
                if cache.memo.contains_key(&target) {
                    continue;
                }
                if !state.indices.contains_key(&target) {
                    strongconnect(target, functions, cache, state)?;
                    let target_low = state.lowlink[&target];
                    let v_low = state.lowlink.get_mut(&v).expect("visited node lowlink");
                    *v_low = (*v_low).min(target_low);
                } else if state.on_stack.contains(&target) {
                    let target_idx = state.indices[&target];
                    let v_low = state.lowlink.get_mut(&v).expect("visited node lowlink");
                    *v_low = (*v_low).min(target_idx);
                }
            }

            state.summaries.insert(v, (local_stack, resolved_edges));

            if state.lowlink[&v] == state.indices[&v] {
                let mut scc_members = Vec::new();
                while let Some(member) = state.stack.pop() {
                    state.on_stack.remove(&member);
                    scc_members.push(member);
                    if member == v {
                        break;
                    }
                }
                let scc_set: std::collections::HashSet<CallNode> =
                    scc_members.iter().copied().collect();
                let mut scc_max = 0usize;
                for &member in &scc_members {
                    let (member_stack, edges) = &state.summaries[&member];
                    scc_max = scc_max.max(*member_stack);
                    for &(edge_live, target) in edges {
                        if scc_set.contains(&target) {
                            if edge_live > 0 {
                                let name = functions
                                    .get(member.0)
                                    .map_or("<unknown>", |f| f.name.as_str());
                                return Err(BuildError(format!(
                                    "recursive call cycle through `{name}` adds {edge_live} bytes of stack per iteration"
                                )));
                            }
                        } else {
                            let target_stack = cache.memo.get(&target).copied().unwrap_or(0);
                            scc_max = scc_max.max(edge_live + target_stack);
                        }
                    }
                }
                for member in scc_members {
                    cache.memo.insert(member, scc_max);
                }
            }
            Ok(())
        }

        let mut tarjan = TarjanState {
            next_index: 0,
            indices: HashMap::new(),
            lowlink: HashMap::new(),
            stack: Vec::new(),
            on_stack: std::collections::HashSet::new(),
            summaries: HashMap::new(),
        };
        strongconnect(root, functions, self, &mut tarjan)?;
        Ok(self.memo.get(&root).copied().unwrap_or(0))
    }
}

fn find_function_by_audit_addr(
    functions: &[DisassembledFunction],
    func_addr: u32,
) -> Result<usize, BuildError> {
    let target = u64::from(func_addr);
    functions
        .iter()
        .position(|function| function.address == Some(target))
        .ok_or_else(|| {
            BuildError(format!(
                "stack-audit record references missing function at address {func_addr:#x}"
            ))
        })
}

#[cfg(test)]
fn validate_loader_init_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_loader_init_stack_functions(&functions, &mut cache)
}

fn validate_loader_init_stack_functions(
    functions: &[DisassembledFunction],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut checked = false;
    for (index, initializer) in functions
        .iter()
        .enumerate()
        .filter(|(_, function)| ["init", "package_lib_init"].contains(&function.name.as_str()))
    {
        checked = true;
        if let Some(error) = &initializer.parse_error {
            return Err(BuildError(error.clone()));
        }
        if initializer.stack_bytes > LOADER_INIT_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} uses {} bytes of stack; VESC native library init permits at most the {LOADER_INIT_STACK_BUDGET}-byte package budget within its {VESC_EVALUATOR_USABLE_STACK_BYTES} bytes of usable stack",
                initializer.name, initializer.stack_bytes,
            )));
        }

        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > LOADER_INIT_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack, exceeding the {LOADER_INIT_STACK_BUDGET}-byte package init budget ({VESC_EVALUATOR_FIRMWARE_STACK_RESERVE_BYTES} bytes reserved for LispBM within VESC's {VESC_EVALUATOR_USABLE_STACK_BYTES}-byte eval_thread_wa)",
                initializer.name,
            )));
        }
    }

    if !checked {
        return Err(BuildError(
            "could not find native init entrypoint in loader disassembly".to_owned(),
        ));
    }
    Ok(())
}

#[cfg(test)]
fn validate_app_data_callback_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_app_data_callback_stack_functions(&functions, &[], &mut cache)
}

fn validate_app_data_callback_stack_functions(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut indices = BTreeSet::new();
    for record in audit_records {
        if record.kind == ElfStackAuditKind::PacketCallback {
            indices.insert(find_function_by_audit_addr(functions, record.func_addr)?);
        }
    }
    for (index, function) in functions.iter().enumerate() {
        let stem = strip_rust_symbol_hash(&function.name);
        if stem.ends_with("app_data_callback")
            || stem.ends_with("custom_config_set")
            || stem.ends_with("custom_config_get")
        {
            indices.insert(index);
        }
    }
    for index in indices {
        let callback = &functions[index];
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > APP_DATA_CALLBACK_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack; cargo-vescpkg permits at most {APP_DATA_CALLBACK_STACK_BUDGET} package bytes so {VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES} bytes remain within VESC's {VESC_PACKET_THREAD_STACK_BYTES}-byte UART/USB packet thread",
                callback.name,
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
fn validate_imu_callback_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_imu_callback_stack_functions(&functions, &[], &mut cache)
}

fn validate_imu_callback_stack_functions(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut indices = BTreeSet::new();
    for record in audit_records {
        if record.kind == ElfStackAuditKind::ImuCallback {
            indices.insert(find_function_by_audit_addr(functions, record.func_addr)?);
        }
    }
    for (index, function) in functions.iter().enumerate() {
        if strip_rust_symbol_hash(&function.name).ends_with("imu_read_callback") {
            indices.insert(index);
        }
    }
    for index in indices {
        let callback = &functions[index];
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > VESC_IMU_CALLBACK_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding cargo-vescpkg's {VESC_IMU_CALLBACK_STACK_BUDGET}-byte IMU callback budget; {VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES} bytes remain within VESC's {VESC_IMU_THREAD_STACK_BYTES}-byte IMU thread",
                callback.name,
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
fn validate_firmware_thread_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_firmware_thread_stack_functions(&functions, &[], false, &mut cache)
}

fn validate_firmware_thread_stack_functions(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    require_thread_audit: bool,
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut audited_indices = BTreeSet::new();
    for record in audit_records {
        let ElfStackAuditKind::ThreadSpawn { working_area_bytes } = record.kind else {
            continue;
        };
        let index = find_function_by_audit_addr(functions, record.func_addr)?;
        let thread = &functions[index];
        let working_area = usize::try_from(working_area_bytes)
            .map_err(|_| BuildError("thread working area exceeds usize".to_owned()))?;
        let usable_budget = working_area
            .checked_sub(F407_THREAD_OVERHEAD_BYTES)
            .ok_or_else(|| {
                BuildError(format!(
                    "{} declares a {working_area_bytes}-byte working area below the {F407_THREAD_OVERHEAD_BYTES}-byte ChibiOS overhead",
                    thread.name
                ))
            })?;
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > usable_budget {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding its {usable_budget}-byte usable stack budget ({working_area_bytes}-byte working area minus {F407_THREAD_OVERHEAD_BYTES}-byte ChibiOS overhead)",
                thread.name,
            )));
        }
        audited_indices.insert(index);
    }

    for (index, thread) in functions.iter().enumerate().filter(|(idx, function)| {
        !audited_indices.contains(idx) && function.name.contains("firmware_thread_entry")
    }) {
        if require_thread_audit {
            return Err(BuildError(format!(
                "firmware thread entrypoint `{}` is missing a `.vescpkg.stack_audit` ThreadSpawn record",
                thread.name
            )));
        }
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > FIRMWARE_THREAD_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding cargo-vescpkg's {FIRMWARE_THREAD_STACK_BUDGET}-byte spawned thread budget",
                thread.name,
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
fn validate_lbm_extension_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_lbm_extension_stack_functions(&functions, &mut cache)
}

fn validate_lbm_extension_stack_functions(
    functions: &[DisassembledFunction],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    for (index, extension) in functions
        .iter()
        .enumerate()
        .filter(|(_, function)| function.name.contains("lbm_extension_handler"))
    {
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > LOADER_INIT_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack, exceeding the {LOADER_INIT_STACK_BUDGET}-byte LispBM extension budget within VESC's {VESC_EVALUATOR_USABLE_STACK_BYTES}-byte eval_thread_wa",
                extension.name,
            )));
        }
    }
    Ok(())
}

fn package_slug(name: &str) -> String {
    name.chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || character == '-' || character == '_' {
                character
            } else {
                '-'
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::{
        APP_DATA_CALLBACK_STACK_BUDGET, BuildOptions, PackageCompression, PackageMetadata,
        PayloadKind, VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES, VESC_PACKET_THREAD_STACK_BYTES,
        VESC_TARGET, build_package_bytes, cargo_build_command, cargo_message_artifacts,
        command_failure_message, package_slug, select_package, stage_generated_assets,
        staged_artifacts_match_stamp, validate_app_data_callback_stack_report,
        validate_descriptor_fullscreen, validate_firmware_thread_stack_report,
        validate_imu_callback_stack_report, validate_lbm_extension_stack_report,
        validate_loader_init_stack_report, validate_target, write_build_stamp,
    };
    use crate::package::Package;
    use crate::package_wire::parse_vescpkg;
    use flate2::read::ZlibDecoder;
    use serde_json::json;
    use std::fs;
    use std::io::Read;
    use std::path::Path;

    const FLOAT_OUT_BOY_QML: &str = include_str!("../../../examples/float-out-boy/package/ui.qml");

    fn float_out_boy_config_xml() -> String {
        let compressed =
            include_bytes!("../../../examples/float-out-boy/src/conf/float_out_boy_config.dat");
        let mut xml = String::new();
        ZlibDecoder::new(&compressed[4..])
            .read_to_string(&mut xml)
            .expect("Float Out Boy config XML");
        xml
    }

    fn xml_parameter<'a>(xml: &'a str, name: &str) -> &'a str {
        let start_tag = format!("<{name}>");
        let end_tag = format!("</{name}>");
        let start = xml.find(&start_tag).expect("config parameter start");
        let end = xml[start..].find(&end_tag).expect("config parameter end");
        &xml[start..start + end + end_tag.len()]
    }

    #[test]
    fn package_slug_matches_existing_artifact_names() {
        assert_eq!(package_slug("A minimal package"), "A-minimal-package");
    }

    #[test]
    fn float_out_boy_config_xml_has_its_own_identity() {
        let xml = float_out_boy_config_xml();

        assert!(xml.contains("<valString>FloatOutBoyConfig</valString>"));
        assert!(xml.contains("<longName>Float Out Boy Cfg</longName>"));
        assert!(!xml.to_ascii_lowercase().contains("refloat"));
    }

    fn xml_tag_value<'a>(block: &'a str, tag: &str) -> Option<&'a str> {
        let opening = format!("<{tag}>");
        let closing = format!("</{tag}>");
        let value = block.split_once(&opening)?.1.split_once(&closing)?.0;
        Some(value.trim())
    }

    fn integer_parameter_blocks(xml: &str) -> Vec<(String, &str)> {
        let params_start = xml.find("<Params>").expect("<Params> start") + "<Params>".len();
        let params_end = xml[params_start..]
            .find("</Params>")
            .expect("</Params> end")
            + params_start;
        let mut cursor = params_start;
        let mut blocks = Vec::new();
        while cursor < params_end {
            let Some(open_rel) = xml[cursor..params_end].find('<') else {
                break;
            };
            let open = cursor + open_rel;
            let Some(gt_rel) = xml[open..params_end].find('>') else {
                break;
            };
            let name = &xml[open + 1..open + gt_rel];
            let closing = format!("</{name}>");
            let close_rel = xml[open + gt_rel + 1..params_end]
                .find(&closing)
                .expect("parameter closing tag");
            let block_end = open + gt_rel + 1 + close_rel + closing.len();
            let block = &xml[open..block_end];
            if xml_tag_value(block, "type") == Some("2") {
                blocks.push((name.to_owned(), block));
            }
            cursor = block_end;
        }
        blocks
    }

    fn integer_wire_range(vtx: u8) -> Option<(i64, i64)> {
        match vtx {
            1 => Some((i64::from(u8::MIN), i64::from(u8::MAX))),
            2 => Some((i64::from(i8::MIN), i64::from(i8::MAX))),
            3 => Some((i64::from(u16::MIN), i64::from(u16::MAX))),
            4 => Some((i64::from(i16::MIN), i64::from(i16::MAX))),
            5 => Some((i64::from(u32::MIN), i64::from(u32::MAX))),
            6 => Some((i64::from(i32::MIN), i64::from(i32::MAX))),
            _ => None,
        }
    }

    fn integer_wire_round_trip(value: i64, vtx: u8) -> i64 {
        match vtx {
            1 => i64::from(u8::try_from(value).expect("u8 range")),
            2 => i64::from(i8::try_from(value).expect("i8 range")),
            3 => i64::from(u16::try_from(value).expect("u16 range")),
            4 => i64::from(i16::try_from(value).expect("i16 range")),
            5 => i64::from(u32::try_from(value).expect("u32 range")),
            6 => i64::from(i32::try_from(value).expect("i32 range")),
            _ => panic!("unsupported integer parameter wire type"),
        }
    }

    #[test]
    fn float_out_boy_checked_config_source_matches_packaged_blob() {
        let compressed =
            include_bytes!("../../../examples/float-out-boy/src/conf/float_out_boy_config.dat");
        let expected = include_str!("../../../examples/float-out-boy/src/conf/settings.xml");
        let mut actual = String::new();
        ZlibDecoder::new(&compressed[4..])
            .read_to_string(&mut actual)
            .expect("Float Out Boy config XML");

        assert_eq!(actual, expected);
    }

    #[test]
    fn float_out_boy_integer_ui_ranges_fit_wire_types() {
        let xml = include_str!("../../../examples/float-out-boy/src/conf/settings.xml");

        for (name, block) in integer_parameter_blocks(xml) {
            let min = xml_tag_value(block, "minInt")
                .expect("integer parameter minimum")
                .parse::<i64>()
                .expect("integer parameter minimum value");
            let max = xml_tag_value(block, "maxInt")
                .expect("integer parameter maximum")
                .parse::<i64>()
                .expect("integer parameter maximum value");
            let vtx = xml_tag_value(block, "vTx")
                .expect("integer parameter wire type")
                .parse::<u8>()
                .expect("integer parameter wire type value");
            let (wire_min, wire_max) =
                integer_wire_range(vtx).expect("supported integer parameter wire type");

            assert!(
                (wire_min..=wire_max).contains(&min) && (wire_min..=wire_max).contains(&max),
                "{name} range {min}..={max} does not fit vTx {vtx} range {wire_min}..={wire_max}"
            );
            assert_eq!(integer_wire_round_trip(min, vtx), min, "{name} minimum");
            assert_eq!(integer_wire_round_trip(max, vtx), max, "{name} maximum");
        }
    }

    #[test]
    fn float_out_boy_runtime_allocation_retains_pointer_provenance() {
        let float_out_boy_main = include_str!("../../../examples/float-out-boy/src/main.rs");
        assert!(float_out_boy_main.contains("#![forbid(unsafe_code)]"));

        let dma_source = include_str!("../../vescpkg-rs/src/stm32/circular_dma_pwm.rs");
        let dma_buffer_owner = dma_source
            .split("pub struct Stm32F4CircularDmaPwmConfig")
            .next()
            .expect("DMA buffer owner source");

        assert!(dma_buffer_owner.contains("pub struct DmaHalfWordBuffer"));
        assert!(!dma_buffer_owner.contains("address: usize"));
        assert!(!dma_buffer_owner.contains("without_provenance"));
    }

    #[test]
    fn float_out_boy_config_xml_has_integer_axis_fault_limits() {
        let xml = float_out_boy_config_xml();

        for name in ["fault_pitch", "fault_roll"] {
            let parameter = xml_parameter(&xml, name);
            assert!(parameter.contains("<type>2</type>"));
            assert!(parameter.contains("<minInt>45</minInt>"));
            assert!(parameter.contains("<maxInt>90</maxInt>"));
            assert!(parameter.contains("<stepInt>5</stepInt>"));
            assert!(parameter.contains("<valInt>60</valInt>"));
        }
    }

    #[test]
    fn float_out_boy_config_xml_removes_retired_refloat_algorithm_fields() {
        let xml = float_out_boy_config_xml();

        for removed in [
            "<kp_brake>",
            "<kp2_brake>",
            "<atr.transition_boost>",
            "<atr.filter.time_constant>",
            "<atr.filter.on_speed_time_constant>",
            "<atr.filter.off_speed_time_constant>",
            "<torque_tilt.filter.time_constant>",
            "<torque_tilt.filter.on_speed_limit>",
            "<torque_tilt.filter.off_speed_limit>",
            "<turn_tilt.filter.time_constant>",
            "<booster_angle>",
            "<brkbooster_angle>",
            "<torquetilt_strength>",
            "<turntilt_strength>",
            "<atr_strength_up>",
            "<braketilt_strength>",
            "<atr_filter>",
            "<hertz>",
            "<turntilt_speed>",
            "<inputtilt_speed>",
            "<atr_response_boost>",
            "<subgroupName>ATR</subgroupName>",
            "::sep::Brake Scaling",
            "::sep::Torque Tiltback",
            "::sep::Turn Tiltback",
            "::sep::Booster (Acceleration)",
            "::sep::Booster (Braking)",
            "<param>kp_brake</param>",
            "<param>kp2_brake</param>",
        ] {
            assert!(
                !xml.contains(removed),
                "unexpected retired XML entry {removed}"
            );
        }
        assert!(xml.contains("<motor_current_filter>"));
        assert!(xml.contains("<hardware.swap_footpad_adcs>"));
        assert!(xml.contains("<subgroupName>Tune</subgroupName>"));
        assert!(xml.contains("<subgroupName>Tune Modifiers</subgroupName>"));
        assert!(xml.contains("<param>::sep::Nose Angling</param>"));
    }

    #[test]
    fn float_out_boy_config_xml_strips_description_tooltips_while_keeping_params() {
        let xml = float_out_boy_config_xml();
        assert!(!xml.contains("<description"));
        assert!(!xml.contains("</description>"));

        let simple_start = xml_parameter(&xml, "startup_simplestart_enabled");
        let leds_on = xml_parameter(&xml, "leds.on");
        let headlights_on = xml_parameter(&xml, "leds.headlights_on");

        assert!(simple_start.contains("<longName>Enable Simple Start</longName>"));
        assert!(leds_on.contains("<longName>LEDs On</longName>"));
        assert!(headlights_on.contains("<longName>Headlights On</longName>"));
    }

    #[test]
    fn float_out_boy_config_xml_has_motor_utilization_status_settings() {
        let xml = float_out_boy_config_xml();
        let utilization = xml_parameter(&xml, "leds.status.motor_utilization_threshold");

        assert!(utilization.contains("<valDouble>0.6</valDouble>"));
        assert!(!utilization.contains("<description"));
        assert!(xml.contains("<leds.status.red_bar_percentage>"));
        assert!(!xml.contains("<leds.status.duty_threshold>"));
    }

    #[test]
    fn float_out_boy_qml_drops_refloat_compatibility_and_legacy_migrations() {
        assert!(!FLOAT_OUT_BOY_QML.contains("[tuneManager.packageName,\"Refloat\"].includes"));
        assert!(!FLOAT_OUT_BOY_QML.contains("Refloat"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(!config.package||config.package.name!==tuneManager.packageName){VescIf.emitStatusMessage(\"Error: Backup belongs to another package\",false);return false;}"));
        assert!(FLOAT_OUT_BOY_QML.contains("category:\"fob_configs\""));
        assert!(FLOAT_OUT_BOY_QML.contains("category:\"fob_preferences\""));
        assert!(FLOAT_OUT_BOY_QML.contains("category:\"fob_persistentData\""));
        assert!(FLOAT_OUT_BOY_QML.contains("category:\"fob_uiHints\""));
        assert!(FLOAT_OUT_BOY_QML.contains("backup.package.name!==packageName"));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("\"package\":{\"name\":packageName,\"version\":packageVersion}")
        );
        for removed in [
            "tuneArchiveDialog",
            "float_package_tunes_via_http",
            "editTuneDialog",
            "parseCsv",
            "loadTuneArchive",
            "saveTuneArchive",
            "getTuneArchiveDate",
            "normalizeArchiveTune",
            "loadTune",
            "saveTune",
            "eraseTune",
            "createTune",
            "updateTune",
            "tuneSlotCount",
            "showTuneDiffCount",
            "downloadTunesButton",
            "tunesPage",
            "convertTuneDialog",
            "canConvertFrom12",
            "convertFromOldFormat",
            "convertToOldFormat",
            "migrateTune",
            "torqueConstantRatio",
            "torqueConversionDiff",
            "applyTorqueConversion",
            "replaceProperty",
            "Convert from 1.2",
        ] {
            assert!(
                !FLOAT_OUT_BOY_QML.contains(removed),
                "removed tune UI/downloader symbol {removed} still present"
            );
        }
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "function versionMajorMinor(ver){if(typeof ver!==\"string\"){return[0,0];}"
            )
        );
        assert!(FLOAT_OUT_BOY_QML.contains("!/^\\d+$/.test(arr[0])||!/^\\d+$/.test(arr[1])"));
        assert!(
            FLOAT_OUT_BOY_QML.contains("Number.isSafeInteger(major)&&Number.isSafeInteger(minor)")
        );
        assert!(FLOAT_OUT_BOY_QML.contains(
            "var imported=JSON.parse(request.responseText);var invalid=packageConfig.configValidationErrors(imported);if(invalid.length>0)"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "applyConfigDialog.show(imported,false,packageConfig.isTuneConfig(imported));"
        ));
    }

    #[test]
    fn float_out_boy_qml_uses_cutoff_command_ids_and_logical_realtime_names() {
        for declaration in [
            "c_REMOTE:15",
            "c_REALTIME_DATA_INTERNAL:31",
            "c_REALTIME_DATA_INTERNAL_IDS:32",
        ] {
            assert!(FLOAT_OUT_BOY_QML.contains(declaration));
        }

        for name in ["\"adc_left\"", "\"adc_right\"", "\"remote.setpoint\""] {
            assert!(FLOAT_OUT_BOY_QML.contains(name));
        }
        for removed in [
            "Requested current",
            "Filtered current",
            "Remote input",
            "Remote Tilt setpoint",
        ] {
            assert!(
                !FLOAT_OUT_BOY_QML.contains(removed),
                "legacy debug tab field {removed} still present"
            );
        }

        assert!(!FLOAT_OUT_BOY_QML.contains("c_RC_MOVE"));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"footpad.adc1\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"footpad.adc2\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"booster.current\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"booster.torque\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"atr.transition_boost\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"brake_tilt.setpoint\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"turn_tilt.setpoint\""));
    }

    #[test]
    fn float_out_boy_qml_removes_legacy_charts_and_keeps_trail_csv_uploader() {
        for removed in [
            "c_DATA_RECORD",
            "c_DATA_RECORD_HEADER",
            "c_DATA_RECORD_DATA",
            "rtPlot",
            "recordedPlot",
            "OverlayPlot",
            "PlotData",
            "RecordedPlotData",
            "plotSeriesMetaData",
            "plotMaxWindowMinutes",
            "toggleDataPlotButton",
            "sendDataRecordControl",
        ] {
            assert!(!FLOAT_OUT_BOY_QML.contains(removed));
        }

        for kept in [
            "Column{id:debugColumn",
            "text:\"Trail Feel Debug\"",
            "DebugField{label:\"Trail load\"",
            "DebugField{label:\"Aided pitch\"",
            "DebugField{label:\"RLS k_a\"",
            "state.trailObserverStatusText()",
            "state.formatTrailUnit((state.trailExpValidMask&0x02)!==0,state.trailCurvatureRate,2,\" rad/s\")",
            "state.formatTrailUnit((state.trailExpValidMask&0x04)!==0,state.trailPitchAided,2,\"°\")",
            "state.trailTelemetryValid&&state.trailRlsValid&&state.trailLearnedMassKg>0",
            "dv.getUint8(80)",
            "dv.getFloat32(88,true)",
            "CloseToolButton",
            "trailUploadUrl",
            "trailCsvRecording",
            "uploadTrailCsv",
            "buildTrailCsv",
            "c_TRAIL_TELEMETRY:47",
        ] {
            assert!(FLOAT_OUT_BOY_QML.contains(kept));
        }

        let expected_statuses = float_out_boy_protocol::trail_telemetry::TrailObserverStatus::ALL
            .iter()
            .map(|status| format!("\"{}\"", status.label()))
            .collect::<Vec<_>>()
            .join(",");
        assert!(
            FLOAT_OUT_BOY_QML.contains(&format!(
                "readonly property var trailObserverStatusLabels:[{expected_statuses}]"
            )),
            "QML observer status labels drifted from TrailObserverStatus::ALL"
        );

        let expected_gates = float_out_boy_protocol::trail_telemetry::TrailGateMask::FLAG_LABELS
            .iter()
            .map(|(flag, label)| format!("[0x{:02x},\"{label}\"]", flag.bits()))
            .collect::<Vec<_>>()
            .join(",");
        assert!(
            FLOAT_OUT_BOY_QML.contains(&format!(
                "readonly property var trailGateFlagLabels:[{expected_gates}]"
            )),
            "QML gate flag labels drifted from TrailGateMask::FLAG_LABELS"
        );

        let expected_limits = float_out_boy_protocol::trail_telemetry::TrailLimitMask::FLAG_LABELS
            .iter()
            .map(|(flag, label)| format!("[0x{:02x},\"{label}\"]", flag.bits()))
            .collect::<Vec<_>>()
            .join(",");
        assert!(
            FLOAT_OUT_BOY_QML.contains(&format!(
                "readonly property var trailLimitFlagLabels:[{expected_limits}]"
            )),
            "QML limit flag labels drifted from TrailLimitMask::FLAG_LABELS"
        );

        let expected_exps =
            float_out_boy_protocol::trail_telemetry::TrailExperimentsMask::FLAG_LABELS
                .iter()
                .map(|(flag, label)| format!("[0x{:02x},\"{label}\"]", flag.bits()))
                .collect::<Vec<_>>()
                .join(",");
        assert!(
            FLOAT_OUT_BOY_QML.contains(&format!(
                "readonly property var trailExpFlagLabels:[{expected_exps}]"
            )),
            "QML experiment flag labels drifted from TrailExperimentsMask::FLAG_LABELS"
        );
    }

    #[test]
    fn float_out_boy_qml_has_one_remote_command_and_fullscreen_overlay() {
        assert!(FLOAT_OUT_BOY_QML.contains("function sendRemote(value)"));
        assert!(FLOAT_OUT_BOY_QML.contains("var data=createData(3,c_REMOTE)"));
        assert!(FLOAT_OUT_BOY_QML.contains("Popup{id:remoteOverlay"));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Fullscreen Remote\""));
        assert!(FLOAT_OUT_BOY_QML.contains("commands.sendRemote(remoteOverlay.value)"));
        assert!(!FLOAT_OUT_BOY_QML.contains("sendRcMove"));
    }

    #[test]
    fn float_out_boy_qml_has_cutoff_defaults_tips_and_led_status() {
        assert!(FLOAT_OUT_BOY_QML.contains("standardButton(Dialog.Close).text=\"Keep Defaults\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("prefTuneSlotCount"));
        assert!(!FLOAT_OUT_BOY_QML.contains("prefShowTuneDiffCount"));
        assert!(FLOAT_OUT_BOY_QML.contains("Glow{anchors.fill:uiHintRect"));
        assert!(FLOAT_OUT_BOY_QML.contains("\"persistent_fatal_error\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("leds.status.duty_threshold"));
        assert!(FLOAT_OUT_BOY_QML.contains("property string tabTitle:\"Float Out Boy\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Float Out Boy 0.1.0\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("text:\"Refloat"));
    }

    #[test]
    fn float_out_boy_qml_has_trail_tab_without_legacy_shadow_or_mode_selector() {
        assert!(FLOAT_OUT_BOY_QML.contains("TabButton{text:\"Presets\"}"));
        assert!(!FLOAT_OUT_BOY_QML.contains("TabButton{text:\"Tunes\"}"));
        assert!(FLOAT_OUT_BOY_QML.contains("TabButton{text:\"Control\"}"));
        assert!(FLOAT_OUT_BOY_QML.contains("TabButton{text:\"Data\"}"));
        assert!(FLOAT_OUT_BOY_QML.contains("TabButton{text:\"Trail\"}"));
        assert!(FLOAT_OUT_BOY_QML.contains("readonly property int c_GET_TRAIL_CONFIG:44"));
        assert!(FLOAT_OUT_BOY_QML.contains("readonly property int c_SET_TRAIL_CONFIG:45"));
        assert!(FLOAT_OUT_BOY_QML.contains("readonly property int c_TRAIL_SESSION_INFO:46"));
        assert!(FLOAT_OUT_BOY_QML.contains("readonly property int c_TRAIL_TELEMETRY:47"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(dv.byteLength<186){return;}"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(dv.byteLength<187){return;}"));
        assert!(FLOAT_OUT_BOY_QML.contains("state.trailConfigRaw.length!==184"));
        assert!(FLOAT_OUT_BOY_QML.contains("magic!==0x314C5254||ver!==3"));
        assert!(!FLOAT_OUT_BOY_QML.contains("text:\"Ride Preset\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("applyRidePreset"));
        assert!(!FLOAT_OUT_BOY_QML.contains("draftPresetLabel"));
        assert!(FLOAT_OUT_BOY_QML.contains("var buf=new ArrayBuffer(187);"));
        assert!(FLOAT_OUT_BOY_QML.contains("out[186]=persist?1:0;"));
        assert!(FLOAT_OUT_BOY_QML.contains("Advanced Terrain Shaping"));
        assert!(FLOAT_OUT_BOY_QML.contains("Uphill Lift:"));
        assert!(FLOAT_OUT_BOY_QML.contains("Downhill Tilt:"));
        assert!(FLOAT_OUT_BOY_QML.contains("Bump Punch:"));
        assert!(FLOAT_OUT_BOY_QML.contains("Max Uphill Tilt:"));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Aided AHRS\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Auto-Calibrate Mass\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Use Learned\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Slip Traction Ctrl\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Spinup Cap\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Airborne Cap\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Early HV Pushback\""));
        assert!(FLOAT_OUT_BOY_QML.contains("Load FF:"));
        assert!(FLOAT_OUT_BOY_QML.contains("Bump FF:"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(dv.byteLength<188){return;}"));
        assert!(!FLOAT_OUT_BOY_QML.contains("Shadow Compare"));
        assert!(!FLOAT_OUT_BOY_QML.contains("trailModeCombo"));
        assert!(!FLOAT_OUT_BOY_QML.contains("trailShadowSwitch"));
        assert!(!FLOAT_OUT_BOY_QML.contains("ObserverOnly"));
        assert!(FLOAT_OUT_BOY_QML.contains("dv.setUint8(6,2);"));
        assert!(FLOAT_OUT_BOY_QML.contains("trailPersistStatus=dv.getUint8(81);"));
        assert!(FLOAT_OUT_BOY_QML.contains("trailSaveReadiness=dv.getUint8(82);"));
        assert!(!FLOAT_OUT_BOY_QML.contains("((trailGateMask>>>0)&0x200)!==0"));
        assert!(
            FLOAT_OUT_BOY_QML.contains("state.resetTrailConfigState();state.trailConfigCrc32=0")
        );
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("enabled:state.trailConfigLoaded&&!state.trailConfigPending")
        );
        assert!(FLOAT_OUT_BOY_QML.contains("Dl.FileDialog{id:csvSaveDialog"));
        assert!(FLOAT_OUT_BOY_QML.contains("nameFilters:[\"CSV (*.csv)\"]"));
        assert!(FLOAT_OUT_BOY_QML.contains("BaseDialog{id:csvExportDialog"));
        assert!(FLOAT_OUT_BOY_QML.contains("TextArea{id:csvTextArea"));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"CSV Text Box\""));
        assert!(FLOAT_OUT_BOY_QML.contains("function copyTrailCsvToClipboard("));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Copy CSV\""));
        assert!(FLOAT_OUT_BOY_QML.contains("function buildTrailCsv()"));
        assert!(!FLOAT_OUT_BOY_QML.contains("theta_load_shadow_deg"));
        assert!(!FLOAT_OUT_BOY_QML.contains("setpoint_shadow_deg"));
        assert!(!FLOAT_OUT_BOY_QML.contains("i_cmd_shadow_a"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(dv.byteLength<38){return;}"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real trailSessionReqMs:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("function invalidateTrailSessionInfo()"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real trailConfigCrc32:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("var learnedMass=dv.getFloat32(88,true);"));
        assert!(!FLOAT_OUT_BOY_QML.contains(
            "trailSessionInfo.torqueConstant/(trailSessionInfo.wheelRadiusM*trailRlsKaEst)"
        ));
        assert!(
            FLOAT_OUT_BOY_QML.contains("trailSessionInfo.configCrc32!==state.trailConfigCrc32")
        );
        // 32-bit unsigned bitmasks (with bit 31 used) must be `real` to avoid ARM64 QML int32 saturation to 0x7FFFFFFF.
        let expected_persist_statuses =
            float_out_boy_protocol::trail_telemetry::TrailConfigPersistStatus::ALL
                .iter()
                .map(|status| format!("\"{}\"", status.label()))
                .collect::<Vec<_>>()
                .join(",");
        assert!(
            FLOAT_OUT_BOY_QML.contains(&format!(
                "readonly property var trailPersistStatusLabels:[{expected_persist_statuses}]"
            )),
            "QML persist status labels drifted from TrailConfigPersistStatus::ALL"
        );
        let expected_save_readiness =
            float_out_boy_protocol::trail_telemetry::TrailConfigSaveReadiness::ALL
                .iter()
                .map(|readiness| format!("\"{}\"", readiness.label()))
                .collect::<Vec<_>>()
                .join(",");
        assert!(
            FLOAT_OUT_BOY_QML.contains(&format!(
                "readonly property var trailSaveReadinessLabels:[{expected_save_readiness}]"
            )),
            "QML save readiness labels drifted from TrailConfigSaveReadiness::ALL"
        );

        assert!(FLOAT_OUT_BOY_QML.contains("property real trailGateMask:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real trailLimitMask:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real trailLatchedGateMask:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real trailLatchedLimitMask:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real trailExpValidMask:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("property real activeAlertsMask:0"));
        assert!(FLOAT_OUT_BOY_QML.contains("property bool isParked:commsState===comms_Initialized&&trailTelemetryValid&&trailSaveReadiness===4"));
    }

    #[test]
    fn float_out_boy_qml_replaces_tunes_tab_with_shared_trail_feel_presets() {
        assert_eq!(
            FLOAT_OUT_BOY_QML
                .matches("readonly property var trailRidePresets:[")
                .count(),
            1
        );
        assert!(FLOAT_OUT_BOY_QML.contains("QtObject{id:trailPresets"));
        assert!(FLOAT_OUT_BOY_QML.contains("Item{id:presetsPage"));
        for label in [
            "\"Balanced\"",
            "\"Snowboard\"",
            "\"Skateboard\"",
            "\"Longboard\"",
            "\"Trail\"",
        ] {
            assert!(FLOAT_OUT_BOY_QML.contains(label), "missing preset {label}");
        }
        assert!(FLOAT_OUT_BOY_QML.contains(
            "onClicked:{commands.sendSetTrailConfig(trailPresets.applyPresetToObject(trailPresets.stateConfig(),modelData),false);}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending"
        ));
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "onClicked:{commands.sendSetTrailConfig(trailPresets.stateConfig(),true);}"
            )
        );
        assert!(FLOAT_OUT_BOY_QML.contains(
            "property real tempMotorStart:mcConfig.getParamDouble(\"l_temp_motor_start\")"
        ));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("property real currentMin:mcConfig.getParamDouble(\"l_current_min\")")
        );
        assert!(!FLOAT_OUT_BOY_QML.contains("disengageSettleTimer"));
        assert!(!FLOAT_OUT_BOY_QML.contains("Math.abs(rtData[\"speed\"])>0.9"));
        assert!(FLOAT_OUT_BOY_QML.contains("var keepUnsaved=ackStatus===0&&trailConfigLoaded&&trailConfigUnsaved&&recvdCrc===trailConfigCrc32;"));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "height:Math.max(presetsColumn.implicitHeight+0.30*mainItem.unit,presetsPage.height)"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending&&mainItem.state.isParked"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains("text:mainItem.state.trailConfigWriteStatus"));
        assert!(FLOAT_OUT_BOY_QML.contains("visible:trailPresets.livePresetLabel===\"Custom\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Reset Default Tune\""));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("applyConfigDialog.show(tuneManager.defaultTuneConfig(),false,true);")
        );
        assert!(FLOAT_OUT_BOY_QML.contains("function onTrailConfigSynced()"));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "onClicked:{commands.sendSetTrailConfig(trailPresets.draftConfig(),false);}"
        ));
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "onClicked:{commands.sendSetTrailConfig(trailPresets.draftConfig(),true);}"
            )
        );
    }

    #[test]
    fn float_out_boy_qml_default_tune_settings_has_only_live_keys() {
        assert!(FLOAT_OUT_BOY_QML.contains("function mergeTuneWithDefaults(cfg)"));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(defaultTuneSettings.hasOwnProperty(k)||mainItem.trailSafetyOverrideKeys.includes(k))"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains("readonly property var defaultTuneSettings:("));
        let marker = "readonly property var defaultTuneSettings:(";
        let start = FLOAT_OUT_BOY_QML
            .find(marker)
            .expect("defaultTuneSettings marker")
            + marker.len();
        let end = FLOAT_OUT_BOY_QML[start..]
            .find(")\n")
            .expect("closing paren for defaultTuneSettings");
        let parsed: serde_json::Value =
            serde_json::from_str(&FLOAT_OUT_BOY_QML[start..start + end])
                .expect("valid JSON object in defaultTuneSettings");
        let obj = parsed.as_object().expect("defaultTuneSettings object");
        assert_eq!(obj.len(), 12);
        assert_eq!(obj.get("kp"), Some(&serde_json::json!(20)));
        assert_eq!(obj.get("kp2"), Some(&serde_json::json!(0.6)));
        assert_eq!(obj.get("ki"), Some(&serde_json::json!(0.005)));
        assert_eq!(obj.get("mahony_kp"), Some(&serde_json::json!(2)));
        assert_eq!(obj.get("mahony_kp_roll"), Some(&serde_json::json!(1.4)));
        assert_eq!(obj.get("tiltback_constant"), Some(&serde_json::json!(0)));
        assert_eq!(obj.get("noseangling_speed"), Some(&serde_json::json!(5)));
        for legacy in [
            "kp_brake",
            "kp2_brake",
            "booster_current",
            "brkbooster_current",
            "torquetilt_strength",
            "turntilt_strength",
            "atr_strength_up",
            "braketilt_strength",
        ] {
            assert!(!obj.contains_key(legacy), "unexpected legacy key {legacy}");
        }
        assert!(!obj.contains_key("tiltback_hv"));
        assert!(!obj.contains_key("fault_adc1"));
    }

    #[test]
    fn float_out_boy_qml_has_mass_hint_presets_and_wrapped_copy() {
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Light\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Medium\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Heavy\""));
        assert!(FLOAT_OUT_BOY_QML.contains("trailPage.draftMassKg=60.0"));
        assert!(FLOAT_OUT_BOY_QML.contains("trailPage.draftMassKg=85.0"));
        assert!(FLOAT_OUT_BOY_QML.contains("trailPage.draftMassKg=110.0"));
        assert!(FLOAT_OUT_BOY_QML.contains("width:parent.width-0.4*mainItem.unit"));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("wrapMode:Text.WordWrap\ntext:\"Optional total rider + board mass hint")
        );
    }

    #[test]
    fn float_out_boy_qml_rejects_invalid_config_types_and_enforces_trail_feel_guards() {
        assert!(!FLOAT_OUT_BOY_QML.contains("trailFeelSafeModeConfirmed"));
        assert!(FLOAT_OUT_BOY_QML.contains("function trailFeelTuneWarnings(cfg,isTune)"));
        assert!(FLOAT_OUT_BOY_QML.contains("function trailFeelApplyBlocked(cfg,isTune)"));
        assert!(!FLOAT_OUT_BOY_QML.contains("Disabled (Safe Mode)"));
        assert!(FLOAT_OUT_BOY_QML.contains("High PID gains (kp/kp2/ki)"));
        assert!(!FLOAT_OUT_BOY_QML.contains("kp_brake"));
        assert!(!FLOAT_OUT_BOY_QML.contains("kp2_brake"));
        assert!(FLOAT_OUT_BOY_QML.contains("Aggressive Mahony AHRS gains"));
        assert!(FLOAT_OUT_BOY_QML.contains("Non-zero constant tiltback"));
        assert!(FLOAT_OUT_BOY_QML.contains("Math.abs(tiltback)>1e-6"));
        assert!(
            FLOAT_OUT_BOY_QML.contains("This file contains invalid values and cannot be applied.")
        );
        assert!(FLOAT_OUT_BOY_QML.contains("Safety/fault/voltage/duty limit overrides"));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("applyConfigDialog.trailWarnings.length>0||applyConfigDialog.invalidConfigValues.length>0?0:Dialog.Apply")
        );
        assert!(FLOAT_OUT_BOY_QML.contains("tuneManager.trailFeelApplyBlocked(config,isTune)"));
        assert!(FLOAT_OUT_BOY_QML.contains("tuneManager.trailFeelApplyBlocked(config)"));
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "readonly property var trailSafetyOverrideKeys:[\"tiltback_return_speed\""
            )
        );
        assert!(FLOAT_OUT_BOY_QML.contains("\"is_dutybeep_enabled\""));
        assert!(FLOAT_OUT_BOY_QML.contains("mainItem.trailSafetyOverrideKeys.includes(k)"));
        assert!(!FLOAT_OUT_BOY_QML.contains("var tuneSafetyOverrides="));
        assert!(FLOAT_OUT_BOY_QML.contains("function isParamValueValid(name,value)"));
        assert!(FLOAT_OUT_BOY_QML.contains("typeof value===\"number\"&&Number.isFinite(value)"));
        assert!(FLOAT_OUT_BOY_QML.contains("typeof value===\"boolean\""));
        assert!(
            FLOAT_OUT_BOY_QML.contains("Number.isInteger(value)&&value>=0&&value<enumNames.length")
        );

        assert!(FLOAT_OUT_BOY_QML.contains("function configValidationErrors(config)"));
        assert!(FLOAT_OUT_BOY_QML.contains("function applyConfig(config)"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(!setParamValue(key,value)){return;}"));
        assert!(FLOAT_OUT_BOY_QML.contains("return\"[invalid value]\""));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "function onPortConnectedChanged(){state.resetTrailConfigState();if(VescIf.isPortConnected()){commands.sendGetTrailConfig();commands.sendTrailTelemetry();}}"
        ));
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "function onUnintentionalBleDisconnect(){state.resetTrailConfigState();}"
            )
        );
        assert!(FLOAT_OUT_BOY_QML.contains("trailTelemetryIntervalValid=trailIntervalSamples>0"));
        assert!(FLOAT_OUT_BOY_QML.contains("applyConfigDialog.trailWarnings.length===0&&applyConfigDialog.invalidConfigValues.length===0"));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending"
        ));
    }

    #[test]
    fn float_out_boy_qml_validates_imports_and_trail_ack_guards() {
        assert!(FLOAT_OUT_BOY_QML.contains(
            "function configValidationErrors(config){if(!pkgConfig||!config||!config.settings"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "getParamType(keys[i])!==null&&!isParamValueValid(keys[i],config.settings[keys[i]])"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "var invalid=packageConfig.configValidationErrors(imported);if(invalid.length>0)"
        ));
        assert!(!FLOAT_OUT_BOY_QML.contains("function parseCsv"));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("onInvalidConfigValuesChanged:{Qt.callLater(syncApplyButtonLabel);}")
        );
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "visible:mainItem.state.trailRlsValid&&mainItem.state.trailLearnedMassKg"
            )
        );
        assert!(FLOAT_OUT_BOY_QML.contains("Math.round(mainItem.state.trailLearnedMassKg*2)/2"));
        assert!(FLOAT_OUT_BOY_QML.contains("bottomStackTabs.currentIndex===0||bottomStackTabs.currentIndex===2||bottomStackTabs.currentIndex===3||applyConfigDialog.visible||state.trailCsvRecording"));
        assert!(
            FLOAT_OUT_BOY_QML.contains("state.resetTrailConfigState();state.trailConfigCrc32=0")
        );
        assert!(FLOAT_OUT_BOY_QML.contains(
            "function isTuneConfig(config){if(!config||!config.settings||typeof config.settings!==\"object\"||Array.isArray(config.settings)"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "property var invalidConfigValues:config?packageConfig.configValidationErrors(config):[]"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(state.trailConfigWritePending){state.trailConfigWriteStatus=\"Write already pending\";return;}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(ackStatus!==0&&trailExpectedWriteCrc<0){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);return;}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(ackStatus===4&&trailPendingWriteCount>1){trailPendingWriteCount--;return;}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(ackStatus!==0&&ackStatus!==4&&recvdCrc!==trailExpectedWriteCrc){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);return;}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(ackStatus!==0){trailExpectedWriteCrc=-1;trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "enabled:mainItem.state.commsState===mainItem.state.comms_Initialized&&!mainItem.state.trailConfigWritePending"
        ));
    }

    #[test]
    fn rejects_non_vesc_build_targets() {
        let error = validate_target("aarch64-apple-darwin").expect_err("host target");

        assert_eq!(
            error.to_string(),
            "unsupported VESC package target `aarch64-apple-darwin`"
        );
    }

    #[test]
    fn accepts_the_vesc_build_target() {
        assert!(validate_target("thumbv7em-none-eabihf").is_ok());
    }

    #[test]
    fn preserves_rendered_cargo_diagnostics() {
        let stdout = br#"{"reason":"compiler-message","message":{"rendered":"error[E0308]: mismatched types\n"}}
{"reason":"build-finished","success":false}
"#;

        assert_eq!(
            command_failure_message(stdout, b"error: could not compile `broken`"),
            "error[E0308]: mismatched types\n"
        );
    }

    #[test]
    fn stages_generated_qml_and_lisp_imports() {
        let temp = tempfile::tempdir().expect("tempdir");
        let generated = temp.path().join("generated");
        let output = temp.path().join("output");
        std::fs::create_dir_all(&generated).expect("generated directory");
        std::fs::create_dir_all(&output).expect("output directory");
        std::fs::write(generated.join("ui.qml"), "Item {}\n").expect("QML");
        std::fs::write(generated.join("bms.lisp"), "(define bms true)\n").expect("BMS Lisp");

        stage_generated_assets(&generated, &output).expect("stage assets");

        assert_eq!(
            std::fs::read_to_string(output.join("ui.qml")).expect("staged QML"),
            "Item {}\n"
        );
        assert_eq!(
            std::fs::read_to_string(output.join("bms.lisp")).expect("staged BMS Lisp"),
            "(define bms true)\n"
        );
    }

    #[test]
    fn stages_nested_generated_assets() {
        let temp = tempfile::tempdir().expect("tempdir");
        let generated = temp.path().join("generated");
        let output = temp.path().join("output");
        std::fs::create_dir_all(generated.join("lib/config")).expect("generated directory");
        std::fs::create_dir_all(&output).expect("output directory");
        std::fs::write(generated.join("lib/config/defaults.lisp"), "(define x 1)\n")
            .expect("nested Lisp");

        stage_generated_assets(&generated, &output).expect("stage assets");

        assert_eq!(
            std::fs::read_to_string(output.join("lib/config/defaults.lisp"))
                .expect("staged nested Lisp"),
            "(define x 1)\n"
        );
    }

    #[test]
    fn generated_assets_cannot_replace_the_native_payload() {
        let temp = tempfile::tempdir().expect("tempdir");
        let generated = temp.path().join("generated");
        let output = temp.path().join("output");
        std::fs::create_dir_all(generated.join("src")).expect("generated directory");
        std::fs::create_dir_all(output.join("src")).expect("output directory");
        std::fs::write(generated.join("src/package_lib.bin"), b"asset").expect("asset payload");
        std::fs::write(output.join("src/package_lib.bin"), b"native").expect("native payload");

        let error = stage_generated_assets(&generated, &output).expect_err("reserved payload");

        assert!(error.to_string().contains("src/package_lib.bin"));
        assert_eq!(
            std::fs::read(output.join("src/package_lib.bin")).expect("native payload"),
            b"native"
        );
    }

    #[test]
    fn selects_any_single_binary_package_from_cargo_metadata() {
        let metadata = json!({
            "packages": [{
                "name": "minimal-package",
                "id": "path+file:///tmp/minimal-package#0.1.0",
                "version": "0.1.0",
                "targets": [{"name": "minimal-package", "kind": ["bin"]}],
                "metadata": {"vescpkg": {"name": "Minimal package"}}
            }]
        });

        let package = select_package(&metadata, "minimal-package").expect("package metadata");

        assert_eq!(package.name, "minimal-package");
        assert_eq!(package.target_name, "minimal-package");
        assert_eq!(package.display_name, "Minimal package");
        assert_eq!(package.payload_kind, PayloadKind::Binary);
    }

    #[test]
    fn selects_a_staticlib_package_from_cargo_metadata() {
        let metadata = json!({
            "packages": [{
                "name": "static-package",
                "id": "path+file:///tmp/static-package#0.1.0",
                "version": "0.1.0",
                "targets": [{
                    "name": "static_package",
                    "kind": ["lib"],
                    "crate_types": ["staticlib"]
                }],
                "metadata": {"vescpkg": {
                    "name": "Static package",
                    "version": "1.2.1",
                    "qml-fullscreen": true
                }}
            }]
        });

        let package = select_package(&metadata, "static-package").expect("package metadata");

        assert_eq!(package.payload_kind, PayloadKind::Staticlib);
        assert_eq!(package.version, "1.2.1");
        assert!(package.qml_fullscreen);
    }

    #[test]
    fn builds_and_decodes_a_fullscreen_qml_package() {
        let temp = tempfile::tempdir().expect("tempdir");
        std::fs::write(temp.path().join("ui.qml"), "import QtQuick 2.15\nItem {}\n")
            .expect("QML fixture");
        std::fs::write(
            temp.path().join("pkgdesc.qml"),
            "Item {\n\
                 property string pkgDescriptionMd: \"README.md\"\n\
                 property string pkgLisp: \"code.lisp\"\n\
                 property string pkgQml: \"ui.qml\"\n\
                 property bool pkgQmlIsFullscreen: true\n\
                 property string pkgOutput: \"Fullscreen-fixture-0.1.0.vescpkg\"\n\
             }\n",
        )
        .expect("descriptor fixture");
        std::fs::write(temp.path().join("README.md"), "fixture\n").expect("README fixture");
        std::fs::write(temp.path().join("code.lisp"), "(print \"fixture\")\n")
            .expect("Lisp fixture");
        std::fs::create_dir(temp.path().join("src")).expect("payload directory");
        std::fs::write(temp.path().join("src/package_lib.bin"), b"native")
            .expect("payload fixture");
        let package = PackageMetadata {
            id: "fixture".to_owned(),
            name: "fixture".to_owned(),
            target_name: "fixture".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Fullscreen fixture".to_owned(),
            payload_kind: PayloadKind::Binary,
            qml_fullscreen: true,
            audit_builtins: false,
        };

        let bytes = build_package_bytes(
            &package,
            "Fullscreen-fixture-0.1.0",
            temp.path(),
            PackageCompression::Fast,
        )
        .expect("build package");
        let decoded = Package::from_bytes(&bytes).expect("decode package");

        assert!(decoded.qml_app_ui.expect("QML app UI").mode.is_fullscreen());
    }

    #[test]
    fn float_out_boy_archive_embeds_a_descriptor_matching_its_staged_files() {
        let temp = tempfile::tempdir().expect("tempdir");
        for (name, contents) in [
            (
                "README.md",
                include_str!("../../../examples/float-out-boy/package/README.md"),
            ),
            (
                "code.lisp",
                include_str!("../../../examples/float-out-boy/package/code.lisp"),
            ),
            (
                "bms.lisp",
                include_str!("../../../examples/float-out-boy/package/bms.lisp"),
            ),
            (
                "ui.qml",
                include_str!("../../../examples/float-out-boy/package/ui.qml"),
            ),
            (
                "pkgdesc.qml",
                include_str!("../../../examples/float-out-boy/package/pkgdesc.qml"),
            ),
        ] {
            std::fs::write(temp.path().join(name), contents).expect("package fixture");
        }
        std::fs::create_dir(temp.path().join("src")).expect("payload directory");
        std::fs::write(temp.path().join("src/package_lib.bin"), b"native")
            .expect("payload fixture");
        let package = PackageMetadata {
            id: "float-out-boy".to_owned(),
            name: "vesc-example-float-out-boy".to_owned(),
            target_name: "vesc-example-float-out-boy".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Float Out Boy".to_owned(),
            payload_kind: PayloadKind::Binary,
            qml_fullscreen: false,
            audit_builtins: false,
        };

        let bytes = build_package_bytes(
            &package,
            "Float-Out-Boy-0.1.0",
            temp.path(),
            PackageCompression::Fast,
        )
        .expect("build package");
        let descriptor = parse_vescpkg(&bytes)
            .expect("decode package")
            .into_iter()
            .find(|field| field.key == "pkgDescQml")
            .map(|field| String::from_utf8(field.value).expect("UTF-8 descriptor"))
            .expect("embedded descriptor");

        assert!(descriptor.contains("pkgDescriptionMd: \"README.md\""));
        assert!(descriptor.contains("pkgLisp: \"code.lisp\""));
        assert!(descriptor.contains("pkgQml: \"ui.qml\""));
        assert!(descriptor.contains("pkgOutput: \"Float-Out-Boy-0.1.0.vescpkg\""));
        assert!(descriptor.contains("function isCompatible"));
    }

    #[test]
    fn rejects_conflicting_fullscreen_metadata_and_descriptor() {
        let error =
            validate_descriptor_fullscreen("property bool pkgQmlIsFullscreen: true\n", false)
                .expect_err("contradictory descriptor");

        assert!(error.to_string().contains("Cargo metadata"));
    }

    #[test]
    fn rejects_descriptor_paths_that_do_not_match_the_staged_artifact() {
        let temp = tempfile::tempdir().expect("tempdir");
        std::fs::write(temp.path().join("code.lisp"), "(print \"fixture\")\n")
            .expect("Lisp fixture");
        std::fs::write(
            temp.path().join("pkgdesc.qml"),
            "Item {\n\
                 property string pkgDescriptionMd: \"README.md\"\n\
                 property string pkgLisp: \"code.lisp\"\n\
                 property string pkgQml: \"\"\n\
                 property string pkgOutput: \"Fixture-0.1.0.vescpkg\"\n\
             }\n",
        )
        .expect("descriptor fixture");
        let package = PackageMetadata {
            id: "fixture".to_owned(),
            name: "fixture".to_owned(),
            target_name: "fixture".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Fixture".to_owned(),
            payload_kind: PayloadKind::Binary,
            qml_fullscreen: false,
            audit_builtins: false,
        };

        let error = build_package_bytes(
            &package,
            "Fixture-0.1.0",
            temp.path(),
            PackageCompression::Fast,
        )
        .expect_err("stale descriptor path");

        assert!(
            error
                .to_string()
                .contains("pkgDescriptionMd names absent staged file `README.md`")
        );
    }

    #[test]
    fn rejects_a_loader_initializer_larger_than_half_the_lisp_stack() {
        let report = "\
00006640 <package_lib_init>:\n\
    6640:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    6644:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    6648:\tf6ad 3dcc \tsubw\tsp, sp, #3020\t@ 0xbcc\n";

        let error = validate_loader_init_stack_report(report).expect_err("oversized frame");

        assert!(error.to_string().contains("3056 bytes"));
        assert!(error.to_string().contains("1024-byte"));
    }

    #[test]
    fn accepts_the_known_good_float_out_boy_loader_stack_frame() {
        let report = "\
00003720 <package_lib_init>:\n\
    3720:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    3724:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    3728:\tf5ad 7d4b \tsub.w\tsp, sp, #812\t@ 0x32c\n";

        assert!(validate_loader_init_stack_report(report).is_ok());
    }

    #[test]
    fn accepts_a_loader_call_chain_within_the_package_init_budget() {
        let report = "\
000066b0 <package_lib_init>:\n\
    66b0:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    66b2:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    66b6:\tf5ad 7d40 \tsub.w\tsp, sp, #480\n\
    67c0:\tf7fe fae6 \tbl\t4d90 <<vesc_example_float-out-boy::package::start>>\n\
00004d90 <<vesc_example_float-out-boy::package::start>>:\n\
    4d90:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    4d92:\tf5ad 7d40 \tsub.w\tsp, sp, #480\n";

        assert!(validate_loader_init_stack_report(report).is_ok());
    }

    #[test]
    fn rejects_a_loader_call_chain_larger_than_the_package_init_budget() {
        let report = "\
000066b0 <package_lib_init>:\n\
    66b0:\tb5b0      \tpush\t{r4, r5, r7, lr}\n\
    66b2:\tb088      \tsub\tsp, #32\n\
    66b6:\tf7fe fae6 \tbl\t4d90 <helper>\n\
00004d90 <helper>:\n\
    4d90:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    4d92:\tf5ad 7d7d \tsub.w\tsp, sp, #1012\t@ 0x3f4\n";

        let error = validate_loader_init_stack_report(report).expect_err("oversized call chain");

        assert!(error.to_string().contains("1080 bytes"));
        assert!(error.to_string().contains("1024-byte package init budget"));
    }

    #[test]
    fn rejects_a_spawned_firmware_thread_call_chain_larger_than_its_budget() {
        let report = "\
00001000 <vescpkg_rs::thread::firmware_thread_entry::<ExampleThread>>:\n\
    1000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tf5ad 7d80 \tsub.w\tsp, sp, #1024\n\
    1006:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7d80 \tsub.w\tsp, sp, #1024\n";

        let error =
            validate_firmware_thread_stack_report(report).expect_err("oversized thread stack");

        assert!(error.to_string().contains("2088 bytes"));
        assert!(
            error
                .to_string()
                .contains("2048-byte spawned thread budget")
        );
    }

    #[test]
    fn follows_conditional_tail_branches_and_rejects_oversized_lbm_extensions() {
        let report = "\
00001000 <vescpkg_rs::extension::stateful_lbm_extension_handler::<ExtFoo>>:\n\
    1000:\tb510     \tpush\t{r4, lr}\n\
    1002:\td001     \tbeq.w\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7d80 \tsub.w\tsp, sp, #1024\n";

        let error =
            validate_lbm_extension_stack_report(report).expect_err("oversized lbm extension");

        assert!(error.to_string().contains("1052 bytes"));
        assert!(
            error
                .to_string()
                .contains("1024-byte LispBM extension budget")
        );
    }

    #[test]
    fn rejects_an_app_data_callback_that_exceeds_the_real_vesc_packet_thread_after_reserve() {
        let report = "\
0000b1f0 <__vescpkg_image_offset_float_out_boy_app_data_callback>:\n\
    b1f0:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    b1f4:\te92d 0f80 \tstmdb\tsp!, {r7, r8, r9, sl, fp}\n\
    b1f8:\ted2d 8b10 \tvpush\t{d8-d15}\n\
    b1fc:\tf5ad 6db5 \tsub.w\tsp, sp, #1448\t@ 0x5a8\n";

        let error =
            validate_app_data_callback_stack_report(report).expect_err("oversized callback");

        assert!(error.to_string().contains("1552 bytes"));
        assert!(error.to_string().contains("at most 1536 package bytes"));
        assert!(error.to_string().contains("512 bytes remain"));
        assert!(error.to_string().contains("VESC's 2048-byte"));
    }

    #[test]
    fn rejects_an_app_data_callback_call_chain_larger_than_its_budget() {
        let report = "\
00001000 <example_app_data_callback>:\n\
    1000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tb09b      \tsub\tsp, #108\n\
    1004:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7daf \tsub.w\tsp, sp, #1400\n";

        let error =
            validate_app_data_callback_stack_report(report).expect_err("oversized call chain");

        assert!(error.to_string().contains("1548 bytes"));
    }

    #[test]
    fn rejects_an_imu_callback_call_chain_larger_than_the_vesc_thread() {
        let report = "\
00001000 <float_out_boy_imu_read_callback>:\n\
    1000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tb09b     \tsub\tsp, #108\n\
    1004:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7d6f \tsub.w\tsp, sp, #956\n";

        let error = validate_imu_callback_stack_report(report).expect_err("oversized call chain");

        assert!(error.to_string().contains("1104 bytes"));
        assert!(error.to_string().contains("640-byte IMU callback budget"));
        assert!(error.to_string().contains("1024-byte IMU thread"));
    }

    #[test]
    fn accepts_an_app_data_callback_when_package_and_firmware_fill_the_real_vesc_stack() {
        let report = "\
00001000 <example_app_data_callback>:\n\
    1000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tb09b      \tsub\tsp, #108\n\
    1004:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7dac \tsub.w\tsp, sp, #1388\n";

        assert!(validate_app_data_callback_stack_report(report).is_ok());
        assert_eq!(
            APP_DATA_CALLBACK_STACK_BUDGET + VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES,
            VESC_PACKET_THREAD_STACK_BYTES
        );
    }

    #[test]
    fn staticlib_build_uses_cargo_rustc_without_overriding_configured_flags() {
        let package = PackageMetadata {
            id: "fixture".to_owned(),
            name: "fixture".to_owned(),
            target_name: "fixture".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Fixture".to_owned(),
            payload_kind: PayloadKind::Staticlib,
            qml_fullscreen: false,
            audit_builtins: false,
        };
        let options = BuildOptions {
            package: "fixture".to_owned(),
            manifest_path: None,
            target: VESC_TARGET.to_owned(),
            profile: "release".to_owned(),
            features: None,
            compression: PackageCompression::Fast,
        };

        let command =
            cargo_build_command(Path::new("/repo"), &options, &package).expect("Cargo command");
        let args = command
            .get_args()
            .map(|arg| arg.to_string_lossy().into_owned())
            .collect::<Vec<_>>();
        let env = command
            .get_envs()
            .map(|(name, value)| (name.to_owned(), value.map(ToOwned::to_owned)))
            .collect::<Vec<_>>();

        assert_eq!(args.first().map(String::as_str), Some("rustc"));
        assert!(args.iter().any(|arg| arg == "--lib"));
        assert!(args.ends_with(&[
            "--".to_owned(),
            "-C".to_owned(),
            "relocation-model=pic".to_owned(),
        ]));
        assert!(env.is_empty());
    }

    #[test]
    fn binary_build_uses_pic_for_the_selected_cargo_target() {
        let package = PackageMetadata {
            id: "fixture".to_owned(),
            name: "fixture".to_owned(),
            target_name: "fixture-bin".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Fixture".to_owned(),
            payload_kind: PayloadKind::Binary,
            qml_fullscreen: false,
            audit_builtins: false,
        };
        let options = BuildOptions {
            package: "fixture".to_owned(),
            manifest_path: None,
            target: VESC_TARGET.to_owned(),
            profile: "release".to_owned(),
            features: None,
            compression: PackageCompression::Fast,
        };

        let command =
            cargo_build_command(Path::new("/repo"), &options, &package).expect("Cargo command");
        let args = command
            .get_args()
            .map(|arg| arg.to_string_lossy().into_owned())
            .collect::<Vec<_>>();

        assert_eq!(args.first().map(String::as_str), Some("rustc"));
        assert!(args.windows(2).any(|args| args == ["--bin", "fixture-bin"]));
        assert!(args.ends_with(&[
            "--".to_owned(),
            "-C".to_owned(),
            "relocation-model=pic".to_owned(),
        ]));
    }

    #[test]
    fn rejects_a_version_that_is_not_one_path_component() {
        let metadata = json!({
            "packages": [{
                "name": "static-package",
                "id": "path+file:///tmp/static-package#0.1.0",
                "version": "0.1.0",
                "targets": [{
                    "name": "static_package",
                    "kind": ["lib"],
                    "crate_types": ["staticlib"]
                }],
                "metadata": {"vescpkg": {"version": "../../outside"}}
            }]
        });

        let error = select_package(&metadata, "static-package").expect_err("unsafe version");

        assert!(error.to_string().contains("version"));
    }

    #[test]
    fn selects_only_matching_build_artifacts() {
        let package = PackageMetadata {
            id: "path+file:///tmp/minimal-package#0.1.0".to_owned(),
            name: "minimal-package".to_owned(),
            target_name: "minimal-package".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Minimal package".to_owned(),
            payload_kind: PayloadKind::Binary,
            qml_fullscreen: false,
            audit_builtins: false,
        };
        let artifact = json!({
            "reason": "compiler-artifact",
            "package_id": "path+file:///tmp/minimal-package#0.1.0",
            "target": {"name": "minimal-package", "kind": ["bin"]},
            "executable": "/tmp/minimal-package"
        });
        let build_script = json!({
            "reason": "build-script-executed",
            "package_id": "path+file:///tmp/minimal-package#0.1.0",
            "out_dir": "/tmp/out"
        });
        let unrelated = json!({
            "reason": "compiler-artifact",
            "package_id": "path+file:///tmp/other#0.1.0",
            "target": {"name": "minimal-package", "kind": ["bin"]},
            "executable": "/tmp/other"
        });

        assert_eq!(
            cargo_message_artifacts(&artifact, &package),
            (Some("/tmp/minimal-package".into()), None)
        );
        assert_eq!(
            cargo_message_artifacts(&build_script, &package),
            (None, Some("/tmp/out".into()))
        );
        assert_eq!(cargo_message_artifacts(&unrelated, &package), (None, None));
    }

    #[test]
    fn selects_staticlib_archive_from_build_artifacts() {
        let package = PackageMetadata {
            id: "path+file:///tmp/static-package#0.1.0".to_owned(),
            name: "static-package".to_owned(),
            target_name: "static_package".to_owned(),
            version: "0.1.0".to_owned(),
            display_name: "Static package".to_owned(),
            payload_kind: PayloadKind::Staticlib,
            qml_fullscreen: false,
            audit_builtins: false,
        };
        let artifact = json!({
            "reason": "compiler-artifact",
            "package_id": "path+file:///tmp/static-package#0.1.0",
            "target": {
                "name": "static_package",
                "kind": ["lib"],
                "crate_types": ["staticlib"]
            },
            "filenames": ["/tmp/libstatic_package.a"]
        });

        assert_eq!(
            cargo_message_artifacts(&artifact, &package),
            (Some("/tmp/libstatic_package.a".into()), None)
        );
    }

    #[test]
    fn bundled_build_support_linker_script_matches_canonical_scripts() {
        let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
        for relative in [
            "../vescpkg-build-support/vescpkg-link.ld",
            "../../examples/vescpkg-link.ld",
        ] {
            let candidate = manifest_dir.join(relative);
            if candidate.is_file() {
                assert_eq!(
                    vescpkg_build_support::LINKER_SCRIPT,
                    std::fs::read(&candidate).expect("read canonical linker script")
                );
            }
        }
    }

    #[test]
    fn stack_validation_tracks_live_stack_across_frame_release_and_tail_calls() {
        let post_release_tail_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100a:\te8bd 4010 \tldmia.w\tsp!, {r4, lr}\n\
    100e:\tf000 b801 \tb.w\t2000 <tail_helper>\n\
00002000 <tail_helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        assert!(
            validate_loader_init_stack_report(post_release_tail_call).is_ok(),
            "post-release tail branch should not double-count init's released frame"
        );

        let pre_release_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf000 f801 \tbl\t2000 <helper>\n\
    100a:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100e:\tbd10      \tpop\t{r4, pc}\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(pre_release_call)
            .expect_err("call before frame release must accumulate both frames");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let early_return_then_later_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100a:\tbd10      \tpop\t{r4, pc}\n\
    100c:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(early_return_then_later_call)
            .expect_err("early return epilogue must not zero stack for subsequent blocks");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let predicated_early_return_then_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf08      \titt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\tbd10      \tpopeq\t{r4, pc}\n\
    100e:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(predicated_early_return_then_call)
            .expect_err("predicated add/pop in IT block must not undercount fall-through call");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let predicated_ldmia_then_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf04      \tittt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\te8bd 4010 \tldmiaeq.w\tsp!, {r4, lr}\n\
    1010:\t4770      \tbxeq\tlr\n\
    1012:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(predicated_ldmia_then_call)
            .expect_err("predicated ldmia in IT block must not undercount fall-through call");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let indirect_tail_call_then_block = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100a:\te8bd 4010 \tldmia.w\tsp!, {r4, lr}\n\
    100e:\t4718      \tbx\tr3\n\
    1010:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(indirect_tail_call_then_block)
            .expect_err("indirect tail call bx r3 must restore live stack for next basic block");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let predicated_bl_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf08      \tit\teq\n\
    1008:\tf000 f801 \tbleq\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(predicated_bl_call)
            .expect_err("predicated bleq call must be tracked in call graph");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let predicated_release_and_tail_branch = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf04      \tittt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\te8bd 4010 \tldmiaeq.w\tsp!, {r4, lr}\n\
    1010:\tf000 b801 \tbeq.w\t2000 <helper>\n\
    1014:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    1018:\tbd10      \tpop\t{r4, pc}\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        assert!(
            validate_loader_init_stack_report(predicated_release_and_tail_branch).is_ok(),
            "predicated IT-block frame release before tail branch must not double-count released frame"
        );

        let predicated_release_ne_path_still_calls = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf04      \tittt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\te8bd 4010 \tldmiaeq.w\tsp!, {r4, lr}\n\
    1010:\tf000 b801 \tbeq.w\t2000 <helper>\n\
    1014:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
        let err = validate_loader_init_stack_report(predicated_release_ne_path_still_calls)
            .expect_err("NE fall-through path keeps its frame live when calling helper");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let unreachable_dynamic_sp = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tbd10      \tpop\t{r4, pc}\n\
00002000 <unreached_shutdown_handler>:\n\
    2000:\t44a5      \tadd\tsp, r4\n";
        assert!(
            validate_loader_init_stack_report(unreachable_dynamic_sp).is_ok(),
            "unsupported stack adjustment in an unreachable function must not fail audited entrypoints"
        );

        let dynamic_sub_sp = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\teba0 0d03 \tsub.w\tsp, sp, r3\n";
        let err = validate_loader_init_stack_report(dynamic_sub_sp)
            .expect_err("dynamic register sub sp must be rejected");
        assert!(
            err.to_string().contains("dynamic stack allocation"),
            "{err}"
        );
    }

    #[test]
    fn stack_validation_checks_duplicate_demangled_and_hashed_callbacks() {
        let duplicate_app_data = "\
00001000 <pkg::_::__vescpkg_app_data_callback>:\n\
    1000: b510 push {r4, lr}\n\
00002000 <pkg::_::__vescpkg_app_data_callback>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b0ff sub sp, #0x700\n";
        let err = validate_app_data_callback_stack_report(duplicate_app_data)
            .expect_err("second colliding symbol exceeds budget");
        assert!(err.to_string().contains("app_data_callback"));

        let hashed_imu = "\
00003000 <pkg::_::__vescpkg_imu_read_callback::h0123456789abcdef>:\n\
    3000: b510 push {r4, lr}\n\
    3002: b0ff sub sp, #0x400\n";
        let err = validate_imu_callback_stack_report(hashed_imu)
            .expect_err("legacy hashed IMU callback exceeds budget");
        assert!(err.to_string().contains("imu_read_callback"));

        let cfg_branches_and_back_edge = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: d005 beq.n 1010 <init+0x10>\n\
    1004: f5ad 7d80 sub.w sp, sp, #900\n\
    1008: f50d 7d80 add.w sp, sp, #900\n\
    100c: bd10 pop {r4, pc}\n\
    1010: f5ad 7d4b sub.w sp, sp, #200\n\
    1014: f000 f801 bl 2000 <small_helper>\n\
    1018: f50d 7d4b add.w sp, sp, #200\n\
    101c: bd10 pop {r4, pc}\n\
00002000 <small_helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b088 sub sp, #100\n";
        assert!(
            validate_loader_init_stack_report(cfg_branches_and_back_edge).is_ok(),
            "forward branch must inherit branch-point stack depth, not released sibling peak"
        );

        let backward_edge_accumulates = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: e005 b.n 1010 <init+0x10>\n\
    1004: f000 f801 bl 2000 <helper>\n\
    1008: f50d 7d4b add.w sp, sp, #600\n\
    100c: bd10 pop {r4, pc}\n\
    1010: f5ad 7d4b sub.w sp, sp, #600\n\
    1014: d1f6 bne.n 1004 <init+0x4>\n\
    1016: f50d 7d4b add.w sp, sp, #600\n\
    101a: bd10 pop {r4, pc}\n\
00002000 <helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d4b sub.w sp, sp, #600\n";
        let err = validate_loader_init_stack_report(backward_edge_accumulates)
            .expect_err("backward edge must carry live sp frame into earlier call");
        assert!(err.to_string().contains("1216 bytes"), "{err}");

        let recursive_cycle = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: b084 sub sp, #16\n\
    1004: f000 f801 bl 2000 <mutual>\n\
00002000 <mutual>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b084 sub sp, #16\n\
    2004: f000 f801 bl 1000 <init>\n";
        let err = validate_loader_init_stack_report(recursive_cycle)
            .expect_err("recursive call cycle with non-zero stack growth must fail");
        assert!(err.to_string().contains("recursive call cycle"), "{err}");

        let zero_growth_tail_cycle = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: b084 sub sp, #32\n\
    1004: b004 add sp, #32\n\
    1006: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    100a: f000 b801 b.w 2000 <tail_loop>\n\
00002000 <tail_loop>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b088 sub sp, #48\n\
    2004: b008 add sp, #48\n\
    2006: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    200a: f000 b801 b.w 1000 <init>\n";
        assert!(
            validate_loader_init_stack_report(zero_growth_tail_cycle).is_ok(),
            "zero-growth mutual tail-call cycle must stay bounded and pass"
        );
    }

    #[test]
    fn stack_audit_metadata_validates_explicit_callbacks_and_thread_working_areas() {
        let report = "\
00001000 <read_settings>:\n\
    1000: b510 push {r4, lr}\n\
    1002: f5ad 7d80 sub.w sp, sp, #1600\n\
00002000 <sensor_poll>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d80 sub.w sp, sp, #700\n\
00003000 <vescpkg_rs::thread::firmware_thread_entry::<SmallWorker>>:\n\
    3000: b510 push {r4, lr}\n\
    3002: f5ad 7d80 sub.w sp, sp, #700\n";
        let functions = super::disassembled_functions(report);

        let mut cache = super::StackAuditCache::default();
        let err = super::validate_app_data_callback_stack_functions(
            &functions,
            &[super::ElfStackAuditRecord {
                kind: super::ElfStackAuditKind::PacketCallback,
                func_addr: 0x1000,
            }],
            &mut cache,
        )
        .expect_err("explicit-name packet callback must be audited by metadata");
        assert!(err.to_string().contains("read_settings"), "{err}");

        let mut cache = super::StackAuditCache::default();
        let err = super::validate_imu_callback_stack_functions(
            &functions,
            &[super::ElfStackAuditRecord {
                kind: super::ElfStackAuditKind::ImuCallback,
                func_addr: 0x2000,
            }],
            &mut cache,
        )
        .expect_err("explicit-name IMU callback must be audited by metadata");
        assert!(err.to_string().contains("sensor_poll"), "{err}");

        let mut cache = super::StackAuditCache::default();
        let err = super::validate_firmware_thread_stack_functions(
            &functions,
            &[super::ElfStackAuditRecord {
                kind: super::ElfStackAuditKind::ThreadSpawn {
                    working_area_bytes: 1_024,
                },
                func_addr: 0x3000,
            }],
            true,
            &mut cache,
        )
        .expect_err("1024-byte thread working area allows only 608 usable bytes");
        assert!(err.to_string().contains("608-byte"), "{err}");

        let mut cache = super::StackAuditCache::default();
        super::validate_firmware_thread_stack_functions(
            &functions,
            &[super::ElfStackAuditRecord {
                kind: super::ElfStackAuditKind::ThreadSpawn {
                    working_area_bytes: 1_536,
                },
                func_addr: 0x3000,
            }],
            true,
            &mut cache,
        )
        .expect("1536-byte working area (1120 usable bytes) accommodates 708-byte thread");

        let mut cache = super::StackAuditCache::default();
        let err =
            super::validate_firmware_thread_stack_functions(&functions, &[], true, &mut cache)
                .expect_err("ELF with unannotated firmware_thread_entry must fail");
        assert!(err.to_string().contains("ThreadSpawn"), "{err}");
    }

    #[test]
    fn stack_audit_handles_single_register_writeback_predicated_push_dynamic_add_and_cross_symbol_tail()
     {
        let str_writeback = "\
00001000 <init>:\n\
    1000: f84d ed04 str.w lr, [sp, #-4]!\n\
    1004: f5ad 7d80 sub.w sp, sp, #1020\n\
    1008: f000 f801 bl 2000 <tiny_helper>\n\
    100c: f50d 7d80 add.w sp, sp, #1020\n\
    1010: f85d fb04 ldr.w pc, [sp], #4\n\
00002000 <tiny_helper>:\n\
    2000: b510 push {r4, lr}\n";
        let err = validate_loader_init_stack_report(str_writeback)
            .expect_err("str.w lr, [sp, #-4]! must contribute 4 bytes to live call depth");
        assert!(err.to_string().contains("1032 bytes"), "{err}");

        let post_ldr_pc_exit = "\
00001000 <init>:\n\
    1000: f84d ed04 str.w lr, [sp, #-4]!\n\
    1004: d002 beq.n 100c <init+0xc>\n\
    1006: f85d fb04 ldr.w pc, [sp], #4\n\
    100c: f000 f801 bl 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
        let err = validate_loader_init_stack_report(post_ldr_pc_exit)
            .expect_err("live str.w slot on taken branch before ldr.w pc must push past 1024B");
        assert!(err.to_string().contains("1028 bytes"), "{err}");

        let post_ldr_lr_tail_release = "\
00001000 <init>:\n\
    1000: f84d ed04 str.w lr, [sp, #-4]!\n\
    1004: f85d eb04 ldr.w lr, [sp], #4\n\
    1008: f000 b801 b.w 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
        assert!(
            validate_loader_init_stack_report(post_ldr_lr_tail_release).is_ok(),
            "post-indexed ldr.w [sp], #4 before tail branch must release its 4-byte slot"
        );

        let negative_post_indexed_ldr = "\
00001000 <init>:\n\
    1000: f85d 4904 ldr.w r4, [sp], #-4\n\
    1004: f000 f801 bl 2000 <tiny_helper>\n\
    1008: b001 add sp, #4\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
        let err = validate_loader_init_stack_report(negative_post_indexed_ldr)
            .expect_err("post-indexed ldr.w [sp], #-4 must grow live stack by 4 bytes");
        assert!(err.to_string().contains("1028 bytes"), "{err}");

        let negative_post_indexed_ldr_ok = "\
00001000 <init>:\n\
    1000: f85d 4904 ldr.w r4, [sp], #-4\n\
    1004: b001 add sp, #4\n\
    1006: f000 f801 bl 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
        assert!(
            validate_loader_init_stack_report(negative_post_indexed_ldr_ok).is_ok(),
            "post-indexed ldr.w [sp], #-4 must parse cleanly without failing on #-4"
        );

        let predicated_push = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: bf08 it eq\n\
    1004: e92d 0f00 pusheq {r8, r9}\n\
    1008: f5ad 7d7e sub.w sp, sp, #1012\n";
        let err = validate_loader_init_stack_report(predicated_push)
            .expect_err("predicated pusheq must be conservatively included");
        assert!(err.to_string().contains("1028 bytes"), "{err}");

        let dynamic_add_sp = "\
00001000 <init>:\n\
    1000: 44a5 add sp, r4\n";
        let err = validate_loader_init_stack_report(dynamic_add_sp)
            .expect_err("register-based add sp, r4 must fail closed");
        assert!(
            err.to_string().contains("dynamic stack adjustment"),
            "{err}"
        );

        let dynamic_addw_sp = "\
00001000 <init>:\n\
    1000: eb0d 0d04 add.w sp, sp, r4\n";
        let err = validate_loader_init_stack_report(dynamic_addw_sp)
            .expect_err("register-based add.w sp, sp, r4 must fail closed");
        assert!(
            err.to_string().contains("dynamic stack adjustment"),
            "{err}"
        );

        let cross_symbol_offset_tail = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: b088 sub sp, #32\n\
    1004: b008 add sp, #32\n\
    1006: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    100a: f000 b801 b.w 2002 <helper+0x2>\n\
00002000 <helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d82 sub.w sp, sp, #1040\n\
    2006: 4770 bx lr\n";
        let err = validate_loader_init_stack_report(cross_symbol_offset_tail).expect_err(
            "cross-symbol tail branch to <helper+0x2> must charge stack from 2002 onward",
        );
        assert!(err.to_string().contains("1040 bytes"), "{err}");

        let cross_symbol_shared_epilogue = "\
00001000 <init>:\n\
    1000: f000 b801 b.w 2006 <helper+0x6>\n\
00002000 <helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d82 sub.w sp, sp, #1040\n\
    2006: 4770 bx lr\n";
        assert!(
            validate_loader_init_stack_report(cross_symbol_shared_epilogue).is_ok(),
            "cross-symbol tail branch to shared bx lr epilogue must not charge skipped prologue"
        );

        // 30-level diamond feeding a zero-growth cycle must finish in linear O(V + E) time.
        let mut diamond = String::from(
            "00001000 <init>:\n\
             \x20   1000: f000 f801 bl 2000 <lvl_0>\n\
             \x20   1004: f000 f801 bl 2000 <lvl_0>\n",
        );
        for level in 0..30_u32 {
            let addr = 0x2000 + level * 0x10;
            let next_addr = addr + 0x10;
            let next_name = if level + 1 == 30 {
                "cycle_a".to_owned()
            } else {
                format!("lvl_{}", level + 1)
            };
            diamond.push_str(&format!(
                "{addr:08x} <lvl_{level}>:\n\
                 \x20   {a0:x}: f000 f801 bl {next_addr:x} <{next_name}>\n\
                 \x20   {a1:x}: f000 f801 bl {next_addr:x} <{next_name}>\n",
                a0 = addr,
                a1 = addr + 4,
            ));
        }
        let cyc_a = 0x2000 + 30 * 0x10;
        let cyc_b = cyc_a + 0x10;
        diamond.push_str(&format!(
            "{cyc_a:08x} <cycle_a>:\n\
             \x20   {cyc_a:x}: f000 b801 b.w {cyc_b:x} <cycle_b>\n\
             {cyc_b:08x} <cycle_b>:\n\
             \x20   {cyc_b:x}: f000 b801 b.w {cyc_a:x} <cycle_a>\n"
        ));
        assert!(
            validate_loader_init_stack_report(&diamond).is_ok(),
            "diamond call graph into zero-growth cycle must evaluate linearly without hanging"
        );

        let post_indexed_str_release = "\
00001000 <init>:\n\
    1000: b081 sub sp, #4\n\
    1002: f84d 4b04 str.w r4, [sp], #4\n\
    1006: f000 f801 bl 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
        assert!(
            validate_loader_init_stack_report(post_indexed_str_release).is_ok(),
            "post-indexed str.w r4, [sp], #4 must release its 4-byte stack slot"
        );

        for unmodeled_sp in [
            "00001000 <init>:\n    1000: 46a5 mov sp, r4\n",
            "00001000 <init>:\n    1000: f1ad 0d10 sub.w sp, r7, #16\n",
            "00001000 <init>:\n    1000: bc20 pop {r5, sp}\n",
            "00001000 <init>:\n    1000: e91d 0030 ldmdb sp!, {r4, r5}\n",
        ] {
            let err = validate_loader_init_stack_report(unmodeled_sp)
                .expect_err("unmodeled stack-pointer write must fail closed");
            assert!(
                err.to_string().contains("stack") || err.to_string().contains("dynamic"),
                "{err}"
            );
        }

        let predicated_cmp_sp = "\
00001000 <init>:\n\
    1000: 4585 cmp sp, r0\n\
    1002: bf08 it eq\n\
    1004: 4585 cmpeq sp, r0\n";
        assert!(
            validate_loader_init_stack_report(predicated_cmp_sp).is_ok(),
            "predicated read-only cmpeq sp, r0 must be allowed"
        );

        let jump_table_shared_target = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: d00d beq.n 1020 <init+0x20>\n\
    1004: f5ad 7d80 sub.w sp, sp, #100\n\
    1008: e8df f000 tbb [pc, r0]\n\
    100c: 0a0a .short 0x0a0a\n\
    1020: f000 f801 bl 2000 <helper>\n\
00002000 <helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #950\n";
        let err = validate_loader_init_stack_report(jump_table_shared_target)
            .expect_err("deeper tbb target depth must beat shallow direct predecessor depth");
        assert!(err.to_string().contains("1058 bytes"), "{err}");

        let jump_table_data_isolated = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: e8df f000 tbb [pc, r0]\n\
    1006: 0d01 .short 0x0d01\n\
    1008: f000 f801 bl 2000 <case0_helper>\n\
    100c: e008 b.n 1020 <init+0x20>\n\
    1020: f5ad 7d80 sub.w sp, sp, #100\n\
    1024: f7ff bff0 b.w 3000 <case1_helper>\n\
00002000 <case0_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1000\n\
00003000 <case1_helper>:\n\
    3000: b510 push {r4, lr}\n";
        assert!(
            validate_loader_init_stack_report(jump_table_data_isolated).is_ok(),
            "jump-table .short data must not seed Case 0 with Case 1 max_stack"
        );

        let cross_symbol_collision = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    1006: f000 b801 b.w 3004 <pkg::helper+0x4>\n\
00002000 <pkg::helper>:\n\
    2000: b510 push {r4, lr}\n\
00003000 <pkg::helper>:\n\
    3000: b510 push {r4, lr}\n\
    3002: b082 sub sp, #8\n\
    3004: f5ad 7d81 sub.w sp, sp, #1032\n";
        let err = validate_loader_init_stack_report(cross_symbol_collision).expect_err(
            "cross-symbol +0x4 tail branch must resolve exact entry 0x3000 on name collision",
        );
        assert!(err.to_string().contains("1032 bytes"), "{err}");

        let same_name_cross_symbol = "\
00001000 <init>:\n\
    1000: f000 f801 bl 2000 <pkg::helper>\n\
00002000 <pkg::helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    2006: f000 b801 b.w 3004 <pkg::helper+0x4>\n\
00003000 <pkg::helper>:\n\
    3000: b510 push {r4, lr}\n\
    3002: b082 sub sp, #8\n\
    3004: f5ad 7d81 sub.w sp, sp, #1032\n";
        let err = validate_loader_init_stack_report(same_name_cross_symbol).expect_err(
            "colliding pkg::helper at 0x2000 branching to 0x3004 <pkg::helper+0x4> must resolve 0x3000",
        );
        assert!(err.to_string().contains("1032 bytes"), "{err}");
    }

    #[test]
    fn staged_artifacts_stamp_requires_matching_elf_and_options() {
        let dir = tempfile::tempdir().expect("temp dir");
        let output_dir = dir.path().join("pkg-0.1.0");
        fs::create_dir_all(&output_dir).expect("output dir");
        let elf_path = dir.path().join("pkg.elf");
        fs::write(&elf_path, b"elf-v1").expect("write elf");

        let options = BuildOptions {
            package: "pkg".to_owned(),
            manifest_path: None,
            target: "thumbv7em-none-eabihf".to_owned(),
            profile: "release".to_owned(),
            features: Some("beta, alpha".to_owned()),
            compression: PackageCompression::Fast,
        };
        assert!(!staged_artifacts_match_stamp(
            &output_dir,
            "pkg",
            &options,
            &elf_path,
        ));

        write_build_stamp(&output_dir, "pkg", &options, &elf_path).expect("write stamp");
        assert!(staged_artifacts_match_stamp(
            &output_dir,
            "pkg",
            &options,
            &elf_path,
        ));

        let reordered_features = BuildOptions {
            features: Some("alpha beta".to_owned()),
            ..options.clone()
        };
        assert!(staged_artifacts_match_stamp(
            &output_dir,
            "pkg",
            &reordered_features,
            &elf_path,
        ));

        let different_features = BuildOptions {
            features: Some("gamma".to_owned()),
            ..options.clone()
        };
        assert!(!staged_artifacts_match_stamp(
            &output_dir,
            "pkg",
            &different_features,
            &elf_path,
        ));

        let different_profile = BuildOptions {
            profile: "dev".to_owned(),
            ..options.clone()
        };
        assert!(!staged_artifacts_match_stamp(
            &output_dir,
            "pkg",
            &different_profile,
            &elf_path,
        ));

        fs::write(&elf_path, b"elf-v2").expect("overwrite elf");
        assert!(!staged_artifacts_match_stamp(
            &output_dir,
            "pkg",
            &options,
            &elf_path,
        ));
    }
}
