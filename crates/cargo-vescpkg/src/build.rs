use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Output};

use serde_json::Value;

use crate::package_format::{
    VescPackageInput, build_vesc_package, descriptor_bool_property, descriptor_string_property,
};

const DEFAULT_LOADER: &str = concat!(
    "(import \"src/package_lib.bin\" 'package-lib)\n",
    "(print \"vesc-rust-load-v7\")\n",
    "(print (load-native-lib package-lib))\n",
);
// PIC may store function offsets in `.got`. SDK callback macros emit symbol-table-only aliases
// for package-local addresses they normalize against the loaded image before use.
const IMAGE_OFFSET_MARKER_PREFIX: &str = "__vescpkg_image_offset_";
// VESC release_6_06 commit 94b305ec declares the Lisp evaluator with
// THD_WORKING_AREA(eval_thread_wa, 2048) in lispBM/lispif.c. ChibiOS adds
// its thread metadata, port contexts, and interrupt reserve to that requested
// stack size, so package call frames have the full 2048 bytes available.
const LOADER_INIT_STACK_BUDGET: usize = 1024;
const VESC_EVALUATOR_USABLE_STACK_BYTES: usize = 2048;
// VESC bldc 9ff7e2ef runs UART and USB packet processing on 2048-byte threads
// and invokes native app-data callbacks synchronously from that stack.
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
const STATICLIB_LINKER_SCRIPT: &[u8] = include_bytes!("vescpkg-link.ld");
const VESC_TARGET: &str = "thumbv7em-none-eabihf";

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct BuildOptions {
    pub(crate) package: String,
    pub(crate) manifest_path: Option<PathBuf>,
    pub(crate) target: String,
    pub(crate) profile: String,
    pub(crate) features: Option<String>,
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

#[derive(Default)]
struct DisassembledFunction {
    address: Option<u64>,
    name: String,
    stack_bytes: usize,
    callees: Vec<(Option<u64>, String)>,
}

pub(crate) fn build_package(root: &Path, options: &BuildOptions) -> Result<PathBuf, BuildError> {
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    let package = select_package(&metadata, &options.package)?;
    let artifacts = cargo_build(root, options, &package)?;
    let allow_got = validate_flat_image_relocations(&artifacts.elf)?;
    crate::elf_audit::audit_elf_path_with_options(
        &artifacts.elf,
        package.audit_builtins,
        allow_got,
    )?;
    validate_native_stack(&artifacts.elf)?;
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
    write_flattened_elf(&artifacts.elf, &output_dir.join("src/package_lib.bin"))?;
    let generated = artifacts.out_dir.as_ref().map(|path| path.join("vescpkg"));
    if let Some(generated) = generated.as_ref() {
        stage_generated_assets(generated, &output_dir)?;
    }
    let bytes = build_package_bytes(&package, &artifact_name, &output_dir)?;
    let output = output_dir.join(format!("{artifact_name}.vescpkg"));
    fs::write(&output, bytes)?;

    Ok(output)
}

fn build_package_bytes(
    package: &PackageMetadata,
    artifact_name: &str,
    output_dir: &Path,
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
    build_vesc_package(&VescPackageInput {
        name: &package.display_name,
        description_md: &description_md,
        lisp_source: &loader,
        lisp_editor_path: output_dir,
        qml_file: &qml,
        pkg_desc_qml: &descriptor,
        qml_is_fullscreen: package.qml_fullscreen,
    })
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
        PayloadKind::Staticlib => format!("{}.elf", package.target_name.replace('-', "_")),
    };
    let elf_path = target_dir.join(target).join(profile_dir).join(elf_name);
    let check_builtins = audit_builtins.unwrap_or(package.audit_builtins);
    crate::elf_audit::audit_elf_path(&elf_path, check_builtins)?;
    Ok(elf_path)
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
        PayloadKind::Staticlib => link_staticlib(&payload)?,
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

fn link_staticlib(archive: &Path) -> Result<PathBuf, BuildError> {
    let elf = archive.with_extension("elf");
    let linker_script = archive.with_extension("vescpkg-link.ld");
    fs::write(&linker_script, STATICLIB_LINKER_SCRIPT)?;
    let mut command = Command::new("arm-none-eabi-gcc");
    command.args([
        "-nostartfiles",
        "-static",
        "-mcpu=cortex-m4",
        "-mthumb",
        "-mfloat-abi=hard",
        "-mfpu=fpv4-sp-d16",
    ]);
    command
        .arg(archive)
        .args([
            "-Wl,--emit-relocs",
            "-Wl,--gc-sections",
            "-Wl,--undefined=init",
            "-T",
        ])
        .arg(linker_script)
        .arg("-o")
        .arg(&elf);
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

fn validate_flat_image_relocations(elf: &Path) -> Result<bool, BuildError> {
    let output = Command::new("arm-none-eabi-readelf")
        .args(["--relocs", "--sections", "--symbols", "--wide"])
        .arg(elf)
        .output()?;
    if !output.status.success() {
        return Err(BuildError(format!(
            "arm-none-eabi-readelf failed for {} with {}",
            elf.display(),
            output.status
        )));
    }
    let report = String::from_utf8_lossy(&output.stdout);
    validate_loader_entrypoint_layout(&report)?;
    let allow_got = validate_image_offset_relocations(&report)?;
    validate_writable_section_report(&report, allow_got)?;
    validate_relocation_report(&report)?;
    Ok(allow_got)
}

fn validate_native_stack(elf: &Path) -> Result<(), BuildError> {
    let output = command_output(
        Command::new("arm-none-eabi-objdump")
            .args(["--disassemble", "--demangle=rust"])
            .arg(elf),
    )?;
    let report = String::from_utf8_lossy(&output.stdout);
    validate_loader_init_stack_report(&report)?;
    validate_app_data_callback_stack_report(&report)?;
    validate_imu_callback_stack_report(&report)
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

#[allow(clippy::manual_let_else)]
fn disassembled_functions(report: &str) -> Result<Vec<DisassembledFunction>, BuildError> {
    let mut functions = Vec::new();
    for line in report.lines() {
        let line = line.trim_end();
        if let Some((address, name)) = line.split_once(" <")
            && !address.is_empty()
            && address
                .chars()
                .all(|character| character.is_ascii_hexdigit())
            && let Some(name) = name.strip_suffix(">:")
        {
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

        let fields = line.split_whitespace().collect::<Vec<_>>();
        let saves_registers = fields
            .iter()
            .any(|field| matches!(*field, "push" | "push.w" | "vpush"))
            || fields
                .windows(2)
                .any(|fields| fields[0].starts_with("stmdb") && fields[1] == "sp!,");
        if saves_registers
            && let Some(registers) = line
                .split_once('{')
                .and_then(|(_, registers)| registers.split_once('}'))
                .map(|(registers, _)| registers)
        {
            function.stack_bytes += saved_register_bytes(registers);
        }

        if let Some(subtract) = fields.iter().position(|field| field.starts_with("sub")) {
            let immediate = match fields.get(subtract + 1..) {
                Some(["sp,", "sp,", immediate, ..] | ["sp,", immediate, ..]) => immediate,
                _ => continue,
            };
            let immediate = immediate.trim_start_matches('#');
            let bytes = immediate
                .strip_prefix("0x")
                .map_or_else(
                    || immediate.parse(),
                    |value| usize::from_str_radix(value, 16),
                )
                .map_err(|_| {
                    BuildError(format!("could not read loader stack size `{immediate}`"))
                })?;
            function.stack_bytes += bytes;
        }

        if let Some(branch) = fields
            .iter()
            .position(|field| matches!(*field, "bl" | "bl.w"))
            && let (Some(start), Some(end)) = (line.find('<'), line.rfind('>'))
            && start < end
        {
            let target_address = fields
                .get(branch + 1)
                .and_then(|value| u64::from_str_radix(value, 16).ok());
            let callee = line[start + 1..end]
                .split_once("+0x")
                .map_or(&line[start + 1..end], |(name, _)| name);
            function.callees.push((target_address, callee.to_owned()));
        }
    }

    Ok(functions)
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

fn stack_through_index(
    index: usize,
    functions: &[DisassembledFunction],
    active: &mut Vec<usize>,
) -> usize {
    if active.contains(&index) {
        return 0;
    }
    let Some(function) = functions.get(index) else {
        return 0;
    };
    active.push(index);
    let callee_stack = function
        .callees
        .iter()
        .map(|(address, callee)| {
            let target_index = address
                .and_then(|addr| {
                    functions
                        .iter()
                        .position(|candidate| candidate.address == Some(addr))
                })
                .or_else(|| {
                    functions
                        .iter()
                        .position(|candidate| candidate.name == *callee)
                });
            target_index.map_or(0, |target| stack_through_index(target, functions, active))
        })
        .max()
        .unwrap_or(0);
    active.pop();
    function.stack_bytes + callee_stack
}

fn validate_loader_init_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report)?;

    let Some(initializer_index) = functions
        .iter()
        .position(|function| function.name == "package_lib_init")
        .or_else(|| {
            functions
                .iter()
                .position(|function| function.name == "init")
        })
    else {
        return Err(BuildError(
            "could not find native init entrypoint in loader disassembly".to_owned(),
        ));
    };
    let initializer = &functions[initializer_index];
    if initializer.stack_bytes > LOADER_INIT_STACK_BUDGET {
        return Err(BuildError(format!(
            "{} uses {} bytes of stack; VESC native library init permits at most the {LOADER_INIT_STACK_BUDGET}-byte package budget within its {VESC_EVALUATOR_USABLE_STACK_BYTES} bytes of usable stack",
            initializer.name, initializer.stack_bytes,
        )));
    }

    let call_chain_bytes = stack_through_index(initializer_index, &functions, &mut Vec::new());
    if call_chain_bytes > VESC_EVALUATOR_USABLE_STACK_BYTES {
        return Err(BuildError(format!(
            "{} call chain uses {call_chain_bytes} bytes of stack, exceeding the VESC Lisp evaluator's {VESC_EVALUATOR_USABLE_STACK_BYTES} bytes of usable stack; its direct frame must also stay within the {LOADER_INIT_STACK_BUDGET}-byte package budget",
            initializer.name,
        )));
    }
    Ok(())
}

fn validate_app_data_callback_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report)?;
    for (index, callback) in functions.iter().enumerate().filter(|(_, function)| {
        strip_rust_symbol_hash(&function.name).ends_with("app_data_callback")
    }) {
        let call_chain_bytes = stack_through_index(index, &functions, &mut Vec::new());
        if call_chain_bytes > APP_DATA_CALLBACK_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack; cargo-vescpkg permits at most {APP_DATA_CALLBACK_STACK_BUDGET} package bytes so {VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES} bytes remain within VESC's {VESC_PACKET_THREAD_STACK_BYTES}-byte UART/USB packet thread",
                callback.name,
            )));
        }
    }
    Ok(())
}

fn validate_imu_callback_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report)?;
    for (index, callback) in functions.iter().enumerate().filter(|(_, function)| {
        strip_rust_symbol_hash(&function.name).ends_with("imu_read_callback")
    }) {
        let call_chain_bytes = stack_through_index(index, &functions, &mut Vec::new());
        if call_chain_bytes > VESC_IMU_CALLBACK_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding cargo-vescpkg's {VESC_IMU_CALLBACK_STACK_BUDGET}-byte IMU callback budget; {VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES} bytes remain within VESC's {VESC_IMU_THREAD_STACK_BYTES}-byte IMU thread",
                callback.name,
            )));
        }
    }
    Ok(())
}

fn validate_loader_entrypoint_layout(report: &str) -> Result<(), BuildError> {
    let symbol_address = |name| {
        report.lines().find_map(|line| {
            let fields = line.split_whitespace().collect::<Vec<_>>();
            (fields.get(7) == Some(&name) && fields.get(6) != Some(&"UND"))
                .then(|| usize::from_str_radix(fields.get(1)?, 16).ok())
                .flatten()
        })
    };
    let prog_ptr = symbol_address("prog_ptr");
    let init = symbol_address("init");
    if prog_ptr == Some(0) && init.is_some_and(|address| address & !1 == 4) {
        return Ok(());
    }
    Err(BuildError(format!(
        "invalid VESC loader entrypoint layout: expected `prog_ptr` at 0x0 and `init` at 0x4, found {prog_ptr:?} and {init:?}"
    )))
}

fn validate_image_offset_relocations(report: &str) -> Result<bool, BuildError> {
    let image_offset_symbols = image_offset_symbols(report);
    let mut relocation_section = "";
    let mut allow_got = false;
    for line in report.lines() {
        if let Some(section) = line
            .strip_prefix("Relocation section '")
            .and_then(|line| line.split_once('\'').map(|(section, _)| section))
        {
            relocation_section = section;
            continue;
        }
        let fields = line.split_whitespace().collect::<Vec<_>>();
        if let Some(relocation) = fields
            .iter()
            .copied()
            .find(|field| field.starts_with("R_ARM_") && field.contains("GOT"))
        {
            let symbol = fields.last().copied().unwrap_or_default();
            if relocation != "R_ARM_GOT_PREL" {
                return Err(BuildError(format!(
                    "unsupported GOT relocation `{relocation}` in `{relocation_section}`; VESC flat images only support marked image offsets"
                )));
            }
            if !image_offset_symbols.contains(&symbol) {
                return Err(BuildError(format!(
                    "unmarked image-offset symbol `{symbol}` in `{relocation_section}`; SDK-resolved callbacks must emit a `{IMAGE_OFFSET_MARKER_PREFIX}{symbol}` alias"
                )));
            }
            allow_got = true;
        }
    }
    Ok(allow_got)
}

fn validate_relocation_report(report: &str) -> Result<(), BuildError> {
    const NON_LOADABLE_PREFIXES: [&str; 3] =
        [".rel.debug", ".rel.comment", ".rel.vescpkg.image_offsets"];
    const ABSOLUTE_RELOCATIONS: [&str; 4] = [
        "R_ARM_ABS32",
        "R_ARM_TARGET1",
        "R_ARM_MOVW_ABS_NC",
        "R_ARM_MOVT_ABS",
    ];

    let mut relocation_section = "";
    for line in report.lines() {
        if let Some(section) = line
            .strip_prefix("Relocation section '")
            .and_then(|line| line.split_once('\'').map(|(section, _)| section))
        {
            relocation_section = section;
            continue;
        }
        let relocation = line
            .split_whitespace()
            .find(|field| ABSOLUTE_RELOCATIONS.contains(field));
        let non_loadable = NON_LOADABLE_PREFIXES
            .iter()
            .any(|prefix| relocation_section.starts_with(prefix));
        if let Some(relocation) = relocation
            && !non_loadable
        {
            return Err(BuildError(format!(
                "unsupported absolute relocation `{relocation}` in `{relocation_section}`; VESC flat images cannot contain pointer-bearing loadable statics"
            )));
        }
    }
    Ok(())
}

fn section_header(line: &str) -> Option<(&str, &str, &str, &str)> {
    let fields = line.split_whitespace().collect::<Vec<_>>();
    let name_index = fields.iter().position(|field| field.starts_with('.'))?;
    let index = fields
        .get(name_index.checked_sub(1)?)?
        .trim_matches(['[', ']']);
    index.parse::<usize>().ok()?;
    Some((
        index,
        fields[name_index],
        fields.get(name_index + 4)?,
        fields.get(name_index + 6)?,
    ))
}

fn image_offset_symbols(report: &str) -> Vec<&str> {
    let mut relocation_section = "";
    let mut marker_reloc_symbols = Vec::new();
    for line in report.lines() {
        if let Some(section) = line
            .strip_prefix("Relocation section '")
            .and_then(|line| line.split_once('\'').map(|(section, _)| section))
        {
            relocation_section = section;
            continue;
        }
        if relocation_section == ".rel.vescpkg.image_offsets" {
            let fields = line.split_whitespace().collect::<Vec<_>>();
            if matches!(fields.get(2).copied(), Some("R_ARM_ABS32"))
                && let Some(symbol) = fields.get(4).copied()
            {
                marker_reloc_symbols.push(symbol);
            }
        }
    }

    let symbols = report
        .lines()
        .filter_map(|line| {
            let fields = line.split_whitespace().collect::<Vec<_>>();
            Some((
                fields.get(1).copied()?,
                fields.get(3).copied()?,
                fields.get(6).copied()?,
                fields.get(7).copied()?,
            ))
        })
        .collect::<Vec<_>>();

    symbols
        .iter()
        .filter_map(|(value, kind, section, name)| {
            (*kind == "FUNC"
                && (marker_reloc_symbols.contains(name)
                    || symbols
                        .iter()
                        .any(|(marker_value, _, marker_section, marker)| {
                            *marker_value == *value
                                && *marker_section == *section
                                && marker
                                    .strip_prefix(IMAGE_OFFSET_MARKER_PREFIX)
                                    .is_some_and(|marked| marked == *name)
                        })))
            .then_some(*name)
        })
        .collect()
}

fn validate_writable_section_report(report: &str, allow_got: bool) -> Result<(), BuildError> {
    for line in report.lines() {
        let Some((_, section, size, flags)) = section_header(line) else {
            continue;
        };
        let size = usize::from_str_radix(size, 16)
            .map_err(|_| BuildError(format!("could not read `{section}` section size")))?;
        let writable = flags.contains('W') && flags.contains('A');
        if size != 0 && writable && !(section == ".got" && allow_got) {
            return Err(BuildError(format!(
                "unsupported writable section `{section}` ({size} bytes); VESC flat images execute in place"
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
        APP_DATA_CALLBACK_STACK_BUDGET, BuildOptions, PackageMetadata, PayloadKind,
        VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES, VESC_PACKET_THREAD_STACK_BYTES, VESC_TARGET,
        build_package_bytes, cargo_build_command, cargo_message_artifacts, command_failure_message,
        package_slug, select_package, stage_generated_assets,
        validate_app_data_callback_stack_report, validate_descriptor_fullscreen,
        validate_image_offset_relocations, validate_imu_callback_stack_report,
        validate_loader_entrypoint_layout, validate_loader_init_stack_report,
        validate_relocation_report, validate_target, validate_writable_section_report,
    };
    use crate::package::Package;
    use crate::package_wire::parse_vescpkg;
    use flate2::read::ZlibDecoder;
    use serde_json::json;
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
        let mut blocks = Vec::new();
        let mut offset = 0;
        for line in xml.split_inclusive('\n') {
            let trimmed = line.trim();
            if line.starts_with("        <")
                && !trimmed.starts_with("</")
                && let Some(name) = trimmed
                    .strip_prefix('<')
                    .and_then(|value| value.strip_suffix('>'))
            {
                let closing = format!("        </{name}>");
                let remaining = &xml[offset..];
                if let Some(end) = remaining.find(&closing) {
                    let block = &remaining[..end + closing.len()];
                    if xml_tag_value(block, "type") == Some("2") {
                        blocks.push((name.to_owned(), block));
                    }
                }
            }
            offset += line.len();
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
        let source = include_str!(
            "../../../examples/float-out-boy/src/package/state/internal_leds/hardware.rs"
        );
        let runtime_owner = source
            .split("pub(super) struct PulseAllocation")
            .next()
            .expect("runtime allocation source");

        assert!(!runtime_owner.contains("address: usize"));
        assert!(!runtime_owner.contains("without_provenance"));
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
    fn float_out_boy_config_xml_has_cutoff_tuning_fields_and_limits() {
        let xml = float_out_boy_config_xml();
        let regen = xml_parameter(&xml, "torquetilt_strength_regen");

        assert!(regen.contains("<stepDouble>0.01</stepDouble>"));
        assert!(xml.contains("<atr.transition_boost>"));
        assert!(xml.contains("<atr.filter.on_speed_time_constant>"));
        assert!(xml.contains("<atr.filter.off_speed_time_constant>"));
        assert!(xml.contains("<torque_tilt.filter.on_speed_limit>"));
        assert!(xml.contains("<torque_tilt.filter.off_speed_limit>"));
        assert!(xml.contains("<hardware.swap_footpad_adcs>"));
        assert!(!xml.contains("<hertz>"));
        assert!(!xml.contains("<turntilt_speed>"));
        assert!(!xml.contains("<inputtilt_speed>"));
        assert!(!xml.contains("<atr_response_boost>"));
    }

    #[test]
    fn float_out_boy_config_xml_explains_startup_and_runtime_light_behavior() {
        let xml = float_out_boy_config_xml();
        let simple_start = xml_parameter(&xml, "startup_simplestart_enabled");
        let leds_on = xml_parameter(&xml, "leds.on");
        let headlights_on = xml_parameter(&xml, "leds.headlights_on");

        assert!(simple_start.contains("still allowing heel-lift dismounts"));
        assert!(simple_start.contains("disabled for one second from the last disengagement"));
        assert!(leds_on.contains("can be toggled via a button in Float Out Boy UI"));
        assert!(leds_on.contains("until the next board restart"));
        assert!(headlights_on.contains("LEFT LEFT RIGHT"));
        assert!(headlights_on.contains("RIGHT RIGHT LEFT"));
        assert!(headlights_on.contains("until the next board restart"));
    }

    #[test]
    fn float_out_boy_config_xml_has_motor_utilization_status_settings() {
        let xml = float_out_boy_config_xml();
        let utilization = xml_parameter(&xml, "leds.status.motor_utilization_threshold");

        assert!(utilization.contains("<valDouble>0.6</valDouble>"));
        assert!(utilization.contains("maximum of duty cycle, motor current saturation"));
        assert!(xml.contains("<leds.status.red_bar_percentage>"));
        assert!(!xml.contains("<leds.status.duty_threshold>"));
    }

    #[test]
    fn float_out_boy_qml_migrates_tunes_without_restoring_refloat_backups() {
        assert!(FLOAT_OUT_BOY_QML.contains("[tuneManager.packageName,\"Refloat\"].includes"));
        assert!(FLOAT_OUT_BOY_QML.contains("backup.package.name!==packageName"));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("normalized.package={\"name\":packageName,\"version\":packageVersion}")
        );
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("\"package\":{\"name\":packageName,\"version\":packageVersion}")
        );
        assert!(FLOAT_OUT_BOY_QML.contains("var lines=csv.split(/\\r?\\n/)"));
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("append({\"tune\":tuneManager.normalizeArchiveTune(tunes[i])})")
        );
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("if(tuneArchive&&tuneArchive.length>0){downloadedTunesModel.setTunes")
        );
        assert!(FLOAT_OUT_BOY_QML.contains(
            "https://us-central1-mimetic-union-377520.cloudfunctions.net/float_package_tunes_via_http"
        ));
        assert!(!FLOAT_OUT_BOY_QML.contains(
            "http://us-central1-mimetic-union-377520.cloudfunctions.net/float_package_tunes_via_http"
        ));
        assert!(
            FLOAT_OUT_BOY_QML.contains(
                "function versionMajorMinor(ver){if(typeof ver!==\"string\"){return[0,0];}"
            )
        );
        assert!(FLOAT_OUT_BOY_QML.contains("!/^\\d+$/.test(arr[0])||!/^\\d+$/.test(arr[1])"));
        assert!(
            FLOAT_OUT_BOY_QML.contains("Number.isSafeInteger(major)&&Number.isSafeInteger(minor)")
        );
        assert!(FLOAT_OUT_BOY_QML.contains("function canConvertFrom12(tune)"));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "normalized=migrateTune(normalized);normalized.package={\"name\":packageName,\"version\":packageVersion}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains(
            "applyConfigDialog.set(tuneManager.migrateTune(tuneManager.convertFromOldFormat(JSON.parse(request.responseText))))"
        ));
        assert!(
            FLOAT_OUT_BOY_QML.contains("visible:tuneManager.canConvertFrom12(editTuneDialog.tune)")
        );
        assert!(
            FLOAT_OUT_BOY_QML
                .contains("visible:tuneManager.canConvertFrom12(applyConfigDialog.config)")
        );
    }

    #[test]
    fn float_out_boy_qml_uses_cutoff_command_ids_and_logical_realtime_names() {
        for declaration in [
            "c_REMOTE:15",
            "c_REALTIME_DATA_INTERNAL:31",
            "c_REALTIME_DATA_INTERNAL_IDS:32",
            "c_DATA_RECORD:41",
            "c_DATA_RECORD_HEADER:42",
            "c_DATA_RECORD_DATA:43",
        ] {
            assert!(FLOAT_OUT_BOY_QML.contains(declaration));
        }

        for name in [
            "\"adc_left\"",
            "\"adc_right\"",
            "\"booster.torque\"",
            "\"atr.transition_boost\"",
            "\"control.freq\"",
            "\"state.sat\"",
        ] {
            assert!(FLOAT_OUT_BOY_QML.contains(name));
        }

        assert!(!FLOAT_OUT_BOY_QML.contains("c_RC_MOVE"));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"footpad.adc1\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"footpad.adc2\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("\"booster.current\""));
    }

    #[test]
    fn float_out_boy_qml_downloads_records_by_offset_not_timestamp() {
        assert!(FLOAT_OUT_BOY_QML.contains(
            "if(offset!==undefined){if(offset!==data.length){return;}}else if(lastTime===sampleTime){return;}"
        ));
        assert!(FLOAT_OUT_BOY_QML.contains("Math.round(decimationSlider.value)"));
        assert!(FLOAT_OUT_BOY_QML.contains("recMenu.recordDuration*decimationSlider.value"));
        assert!(FLOAT_OUT_BOY_QML.contains("c_DATA_RECORD_DATA"));
    }

    #[test]
    fn float_out_boy_qml_has_grouped_nan_safe_clipped_plots() {
        assert!(FLOAT_OUT_BOY_QML.contains("\"scalingGroup\":\"current\""));
        assert!(FLOAT_OUT_BOY_QML.contains("\"scalingGroup\":\"pitch\""));
        assert!(FLOAT_OUT_BOY_QML.contains("function getMinMaxKey(seriesMd,index)"));
        assert!(FLOAT_OUT_BOY_QML.contains("if(!Number.isNaN(y))"));
        assert!(FLOAT_OUT_BOY_QML.contains("component TapSlider:Item"));
        assert!(FLOAT_OUT_BOY_QML.contains("component CloseToolButton:FloatingToolButton"));
        assert!(FLOAT_OUT_BOY_QML.contains("var yBoundsTop=-yMax-0.001"));
        assert!(FLOAT_OUT_BOY_QML.contains("var yBoundsBottom=-yMin+0.001"));
        assert!(FLOAT_OUT_BOY_QML.contains("var yInBounds=y>=yBoundsTop&&y<=yBoundsBottom"));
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
        assert!(FLOAT_OUT_BOY_QML.contains("value:6"));
        assert!(FLOAT_OUT_BOY_QML.contains("Glow{anchors.fill:uiHintRect"));
        assert!(FLOAT_OUT_BOY_QML.contains("\"persistent_fatal_error\""));
        assert!(FLOAT_OUT_BOY_QML.contains("leds.status.motor_utilization_threshold"));
        assert!(FLOAT_OUT_BOY_QML.contains("property string tabTitle:\"Float Out Boy\""));
        assert!(FLOAT_OUT_BOY_QML.contains("text:\"Float Out Boy 0.1.0\""));
        assert!(!FLOAT_OUT_BOY_QML.contains("text:\"Refloat"));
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

        let bytes = build_package_bytes(&package, "Fullscreen-fixture-0.1.0", temp.path())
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

        let bytes = build_package_bytes(&package, "Float-Out-Boy-0.1.0", temp.path())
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

        let error = build_package_bytes(&package, "Fixture-0.1.0", temp.path())
            .expect_err("stale descriptor path");

        assert!(
            error
                .to_string()
                .contains("pkgDescriptionMd names absent staged file `README.md`")
        );
    }

    #[test]
    fn rejects_absolute_relocations_in_loadable_static_data() {
        let report = "\
Relocation section '.rel.rodata' at offset 0x100 contains 1 entry:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000000  00000102 R_ARM_ABS32            00000004   STATIC_NAME\n";

        let error = validate_relocation_report(report).expect_err("pointer-bearing static");

        assert!(error.to_string().contains("R_ARM_ABS32"));
        assert!(
            error
                .to_string()
                .contains("pointer-bearing loadable statics")
        );
    }

    #[test]
    fn accepts_the_vesc_loader_entrypoint_layout() {
        let report = "\
Symbol table '.symtab' contains 2 entries:\n\
   Num:    Value  Size Type    Bind   Vis      Ndx Name\n\
     1: 00000000     4 OBJECT  GLOBAL DEFAULT    1 prog_ptr\n\
     2: 00000005    12 FUNC    GLOBAL DEFAULT    2 init\n";

        assert!(validate_loader_entrypoint_layout(report).is_ok());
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
    fn accepts_a_loader_call_chain_within_the_evaluator_stack() {
        let report = "\
000066b0 <package_lib_init>:\n\
    66b0:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    66b2:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    66b6:\tf5ad 7d77 \tsub.w\tsp, sp, #988\t@ 0x3dc\n\
    67c0:\tf7fe fae6 \tbl\t4d90 <<vesc_example_float-out-boy::package::state::FloatOutBoyPackageState>::read_config_from_eeprom>\n\
00004d90 <<vesc_example_float-out-boy::package::state::FloatOutBoyPackageState>::read_config_from_eeprom>:\n\
    4d90:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    4d92:\tf5ad 7d13 \tsub.w\tsp, sp, #592\t@ 0x250\n";

        assert!(validate_loader_init_stack_report(report).is_ok());
    }

    #[test]
    fn rejects_a_loader_call_chain_larger_than_the_evaluator_stack() {
        let report = "\
000066b0 <package_lib_init>:\n\
    66b0:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    66b2:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    66b6:\tf5ad 7d77 \tsub.w\tsp, sp, #988\t@ 0x3dc\n\
    67c0:\tf7fe fae6 \tbl\t4d90 <helper>\n\
00004d90 <helper>:\n\
    4d90:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    4d92:\tf5ad 7d7d \tsub.w\tsp, sp, #1012\t@ 0x3f4\n";

        let error = validate_loader_init_stack_report(report).expect_err("oversized call chain");

        assert!(error.to_string().contains("2056 bytes"));
        assert!(error.to_string().contains("2048 bytes of usable stack"));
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
    fn rejects_a_helper_before_the_vesc_loader_entrypoint() {
        let report = "\
Symbol table '.symtab' contains 2 entries:\n\
   Num:    Value  Size Type    Bind   Vis      Ndx Name\n\
     1: 00000000     4 OBJECT  GLOBAL DEFAULT    1 prog_ptr\n\
     2: 0000000f    12 FUNC    GLOBAL DEFAULT    2 init\n";

        let error = validate_loader_entrypoint_layout(report).expect_err("misplaced init");
        assert!(error.to_string().contains("`init` at 0x4"));
    }

    #[test]
    fn rejects_absolute_relocations_in_code() {
        let report = "\
Relocation section '.rel.text' at offset 0x100 contains 1 entry:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000070  00000e02 R_ARM_ABS32            00000191   stop_package\n";

        assert!(validate_relocation_report(report).is_err());
    }

    #[test]
    fn ignores_debug_relocations_omitted_from_the_flat_binary() {
        let report = "\
Relocation section '.rel.debug_frame' at offset 0x100 contains 1 entry:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000014  00000902 R_ARM_ABS32            00000000   .debug_frame\n";

        assert!(validate_relocation_report(report).is_ok());
    }

    #[test]
    fn rejects_newlib_state_even_when_c_float_math_was_requested() {
        let report = "\
Relocation section '.rel.data' at offset 0x100 contains 2 entries:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000010  00013502 R_ARM_ABS32            00000018   _impure_data\n\
0000001c  00012602 R_ARM_ABS32            00000218   __sf\n";

        assert!(validate_relocation_report(report).is_err());
    }

    #[test]
    fn rejects_nonempty_writable_sections() {
        let report = "\
  [ 2] .data             PROGBITS        00000010 001010 00000c 00  WA  0   0  4\n\
  [ 3] .bss              NOBITS          0000001c 00101c 000001 00  WA  0   0  1\n";

        let error = validate_writable_section_report(report, false).expect_err("writable section");

        assert!(error.to_string().contains(".data"));
    }

    #[test]
    fn rejects_nonempty_custom_writable_sections() {
        let report = "\
  [ 2] .package_state    PROGBITS        00000010 001010 00000c 00  WA  0   0  4\n";

        let error = validate_writable_section_report(report, false).expect_err("writable section");

        assert!(error.to_string().contains(".package_state"));
    }

    #[test]
    fn rejects_image_offsets_without_symbol_alias_markers() {
        let report = "\
Section Headers:\n\
  [ 2] .text             PROGBITS 00000010 001010 000004 00  AX  0   0  4\n\
Relocation section '.rel.text' at offset 0x100 contains 1 entry:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000000  00000160 R_ARM_GOT_PREL         00000010   callback\n\
Symbol table '.symtab' contains 2 entries:\n\
   Num:    Value  Size Type    Bind   Vis      Ndx Name\n\
     1: 00000010     4 FUNC    GLOBAL DEFAULT    2 callback\n";

        let error = validate_image_offset_relocations(report).expect_err("invalid marker");

        assert!(error.to_string().contains("unmarked image-offset symbol"));
    }

    #[test]
    fn accepts_symbol_alias_image_offset_markers() {
        let report = "\
Section Headers:\n\
  [ 2] .text             PROGBITS 00000010 001010 000004 00  AX  0   0  4\n\
Relocation section '.rel.text' at offset 0x100 contains 1 entry:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000000  00000160 R_ARM_GOT_PREL         00000010   callback\n\
Symbol table '.symtab' contains 3 entries:\n\
   Num:    Value  Size Type    Bind   Vis      Ndx Name\n\
     1: 00000010     4 FUNC    GLOBAL DEFAULT    2 callback\n\
     2: 00000010     0 NOTYPE  GLOBAL DEFAULT    2 __vescpkg_image_offset_callback\n";

        assert!(validate_image_offset_relocations(report).expect("marked offset"));
    }

    #[test]
    fn accepts_vescpkg_image_offsets_section_markers_and_skips_relocations() {
        let report = "\
Section Headers:\n\
  [ 2] .text             PROGBITS 00000010 001010 000008 00  AX  0   0  4\n\
  [ 5] .vescpkg.image_offsets PROGBITS 00000000 001020 000008 00      0   0  1\n\
Relocation section '.rel.text' at offset 0x100 contains 2 entries:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000000  00000160 R_ARM_GOT_PREL         00000010   _ZN4pkg1aE\n\
00000004  00000260 R_ARM_GOT_PREL         00000014   _ZN4pkg1bE\n\
Relocation section '.rel.vescpkg.image_offsets' at offset 0x120 contains 2 entries:\n\
 Offset     Info    Type                Sym. Value  Symbol's Name\n\
00000000  00000102 R_ARM_ABS32            00000010   _ZN4pkg1aE\n\
00000004  00000202 R_ARM_ABS32            00000014   _ZN4pkg1bE\n\
Symbol table '.symtab' contains 3 entries:\n\
   Num:    Value  Size Type    Bind   Vis      Ndx Name\n\
     1: 00000010     4 FUNC    LOCAL  DEFAULT    2 _ZN4pkg1aE\n\
     2: 00000014     4 FUNC    LOCAL  DEFAULT    2 _ZN4pkg1bE\n";

        assert!(validate_image_offset_relocations(report).expect("section markers"));
        validate_relocation_report(report).expect("non-loadable marker section allowed");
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
                    super::STATICLIB_LINKER_SCRIPT,
                    std::fs::read(&candidate).expect("read canonical linker script")
                );
            }
        }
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
    }
}
