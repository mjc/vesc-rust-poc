use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Output};

use serde_json::Value;

use crate::elf_audit::inspect_elf_stack_audit;
use crate::package_format::{
    PackageCompression, VescPackageBuildOptions, VescPackageInput, build_vesc_package_with_options,
    descriptor_bool_property, descriptor_string_property,
};

mod stack_audit;
#[cfg(test)]
mod stack_audit_tests;
#[cfg(test)]
mod tests;

const DEFAULT_LOADER: &str = concat!(
    "(import \"src/package_lib.bin\" 'package-lib)\n",
    "(print \"vesc-rust-load-v7\")\n",
    "(print (load-native-lib package-lib))\n",
);
pub(crate) const OBJCOPY_CANDIDATES: [&str; 2] = ["arm-none-eabi-objcopy", "rust-objcopy"];
pub(crate) const VESC_TARGET: &str = "thumbv7em-none-eabihf";

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct BuildOptions {
    pub(crate) package: Option<String>,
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
    let (metadata, package) = resolve_selected_package(root, options)?;
    let artifacts = build_audited_payload(root, options, &package)?;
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
    let elf_bytes = fs::read(&artifacts.elf)?;
    if let Some(mut contract) = crate::elf_audit::extract_contract_section(&elf_bytes)
        .map_err(|error| BuildError(error.to_string()))?
    {
        contract.package_name = Some(package.name.clone());
        let package_record = vescpkg_schema::contract::encode_contract_record(
            vescpkg_schema::contract::ContractRecordKind::Package,
            &contract,
        )
        .map_err(|error| BuildError(format!("failed to encode package contract: {error}")))?;
        contract = vescpkg_schema::contract::decode_contract_section(&package_record).map_err(
            |error| BuildError(format!("failed to update package contract digest: {error}")),
        )?;
        let json = serde_json::to_string_pretty(&contract)
            .map_err(|error| BuildError(error.to_string()))?;
        fs::write(output_dir.join("contract.json"), format!("{json}\n"))?;
    }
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

/// Builds and audits the package's ARM ELF without staging or compressing a package archive.
///
/// Package selection and `audit-builtins` are resolved from Cargo metadata for the supplied
/// manifest, matching [`build_package`].
pub(crate) fn check_package_elf(
    root: &Path,
    options: &BuildOptions,
) -> Result<PathBuf, BuildError> {
    let (_, package) = resolve_selected_package(root, options)?;
    Ok(build_audited_payload(root, options, &package)?.elf)
}

fn resolve_selected_package(
    root: &Path,
    options: &BuildOptions,
) -> Result<(Value, PackageMetadata), BuildError> {
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    let package_root = package_root(root, options.manifest_path.as_deref())?;
    let package = select_package_in(&package_root, &metadata, options.package.as_deref())?;
    Ok((metadata, package))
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
    let output = command
        .output()
        .map_err(|error| process_error(command.get_program(), &error))?;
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
    let mut message = if rendered.is_empty() {
        String::from_utf8_lossy(stderr).into_owned()
    } else {
        rendered
    };
    let diagnostics =
        format!("{message}\n{}", String::from_utf8_lossy(stderr)).to_ascii_lowercase();
    if diagnostics.contains("libclang")
        && ["unable", "could not find", "couldn't find"]
            .iter()
            .any(|hint| diagnostics.contains(hint))
    {
        message.push_str(
            "\n\nThe bindgen build needs the libclang shared library. Enable this repository's devenv with `direnv allow`, or set LIBCLANG_PATH to the directory containing libclang.",
        );
    }
    message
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
    command.args(["metadata", "--no-deps", "--format-version", "1"]);
    configure_manifest(&mut command, root, options.manifest_path.as_deref())?;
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

#[cfg(test)]
fn select_package(
    metadata: &Value,
    requested: Option<&str>,
) -> Result<PackageMetadata, BuildError> {
    select_package_in(Path::new("."), metadata, requested)
}

fn package_root(root: &Path, manifest: Option<&Path>) -> Result<PathBuf, BuildError> {
    let Some(manifest) = manifest else {
        return Ok(root.to_owned());
    };
    root.join(manifest)
        .canonicalize()
        .map_err(|error| {
            BuildError(format!(
                "failed to resolve manifest {}: {error}",
                manifest.display()
            ))
        })?
        .parent()
        .map(Path::to_owned)
        .ok_or_else(|| {
            BuildError(format!(
                "manifest {} has no parent directory",
                manifest.display()
            ))
        })
}

fn select_package_in(
    root: &Path,
    metadata: &Value,
    requested: Option<&str>,
) -> Result<PackageMetadata, BuildError> {
    let packages = metadata["packages"]
        .as_array()
        .ok_or_else(|| BuildError("Cargo metadata has no packages".to_owned()))?;
    let package = if let Some(requested) = requested {
        if requested.is_empty() {
            return Err(BuildError("package name cannot be empty".to_owned()));
        }
        packages
            .iter()
            .find(|package| package["name"].as_str() == Some(requested))
            .ok_or_else(|| BuildError(format!("Cargo package `{requested}` was not found")))?
    } else {
        match packages.as_slice() {
            [package] => package,
            [] => return Err(BuildError("Cargo metadata has no packages".to_owned())),
            _ => select_package_for_directory(root, packages).ok_or_else(|| {
                BuildError("multiple Cargo packages found; run from a package directory or select one with -p/--package".to_owned())
            })?,
        }
    };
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

fn select_package_for_directory<'a>(root: &Path, packages: &'a [Value]) -> Option<&'a Value> {
    let root = root.canonicalize().ok()?;
    packages
        .iter()
        .filter_map(|package| {
            let manifest = Path::new(package["manifest_path"].as_str()?);
            let package_root = manifest.parent()?;
            let package_root = package_root.canonicalize().ok()?;
            root.starts_with(&package_root)
                .then_some((package_root.components().count(), package))
        })
        .max_by_key(|(depth, _)| *depth)
        .map(|(_, package)| package)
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
        package: Some(package_name.to_owned()),
        manifest_path: None,
        target: target.to_owned(),
        profile: profile.to_owned(),
        features: None,
        compression: PackageCompression::Fast,
    };
    let metadata = cargo_metadata(root, &options)?;
    let package = select_package_in(root, &metadata, Some(package_name))?;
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
    let package_root = package_root(root, options.manifest_path.as_deref())?;
    let package = select_package_in(&package_root, &metadata, options.package.as_deref())?;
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

fn build_audited_payload(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
) -> Result<CargoArtifacts, BuildError> {
    let audit = crate::elf_audit::AuditOptions {
        audit_builtins: package.audit_builtins,
        strict_writable_and_got: package.audit_builtins,
    };
    let mut command = cargo_build_command(root, options, package)?;
    let artifacts = cargo_build(&mut command, package)?;
    let Err(error) = crate::elf_audit::audit_elf_path(&artifacts.elf, audit) else {
        return Ok(artifacts);
    };

    // Disabling all jump tables costs code space. Only retry affected apps,
    // and keep the original diagnostic on compilers predating this option.
    if !crate::elf_audit::has_writable_switch_table(&artifacts.elf) {
        return Err(error);
    }
    let mut compiler = Command::new("rustc");
    if let Some(dir) = command.get_current_dir() {
        compiler.current_dir(dir);
    }
    if !compiler
        .args(["-C", "jump-tables=no", "--print", "sysroot"])
        .output()
        .is_ok_and(|result| result.status.success())
    {
        return Err(BuildError(format!(
            "{error}\nUse Rust 1.93 or later for automatic lookup table removal, or write the reply inside each match arm."
        )));
    }
    eprintln!("Rebuilding without compiler-generated lookup tables for the VESC loader.");
    command.args(["-C", "jump-tables=no"]);
    let rebuilt = cargo_build(&mut command, package)?;
    crate::elf_audit::audit_elf_path(&rebuilt.elf, audit)?;
    Ok(rebuilt)
}

fn cargo_build(
    command: &mut Command,
    package: &PackageMetadata,
) -> Result<CargoArtifacts, BuildError> {
    let output = command_output(command)?;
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
    command.args([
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
    configure_manifest(&mut command, root, options.manifest_path.as_deref())?;
    if let Some(features) = &options.features {
        command.args(["--features", features]);
    }
    command.args(["--", "-C", "relocation-model=pic"]);
    Ok(command)
}

// Cargo discovers .cargo/config.toml relative to its working directory, even
// with --manifest-path. Use the same linker and target directory for both calls.
fn configure_manifest(
    command: &mut Command,
    root: &Path,
    manifest: Option<&Path>,
) -> Result<(), BuildError> {
    command.current_dir(root);
    if let Some(manifest) = manifest {
        let path = root.join(manifest);
        let path = path.canonicalize().map_err(|error| {
            BuildError(format!(
                "failed to resolve manifest {}: {error}",
                path.display()
            ))
        })?;
        let parent = path
            .parent()
            .ok_or_else(|| BuildError("manifest path has no parent directory".to_owned()))?;
        command.current_dir(parent).arg("--manifest-path").arg(path);
    }
    Ok(())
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
    write_flattened_elf_with_tools(elf, output, &OBJCOPY_CANDIDATES.map(PathBuf::from))
}

fn write_flattened_elf_with_tools(
    elf: &Path,
    output: &Path,
    objcopies: &[PathBuf],
) -> Result<(), BuildError> {
    let mut failures = Vec::new();
    for objcopy in objcopies {
        let result = Command::new(objcopy)
            .arg(elf)
            .args(["-O", "binary"])
            .arg(output)
            .output();
        match result {
            Ok(result) if result.status.success() => {
                if !result.stderr.is_empty() {
                    let _ = std::io::stderr().write_all(&result.stderr);
                }
                return Ok(());
            }
            Ok(result) => failures.push(format!(
                "{} failed with {}: {}",
                objcopy.display(),
                result.status,
                String::from_utf8_lossy(&result.stderr).trim()
            )),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => failures.push(format!("{} failed to run: {error}", objcopy.display())),
        }
    }

    if failures.is_empty() {
        return Err(BuildError(missing_tool_message("objcopy")));
    }
    Err(BuildError(format!(
        "failed to extract a flat binary from {}:\n{}",
        elf.display(),
        failures.join("\n")
    )))
}

fn process_error(program: &std::ffi::OsStr, error: &std::io::Error) -> BuildError {
    if error.kind() == std::io::ErrorKind::NotFound {
        let tool = program.to_string_lossy();
        BuildError(missing_tool_message(&tool))
    } else {
        BuildError(error.to_string())
    }
}

fn missing_tool_message(tool: &str) -> String {
    match tool {
        "arm-none-eabi-gcc" | "arm-none-eabi-objdump" => format!(
            "{tool} is required to build and audit VESC packages; install the GNU Arm Embedded Toolchain or enable this repository's devenv with `direnv allow`"
        ),
        "rust-objcopy" | "arm-none-eabi-objcopy" | "objcopy" => {
            "ELF extraction needs rust-objcopy or arm-none-eabi-objcopy; install cargo-binutils and `rustup component add llvm-tools-preview`, install GNU Arm binutils, or enable this repository's devenv with `direnv allow`".to_owned()
        }
        "cargo" | "rustc" => format!(
            "{tool} is required; install the Rust toolchain or enable this repository's devenv with `direnv allow`"
        ),
        _ => format!("required tool `{tool}` was not found on PATH"),
    }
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
    stack_audit::validate_native_stack_report(&report, &audit_records)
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
