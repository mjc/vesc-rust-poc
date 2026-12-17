use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Output};

use serde_json::Value;

use crate::elf_audit::inspect_elf_stack_audit;
use crate::package::Package;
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
pub(crate) const VESC_TARGET: &str = "thumbv7em-none-eabihf";
pub(crate) const VESCPKG_IN_BUILD_SCRIPT_ENV: &str = "VESCPKG_IN_BUILD_SCRIPT";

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
    deny_panic: bool,
}

impl PackageMetadata {
    fn audit_options(
        &self,
        audit_builtins_override: Option<bool>,
        deny_panic_override: bool,
    ) -> crate::elf_audit::AuditOptions {
        crate::elf_audit::AuditOptions {
            audit_builtins: audit_builtins_override.unwrap_or(self.audit_builtins),
            strict_writable_and_got: self.audit_builtins,
            deny_panic: deny_panic_override || self.deny_panic,
        }
    }
}

#[derive(Debug)]
struct VescPackageMetadata {
    name: Option<String>,
    version: Option<String>,
    audit_builtins: bool,
    deny_panic: bool,
    qml: Option<String>,
    qml_fullscreen: bool,
    readme: Option<String>,
    description: Option<String>,
}

impl Default for VescPackageMetadata {
    fn default() -> Self {
        Self {
            name: None,
            version: None,
            audit_builtins: true,
            deny_panic: false,
            qml: None,
            qml_fullscreen: false,
            readme: None,
            description: None,
        }
    }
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

#[derive(Debug, Clone, Default)]
pub(crate) struct BuildTargetDirs {
    pub(crate) nested_cargo_target_dir: Option<PathBuf>,
    pub(crate) artifact_target_dir: Option<PathBuf>,
}

#[cfg(feature = "cli")]
pub(crate) fn build_package(root: &Path, options: &BuildOptions) -> Result<PathBuf, BuildError> {
    build_package_artifacts(root, options)?
        .vescpkg_path
        .ok_or_else(|| BuildError("package build did not produce a .vescpkg artifact".to_owned()))
}

#[cfg(feature = "cli")]
fn build_package_artifacts(
    root: &Path,
    options: &BuildOptions,
) -> Result<PackageArtifactPaths, BuildError> {
    validate_target(&options.target)?;
    let metadata = cargo_metadata(root, options)?;
    build_package_artifacts_with_metadata_and_dirs(
        root,
        options,
        &metadata,
        &BuildTargetDirs::default(),
    )
}

pub(crate) fn build_package_artifacts_with_metadata_and_dirs(
    root: &Path,
    options: &BuildOptions,
    metadata: &Value,
    dirs: &BuildTargetDirs,
) -> Result<PackageArtifactPaths, BuildError> {
    validate_target(&options.target)?;
    let package = select_package(metadata, &options.package)?;
    let artifacts = cargo_build(
        root,
        options,
        &package,
        dirs.nested_cargo_target_dir.as_deref(),
    )?;
    crate::elf_audit::audit_elf_path(&artifacts.elf, package.audit_options(None, false))?;
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let target_root = match &dirs.artifact_target_dir {
        Some(path) => path.clone(),
        None => metadata_target_dir(metadata)?,
    };
    let artifact_root = target_root.join("vescpkg");
    let output_dir = artifact_root.join(&artifact_name);
    if output_dir.parent() != Some(artifact_root.as_path()) {
        return Err(BuildError(
            "package artifact escaped its output root".to_owned(),
        ));
    }

    fs::create_dir_all(&artifact_root)?;
    let staging = tempfile::Builder::new()
        .prefix(".vescpkg-stage-")
        .tempdir_in(&artifact_root)?;
    fs::create_dir_all(staging.path().join("src"))?;
    let staged_flat_bin = staging.path().join("src/package_lib.bin");
    write_flattened_elf(&artifacts.elf, &staged_flat_bin)?;
    let generated = artifacts.out_dir.as_ref().map(|path| path.join("vescpkg"));
    if let Some(generated) = generated.as_ref() {
        stage_generated_assets(generated, staging.path())?;
    }
    let bytes = build_package_bytes(
        &package,
        &artifact_name,
        staging.path(),
        options.compression,
    )?;
    Package::from_bytes(&bytes)
        .map_err(|error| BuildError(format!("generated package failed validation: {error}")))?;
    let archive_name = format!("{artifact_name}.vescpkg");
    fs::write(staging.path().join(&archive_name), bytes)?;
    write_build_stamp(staging.path(), &package.name, options, &artifacts.elf)?;

    sync_staged_directory(staging, &output_dir, &artifact_root)?;

    let flat_bin_path = output_dir.join("src/package_lib.bin");
    let output = output_dir.join(archive_name);

    Ok(PackageArtifactPaths {
        package_name: package.name,
        display_name: package.display_name,
        elf_path: artifacts.elf,
        flat_bin_path: Some(flat_bin_path),
        vescpkg_path: Some(output),
    })
}

fn sync_staged_directory(
    staging: tempfile::TempDir,
    output_dir: &Path,
    artifact_root: &Path,
) -> Result<(), BuildError> {
    if output_dir.is_dir() && directories_match_bytes(staging.path(), output_dir)? {
        return Ok(());
    }
    let staged_path = staging.keep();
    if output_dir.exists() {
        let backup = tempfile::Builder::new()
            .prefix(".vescpkg-old-")
            .tempdir_in(artifact_root)?;
        let backup_dir = backup.path().join("old");
        if let Err(error) = fs::rename(output_dir, &backup_dir) {
            let _ = fs::remove_dir_all(&staged_path);
            return Err(BuildError::from(error));
        }
        if let Err(error) = fs::rename(&staged_path, output_dir) {
            let _ = fs::rename(&backup_dir, output_dir);
            let _ = fs::remove_dir_all(&staged_path);
            return Err(BuildError::from(error));
        }
    } else if let Err(error) = fs::rename(&staged_path, output_dir) {
        let _ = fs::remove_dir_all(&staged_path);
        return Err(BuildError::from(error));
    }
    Ok(())
}

fn directories_match_bytes(left: &Path, right: &Path) -> Result<bool, std::io::Error> {
    let left_entries = collect_relative_entries(left, left)?;
    let right_entries = collect_relative_entries(right, right)?;
    if left_entries != right_entries {
        return Ok(false);
    }
    for (relative, is_dir) in left_entries {
        if !is_dir && fs::read(left.join(&relative))? != fs::read(right.join(&relative))? {
            return Ok(false);
        }
    }
    Ok(true)
}

fn collect_relative_entries(
    root: &Path,
    dir: &Path,
) -> Result<Vec<(PathBuf, bool)>, std::io::Error> {
    let mut entries = Vec::new();
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        let relative = path
            .strip_prefix(root)
            .map_err(std::io::Error::other)?
            .to_path_buf();
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            entries.push((relative, true));
            entries.extend(collect_relative_entries(root, &path)?);
        } else if file_type.is_file() {
            entries.push((relative, false));
        } else {
            return Err(std::io::Error::other(format!(
                "staged entry `{}` is not a regular file or directory",
                path.display()
            )));
        }
    }
    entries.sort();
    Ok(entries)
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
            "import QtQuick 2.15\n\nItem {{\n    property string pkgName: \"{}\"\n    property string pkgDescriptionMd: \"README.md\"\n    property string pkgLisp: \"code.lisp\"\n    property string pkgQml: \"{}\"\n    property bool pkgQmlIsFullscreen: {}\n    property string pkgOutput: \"{}.vescpkg\"\n}}\n",
            qml_escape_string(&package.display_name),
            qml_escape_string(qml_path),
            package.qml_fullscreen,
            qml_escape_string(artifact_name),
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

fn qml_escape_string(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            ch if ch.is_control() => {
                use std::fmt::Write as _;
                let code = u32::from(ch);
                let _ = write!(out, "\\u{code:04x}");
            }
            ch => out.push(ch),
        }
    }
    out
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
    match components.next() {
        Some(Component::Normal(_))
            if components.next().is_none() && !value.contains(['/', '\\']) =>
        {
            Ok(())
        }
        _ => Err(BuildError(format!(
            "{label} `{value}` must be one normal filesystem path component"
        ))),
    }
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

fn cargo_program() -> OsString {
    std::env::var_os("CARGO").unwrap_or_else(|| OsString::from("cargo"))
}

#[cfg(feature = "cli")]
fn cargo_metadata(root: &Path, options: &BuildOptions) -> Result<Value, BuildError> {
    run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        true,
        options.features.as_deref(),
    )
}

/// Finds local Cargo package roots that can affect one selected package build.
#[cfg(feature = "cli")]
pub(crate) fn package_watch_roots(
    root: &Path,
    options: &BuildOptions,
) -> Result<Vec<PathBuf>, BuildError> {
    let metadata = run_cargo_metadata(
        root,
        options.manifest_path.as_deref(),
        false,
        options.features.as_deref(),
    )?;
    let package = select_package(&metadata, &options.package)?;
    let mut package_ids = std::collections::BTreeSet::from([package.id]);
    let mut pending = package_ids.iter().cloned().collect::<Vec<_>>();
    while let Some(id) = pending.pop() {
        if let Some(dependencies) = metadata["resolve"]["nodes"]
            .as_array()
            .and_then(|nodes| nodes.iter().find(|node| node["id"].as_str() == Some(&id)))
            .and_then(|node| node["deps"].as_array())
        {
            for dependency in dependencies {
                let Some(dependency_id) = dependency["pkg"].as_str() else {
                    continue;
                };
                let dependency_id = dependency_id.to_owned();
                if package_ids.insert(dependency_id.clone()) {
                    pending.push(dependency_id);
                }
            }
        }
    }

    let mut roots = metadata["packages"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|package| {
            package["source"].is_null()
                && package["id"]
                    .as_str()
                    .is_some_and(|id| package_ids.contains(id))
        })
        .filter_map(|package| package["manifest_path"].as_str())
        .filter_map(|manifest| Path::new(manifest).parent().map(Path::to_path_buf))
        .collect::<Vec<_>>();
    if let Some(workspace_root) = metadata["workspace_root"].as_str() {
        let workspace_root = PathBuf::from(workspace_root);
        roots.push(workspace_root.join("Cargo.toml"));
        for input in ["Cargo.lock", ".cargo"] {
            let path = workspace_root.join(input);
            if path.exists() {
                roots.push(path);
            }
        }
    } else {
        return Err(BuildError(
            "Cargo metadata has no workspace root".to_owned(),
        ));
    }
    roots.sort();
    roots.dedup();
    Ok(roots)
}

pub(crate) fn cargo_metadata_with_deps(
    root: &Path,
    manifest_path: Option<&Path>,
) -> Result<Value, BuildError> {
    run_cargo_metadata(root, manifest_path, false, None)
}

fn run_cargo_metadata(
    root: &Path,
    manifest_path: Option<&Path>,
    no_deps: bool,
    features: Option<&str>,
) -> Result<Value, BuildError> {
    let mut command = Command::new(cargo_program());
    command.current_dir(root).arg("metadata");
    if no_deps {
        command.arg("--no-deps");
    }
    command.args(["--format-version", "1"]);
    if let Some(path) = manifest_path {
        command.args([
            "--manifest-path",
            path.to_str()
                .ok_or_else(|| BuildError("manifest path is not valid UTF-8".to_owned()))?,
        ]);
    }
    if let Some(features) = features {
        command.args(["--features", features]);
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
    let vescpkg = parse_vescpkg_metadata(package)?;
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
    let _ = (&vescpkg.qml, &vescpkg.readme, &vescpkg.description);
    let display_name = vescpkg.name.unwrap_or_else(|| name.to_owned());
    let version = vescpkg.version.unwrap_or_else(|| cargo_version.to_owned());
    validate_path_component("package version", &version)?;

    Ok(PackageMetadata {
        id: id.to_owned(),
        name: name.to_owned(),
        target_name: (*target_name).to_owned(),
        version,
        display_name,
        payload_kind: *payload_kind,
        qml_fullscreen: vescpkg.qml_fullscreen,
        audit_builtins: vescpkg.audit_builtins,
        deny_panic: vescpkg.deny_panic,
    })
}

fn parse_vescpkg_metadata(package: &Value) -> Result<VescPackageMetadata, BuildError> {
    let Some(metadata) = package.get("metadata") else {
        return Ok(VescPackageMetadata::default());
    };
    if metadata.is_null() {
        return Ok(VescPackageMetadata::default());
    }
    let Some(metadata) = metadata.as_object() else {
        return Err(BuildError(
            "Cargo package metadata must be an object".to_owned(),
        ));
    };
    let Some(vescpkg) = metadata.get("vescpkg") else {
        return Ok(VescPackageMetadata::default());
    };
    let Some(vescpkg) = vescpkg.as_object() else {
        return Err(BuildError(
            "package.metadata.vescpkg must be a table".to_owned(),
        ));
    };

    for key in vescpkg.keys() {
        if key != "name"
            && key != "version"
            && key != "audit-builtins"
            && key != "deny-panic"
            && key != "qml"
            && key != "qml-fullscreen"
            && key != "readme"
            && key != "description"
        {
            return Err(BuildError(format!(
                "unknown package.metadata.vescpkg key `{key}`"
            )));
        }
    }

    let optional_string = |key: &str| -> Result<Option<String>, BuildError> {
        vescpkg
            .get(key)
            .map(|value| {
                value.as_str().map(str::to_owned).ok_or_else(|| {
                    BuildError(format!("package.metadata.vescpkg.{key} must be a string"))
                })
            })
            .transpose()
    };
    let optional_bool = |key: &str, default: bool| -> Result<bool, BuildError> {
        vescpkg
            .get(key)
            .map(|value| {
                value.as_bool().ok_or_else(|| {
                    BuildError(format!("package.metadata.vescpkg.{key} must be a boolean"))
                })
            })
            .transpose()
            .map(|value| value.unwrap_or(default))
    };

    Ok(VescPackageMetadata {
        name: optional_string("name")?,
        version: optional_string("version")?,
        audit_builtins: optional_bool("audit-builtins", true)?,
        deny_panic: optional_bool("deny-panic", false)?,
        qml: optional_string("qml")?,
        qml_fullscreen: optional_bool("qml-fullscreen", false)?,
        readme: optional_string("readme")?,
        description: optional_string("description")?,
    })
}

#[cfg(feature = "cli")]
pub(crate) fn audit_built_package_elf(
    root: &Path,
    options: &BuildOptions,
    audit_builtins: Option<bool>,
    deny_panic: bool,
) -> Result<PathBuf, BuildError> {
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
    let relative_elf = Path::new(&options.target).join(profile_dir).join(elf_name);
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let output_dir = target_dir.join("vescpkg").join(&artifact_name);
    let elf_path = package_elf_path(
        &target_dir,
        &relative_elf,
        &output_dir,
        &options.package,
        options,
    );
    crate::elf_audit::audit_elf_path(&elf_path, package.audit_options(audit_builtins, deny_panic))?;
    Ok(elf_path)
}

/// Cargo-produced ELF, flat native payload, and `.vescpkg` paths for one package.
#[derive(Debug, Clone)]
#[allow(dead_code)]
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
        "elf_sha256": crate::digest::sha256_hex(&elf_bytes),
    });
    let encoded = serde_json::to_vec_pretty(&stamp)
        .map_err(|error| BuildError(format!("failed to serialize build stamp: {error}")))?;
    fs::write(output_dir.join(BUILD_STAMP_FILENAME), encoded)?;
    Ok(())
}

#[cfg(any(feature = "cli", test))]
fn stamp_matches_options(stamp: &Value, package_name: &str, options: &BuildOptions) -> bool {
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
}

#[cfg(any(feature = "cli", test))]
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
    let elf_sha256 = crate::digest::sha256_hex(&elf_bytes);
    stamp_matches_options(&stamp, package_name, options)
        && stamp["elf_sha256"].as_str() == Some(elf_sha256.as_str())
}

#[cfg(any(feature = "cli", test))]
fn package_elf_path(
    target_dir: &Path,
    relative_elf: &Path,
    output_dir: &Path,
    package_name: &str,
    options: &BuildOptions,
) -> PathBuf {
    // A direct build can leave an unrelated ELF in Cargo's ordinary target
    // directory. Prefer the nested build only when its digest and options
    // match the archive. Never read a file path supplied by the stamp.
    let nested = target_dir
        .join(crate::build_script::NESTED_TARGET_DIR_NAME)
        .join(relative_elf);
    if staged_artifacts_match_stamp(output_dir, package_name, options, &nested) {
        nested
    } else {
        target_dir.join(relative_elf)
    }
}

#[cfg(feature = "cli")]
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
    let relative_elf = Path::new(&options.target).join(profile_dir).join(elf_name);
    let package_slug = package_slug(&package.display_name);
    let artifact_name = format!("{package_slug}-{}", package.version);
    let artifact_root = target_dir.join("vescpkg");
    let output_dir = artifact_root.join(&artifact_name);
    if output_dir.parent() != Some(artifact_root.as_path()) {
        return Err(BuildError(
            "package artifact escaped its output root".to_owned(),
        ));
    }
    let elf_path = package_elf_path(
        &target_dir,
        &relative_elf,
        &output_dir,
        &package.name,
        options,
    );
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
    nested_cargo_target_dir: Option<&Path>,
) -> Result<CargoArtifacts, BuildError> {
    let mut command =
        cargo_build_command_with_target_dir(root, options, package, nested_cargo_target_dir)?;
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

#[cfg(test)]
fn cargo_build_command(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
) -> Result<Command, BuildError> {
    cargo_build_command_with_target_dir(root, options, package, None)
}

fn cargo_build_command_with_target_dir(
    root: &Path,
    options: &BuildOptions,
    package: &PackageMetadata,
    nested_cargo_target_dir: Option<&Path>,
) -> Result<Command, BuildError> {
    let mut command = Command::new(cargo_program());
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
    if let Some(target_dir) = nested_cargo_target_dir {
        command
            .env("CARGO_TARGET_DIR", target_dir)
            .env(VESCPKG_IN_BUILD_SCRIPT_ENV, "1")
            .env_remove("CARGO_ENCODED_RUSTFLAGS")
            .env_remove("RUSTFLAGS")
            .env_remove("CARGO_MAKEFLAGS");
    }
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

#[cfg(test)]
mod strict_metadata_tests {
    use super::select_package;
    use serde_json::json;

    fn package(metadata: serde_json::Value) -> serde_json::Value {
        json!({
            "packages": [{
                "name": "demo",
                "id": "demo 0.1.0 (path+file:///demo)",
                "version": "0.1.0",
                "targets": [{"name": "demo", "kind": ["bin"]}],
                "metadata": metadata
            }]
        })
    }

    #[test]
    fn absent_metadata_fields_use_defaults() {
        let selected =
            select_package(&package(json!({"vescpkg": {}})), "demo").expect("default metadata");
        assert_eq!(selected.display_name, "demo");
        assert_eq!(selected.version, "0.1.0");
        assert!(!selected.qml_fullscreen);
        assert!(selected.audit_builtins);
        assert!(!selected.deny_panic);
    }

    #[test]
    fn present_wrong_typed_metadata_field_is_an_error() {
        let error = select_package(
            &package(json!({"vescpkg": {"qml-fullscreen": "true"}})),
            "demo",
        )
        .expect_err("wrong type must not use the default");

        assert!(
            error
                .to_string()
                .contains("qml-fullscreen must be a boolean")
        );
    }

    #[test]
    fn rejects_unknown_metadata_keys() {
        let error = select_package(&package(json!({"vescpkg": {"unexpected": true}})), "demo")
            .expect_err("unknown key must be rejected");

        assert!(
            error
                .to_string()
                .contains("unknown package.metadata.vescpkg key")
        );
    }
}
