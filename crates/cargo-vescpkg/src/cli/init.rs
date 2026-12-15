use std::fs;
use std::path::{Component, Path, PathBuf};
use std::process::ExitCode;

use clap::Args;

const CARGO_VESCPKG_MANIFEST_DIR: &str = env!("CARGO_MANIFEST_DIR");

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct NewArgs {
    /// Cargo package name.
    pub(super) name: String,
    /// Directory to create. Defaults to a directory named after the package.
    #[arg(long)]
    pub(super) path: Option<PathBuf>,
    /// VESC Rust SDK checkout to use for local path dependencies.
    #[arg(long)]
    pub(super) sdk_path: Option<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct InitArgs {
    /// Existing empty directory to initialize (defaults to the current directory).
    pub(super) path: Option<PathBuf>,
    /// Cargo package name (defaults to the directory name).
    #[arg(long)]
    pub(super) name: Option<String>,
    /// VESC Rust SDK checkout to use for local path dependencies.
    #[arg(long)]
    pub(super) sdk_path: Option<PathBuf>,
}

pub(super) fn run_new(args: NewArgs) -> ExitCode {
    let path = args.path.unwrap_or_else(|| PathBuf::from(&args.name));
    run_initialize(&args.name, &path, args.sdk_path.as_deref(), true)
}

pub(super) fn run_init(args: InitArgs) -> ExitCode {
    let path = args.path.unwrap_or_else(|| PathBuf::from("."));
    let name = args.name.or_else(|| {
        path.file_name()
            .and_then(|value| value.to_str())
            .map(str::to_owned)
    });
    let Some(name) = name else {
        eprintln!("cargo vescpkg init failed: pass --name when initializing `.`");
        return ExitCode::FAILURE;
    };
    run_initialize(&name, &path, args.sdk_path.as_deref(), false)
}

fn run_initialize(
    name: &str,
    path: &Path,
    sdk_path: Option<&Path>,
    create_directory: bool,
) -> ExitCode {
    match initialize(name, path, sdk_path, create_directory) {
        Ok(()) => {
            println!(
                "Initialized Rust VESC package `{name}` in {}",
                path.display()
            );
            println!(
                "Build it with `cargo vescpkg build --manifest-path {}/Cargo.toml -p {name}`",
                path.display()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg init failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn initialize(
    name: &str,
    path: &Path,
    sdk_path: Option<&Path>,
    create_directory: bool,
) -> Result<(), String> {
    validate_package_name(name)?;
    let sdk_root = sdk_path
        .map(Path::to_path_buf)
        .or_else(|| find_sdk_root(Path::new(CARGO_VESCPKG_MANIFEST_DIR)))
        .ok_or_else(|| {
            "could not locate the VESC Rust SDK checkout; pass `--sdk-path <checkout>`".to_owned()
        })?;
    validate_sdk_root(&sdk_root)?;

    if create_directory {
        if path.exists()
            && (!path.is_dir()
                || fs::read_dir(path)
                    .map_err(|error| error.to_string())?
                    .next()
                    .is_some())
        {
            return Err(format!(
                "destination `{}` already exists and is not empty",
                path.display()
            ));
        }
        fs::create_dir_all(path).map_err(|error| error.to_string())?;
    } else if !path.is_dir() {
        return Err(format!("directory `{}` does not exist", path.display()));
    }

    let manifest_dir = path.canonicalize().map_err(|error| error.to_string())?;
    let sdk_root = sdk_root.canonicalize().map_err(|error| error.to_string())?;
    let rs_path = relative_path(&manifest_dir, &sdk_root.join("crates/vescpkg-rs"))?;
    let build_support_path = relative_path(
        &manifest_dir,
        &sdk_root.join("crates/vescpkg-build-support"),
    )?;
    let display_name = display_name(name);
    let files = [
        (
            "Cargo.toml",
            format!(
                "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\ndescription = \"Rust VESC package\"\npublish = false\n\n[package.metadata.vescpkg]\nname = \"{}\"\nversion = \"0.1.0\"\n\n[dependencies]\nvescpkg-rs = {{ path = \"{}\", default-features = false, features = [\"global-allocator\", \"macros\", \"panic-halt\"] }}\n\n[build-dependencies]\nvescpkg-build-support = {{ path = \"{}\" }}\n\n[profile.release]\npanic = \"abort\"\nlto = true\ncodegen-units = 1\nopt-level = \"z\"\n\n[workspace]\n",
                toml_escape(&display_name),
                toml_escape(&rs_path),
                toml_escape(&build_support_path),
            ),
        ),
        (
            "build.rs",
            "fn main() {\n    vescpkg_build_support::build_current_package();\n}\n".to_owned(),
        ),
        (
            "src/main.rs",
            "#![cfg_attr(target_arch = \"arm\", no_std)]\n#![cfg_attr(target_arch = \"arm\", no_main)]\n\nextern crate alloc;\n\nuse alloc::vec::Vec;\nuse vescpkg_rs::prelude::*;\n\nstruct Package;\nstruct EchoAppData;\n\nimpl VescPackage for Package {\n    type State = ();\n\n    fn start(start: PackageStart<'_>) -> Result<StatefulPackageStart<'_, ()>, PackageStartError> {\n        let mut started = start.install_stateless()?;\n        started.register_app_data::<EchoAppData>()?;\n        Ok(started)\n    }\n}\n\nvescpkg_rs::vesc_package!(Package, app_data = EchoAppData);\n\nimpl AppDataHandler for EchoAppData {\n    type State = ();\n\n    fn handle(\n        _context: &mut StatefulCallbackContext<'_, Self::State>,\n        packet: AppDataPacket<'_>,\n        reply: &mut AppDataReply<'_>,\n    ) {\n        let mut response = Vec::new();\n        response.extend_from_slice(packet.as_bytes());\n        let response_len = response.len();\n        let _ = reply.write_prefix(&response, response_len);\n    }\n}\n".to_owned(),
        ),
        (
            "package/README.md",
            format!("# {display_name}\n\nA minimal Rust VESC package.\n"),
        ),
    ];
    for (relative, _) in &files {
        if manifest_dir.join(relative).exists() {
            return Err(format!(
                "refusing to overwrite `{}`",
                manifest_dir.join(relative).display()
            ));
        }
    }
    for (relative, contents) in files {
        let destination = manifest_dir.join(relative);
        if let Some(parent) = destination.parent() {
            fs::create_dir_all(parent).map_err(|error| error.to_string())?;
        }
        fs::write(destination, contents).map_err(|error| error.to_string())?;
    }
    Ok(())
}

fn validate_package_name(name: &str) -> Result<(), String> {
    if name.is_empty()
        || !name.as_bytes()[0].is_ascii_alphanumeric()
        || !name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'_'))
    {
        return Err(format!(
            "invalid Cargo package name `{name}`; use ASCII letters, digits, `-`, or `_`"
        ));
    }
    Ok(())
}

fn validate_sdk_root(root: &Path) -> Result<(), String> {
    for relative in [
        "crates/vescpkg-rs/Cargo.toml",
        "crates/vescpkg-build-support/Cargo.toml",
    ] {
        if !root.join(relative).is_file() {
            return Err(format!(
                "SDK checkout `{}` is missing `{relative}`",
                root.display()
            ));
        }
    }
    Ok(())
}

fn find_sdk_root(start: &Path) -> Option<PathBuf> {
    start.ancestors().find_map(|ancestor| {
        (ancestor.join("crates/vescpkg-rs/Cargo.toml").is_file()
            && ancestor
                .join("crates/vescpkg-build-support/Cargo.toml")
                .is_file())
        .then(|| ancestor.to_path_buf())
    })
}

fn relative_path(from: &Path, to: &Path) -> Result<String, String> {
    let from_components = from.components().collect::<Vec<_>>();
    let to_components = to.components().collect::<Vec<_>>();
    let common = from_components
        .iter()
        .zip(&to_components)
        .take_while(|(left, right)| left == right)
        .count();
    if common == 0
        || matches!(from_components.first(), Some(Component::Prefix(_)))
            != matches!(to_components.first(), Some(Component::Prefix(_)))
    {
        return Err(
            "SDK checkout and package directory must be on a compatible filesystem root".to_owned(),
        );
    }
    let mut parts = vec!["..".to_owned(); from_components.len() - common];
    parts.extend(
        to_components[common..]
            .iter()
            .map(|component| component.as_os_str().to_string_lossy().into_owned()),
    );
    if parts.is_empty() {
        parts.push(".".to_owned());
    }
    Ok(parts.join("/"))
}

fn display_name(name: &str) -> String {
    name.split(['-', '_'])
        .map(|part| {
            let mut chars = part.chars();
            chars.next().map_or_else(String::new, |first| {
                first.to_uppercase().chain(chars).collect()
            })
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn toml_escape(value: &str) -> String {
    value.replace('\\', "\\\\").replace('"', "\\\"")
}

#[cfg(test)]
mod tests {
    use super::{find_sdk_root, initialize};
    use std::path::{Path, PathBuf};

    fn sdk_root() -> PathBuf {
        find_sdk_root(Path::new(env!("CARGO_MANIFEST_DIR"))).expect("locate SDK checkout")
    }

    #[test]
    fn new_creates_buildable_minimal_package_from_native_template() {
        let root = tempfile::tempdir().expect("temp root");
        let package = root.path().join("sample-package");

        initialize("sample-package", &package, Some(&sdk_root()), true)
            .expect("initialize package");

        assert!(package.join("Cargo.toml").is_file());
        assert!(package.join("build.rs").is_file());
        assert!(package.join("src/main.rs").is_file());
        assert!(package.join("package/README.md").is_file());
        let manifest = std::fs::read_to_string(package.join("Cargo.toml")).expect("manifest");
        assert!(manifest.contains("features = [\"global-allocator\", \"macros\", \"panic-halt\"]"));
        assert!(manifest.contains("[workspace]"));
        assert!(manifest.contains("path = \"../"));
        assert!(manifest.contains(
            "[profile.release]\npanic = \"abort\"\nlto = true\ncodegen-units = 1\nopt-level = \"z\""
        ));
        let entrypoint = std::fs::read_to_string(package.join("src/main.rs")).expect("entrypoint");
        assert!(entrypoint.contains("vescpkg_rs::vesc_package!(Package, app_data = EchoAppData);"));
        assert!(entrypoint.contains("reply.write_prefix(&response, response_len)"));
    }

    #[test]
    fn init_adds_scaffold_to_existing_directory_without_overwriting_files() {
        let root = tempfile::tempdir().expect("temp root");
        std::fs::write(root.path().join("keep.txt"), "preserve").expect("sentinel");

        initialize("sample-package", root.path(), Some(&sdk_root()), false)
            .expect("initialize package");

        assert!(root.path().join("Cargo.toml").is_file());
        assert_eq!(
            std::fs::read_to_string(root.path().join("keep.txt")).expect("sentinel"),
            "preserve"
        );
    }

    #[test]
    fn init_refuses_to_overwrite_a_manifest() {
        let root = tempfile::tempdir().expect("temp root");
        std::fs::write(root.path().join("Cargo.toml"), "keep manifest").expect("manifest");

        let error = initialize("sample-package", root.path(), Some(&sdk_root()), false)
            .expect_err("existing manifest must be rejected");

        assert!(error.contains("refusing to overwrite"));
        assert_eq!(
            std::fs::read_to_string(root.path().join("Cargo.toml")).expect("manifest"),
            "keep manifest"
        );
    }

    #[test]
    fn package_name_validation_rejects_paths_and_leading_punctuation() {
        for name in ["../escape", "-leading", "bad name"] {
            let root = tempfile::tempdir().expect("temp root");
            assert!(
                initialize(name, &root.path().join("package"), Some(&sdk_root()), true).is_err()
            );
        }
    }
}
