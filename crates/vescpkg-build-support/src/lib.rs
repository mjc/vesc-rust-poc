//! Shared Cargo build-script support for VESC package examples.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

/// Canonical VESC STM32 package linker script bytes.
pub const LINKER_SCRIPT: &[u8] = include_bytes!("../vescpkg-link.ld");

/// Canonical ARM Cortex-M4 compiler/driver flags used when linking VESC packages.
pub const ARM_COMPILER_FLAGS: &[&str] = &[
    "-nostartfiles",
    "-static",
    "-mcpu=cortex-m4",
    "-mthumb",
    "-mfloat-abi=hard",
    "-mfpu=fpv4-sp-d16",
];

/// Canonical GNU `ld` flags passed through the ARM GCC driver for VESC packages.
pub const ARM_LD_FLAGS: &[&str] = &[
    "-Wl,--emit-relocs",
    "-Wl,--gc-sections",
    "-Wl,--undefined=init",
];

/// Complete canonical ARM linker arguments passed to `rustc` for VESC package binaries.
pub const ARM_LINKER_ARGS: &[&str] = &[
    "-nostartfiles",
    "-static",
    "-mcpu=cortex-m4",
    "-mthumb",
    "-mfloat-abi=hard",
    "-mfpu=fpv4-sp-d16",
    "-Wl,--emit-relocs",
    "-Wl,--gc-sections",
    "-Wl,--undefined=init",
];

/// Copy package assets and configure the ARM package linker for the current Cargo package.
///
/// Reads `CARGO_MANIFEST_DIR` from the build-script environment and forwards to
/// [`build_package`].
///
/// # Panics
///
/// Panics when Cargo did not set `CARGO_MANIFEST_DIR` or `OUT_DIR`, or when
/// package assets or the linker script cannot be written.
pub fn build_current_package() {
    let manifest_dir = env::var_os("CARGO_MANIFEST_DIR").expect("Cargo sets CARGO_MANIFEST_DIR");
    build_package(Path::new(&manifest_dir));
}

/// Copy package assets and configure the ARM package linker when requested.
///
/// # Panics
///
/// Panics when Cargo did not set `OUT_DIR` or the linker script cannot be written.
pub fn build_package(manifest_dir: &Path) {
    let _ = prepare_package_assets(manifest_dir);
    println!("cargo::rerun-if-env-changed=TARGET");

    if env::var("TARGET").is_ok_and(|target| target == "thumbv7em-none-eabihf") {
        let out_dir = env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR");
        for line in arm_linker_directives(Path::new(&out_dir)) {
            println!("{line}");
        }
    }
}

fn write_linker_script_if_changed(linker_script: &Path) {
    if fs::read(linker_script).ok().as_deref() != Some(LINKER_SCRIPT) {
        fs::write(linker_script, LINKER_SCRIPT).expect("write bundled linker script");
    }
}

fn arm_linker_directives(out_dir: &Path) -> Vec<String> {
    let linker_script = out_dir.join("vescpkg-link.ld");
    write_linker_script_if_changed(&linker_script);
    let mut directives = Vec::with_capacity(ARM_LINKER_ARGS.len() + 2);
    directives.push(format!(
        "cargo::rustc-link-search=native={}",
        out_dir.display()
    ));
    directives.extend(
        ARM_LINKER_ARGS
            .iter()
            .map(|arg| format!("cargo::rustc-link-arg-bins={arg}")),
    );
    directives.push("cargo::rustc-link-arg-bins=-Tvescpkg-link.ld".to_owned());
    directives
}

/// Prepare a clean generated-asset directory and copy static package assets into it.
///
/// # Panics
///
/// Panics when Cargo did not set `OUT_DIR` or package assets cannot be prepared.
#[must_use]
pub fn prepare_package_assets(manifest_dir: &Path) -> PathBuf {
    let out_dir = env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR");
    let assets = Path::new(&out_dir).join("vescpkg");
    for line in copy_package_assets_directives(manifest_dir, &assets) {
        println!("{line}");
    }
    assets
}

fn copy_package_assets_directives(manifest_dir: &Path, assets: &Path) -> Vec<String> {
    let package = manifest_dir.join("package");
    if assets.exists() {
        fs::remove_dir_all(assets).expect("clear package asset directory");
    }
    fs::create_dir_all(assets).expect("create package asset directory");

    let mut rerun_paths = Vec::new();
    if package.exists() {
        rerun_paths.push(package.clone());
        copy_asset_tree(&package, assets, &package, &mut rerun_paths).expect("copy package assets");
    } else {
        let cargo_toml = manifest_dir.join("Cargo.toml");
        if cargo_toml.exists() {
            rerun_paths.push(cargo_toml);
        }
    }
    rerun_paths
        .into_iter()
        .map(|path| format!("cargo::rerun-if-changed={}", path.display()))
        .collect()
}

fn copy_asset_tree(
    source: &Path,
    destination: &Path,
    root: &Path,
    rerun_paths: &mut Vec<PathBuf>,
) -> std::io::Result<()> {
    let mut entries = fs::read_dir(source)?.collect::<std::io::Result<Vec<_>>>()?;
    entries.sort_by_key(std::fs::DirEntry::file_name);

    for entry in entries {
        let source = entry.path();
        let relative = source.strip_prefix(root).map_err(|error| {
            std::io::Error::other(format!(
                "asset `{}` is outside package root `{}`: {error}",
                source.display(),
                root.display()
            ))
        })?;
        if relative == Path::new("src/package_lib.bin") {
            return Err(std::io::Error::other(
                "package asset `src/package_lib.bin` conflicts with the native payload",
            ));
        }
        let destination = destination.join(entry.file_name());
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            rerun_paths.push(source.clone());
            fs::create_dir_all(&destination)?;
            copy_asset_tree(&source, &destination, root, rerun_paths)?;
        } else if file_type.is_file() {
            rerun_paths.push(source.clone());
            fs::copy(source, destination)?;
        } else {
            return Err(std::io::Error::other(format!(
                "package asset `{}` must be a regular file or directory",
                source.display()
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deleted_package_assets_do_not_survive_a_rebuild() {
        let root = env::temp_dir().join(format!("vescpkg-build-support-{}", std::process::id()));
        let manifest = root.join("manifest");
        let source = manifest.join("package/README.md");
        let assets = root.join("assets");
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(source.parent().expect("package directory")).expect("create package");
        fs::write(&source, "old description").expect("write package asset");

        let _ = copy_package_assets_directives(&manifest, &assets);
        fs::remove_file(source).expect("remove package asset");
        let _ = copy_package_assets_directives(&manifest, &assets);

        assert!(!assets.join("README.md").exists());
        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn nested_package_assets_are_copied_deleted_and_emit_rerun_directives() {
        let root = env::temp_dir().join(format!(
            "vescpkg-build-support-nested-{}",
            std::process::id()
        ));
        let manifest = root.join("manifest");
        let source = manifest.join("package/lib/config/defaults.lisp");
        let readme = manifest.join("package/README.md");
        let assets = root.join("assets");
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(source.parent().expect("package directory")).expect("create package");
        fs::write(&source, "(define x 1)\n").expect("write nested package asset");
        fs::write(&readme, "readme\n").expect("write root package asset");

        let directives = copy_package_assets_directives(&manifest, &assets);
        assert_eq!(
            directives,
            vec![
                format!(
                    "cargo::rerun-if-changed={}",
                    manifest.join("package").display()
                ),
                format!("cargo::rerun-if-changed={}", readme.display()),
                format!(
                    "cargo::rerun-if-changed={}",
                    manifest.join("package/lib").display()
                ),
                format!(
                    "cargo::rerun-if-changed={}",
                    manifest.join("package/lib/config").display()
                ),
                format!("cargo::rerun-if-changed={}", source.display()),
            ]
        );
        assert_eq!(
            fs::read_to_string(assets.join("lib/config/defaults.lisp"))
                .expect("copied nested asset"),
            "(define x 1)\n"
        );

        fs::remove_file(source).expect("remove nested package asset");
        let _ = copy_package_assets_directives(&manifest, &assets);
        assert!(!assets.join("lib/config/defaults.lisp").exists());
        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn missing_package_dir_does_not_emit_nonexistent_rerun_path() {
        let root = env::temp_dir().join(format!(
            "vescpkg-build-support-missing-{}",
            std::process::id()
        ));
        let manifest = root.join("manifest");
        let assets = root.join("assets");
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&manifest).expect("create manifest dir");

        let without_cargo_toml = copy_package_assets_directives(&manifest, &assets);
        assert!(
            without_cargo_toml.is_empty(),
            "missing package/ and Cargo.toml must not emit rerun-if-changed on nonexistent paths: {without_cargo_toml:?}"
        );

        let cargo_toml = manifest.join("Cargo.toml");
        fs::write(&cargo_toml, "[package]\nname = \"x\"\n").expect("write Cargo.toml");
        let with_cargo_toml = copy_package_assets_directives(&manifest, &assets);
        assert_eq!(
            with_cargo_toml,
            vec![format!("cargo::rerun-if-changed={}", cargo_toml.display())]
        );
        assert!(
            with_cargo_toml
                .iter()
                .all(|line| !line.contains(&manifest.join("package").display().to_string())),
            "missing package/ directory must not be watched"
        );

        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn arm_linker_directives_write_script_without_workspace_relative_path() {
        let root =
            env::temp_dir().join(format!("vescpkg-build-support-out-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).expect("create out dir");

        let directives = arm_linker_directives(&root);
        let script = root.join("vescpkg-link.ld");
        assert_eq!(
            fs::read(&script).expect("bundled linker script"),
            LINKER_SCRIPT
        );
        assert_eq!(
            directives.first().map(String::as_str),
            Some(format!("cargo::rustc-link-search=native={}", root.display()).as_str())
        );
        assert_eq!(
            directives.last().map(String::as_str),
            Some("cargo::rustc-link-arg-bins=-Tvescpkg-link.ld")
        );
        assert!(
            directives
                .iter()
                .skip(1)
                .all(|line| line.starts_with("cargo::rustc-link-arg-bins=")),
            "all linker args must be scoped to binaries: {directives:?}"
        );

        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn external_crate_links_on_arm_without_workspace_linker_script() {
        let root =
            env::temp_dir().join(format!("vescpkg-build-support-ext-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let src_dir = root.join("src");
        let cargo_dir = root.join(".cargo");
        fs::create_dir_all(&src_dir).expect("create external crate src");
        fs::create_dir_all(&cargo_dir).expect("create external crate .cargo");

        let build_support_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
        fs::write(
            cargo_dir.join("config.toml"),
            "[target.thumbv7em-none-eabihf]\nlinker = \"arm-none-eabi-gcc\"\n",
        )
        .expect("write .cargo/config.toml");
        fs::write(
            root.join("Cargo.toml"),
            format!(
                "[package]\nname = \"ext-pkg-smoke\"\nversion = \"0.1.0\"\nedition = \"2024\"\n\n[build-dependencies]\nvescpkg-build-support = {{ path = {:?} }}\n",
                build_support_dir.display()
            ),
        )
        .expect("write Cargo.toml");
        fs::write(
            root.join("build.rs"),
            "fn main() { vescpkg_build_support::build_current_package(); }\n",
        )
        .expect("write build.rs");
        fs::write(
            src_dir.join("main.rs"),
            "#![no_std]\n#![no_main]\n#[panic_handler]\nfn panic(_: &core::panic::PanicInfo<'_>) -> ! { loop {} }\n#[unsafe(no_mangle)]\npub extern \"C\" fn init() {}\n",
        )
        .expect("write main.rs");

        let status = std::process::Command::new(env!("CARGO"))
            .current_dir(&root)
            .args(["build", "--offline", "--target", "thumbv7em-none-eabihf"])
            .env("CARGO_TARGET_DIR", root.join("target"))
            .status()
            .expect("invoke cargo build for external crate");
        assert!(status.success(), "external ARM link failed: {status}");

        let _ = fs::remove_dir_all(root);
    }
}
