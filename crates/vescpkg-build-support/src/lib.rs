//! Shared Cargo build-script support for VESC package examples.

use std::env;
use std::fs;
use std::path::Path;

const LINKER_SCRIPT: &[u8] = include_bytes!("../vescpkg-link.ld");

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
    let mut directives = [
        "-nostartfiles",
        "-static",
        "-mcpu=cortex-m4",
        "-mthumb",
        "-mfloat-abi=hard",
        "-mfpu=fpv4-sp-d16",
        "-Wl,--emit-relocs",
        "-Wl,--gc-sections",
        "-Wl,--undefined=init",
    ]
    .into_iter()
    .map(|arg| format!("cargo::rustc-link-arg={arg}"))
    .collect::<Vec<_>>();
    directives.push(format!(
        "cargo::rustc-link-arg=-T{}",
        linker_script.display()
    ));
    directives
}

/// Prepare a clean generated-asset directory and copy static package assets into it.
///
/// # Panics
///
/// Panics when Cargo did not set `OUT_DIR` or package assets cannot be prepared.
#[must_use]
pub fn prepare_package_assets(manifest_dir: &Path) -> std::path::PathBuf {
    let out_dir = env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR");
    let assets = Path::new(&out_dir).join("vescpkg");
    copy_package_assets(manifest_dir, &assets);
    assets
}

fn copy_package_assets(manifest_dir: &Path, assets: &Path) {
    let package = manifest_dir.join("package");
    println!("cargo::rerun-if-changed={}", package.display());
    if assets.exists() {
        fs::remove_dir_all(assets).expect("clear package asset directory");
    }
    fs::create_dir_all(assets).expect("create package asset directory");
    if package.exists() {
        copy_asset_tree(&package, assets, &package).expect("copy package assets");
    }
}

fn copy_asset_tree(source: &Path, destination: &Path, root: &Path) -> std::io::Result<()> {
    for entry in fs::read_dir(source)? {
        let entry = entry?;
        let source = entry.path();
        let relative = source
            .strip_prefix(root)
            .expect("asset is below package root");
        if relative == Path::new("src/package_lib.bin") {
            return Err(std::io::Error::other(
                "package asset `src/package_lib.bin` conflicts with the native payload",
            ));
        }
        let destination = destination.join(entry.file_name());
        let file_type = entry.file_type()?;
        if file_type.is_dir() {
            fs::create_dir_all(&destination)?;
            copy_asset_tree(&source, &destination, root)?;
        } else if file_type.is_file() {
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

        copy_package_assets(&manifest, &assets);
        fs::remove_file(source).expect("remove package asset");
        copy_package_assets(&manifest, &assets);

        assert!(!assets.join("README.md").exists());
        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn nested_package_assets_are_copied_and_deleted() {
        let root = env::temp_dir().join(format!(
            "vescpkg-build-support-nested-{}",
            std::process::id()
        ));
        let manifest = root.join("manifest");
        let source = manifest.join("package/lib/config/defaults.lisp");
        let assets = root.join("assets");
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(source.parent().expect("package directory")).expect("create package");
        fs::write(&source, "(define x 1)\n").expect("write package asset");

        copy_package_assets(&manifest, &assets);
        assert_eq!(
            fs::read_to_string(assets.join("lib/config/defaults.lisp"))
                .expect("copied nested asset"),
            "(define x 1)\n"
        );

        fs::remove_file(source).expect("remove nested package asset");
        copy_package_assets(&manifest, &assets);
        assert!(!assets.join("lib/config/defaults.lisp").exists());
        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn bundled_linker_script_matches_canonical_scripts() {
        assert_eq!(
            LINKER_SCRIPT,
            include_bytes!("../../cargo-vescpkg/src/vescpkg-link.ld")
        );
        assert_eq!(
            LINKER_SCRIPT,
            include_bytes!("../../../examples/vescpkg-link.ld")
        );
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
            directives.last().map(String::as_str),
            Some(format!("cargo::rustc-link-arg=-T{}", script.display()).as_str())
        );

        fs::remove_dir_all(root).expect("remove test directory");
    }

    #[test]
    fn external_crate_links_on_arm_without_workspace_linker_script() {
        let root =
            env::temp_dir().join(format!("vescpkg-build-support-ext-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let src_dir = root.join("src");
        fs::create_dir_all(&src_dir).expect("create external crate src");

        let build_support_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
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
            "fn main() { vescpkg_build_support::build_package(std::path::Path::new(env!(\"CARGO_MANIFEST_DIR\"))); }\n",
        )
        .expect("write build.rs");
        fs::write(
            src_dir.join("main.rs"),
            "#![no_std]\n#![no_main]\n#[panic_handler]\nfn panic(_: &core::panic::PanicInfo<'_>) -> ! { loop {} }\n#[unsafe(no_mangle)]\npub extern \"C\" fn init() {}\n",
        )
        .expect("write main.rs");

        let status = std::process::Command::new(env!("CARGO"))
            .args([
                "build",
                "--offline",
                "--target",
                "thumbv7em-none-eabihf",
                "--manifest-path",
            ])
            .arg(root.join("Cargo.toml"))
            .env("CARGO_TARGET_DIR", root.join("target"))
            .status()
            .expect("invoke cargo build for external crate");
        assert!(status.success(), "external ARM link failed: {status}");

        let _ = fs::remove_dir_all(root);
    }
}
