//! Compile a standalone package and decode the archive as the installer would.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn run(command: &mut Command) -> String {
    let output = command.output().expect("run package command");
    assert!(
        output.status.success(),
        "{command:?}\n{}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    String::from_utf8(output.stdout).expect("UTF-8 command output")
}

#[test]
fn standalone_init_builds_an_installable_stm32_archive() {
    let temp = tempfile::tempdir().unwrap();
    let project = temp.path().join("demo-package");
    let sdk = Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap();
    let cli = env!("CARGO_BIN_EXE_cargo-vescpkg");
    run(Command::new(cli)
        .current_dir(temp.path())
        .args(["vescpkg", "init", "demo-package", "--sdk-path"])
        .arg(sdk));

    let target = temp.path().join("build output");
    run(Command::new(env!("CARGO"))
        .current_dir(&project)
        .args(["test", "--offline"])
        .env("CARGO_TARGET_DIR", &target));

    // Neither the workspace's .cargo/config.toml nor its target directory
    // should be necessary to compile the generated package.
    let stdout = run(Command::new(cli)
        .current_dir(&project)
        .args(["vescpkg", "build"])
        .env("CARGO_NET_OFFLINE", "true")
        .env("CARGO_TARGET_DIR", &target));
    let archive = PathBuf::from(stdout.trim());
    assert_eq!(archive.extension().unwrap(), "vescpkg");
    let package = cargo_vescpkg::package_install::read_package_from_path(&archive).unwrap();
    assert_eq!(package.name, "demo package");
    let native = fs::read(archive.with_file_name("src").join("package_lib.bin")).unwrap();
    assert!(!native.is_empty());
    assert!(
        package
            .lisp_data
            .windows(native.len())
            .any(|bytes| bytes == native)
    );
}
