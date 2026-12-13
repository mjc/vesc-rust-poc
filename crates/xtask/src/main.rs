//! Workspace Cargo task runner replacing `Makefile` and shell helper scripts.

use std::env;
use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::{SystemTime, UNIX_EPOCH};

/// Exact bit-pattern float comparison for host tests.
#[cfg(test)]
#[macro_export]
macro_rules! assert_f32_eq {
    ($left:expr, $right:expr $(,)?) => {{
        let left_val: f32 = $left;
        let right_val: f32 = $right;
        assert_eq!(
            left_val.to_bits(),
            right_val.to_bits(),
            "f32 bits mismatch: {left_val} vs {right_val}"
        );
    }};
}

mod contact_replay;
mod contact_score;
mod trail;

const ARM_TARGET: &str = "thumbv7em-none-eabihf";
const CLIPPY_FLAGS: &[&str] = &["-D", "warnings"];
const CLIPPY_PEDANTIC_FLAGS: &[&str] = &["-D", "warnings", "-W", "clippy::pedantic"];
const PEDANTIC_PACKAGES: &[&str] = &[
    "vesc-protocol",
    "vescpkg-derive",
    "float-out-boy-protocol",
    "keel-core",
    "keel-sim",
    "vescpkg-build-support",
    "vescpkg-rs-sys",
    "vescpkg-rs-units",
    "vescpkg-rs",
    "vesc-example-alloc-smoke",
    "vesc-example-control-loop-smoke",
    "vesc-example-float-out-boy",
];
const ARM_CLIPPY_PACKAGES: &[&str] = &[
    "vesc-example-alloc-smoke",
    "vesc-example-control-loop-smoke",
    "keel",
    "vesc-example-float-out-boy",
];
const SAFE_EXAMPLES: &[&str] = &[
    "examples/alloc-smoke",
    "examples/control-loop-smoke",
    "crates/keel",
    "examples/float-out-boy",
];
const PACKAGING_EXAMPLES: &[&str] = &[
    "vesc-example-float-out-boy",
    "vesc-example-alloc-smoke",
    "vesc-example-control-loop-smoke",
    "keel",
];

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        None => run_task("check", &[]),
        Some("-h" | "--help" | "help") => {
            print_usage();
            Ok(())
        }
        Some(task) => run_task(task, &args[1..]),
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("xtask error: {error}");
            ExitCode::from(1)
        }
    }
}

fn print_usage() {
    println!(
        "\
Usage: cargo xtask <TASK> [ARGS...]

Tasks:
  check                        fmt, clippy, workspace tests, and doc-test (default)
  check-full                   check, arm-gates, safe-example-check, release/feature tests, doc-all
  pre-commit                   alias for check-full
  fmt                          cargo fmt --all --check
  clippy                       pedantic, target, ARM, and workspace clippy checks
  clippy-pedantic              clippy::pedantic across core crates and examples
  vescpkg-rs-sys-target-check  verify zero normal deps and thumbv7em check
  thumb-dispatch-smoke         lower thumbv7em bitcode and verify VescIf dispatch offsets
  arm-gates                    all ARM target checks, thumb smoke, and representative package builds
  arm-noalloc-check            check vescpkg-rs without default features on thumbv7em
  arm-clippy                   pedantic clippy for vescpkg-rs-sys and release ARM examples
  arm-math-check               check vescpkg-rs --features math on thumbv7em
  arm-alloc-check              check vescpkg-rs --features alloc on thumbv7em
  arm-alloc-math-check         check vescpkg-rs --features 'alloc math' on thumbv7em
  arm-embedded-hal-check       check vescpkg-rs --features embedded-hal on thumbv7em
  safe-example-check           verify safe examples deny/forbid unsafe and avoid -sys
  fob-elf-audit [ELF]          run Float Out Boy ARM ELF section, builtin, and stack audit
  fob-contact-replay [ARGS...] replay Profile 2 54 B CCM dumps or lossless JSON/bin fixtures
  fob-contact-score [ARGS...]  score one or more fob-contact-log CSV captures against Phase 2 gates
  test                         cargo nextest run --workspace --features test-support
  release-eeprom-test          release EEPROM lock regression test
  math-test                    vescpkg-rs math feature test suite
  alloc-math-test              vescpkg-rs alloc+math feature test suite
  embedded-hal-test            vescpkg-rs embedded-hal feature test suite
  doc-test                     cargo test --doc --workspace
  doc-all                      cargo doc --workspace --all-features --no-deps
  package                      check + build and audit Float Out Boy .vescpkg
  package-only                 build and audit Float Out Boy .vescpkg without running check
  package-examples             build all representative example packages
  fob-production-loc [ARGS...] count Float Out Boy production Rust LOC via tools/fob-production-rust
  deploy [-p PKG] [--device N|--address A]  build and deploy a package (default: vesc-example-float-out-boy)
  clean                        cargo clean"
    );
}

const SIMPLE_CARGO_TASKS: &[(&str, &[&str])] = &[
    ("fmt", &["fmt", "--all", "--check"]),
    (
        "arm-noalloc-check",
        &[
            "check",
            "-p",
            "vescpkg-rs",
            "--target",
            ARM_TARGET,
            "--no-default-features",
        ],
    ),
    (
        "arm-math-check",
        &[
            "check",
            "-p",
            "vescpkg-rs",
            "--target",
            ARM_TARGET,
            "--no-default-features",
            "--features",
            "math",
        ],
    ),
    (
        "arm-alloc-check",
        &[
            "check",
            "-p",
            "vescpkg-rs",
            "--target",
            ARM_TARGET,
            "--no-default-features",
            "--features",
            "alloc",
        ],
    ),
    (
        "arm-alloc-math-check",
        &[
            "check",
            "-p",
            "vescpkg-rs",
            "--target",
            ARM_TARGET,
            "--no-default-features",
            "--features",
            "alloc math",
        ],
    ),
    (
        "arm-embedded-hal-check",
        &[
            "check",
            "-p",
            "vescpkg-rs",
            "--target",
            ARM_TARGET,
            "--no-default-features",
            "--features",
            "embedded-hal",
        ],
    ),
    (
        "test",
        &[
            "nextest",
            "run",
            "--workspace",
            "--features",
            "test-support",
        ],
    ),
    (
        "release-eeprom-test",
        &[
            "nextest",
            "run",
            "-p",
            "vesc-example-float-out-boy",
            "--release",
            "--features",
            "test-support",
            "-E",
            "test(flywheel_and_handtest_restore_claim_eeprom_read_lock)",
        ],
    ),
    (
        "math-test",
        &[
            "nextest",
            "run",
            "-p",
            "vescpkg-rs",
            "--features",
            "test-support math",
        ],
    ),
    (
        "alloc-math-test",
        &[
            "nextest",
            "run",
            "-p",
            "vescpkg-rs",
            "--features",
            "test-support alloc math",
        ],
    ),
    (
        "embedded-hal-test",
        &[
            "nextest",
            "run",
            "-p",
            "vescpkg-rs",
            "--features",
            "test-support embedded-hal",
        ],
    ),
    ("doc-test", &["test", "--doc", "--workspace"]),
    (
        "doc-all",
        &["doc", "--workspace", "--all-features", "--no-deps"],
    ),
    (
        "package-only",
        &[
            "run",
            "-p",
            "cargo-vescpkg",
            "--",
            "build",
            "-p",
            "vesc-example-float-out-boy",
        ],
    ),
    ("clean", &["clean"]),
];

fn run_task(task: &str, rest: &[String]) -> Result<(), String> {
    let root = repo_root()?;
    if let Some((_, cargo_args)) = SIMPLE_CARGO_TASKS.iter().find(|(name, _)| *name == task) {
        ensure_no_extra_args(task, rest)?;
        return cargo_status(&root, cargo_args);
    }

    match task {
        "check" => {
            ensure_no_extra_args(task, rest)?;
            run_check(&root)
        }
        "check-full" | "pre-commit" => {
            ensure_no_extra_args(task, rest)?;
            run_check_full(&root)
        }
        "clippy" => {
            ensure_no_extra_args(task, rest)?;
            run_clippy(&root)
        }
        "clippy-pedantic" => {
            ensure_no_extra_args(task, rest)?;
            run_clippy_pedantic(&root)
        }
        "vescpkg-rs-sys-target-check" => {
            ensure_no_extra_args(task, rest)?;
            run_vescpkg_rs_sys_target_check(&root)
        }
        "thumb-dispatch-smoke" => {
            ensure_no_extra_args(task, rest)?;
            run_thumb_dispatch_smoke(&root)
        }
        "arm-clippy" => {
            ensure_no_extra_args(task, rest)?;
            run_arm_clippy(&root)
        }
        "arm-gates" => {
            ensure_no_extra_args(task, rest)?;
            run_arm_gates(&root)
        }
        "safe-example-check" => {
            ensure_no_extra_args(task, rest)?;
            run_safe_example_check(&root)
        }
        "fob-elf-audit" => run_fob_elf_audit(&root, rest),
        "fob-contact-replay" => contact_replay::run_fob_contact_replay(rest),
        "fob-contact-score" => contact_score::run_fob_contact_score(rest),
        "package" => {
            ensure_no_extra_args(task, rest)?;
            run_check(&root)?;
            run_task("package-only", &[])
        }
        "package-examples" => {
            ensure_no_extra_args(task, rest)?;
            run_package_examples(&root)
        }
        "fob-production-loc" => run_fob_production_loc(&root, rest),
        "deploy" => run_deploy(&root, rest),
        other => Err(format!(
            "unknown xtask `{other}` (run `cargo xtask --help`)"
        )),
    }
}

fn ensure_no_extra_args(task: &str, rest: &[String]) -> Result<(), String> {
    if rest.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "task `{task}` does not accept extra arguments: {rest:?}"
        ))
    }
}

fn repo_root() -> Result<PathBuf, String> {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .ok_or_else(|| "failed to resolve repository root from CARGO_MANIFEST_DIR".to_owned())
}

fn cargo_program() -> OsString {
    env::var_os("CARGO").unwrap_or_else(|| OsString::from("cargo"))
}

fn run_check(root: &Path) -> Result<(), String> {
    run_task("fmt", &[])?;
    run_clippy(root)?;
    run_task("test", &[])?;
    run_task("doc-test", &[])
}

fn run_check_full(root: &Path) -> Result<(), String> {
    run_check(root)?;
    run_arm_gates(root)?;
    run_safe_example_check(root)?;
    run_task("release-eeprom-test", &[])?;
    run_task("math-test", &[])?;
    run_task("alloc-math-test", &[])?;
    run_task("embedded-hal-test", &[])?;
    run_task("doc-all", &[])
}

fn run_clippy(root: &Path) -> Result<(), String> {
    run_clippy_pedantic(root)?;
    run_vescpkg_rs_sys_target_check(root)?;
    run_arm_clippy(root)?;
    let mut args = vec![
        "clippy",
        "--workspace",
        "--all-targets",
        "--all-features",
        "--",
    ];
    args.extend_from_slice(CLIPPY_FLAGS);
    cargo_status(root, &args)
}

fn run_clippy_pedantic(root: &Path) -> Result<(), String> {
    let mut args = vec!["clippy"];
    for package in PEDANTIC_PACKAGES {
        args.push("-p");
        args.push(package);
    }
    args.extend_from_slice(&["--all-targets", "--all-features", "--"]);
    args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &args)?;

    // Keel's host build script depends on cargo-vescpkg. Check the crate
    // itself here. Its SDK dependencies are listed above, and the host CLI
    // retains the workspace lint policy in run_clippy.
    let mut keel = vec![
        "clippy",
        "-p",
        "keel",
        "--all-targets",
        "--all-features",
        "--no-deps",
        "--",
    ];
    keel.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &keel)?;

    // `--all-features` enables `alloc`, so also check the supported host test
    // helpers without it; conditional imports can otherwise escape this gate.
    let mut host_args = vec![
        "clippy",
        "-p",
        "vescpkg-rs",
        "--all-targets",
        "--no-default-features",
        "--features",
        "test-support",
        "--",
    ];
    host_args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &host_args)
}

fn run_vescpkg_rs_sys_target_check(root: &Path) -> Result<(), String> {
    let tree = cargo_output(
        root,
        &[
            "tree",
            "-p",
            "vescpkg-rs-sys",
            "--edges",
            "normal",
            "--no-default-features",
            "--prefix",
            "none",
        ],
    )?;
    let line_count = tree.lines().filter(|line| !line.trim().is_empty()).count();
    if line_count != 1 {
        return Err(format!(
            "vescpkg-rs-sys must have no normal dependencies, found {line_count} dependency lines:\n{tree}"
        ));
    }

    cargo_status(
        root,
        &[
            "check",
            "-p",
            "vescpkg-rs-sys",
            "--target",
            ARM_TARGET,
            "--no-default-features",
        ],
    )
}

fn run_arm_clippy(root: &Path) -> Result<(), String> {
    let mut sys_args = vec![
        "clippy",
        "-p",
        "vescpkg-rs-sys",
        "--target",
        ARM_TARGET,
        "--no-default-features",
        "--",
    ];
    sys_args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
    cargo_status(root, &sys_args)?;

    for package in ARM_CLIPPY_PACKAGES {
        let mut args = vec![
            "clippy",
            "-p",
            package,
            "--bin",
            package,
            "--release",
            "--target",
            ARM_TARGET,
        ];
        if *package == "keel" {
            // Keep host packaging code out of the ARM lint group.
            args.push("--no-deps");
        }
        args.push("--");
        args.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
        cargo_status(root, &args)?;
    }
    Ok(())
}

fn run_arm_gates(root: &Path) -> Result<(), String> {
    run_vescpkg_rs_sys_target_check(root)?;
    run_thumb_dispatch_smoke(root)?;
    run_task("arm-noalloc-check", &[])?;
    run_arm_clippy(root)?;
    run_task("arm-math-check", &[])?;
    run_task("arm-alloc-check", &[])?;
    run_task("arm-alloc-math-check", &[])?;
    run_task("arm-embedded-hal-check", &[])?;
    run_package_examples(root)
}

fn run_package_examples(root: &Path) -> Result<(), String> {
    for package in PACKAGING_EXAMPLES {
        cargo_status(
            root,
            &["run", "-p", "cargo-vescpkg", "--", "build", "-p", package],
        )?;
    }
    Ok(())
}

fn run_fob_elf_audit(root: &Path, rest: &[String]) -> Result<(), String> {
    match rest {
        [] => {
            run_task("package-only", &[])?;
            cargo_status(
                root,
                &[
                    "run",
                    "-p",
                    "cargo-vescpkg",
                    "--",
                    "elf-audit",
                    "--deny-panic",
                    "-p",
                    "vesc-example-float-out-boy",
                ],
            )
        }
        [elf] => {
            let resolved = resolve_caller_path(elf)?;
            let elf_arg = format!("--elf={}", resolved.display());
            cargo_status(
                root,
                &[
                    "run",
                    "-p",
                    "cargo-vescpkg",
                    "--",
                    "elf-audit",
                    "--deny-panic",
                    &elf_arg,
                ],
            )
        }
        _ => Err("usage: cargo xtask fob-elf-audit [ELF_PATH]".to_owned()),
    }
}

fn resolve_caller_path(path: &str) -> Result<PathBuf, String> {
    let candidate = Path::new(path);
    if candidate.is_absolute() {
        return Ok(candidate.to_path_buf());
    }
    env::current_dir()
        .map(|cwd| cwd.join(candidate))
        .map_err(|error| format!("failed to resolve current directory: {error}"))
}

fn run_fob_production_loc(root: &Path, rest: &[String]) -> Result<(), String> {
    let temp = TempDir::new("fob-production")?;
    let source = Path::new("examples/float-out-boy/src");
    let destination = temp.path().join(source);
    let src_arg = source.to_string_lossy().into_owned();
    let dst_arg = destination.to_string_lossy().into_owned();
    cargo_status(
        root,
        &[
            "run",
            "--quiet",
            "--manifest-path",
            "tools/fob-production-rust/Cargo.toml",
            "--",
            &src_arg,
            &dst_arg,
        ],
    )?;

    let tokei_path = temp.path().to_string_lossy().into_owned();
    let mut command = if command_available("tokei") {
        let mut cmd = Command::new("tokei");
        cmd.arg(&tokei_path).args(["--types", "Rust"]);
        cmd
    } else {
        let mut cmd = Command::new("nix");
        cmd.args(["run", "nixpkgs#tokei", "--", &tokei_path, "--types", "Rust"]);
        cmd
    };
    command.current_dir(root).args(rest);
    command_status(&mut command)
}

fn build_deploy_args(
    rest: &[String],
    env_device_name: Option<&str>,
    env_device_address: Option<&str>,
) -> Vec<String> {
    let mut owned_args = vec![
        "run".to_owned(),
        "-p".to_owned(),
        "cargo-vescpkg".to_owned(),
        "--".to_owned(),
        "deploy".to_owned(),
    ];
    let mut has_explicit_package = false;
    let mut has_explicit_target = false;
    let mut wants_help_or_version = false;
    let mut skip_value = false;

    for arg in rest {
        if skip_value {
            skip_value = false;
            continue;
        }
        if arg == "--" {
            break;
        }
        match arg.as_str() {
            "-h" | "--help" | "-V" | "--version" => wants_help_or_version = true,
            "-p" | "--package" => {
                has_explicit_package = true;
                skip_value = true;
            }
            "--device" | "--address" | "--port" => {
                has_explicit_target = true;
                skip_value = true;
            }
            "--usb" => {
                has_explicit_target = true;
            }
            "--manifest-path" | "--target" | "--profile" | "--features" => {
                skip_value = true;
            }
            _ => {
                if arg.starts_with("--package=")
                    || (arg.starts_with("-p") && !arg.starts_with("--"))
                {
                    has_explicit_package = true;
                } else if arg.starts_with("--device=")
                    || arg.starts_with("--address=")
                    || arg.starts_with("--port=")
                {
                    has_explicit_target = true;
                }
            }
        }
    }

    if !wants_help_or_version {
        if !has_explicit_package {
            owned_args.push("-p".to_owned());
            owned_args.push("vesc-example-float-out-boy".to_owned());
        }
        if !has_explicit_target {
            if let Some(name) = env_device_name
                && !name.is_empty()
            {
                owned_args.push("--device".to_owned());
                owned_args.push(name.to_owned());
            }
            if let Some(address) = env_device_address
                && !address.is_empty()
            {
                owned_args.push("--address".to_owned());
                owned_args.push(address.to_owned());
            }
        }
    }

    owned_args.extend(rest.iter().cloned());
    owned_args
}

fn run_deploy(root: &Path, rest: &[String]) -> Result<(), String> {
    let device_name = env::var("DEVICE_NAME").ok();
    let device_address = env::var("DEVICE_ADDRESS").ok();
    let owned_args = build_deploy_args(rest, device_name.as_deref(), device_address.as_deref());
    let refs: Vec<&str> = owned_args.iter().map(String::as_str).collect();
    cargo_status(root, &refs)
}

fn run_safe_example_check(root: &Path) -> Result<(), String> {
    for rel in SAFE_EXAMPLES {
        let example_dir = root.join(rel);
        let cargo_toml = example_dir.join("Cargo.toml");
        if !cargo_toml.is_file() {
            return Err(format!(
                "missing example manifest: {}",
                cargo_toml.display()
            ));
        }
        let src_dir = example_dir.join("src");
        if !src_dir.join("main.rs").is_file() && !src_dir.join("lib.rs").is_file() {
            return Err(format!(
                "missing src/main.rs or src/lib.rs in {}",
                example_dir.display()
            ));
        }

        let mut files = Vec::new();
        collect_files(&src_dir, &mut files)?;
        let mut has_unsafe_guard = false;
        for file in &files {
            let bytes = fs::read(file)
                .map_err(|error| format!("failed to read `{}`: {error}", file.display()))?;
            let contents = String::from_utf8_lossy(&bytes);
            if file
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("rs"))
                && has_forbid_or_deny_unsafe(&contents)
            {
                has_unsafe_guard = true;
            }
            if contains_sys_crate_reference(&contents) {
                return Err(format!(
                    "safe example reaches vescpkg-rs-sys in {}",
                    file.display()
                ));
            }
        }
        if !has_unsafe_guard {
            return Err(format!(
                "safe example missing `#![forbid(unsafe_code)]` or `#![deny(unsafe_code)]`: {}",
                example_dir.display()
            ));
        }
        let manifest = read_text(&cargo_toml)?;
        if contains_sys_crate_reference(&manifest) {
            return Err(format!(
                "safe example reaches vescpkg-rs-sys in {}",
                cargo_toml.display()
            ));
        }
    }

    Ok(())
}

fn has_forbid_or_deny_unsafe(source: &str) -> bool {
    source.contains("#![forbid(unsafe_code)]") || source.contains("#![deny(unsafe_code)]")
}

fn contains_sys_crate_reference(text: &str) -> bool {
    const PREFIX: &[u8] = b"vescpkg";
    const SUFFIX: &[u8] = b"sys";
    const WINDOW_LEN: usize = PREFIX.len() + 1 + 2 + 1 + SUFFIX.len();

    text.as_bytes().windows(WINDOW_LEN).any(|window| {
        window.starts_with(PREFIX)
            && matches!(window[7], b'-' | b'_')
            && &window[8..10] == b"rs"
            && matches!(window[10], b'-' | b'_')
            && &window[11..14] == SUFFIX
    })
}

fn run_thumb_dispatch_smoke(root: &Path) -> Result<(), String> {
    let temp = TempDir::new("thumb-dispatch-smoke")?;
    let mut cmd = Command::new(cargo_program());
    cmd.current_dir(root)
        .env("CARGO_TARGET_DIR", temp.path())
        .args([
            "rustc",
            "-p",
            "vescpkg-rs-sys",
            "--target",
            ARM_TARGET,
            "--no-default-features",
            "--lib",
            "--release",
            "--",
            "--emit=llvm-bc",
            "-C",
            "link-dead-code=yes",
        ]);
    command_status(&mut cmd)?;

    let release_dir = temp.path().join(ARM_TARGET).join("release");
    let bitcode = find_first_matching(&release_dir, &|path| {
        path.file_name()
            .and_then(|name| name.to_str())
            .is_some_and(|name| name.starts_with("vescpkg_rs_sys-"))
            && path
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("bc"))
    })?
    .ok_or_else(|| "failed to locate vescpkg_rs_sys LLVM bitcode output".to_owned())?;

    let manifest = find_first_matching(&release_dir.join("build"), &|path| {
        path.file_name().and_then(|name| name.to_str()) == Some("c_vesc_if.rs")
    })?
    .ok_or_else(|| "failed to locate generated c_vesc_if.rs".to_owned())?;

    let llvm_dir = resolve_sysroot_llvm_dir(root)?;
    let object = temp.path().join("vescpkg-rs-sys.o");
    command_status(
        Command::new(llvm_dir.join("llc"))
            .arg(format!("-mtriple={ARM_TARGET}"))
            .arg("-filetype=obj")
            .arg(&bitcode)
            .arg("-o")
            .arg(&object),
    )?;
    let disassembly = command_stdout(
        Command::new(llvm_dir.join("llvm-objdump"))
            .args(["-d", "--symbol-description"])
            .arg(&object),
    )?;
    let manifest_text = read_text(&manifest)?;
    verify_thumb_dispatch(&manifest_text, &disassembly)
}

fn resolve_sysroot_llvm_dir(root: &Path) -> Result<PathBuf, String> {
    let rustc = env::var_os("RUSTC").unwrap_or_else(|| OsString::from("rustc"));
    let version = command_stdout(Command::new(&rustc).current_dir(root).arg("-vV"))?;
    let host = version
        .lines()
        .find_map(|line| line.strip_prefix("host: "))
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .ok_or_else(|| "failed to determine rustc host tuple".to_owned())?;
    let sysroot = command_stdout(
        Command::new(&rustc)
            .current_dir(root)
            .args(["--print", "sysroot"]),
    )?;
    let llvm_dir = PathBuf::from(sysroot.trim())
        .join("lib")
        .join("rustlib")
        .join(host)
        .join("bin");
    if !llvm_dir.is_dir() {
        return Err(format!(
            "missing sysroot LLVM bin dir `{}` (install llvm-tools-preview)",
            llvm_dir.display()
        ));
    }
    Ok(llvm_dir)
}

fn verify_thumb_dispatch(manifest: &str, disassembly: &str) -> Result<(), String> {
    for (symbol, slot_name) in [
        ("sleep_us", "sleep_us"),
        ("can_transmit_sid", "can_transmit_sid"),
        ("can_get_status_msg_id", "can_get_status_msg_id"),
        ("printf", "printf"),
        ("f_i", "f_i"),
        ("system_time_ticks", "system_time_ticks"),
        ("thread_set_priority", "thread_set_priority"),
    ] {
        let slot = manifest_slot_index(manifest, slot_name)?;
        let expected_offset = format!("#0x{:x}", slot * 4);
        let block = function_disassembly(disassembly, symbol).ok_or_else(|| {
            format!("missing `{symbol}` disassembly block in thumb-dispatch-smoke")
        })?;
        let has_ldr_offset = block
            .lines()
            .any(|line| line.contains("ldr.w") && line_has_exact_offset(line, &expected_offset));
        if !has_ldr_offset {
            return Err(format!(
                "`{symbol}` disassembly missing `ldr.w ... {expected_offset}` (slot {slot})"
            ));
        }
    }

    let sleep_block = function_disassembly(disassembly, "sleep_us")
        .ok_or_else(|| "missing `sleep_us` disassembly block".to_owned())?;
    if !contains_bx_r1(&sleep_block) {
        return Err("`sleep_us` missing `bx r1` indirect branch".to_owned());
    }

    let ticks_block = function_disassembly(disassembly, "system_time_ticks")
        .ok_or_else(|| "missing `system_time_ticks` disassembly block".to_owned())?;
    if !ticks_block.contains("cbz") || !ticks_block.contains("blx") {
        return Err("`system_time_ticks` missing `cbz`/`blx` dispatch sequence".to_owned());
    }

    let status_block = function_disassembly(disassembly, "can_get_status_msg_id")
        .ok_or_else(|| "missing `can_get_status_msg_id` disassembly block".to_owned())?;
    if !status_block.contains("cbz") {
        return Err("`can_get_status_msg_id` missing `cbz` null check".to_owned());
    }
    Ok(())
}

fn line_has_exact_offset(line: &str, expected_offset: &str) -> bool {
    let mut rest = line;
    while let Some(pos) = rest.find(expected_offset) {
        let tail = &rest[pos + expected_offset.len()..];
        if !tail
            .bytes()
            .next()
            .is_some_and(|byte| byte.is_ascii_alphanumeric() || byte == b'_')
        {
            return true;
        }
        rest = tail;
    }
    false
}

fn contains_bx_r1(block: &str) -> bool {
    block.lines().any(|line| {
        let tokens: Vec<&str> = line.split_whitespace().collect();
        tokens.windows(2).any(|pair| pair == ["bx", "r1"])
    })
}

fn manifest_slot_index(manifest: &str, slot_name: &str) -> Result<usize, String> {
    let prefix = format!("crate::VescIfSlot::with_header_line(\"{slot_name}\",");
    for line in manifest.lines() {
        let Some((_, after)) = line.split_once(&prefix) else {
            continue;
        };
        let digits: String = after
            .trim_start()
            .chars()
            .take_while(char::is_ascii_digit)
            .collect();
        if digits.is_empty() {
            return Err(format!(
                "invalid byte offset for `{slot_name}` ({line}): missing digits"
            ));
        }
        let byte_offset = digits
            .parse::<usize>()
            .map_err(|error| format!("invalid byte offset for `{slot_name}` ({line}): {error}"))?;
        if byte_offset % 4 != 0 {
            return Err(format!(
                "unaligned byte offset `{byte_offset}` for `{slot_name}`"
            ));
        }
        return Ok(byte_offset / 4);
    }
    Err(format!(
        "failed to resolve slot `{slot_name}` in generated c_vesc_if.rs"
    ))
}

fn function_disassembly(disassembly: &str, symbol: &str) -> Option<String> {
    let target = format!("{symbol}>:");
    let mut captured = String::new();
    let mut in_block = false;
    for line in disassembly.lines() {
        if !in_block {
            if line.contains('<') && line.ends_with(&target) {
                in_block = true;
                captured.push_str(line);
                captured.push('\n');
            }
            continue;
        }
        if line.trim().is_empty() {
            in_block = false;
            continue;
        }
        captured.push_str(line);
        captured.push('\n');
    }
    (!captured.is_empty()).then_some(captured)
}

fn cargo_status(root: &Path, args: &[&str]) -> Result<(), String> {
    let mut cmd = Command::new(cargo_program());
    cmd.current_dir(root).args(args);
    command_status(&mut cmd)
}

fn cargo_output(root: &Path, args: &[&str]) -> Result<String, String> {
    let mut cmd = Command::new(cargo_program());
    cmd.current_dir(root).args(args);
    command_stdout(&mut cmd)
}

fn command_status(cmd: &mut Command) -> Result<(), String> {
    let status = cmd
        .status()
        .map_err(|error| format!("failed to spawn `{}`: {error}", cmd.get_program().display()))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!(
            "command `{}` failed with {status}",
            cmd.get_program().display()
        ))
    }
}

fn command_stdout(cmd: &mut Command) -> Result<String, String> {
    let output = cmd
        .output()
        .map_err(|error| format!("failed to spawn `{}`: {error}", cmd.get_program().display()))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "command `{}` failed with {}: {}",
            cmd.get_program().display(),
            output.status,
            stderr.trim()
        ));
    }
    String::from_utf8(output.stdout).map_err(|error| format!("non-UTF-8 command stdout: {error}"))
}

fn command_available(program: &str) -> bool {
    Command::new(program)
        .arg("--version")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

fn collect_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    for entry in
        fs::read_dir(dir).map_err(|error| format!("failed to read `{}`: {error}", dir.display()))?
    {
        let entry = entry.map_err(|error| format!("directory entry error: {error}"))?;
        let path = entry.path();
        if path.is_dir() {
            collect_files(&path, out)?;
        } else if path.is_file() {
            out.push(path);
        }
    }
    Ok(())
}

fn find_first_matching(
    dir: &Path,
    predicate: &dyn Fn(&Path) -> bool,
) -> Result<Option<PathBuf>, String> {
    if !dir.is_dir() {
        return Ok(None);
    }
    for entry in
        fs::read_dir(dir).map_err(|error| format!("failed to read `{}`: {error}", dir.display()))?
    {
        let entry = entry.map_err(|error| format!("directory entry error: {error}"))?;
        let path = entry.path();
        if path.is_file() && predicate(&path) {
            return Ok(Some(path));
        }
        if path.is_dir()
            && let Some(found) = find_first_matching(&path, predicate)?
        {
            return Ok(Some(found));
        }
    }
    Ok(None)
}

fn read_text(path: &Path) -> Result<String, String> {
    fs::read_to_string(path)
        .map_err(|error| format!("failed to read `{}`: {error}", path.display()))
}

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Result<Self, String> {
        let base = env::temp_dir();
        let base = if base.is_absolute() {
            base
        } else {
            env::current_dir()
                .map_err(|error| format!("failed to resolve current directory: {error}"))?
                .join(base)
        };
        let pid = std::process::id();
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |duration| duration.as_nanos());
        for attempt in 0..32u32 {
            let candidate = base.join(format!("{prefix}-{pid}-{nanos}-{attempt}"));
            match fs::create_dir(&candidate) {
                Ok(()) => return Ok(Self { path: candidate }),
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(error) => {
                    return Err(format!(
                        "failed to create temp dir `{}`: {error}",
                        candidate.display()
                    ));
                }
            }
        }
        Err(format!(
            "failed to create unique temp directory with prefix `{prefix}`"
        ))
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

#[cfg(test)]
mod tests {
    use super::{
        build_deploy_args, contains_bx_r1, contains_sys_crate_reference, function_disassembly,
        has_forbid_or_deny_unsafe, manifest_slot_index, repo_root, run_safe_example_check,
        verify_thumb_dispatch,
    };

    #[test]
    fn manifest_slot_index_parses_generated_all_slots_entry() {
        let manifest = "\
pub(crate) const ALL_SLOTS: [crate::VescIfSlot; 2] = [
    crate::VescIfSlot::with_header_line(\"other\", 396, 100),
    crate::VescIfSlot::with_header_line(\"sleep_us\", 48, 105),
];
";
        assert_eq!(manifest_slot_index(manifest, "sleep_us").expect("slot"), 12);
        assert!(manifest_slot_index(manifest, "missing").is_err());
    }

    #[test]
    fn function_disassembly_extracts_exact_block() {
        let asm = "\
00000000 <sleep_us>:
   0: ldr.w r1, [r0, #0x30]
   4: bx r1

00000008 <can_get_status_msg_id>:
   8: cbz r1, 0x10
";
        let block = function_disassembly(asm, "sleep_us").expect("sleep block");
        assert!(block.contains("ldr.w r1, [r0, #0x30]"));
        assert!(contains_bx_r1(&block));
        assert!(!block.contains("can_get_status_msg_id"));
    }

    #[test]
    fn thumb_dispatch_smoke_validator_enforces_offsets_and_branches() {
        let manifest = "\
pub(crate) const ALL_SLOTS: [crate::VescIfSlot; 7] = [
    crate::VescIfSlot::with_header_line(\"sleep_us\", 4, 10),
    crate::VescIfSlot::with_header_line(\"can_transmit_sid\", 8, 11),
    crate::VescIfSlot::with_header_line(\"can_get_status_msg_id\", 12, 12),
    crate::VescIfSlot::with_header_line(\"printf\", 16, 13),
    crate::VescIfSlot::with_header_line(\"f_i\", 20, 14),
    crate::VescIfSlot::with_header_line(\"system_time_ticks\", 24, 15),
    crate::VescIfSlot::with_header_line(\"thread_set_priority\", 28, 16),
];
";
        let asm = "\
0 <sleep_us>:
  ldr.w r1, [r0, #0x4]
  bx r1

10 <can_transmit_sid>:
  ldr.w r1, [r0, #0x8]

20 <can_get_status_msg_id>:
  ldr.w r1, [r0, #0xc]
  cbz r1, 0x24

30 <printf>:
  ldr.w r1, [r0, #0x10]

40 <f_i>:
  ldr.w r1, [r0, #0x14]

50 <system_time_ticks>:
  ldr.w r1, [r0, #0x18]
  cbz r1, 0x56
  blx r1

60 <thread_set_priority>:
  ldr.w r1, [r0, #0x1c]
";
        verify_thumb_dispatch(manifest, asm).expect("valid thumb dispatch");
        assert!(verify_thumb_dispatch(manifest, &asm.replace("bx r1", "bx r2")).is_err());
        assert!(verify_thumb_dispatch(manifest, &asm.replace("#0x1c", "#0x20")).is_err());
    }

    #[test]
    fn safe_example_checks_pass_on_workspace_examples() {
        assert!(has_forbid_or_deny_unsafe("#![forbid(unsafe_code)]\n"));
        assert!(has_forbid_or_deny_unsafe("#![deny(unsafe_code)]\n"));
        assert!(!has_forbid_or_deny_unsafe("fn main() {}\n"));
        assert!(contains_sys_crate_reference("vescpkg-rs-sys = \"0.1\""));
        assert!(contains_sys_crate_reference("use vescpkg_rs_sys::raw;"));
        assert!(contains_sys_crate_reference("vescpkg-rs_sys = \"0.1\""));
        assert!(contains_sys_crate_reference("vescpkg_rs-sys = \"0.1\""));

        run_safe_example_check(&repo_root().expect("repo root"))
            .expect("workspace safe examples should pass");
    }

    #[test]
    fn deploy_defaults_to_float_out_boy_and_honors_explicit_package() {
        let default_args = build_deploy_args(&[], Some("VESC BLE UART"), None);
        assert_eq!(
            default_args,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-float-out-boy",
                "--device",
                "VESC BLE UART",
            ]
        );

        let extra_flag_args = build_deploy_args(
            &["--skip-qml".to_owned()],
            Some("VESC BLE UART"),
            Some("AA:BB:CC:DD:EE:FF"),
        );
        assert_eq!(
            extra_flag_args,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-float-out-boy",
                "--device",
                "VESC BLE UART",
                "--address",
                "AA:BB:CC:DD:EE:FF",
                "--skip-qml",
            ]
        );

        let explicit_pkg_with_env = build_deploy_args(
            &["-pvesc-example-loopback".to_owned()],
            Some("VESC BLE UART"),
            None,
        );
        assert_eq!(
            explicit_pkg_with_env,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "--device",
                "VESC BLE UART",
                "-pvesc-example-loopback",
            ]
        );

        let override_args = build_deploy_args(
            &[
                "-p".to_owned(),
                "vesc-example-loopback".to_owned(),
                "--usb".to_owned(),
            ],
            Some("VESC BLE UART"),
            Some("AA:BB:CC:DD:EE:FF"),
        );
        assert_eq!(
            override_args,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-loopback",
                "--usb",
            ]
        );

        let help_args = build_deploy_args(&["--help".to_owned()], Some("VESC BLE UART"), None);
        assert_eq!(
            help_args,
            vec!["run", "-p", "cargo-vescpkg", "--", "deploy", "--help"]
        );

        let device_named_like_flag = build_deploy_args(
            &["--device".to_owned(), "-p".to_owned()],
            Some("Ignored"),
            None,
        );
        assert_eq!(
            device_named_like_flag,
            vec![
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "deploy",
                "-p",
                "vesc-example-float-out-boy",
                "--device",
                "-p",
            ]
        );
    }
}
