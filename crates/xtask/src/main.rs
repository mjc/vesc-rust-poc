//! Workspace Cargo task runner replacing `Makefile` and shell helper scripts.

use std::env;
use std::ffi::{OsStr, OsString};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::{SystemTime, UNIX_EPOCH};

const ARM_TARGET: &str = "thumbv7em-none-eabihf";
const CLIPPY_FLAGS: &[&str] = &["-D", "warnings"];
const CLIPPY_PEDANTIC_FLAGS: &[&str] = &["-D", "warnings", "-W", "clippy::pedantic"];
const PEDANTIC_PACKAGES: &[&str] = &[
    "vesc-protocol",
    "vescpkg-derive",
    "float-out-boy-protocol",
    "keel-protocol",
    "keel-core",
    "keel-sim",
    "vescpkg-build-support",
    "vescpkg-rs-sys",
    "vescpkg-rs-units",
    "vescpkg-rs",
    "vescpkg-client",
    "vescpkg-fob",
    "vesc-ui-schema",
    "qml-components",
    "vesc-ui-macros",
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
    let result = parse_args(&args).and_then(|task| match task {
        Task::Help => {
            print_usage();
            Ok(())
        }
        task => execute_task(task),
    });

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SimpleTask {
    Fmt,
    ArmNoallocCheck,
    ArmMathCheck,
    ArmAllocCheck,
    ArmAllocMathCheck,
    ArmEmbeddedHalCheck,
    Test,
    ReleaseEepromTest,
    MathTest,
    AllocMathTest,
    EmbeddedHalTest,
    DocTest,
    DocAll,
    PackageOnly,
    Clean,
}

impl SimpleTask {
    fn cargo_args(self) -> &'static [&'static str] {
        match self {
            Self::Fmt => &["fmt", "--all", "--check"],
            Self::ArmNoallocCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
            ],
            Self::ArmMathCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "math",
            ],
            Self::ArmAllocCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "alloc",
            ],
            Self::ArmAllocMathCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "alloc math",
            ],
            Self::ArmEmbeddedHalCheck => &[
                "check",
                "-p",
                "vescpkg-rs",
                "--target",
                ARM_TARGET,
                "--no-default-features",
                "--features",
                "embedded-hal",
            ],
            Self::Test => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "--workspace",
                "--features",
                "test-support",
            ],
            Self::ReleaseEepromTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vesc-example-float-out-boy",
                "--release",
                "--features",
                "test-support",
                "-E",
                "test(flywheel_and_handtest_restore_claim_eeprom_read_lock)",
            ],
            Self::MathTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vescpkg-rs",
                "--features",
                "test-support math",
            ],
            Self::AllocMathTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vescpkg-rs",
                "--features",
                "test-support alloc math",
            ],
            Self::EmbeddedHalTest => &[
                "nextest",
                "run",
                "--no-pager",
                "--failure-output",
                "immediate-final",
                "-p",
                "vescpkg-rs",
                "--features",
                "test-support embedded-hal",
            ],
            Self::DocTest => &["test", "--doc", "--workspace"],
            Self::DocAll => &["doc", "--workspace", "--all-features", "--no-deps"],
            Self::PackageOnly => &[
                "run",
                "-p",
                "cargo-vescpkg",
                "--",
                "build",
                "-p",
                "vesc-example-float-out-boy",
            ],
            Self::Clean => &["clean"],
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
enum DeployTarget {
    Auto,
    Profile(String),
    Device(String),
    Address(String),
    DeviceAndAddress { device: String, address: String },
    Usb,
    Port(String),
}

#[derive(Debug, PartialEq, Eq)]
struct DeployInvocation {
    package: Option<String>,
    target: DeployTarget,
    forwarded_args: Vec<String>,
    show_help_or_version: bool,
}

#[derive(Debug, PartialEq, Eq)]
enum Task {
    Help,
    Simple(SimpleTask),
    Check,
    CheckFull,
    Clippy,
    ClippyPedantic,
    VescpkgRsSysTargetCheck,
    ThumbDispatchSmoke,
    ArmGates,
    ArmClippy,
    SafeExampleCheck,
    FobElfAudit(Option<PathBuf>),
    FobContactReplay(Vec<String>),
    FobContactScore(Vec<String>),
    Package,
    PackageExamples,
    FobProductionLoc(Vec<String>),
    Deploy(DeployInvocation),
}

fn parse_args(args: &[String]) -> Result<Task, String> {
    let (name, rest) = match args.split_first() {
        None => return Ok(Task::Check),
        Some((name, rest)) => (name.as_str(), rest),
    };
    match name {
        "-h" | "--help" | "help" => Ok(Task::Help),
        "fmt" => no_args(name, rest, Task::Simple(SimpleTask::Fmt)),
        "arm-noalloc-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmNoallocCheck)),
        "arm-math-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmMathCheck)),
        "arm-alloc-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmAllocCheck)),
        "arm-alloc-math-check" => no_args(name, rest, Task::Simple(SimpleTask::ArmAllocMathCheck)),
        "arm-embedded-hal-check" => {
            no_args(name, rest, Task::Simple(SimpleTask::ArmEmbeddedHalCheck))
        }
        "test" => no_args(name, rest, Task::Simple(SimpleTask::Test)),
        "release-eeprom-test" => no_args(name, rest, Task::Simple(SimpleTask::ReleaseEepromTest)),
        "math-test" => no_args(name, rest, Task::Simple(SimpleTask::MathTest)),
        "alloc-math-test" => no_args(name, rest, Task::Simple(SimpleTask::AllocMathTest)),
        "embedded-hal-test" => no_args(name, rest, Task::Simple(SimpleTask::EmbeddedHalTest)),
        "doc-test" => no_args(name, rest, Task::Simple(SimpleTask::DocTest)),
        "doc-all" => no_args(name, rest, Task::Simple(SimpleTask::DocAll)),
        "package-only" => no_args(name, rest, Task::Simple(SimpleTask::PackageOnly)),
        "clean" => no_args(name, rest, Task::Simple(SimpleTask::Clean)),
        "check" => no_args(name, rest, Task::Check),
        "check-full" | "pre-commit" => no_args(name, rest, Task::CheckFull),
        "clippy" => no_args(name, rest, Task::Clippy),
        "clippy-pedantic" => no_args(name, rest, Task::ClippyPedantic),
        "vescpkg-rs-sys-target-check" => no_args(name, rest, Task::VescpkgRsSysTargetCheck),
        "thumb-dispatch-smoke" => no_args(name, rest, Task::ThumbDispatchSmoke),
        "arm-gates" => no_args(name, rest, Task::ArmGates),
        "arm-clippy" => no_args(name, rest, Task::ArmClippy),
        "safe-example-check" => no_args(name, rest, Task::SafeExampleCheck),
        "fob-elf-audit" => match rest {
            [] => Ok(Task::FobElfAudit(None)),
            [path] => Ok(Task::FobElfAudit(Some(PathBuf::from(path)))),
            _ => Err("usage: cargo xtask fob-elf-audit [ELF_PATH]".to_owned()),
        },
        "fob-contact-replay" => Ok(Task::FobContactReplay(rest.to_vec())),
        "fob-contact-score" => Ok(Task::FobContactScore(rest.to_vec())),
        "package" => no_args(name, rest, Task::Package),
        "package-examples" => no_args(name, rest, Task::PackageExamples),
        "fob-production-loc" => Ok(Task::FobProductionLoc(rest.to_vec())),
        "deploy" => parse_deploy(rest).map(Task::Deploy),
        other => Err(format!(
            "unknown xtask `{other}` (run `cargo xtask --help`)"
        )),
    }
}

fn no_args(name: &str, rest: &[String], task: Task) -> Result<Task, String> {
    match rest {
        [] => Ok(task),
        _ => Err(format!(
            "task `{name}` does not accept extra arguments: {rest:?}"
        )),
    }
}

fn parse_deploy(rest: &[String]) -> Result<DeployInvocation, String> {
    let mut package = None;
    let mut target = DeployTarget::Auto;
    let mut forwarded_args = Vec::new();
    let mut show_help_or_version = false;
    let mut args = rest.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--" => {
                forwarded_args.push(arg.clone());
                forwarded_args.extend(args.by_ref().cloned());
                break;
            }
            "-h" | "--help" | "-V" | "--version" => {
                show_help_or_version = true;
                forwarded_args.push(arg.clone());
            }
            "-p" | "--package" => {
                let value = next_deploy_value(&mut args, arg)?;
                package = Some(value.clone());
                forwarded_args.extend([arg.clone(), value]);
            }
            "--device-profile" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Profile(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--device" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Device(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--address" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Address(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--usb" => {
                target = set_deploy_target(target, DeployTarget::Usb)?;
                forwarded_args.push(arg.clone());
            }
            "--port" => {
                let value = next_deploy_value(&mut args, arg)?;
                target = set_deploy_target(target, DeployTarget::Port(value.clone()))?;
                forwarded_args.extend([arg.clone(), value]);
            }
            "--manifest-path" | "--target" | "--profile" | "--features" => {
                let value = next_deploy_value(&mut args, arg)?;
                forwarded_args.extend([arg.clone(), value]);
            }
            _ if arg.starts_with("--package=") => {
                package = Some(value_after_equals(arg, "--package")?);
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--device-profile=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Profile(value_after_equals(arg, "--device-profile")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--device=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Device(value_after_equals(arg, "--device")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--address=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Address(value_after_equals(arg, "--address")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("--port=") => {
                target = set_deploy_target(
                    target,
                    DeployTarget::Port(value_after_equals(arg, "--port")?),
                )?;
                forwarded_args.push(arg.clone());
            }
            _ if arg.starts_with("-p") => {
                if let Some(pkg) = arg.strip_prefix("-p") {
                    package = Some(pkg.to_owned());
                }
                forwarded_args.push(arg.clone());
            }
            _ => forwarded_args.push(arg.clone()),
        }
    }
    Ok(DeployInvocation {
        package,
        target,
        forwarded_args,
        show_help_or_version,
    })
}

fn next_deploy_value<'a>(
    args: &mut impl Iterator<Item = &'a String>,
    flag: &str,
) -> Result<String, String> {
    match args.next() {
        Some(value) => Ok(value.clone()),
        None => Err(format!("missing value for `{flag}`")),
    }
}

fn value_after_equals(arg: &str, flag: &str) -> Result<String, String> {
    match arg.split_once('=') {
        Some((_, value)) if !value.is_empty() => Ok(value.to_owned()),
        _ => Err(format!("missing value for `{flag}`")),
    }
}

fn set_deploy_target(current: DeployTarget, next: DeployTarget) -> Result<DeployTarget, String> {
    match (current, next) {
        (DeployTarget::Auto, next) => Ok(next),
        (DeployTarget::Device(device), DeployTarget::Address(address))
        | (DeployTarget::Address(address), DeployTarget::Device(device)) => {
            Ok(DeployTarget::DeviceAndAddress { device, address })
        }
        _ => Err("deploy target flags cannot be combined".to_owned()),
    }
}

fn execute_task(task: Task) -> Result<(), String> {
    match task {
        Task::Help => {
            print_usage();
            Ok(())
        }
        Task::Simple(simple) => cargo_status(&repo_root()?, simple.cargo_args()),
        Task::Check => run_check(&repo_root()?),
        Task::CheckFull => run_check_full(&repo_root()?),
        Task::Clippy => run_clippy(&repo_root()?),
        Task::ClippyPedantic => run_clippy_pedantic(&repo_root()?),
        Task::VescpkgRsSysTargetCheck => run_vescpkg_rs_sys_target_check(&repo_root()?),
        Task::ThumbDispatchSmoke => run_thumb_dispatch_smoke(&repo_root()?),
        Task::ArmGates => run_arm_gates(&repo_root()?),
        Task::ArmClippy => run_arm_clippy(&repo_root()?),
        Task::SafeExampleCheck => run_safe_example_check(&repo_root()?),
        Task::FobElfAudit(path) => run_fob_elf_audit(&repo_root()?, path),
        Task::FobContactReplay(args) => run_vescpkg_fob(&repo_root()?, "contact-replay", &args),
        Task::FobContactScore(args) => run_vescpkg_fob(&repo_root()?, "contact-score", &args),
        Task::Package => {
            run_check(&repo_root()?)?;
            cargo_status(&repo_root()?, SimpleTask::PackageOnly.cargo_args())
        }
        Task::PackageExamples => run_package_examples(&repo_root()?),
        Task::FobProductionLoc(args) => run_fob_production_loc(&repo_root()?, &args),
        Task::Deploy(invocation) => run_deploy(&repo_root()?, invocation),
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
    cargo_status(root, SimpleTask::Fmt.cargo_args())?;
    run_clippy(root)?;
    cargo_status(root, SimpleTask::Test.cargo_args())?;
    cargo_status(root, SimpleTask::DocTest.cargo_args())
}

fn run_check_full(root: &Path) -> Result<(), String> {
    run_check(root)?;
    run_arm_gates(root)?;
    run_safe_example_check(root)?;
    cargo_status(root, SimpleTask::ReleaseEepromTest.cargo_args())?;
    cargo_status(root, SimpleTask::MathTest.cargo_args())?;
    cargo_status(root, SimpleTask::AllocMathTest.cargo_args())?;
    cargo_status(root, SimpleTask::EmbeddedHalTest.cargo_args())?;
    cargo_status(root, SimpleTask::DocAll.cargo_args())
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

    // Keel's build script and vescpkg-keel's release integration tests depend
    // on cargo-vescpkg. Check those crates with `--no-deps` so the host CLI's
    // legacy audit modules keep their existing workspace lint policy.
    for package in ["keel", "vescpkg-keel", "vesc-ui-codegen"] {
        let mut no_deps = vec![
            "clippy",
            "-p",
            package,
            "--all-targets",
            "--all-features",
            "--no-deps",
            "--",
        ];
        no_deps.extend_from_slice(CLIPPY_PEDANTIC_FLAGS);
        cargo_status(root, &no_deps)?;
    }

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
    cargo_status(root, SimpleTask::ArmNoallocCheck.cargo_args())?;
    run_arm_clippy(root)?;
    cargo_status(root, SimpleTask::ArmMathCheck.cargo_args())?;
    cargo_status(root, SimpleTask::ArmAllocCheck.cargo_args())?;
    cargo_status(root, SimpleTask::ArmAllocMathCheck.cargo_args())?;
    cargo_status(root, SimpleTask::ArmEmbeddedHalCheck.cargo_args())?;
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

fn run_vescpkg_fob(root: &Path, subcommand: &str, args: &[String]) -> Result<(), String> {
    let program = cargo_program();
    run_vescpkg_fob_with(&program, root, subcommand, args)
}

fn run_vescpkg_fob_with(
    program: &OsStr,
    root: &Path,
    subcommand: &str,
    args: &[String],
) -> Result<(), String> {
    let owned_args = build_vescpkg_fob_args(subcommand, args);
    let mut cmd = Command::new(program);
    cmd.current_dir(root).args(&owned_args);
    command_status(&mut cmd)
}

fn build_vescpkg_fob_args(subcommand: &str, args: &[String]) -> Vec<String> {
    let mut owned_args = Vec::with_capacity(6 + args.len());
    owned_args.extend([
        "run".to_owned(),
        "-q".to_owned(),
        "-p".to_owned(),
        "vescpkg-fob".to_owned(),
        "--".to_owned(),
        subcommand.to_owned(),
    ]);
    owned_args.extend(args.iter().cloned());
    owned_args
}

fn run_fob_elf_audit(root: &Path, elf: Option<PathBuf>) -> Result<(), String> {
    match elf {
        None => {
            cargo_status(root, SimpleTask::PackageOnly.cargo_args())?;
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
        Some(elf) => {
            let resolved = resolve_caller_path(&elf)?;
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
    }
}

fn resolve_caller_path(candidate: &Path) -> Result<PathBuf, String> {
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
    invocation: DeployInvocation,
    env_device_name: Option<&str>,
    env_device_address: Option<&str>,
) -> Result<Vec<String>, String> {
    let mut owned_args = vec![
        "run".to_owned(),
        "-p".to_owned(),
        "cargo-vescpkg".to_owned(),
        "--".to_owned(),
        "deploy".to_owned(),
    ];
    if !invocation.show_help_or_version {
        if invocation.package.is_none() {
            owned_args.push("-p".to_owned());
            owned_args.push("vesc-example-float-out-boy".to_owned());
        }
        match invocation.target {
            DeployTarget::Auto => match (
                env_device_name.filter(|name| !name.is_empty()),
                env_device_address.filter(|address| !address.is_empty()),
            ) {
                (Some(name), None) => {
                    owned_args.push("--device".to_owned());
                    owned_args.push(name.to_owned());
                }
                (None, Some(address)) => {
                    owned_args.push("--address".to_owned());
                    owned_args.push(address.to_owned());
                }
                (None, None) => {}
                (Some(_), Some(_)) => {
                    return Err(
                        "both DEVICE_NAME and DEVICE_ADDRESS are set; choose one deploy target"
                            .to_owned(),
                    );
                }
            },
            DeployTarget::Profile(_)
            | DeployTarget::Device(_)
            | DeployTarget::Address(_)
            | DeployTarget::DeviceAndAddress { .. }
            | DeployTarget::Usb
            | DeployTarget::Port(_) => {}
        }
    }

    owned_args.extend(invocation.forwarded_args);
    Ok(owned_args)
}

fn run_deploy(root: &Path, invocation: DeployInvocation) -> Result<(), String> {
    let device_name = env::var("DEVICE_NAME").ok();
    let device_address = env::var("DEVICE_ADDRESS").ok();
    let owned_args = build_deploy_args(
        invocation,
        device_name.as_deref(),
        device_address.as_deref(),
    )?;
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
    let stripped = strip_rust_comments_and_strings(source);
    let compact: String = stripped
        .chars()
        .filter(|ch| !ch.is_ascii_whitespace())
        .collect();
    compact.contains("#![forbid(unsafe_code)]") || compact.contains("#![deny(unsafe_code)]")
}

fn strip_rust_comments_and_strings(source: &str) -> String {
    let bytes = source.as_bytes();
    let mut out = String::with_capacity(source.len());
    let mut idx = 0;

    while idx < bytes.len() {
        // Line comment `//...`
        if bytes.get(idx..idx + 2) == Some(b"//") {
            idx += 2;
            while idx < bytes.len() && bytes[idx] != b'\n' {
                idx += 1;
            }
            out.push(' ');
            continue;
        }
        // Nested block comment `/* ... */`
        if bytes.get(idx..idx + 2) == Some(b"/*") {
            idx += 2;
            let mut depth = 1usize;
            while idx < bytes.len() && depth > 0 {
                if bytes.get(idx..idx + 2) == Some(b"/*") {
                    depth += 1;
                    idx += 2;
                } else if bytes.get(idx..idx + 2) == Some(b"*/") {
                    depth -= 1;
                    idx += 2;
                } else {
                    idx += 1;
                }
            }
            out.push(' ');
            continue;
        }
        // Raw string literal `r"..."` / `r#"..."#` / `br#"..."#` / `cr#"..."#`
        if let Some((prefix_len, hashes)) = raw_string_prefix(bytes, idx) {
            idx += prefix_len;
            while idx < bytes.len() {
                if bytes[idx] == b'"' {
                    let closing_end = idx + 1 + hashes;
                    if bytes
                        .get(idx + 1..closing_end)
                        .is_some_and(|slice| slice.iter().all(|&b| b == b'#'))
                    {
                        idx = closing_end;
                        break;
                    }
                }
                idx += 1;
            }
            out.push(' ');
            continue;
        }
        // Normal or byte/C string literal `"..."`
        if bytes[idx] == b'"' {
            idx += 1;
            while idx < bytes.len() {
                if bytes[idx] == b'\\' {
                    idx = (idx + 2).min(bytes.len());
                } else if bytes[idx] == b'"' {
                    idx += 1;
                    break;
                } else {
                    idx += 1;
                }
            }
            out.push(' ');
            continue;
        }
        // Character literal `'x'` / `'\n'` (avoid swallowing lifetimes like `'a`)
        if bytes[idx] == b'\''
            && let Some(char_lit_len) = char_literal_len(bytes, idx)
        {
            idx += char_lit_len;
            out.push(' ');
            continue;
        }

        if let Some(ch) = source.get(idx..).and_then(|s| s.chars().next()) {
            out.push(ch);
            idx += ch.len_utf8();
        } else {
            break;
        }
    }
    out
}

fn raw_string_prefix(bytes: &[u8], idx: usize) -> Option<(usize, usize)> {
    let prev_is_ident = idx
        .checked_sub(1)
        .and_then(|p| bytes.get(p))
        .is_some_and(|&b| b.is_ascii_alphanumeric() || b == b'_');
    if prev_is_ident {
        return None;
    }
    let after_prefix = if bytes.get(idx) == Some(&b'r') {
        1
    } else if bytes.get(idx..idx + 2) == Some(b"br") || bytes.get(idx..idx + 2) == Some(b"cr") {
        2
    } else {
        return None;
    };
    let mut pos = idx + after_prefix;
    let mut hashes = 0usize;
    while bytes.get(pos) == Some(&b'#') {
        hashes += 1;
        pos += 1;
    }
    (bytes.get(pos) == Some(&b'"')).then_some((pos + 1 - idx, hashes))
}

fn char_literal_len(bytes: &[u8], idx: usize) -> Option<usize> {
    let after_quote = idx + 1;
    if bytes.get(after_quote) == Some(&b'\\') {
        let mut pos = after_quote + 2;
        while pos < bytes.len() && pos <= idx + 12 {
            if bytes[pos] == b'\'' {
                return Some(pos + 1 - idx);
            }
            if bytes[pos] == b'\n' {
                return None;
            }
            pos += 1;
        }
        None
    } else if let Some(&ch) = bytes.get(after_quote)
        && ch != b'\''
        && ch != b'\n'
        && bytes.get(after_quote + 1) == Some(&b'\'')
    {
        Some(3)
    } else {
        None
    }
}

fn contains_sys_crate_reference(text: &str) -> bool {
    const PREFIX: &[u8] = b"vescpkg";
    const SUFFIX: &[u8] = b"sys";
    const WINDOW_LEN: usize = PREFIX.len() + 1 + 2 + 1 + SUFFIX.len();

    text.as_bytes()
        .windows(WINDOW_LEN)
        .any(|window| match window {
            [
                prefix @ ..,
                first_separator,
                b'r',
                b's',
                second_separator,
                b's',
                b'y',
                b's',
            ] => {
                prefix.starts_with(PREFIX)
                    && is_crate_separator(first_separator)
                    && is_crate_separator(second_separator)
            }
            _ => false,
        })
}

fn is_crate_separator(byte: &u8) -> bool {
    *byte == b'-' || *byte == b'_'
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
        let Some(tail) = rest.get(pos + expected_offset.len()..) else {
            break;
        };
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
    match captured.is_empty() {
        true => None,
        false => Some(captured),
    }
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
    #[cfg(unix)]
    use std::os::unix::fs::PermissionsExt as _;

    use super::{
        DeployTarget, SimpleTask, Task, TempDir, build_deploy_args, build_vescpkg_fob_args,
        contains_bx_r1, contains_sys_crate_reference, function_disassembly,
        has_forbid_or_deny_unsafe, manifest_slot_index, parse_args, repo_root,
        run_safe_example_check, run_vescpkg_fob_with, verify_thumb_dispatch,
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
        assert!(has_forbid_or_deny_unsafe(
            "// comment\n#![forbid(unsafe_code)]\n"
        ));
        assert!(!has_forbid_or_deny_unsafe("// #![forbid(unsafe_code)]\n"));
        assert!(!has_forbid_or_deny_unsafe("/* #![deny(unsafe_code)] */\n"));
        assert!(!has_forbid_or_deny_unsafe(
            "/* outer /* inner */ #![forbid(unsafe_code)] */\n"
        ));
        assert!(!has_forbid_or_deny_unsafe(
            "const S: &str = \"#![forbid(unsafe_code)]\";\n"
        ));
        assert!(!has_forbid_or_deny_unsafe(
            "const R: &str = r#\"#![deny(unsafe_code)]\"#;\n"
        ));
        assert!(!has_forbid_or_deny_unsafe("fn main() {}\n"));
        assert!(contains_sys_crate_reference("vescpkg-rs-sys = \"0.1\""));
        assert!(contains_sys_crate_reference("use vescpkg_rs_sys::raw;"));
        assert!(contains_sys_crate_reference("vescpkg-rs_sys = \"0.1\""));
        assert!(contains_sys_crate_reference("vescpkg_rs-sys = \"0.1\""));

        run_safe_example_check(&repo_root().expect("repo root"))
            .expect("workspace safe examples should pass");
    }

    #[test]
    fn parse_args_defaults_to_check_and_accepts_help_aliases() {
        assert_eq!(parse_args(&[]), Ok(Task::Check));
        for help in ["-h", "--help", "help"] {
            assert_eq!(parse_args(&[help.to_owned()]), Ok(Task::Help));
        }
        assert_eq!(parse_args(&["pre-commit".to_owned()]), Ok(Task::CheckFull));
        assert_eq!(
            parse_args(&["fmt".to_owned()]),
            Ok(Task::Simple(SimpleTask::Fmt))
        );
    }

    #[test]
    fn parse_args_rejects_unknown_and_extra_zero_arg_arguments() {
        assert_eq!(
            parse_args(&["missing".to_owned()]),
            Err("unknown xtask `missing` (run `cargo xtask --help`)".to_owned())
        );
        assert!(parse_args(&["clean".to_owned(), "extra".to_owned()]).is_err());
    }

    #[test]
    fn parse_args_typed_deploy_flags_and_rejects_invalid_target_input() {
        let parsed = parse_args(&[
            "deploy".to_owned(),
            "-p".to_owned(),
            "vesc-example-loopback".to_owned(),
            "--device".to_owned(),
            "VESC BLE UART".to_owned(),
        ])
        .expect("valid deploy invocation");
        match parsed {
            Task::Deploy(invocation) => {
                assert_eq!(invocation.package.as_deref(), Some("vesc-example-loopback"));
                assert_eq!(
                    invocation.target,
                    DeployTarget::Device("VESC BLE UART".to_owned())
                );
            }
            task => panic!("expected deploy task, got {task:?}"),
        }
        assert!(parse_args(&["deploy".to_owned(), "--device".to_owned()]).is_err());
        assert!(parse_args(&["deploy".to_owned(), "--address".to_owned()]).is_err());
        assert!(parse_args(&["deploy".to_owned(), "--device-profile".to_owned()]).is_err());
        let combined = parse_args(&[
            "deploy".to_owned(),
            "--device=one".to_owned(),
            "--address=two".to_owned(),
        ])
        .expect("combined --device and --address");
        match combined {
            Task::Deploy(invocation) => assert_eq!(
                invocation.target,
                DeployTarget::DeviceAndAddress {
                    device: "one".to_owned(),
                    address: "two".to_owned(),
                }
            ),
            task => panic!("expected deploy task, got {task:?}"),
        }
        let profile = parse_args(&[
            "deploy".to_owned(),
            "--device-profile=bench-pintv".to_owned(),
        ])
        .expect("profile deploy invocation");
        match profile {
            Task::Deploy(invocation) => assert_eq!(
                invocation.target,
                DeployTarget::Profile("bench-pintv".to_owned())
            ),
            task => panic!("expected deploy task, got {task:?}"),
        }
        assert!(
            parse_args(&[
                "deploy".to_owned(),
                "--device-profile=bench".to_owned(),
                "--device=one".to_owned(),
            ])
            .is_err()
        );
        assert!(
            parse_args(&[
                "deploy".to_owned(),
                "--usb".to_owned(),
                "--device=one".to_owned(),
            ])
            .is_err()
        );
        let address = parse_args(&[
            "deploy".to_owned(),
            "--address=AA:BB:CC:DD:EE:FF".to_owned(),
        ])
        .expect("address deploy invocation");
        match address {
            Task::Deploy(invocation) => assert_eq!(
                invocation.target,
                DeployTarget::Address("AA:BB:CC:DD:EE:FF".to_owned())
            ),
            task => panic!("expected deploy task, got {task:?}"),
        }
    }

    #[test]
    fn deploy_defaults_to_float_out_boy_and_honors_explicit_package() {
        let default = parse_args(&["deploy".to_owned()]).expect("deploy");
        let Task::Deploy(default) = default else {
            panic!("expected deploy")
        };
        let default_args = build_deploy_args(default, Some("VESC BLE UART"), None).expect("args");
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

        let explicit = parse_args(&["deploy".to_owned(), "--skip-qml".to_owned()]).expect("deploy");
        let Task::Deploy(explicit) = explicit else {
            panic!("expected deploy")
        };
        let extra_flag_args =
            build_deploy_args(explicit, Some("VESC BLE UART"), None).expect("args");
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
                "--skip-qml",
            ]
        );

        let explicit_package =
            parse_args(&["deploy".to_owned(), "-pvesc-example-loopback".to_owned()])
                .expect("deploy");
        let Task::Deploy(explicit_package) = explicit_package else {
            panic!("expected deploy")
        };
        let explicit_pkg_with_env =
            build_deploy_args(explicit_package, Some("VESC BLE UART"), None).expect("args");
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

        let explicit_target = parse_args(&[
            "deploy".to_owned(),
            "-p".to_owned(),
            "vesc-example-loopback".to_owned(),
            "--usb".to_owned(),
        ])
        .expect("deploy");
        let Task::Deploy(explicit_target) = explicit_target else {
            panic!("expected deploy")
        };
        let override_args = build_deploy_args(
            explicit_target,
            Some("VESC BLE UART"),
            Some("AA:BB:CC:DD:EE:FF"),
        )
        .expect("args");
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

        let help = parse_args(&["deploy".to_owned(), "--help".to_owned()]).expect("deploy");
        let Task::Deploy(help) = help else {
            panic!("expected deploy")
        };
        let help_args = build_deploy_args(help, Some("VESC BLE UART"), None).expect("args");
        assert_eq!(
            help_args,
            vec!["run", "-p", "cargo-vescpkg", "--", "deploy", "--help"]
        );

        let device_named_like_flag =
            parse_args(&["deploy".to_owned(), "--device".to_owned(), "-p".to_owned()])
                .expect("deploy");
        let Task::Deploy(device_named_like_flag) = device_named_like_flag else {
            panic!("expected deploy")
        };
        let device_named_like_flag =
            build_deploy_args(device_named_like_flag, Some("Ignored"), None).expect("args");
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

    #[test]
    fn fob_contact_tasks_build_vescpkg_fob_forwarder_args() {
        assert_eq!(
            parse_args(&[
                "fob-contact-replay".to_owned(),
                "fixture.json".to_owned(),
                "--json".to_owned(),
            ]),
            Ok(Task::FobContactReplay(vec![
                "fixture.json".to_owned(),
                "--json".to_owned(),
            ]))
        );
        assert_eq!(
            parse_args(&[
                "fob-contact-score".to_owned(),
                "capture.csv".to_owned(),
                "--cruise-gate".to_owned(),
            ]),
            Ok(Task::FobContactScore(vec![
                "capture.csv".to_owned(),
                "--cruise-gate".to_owned(),
            ]))
        );
        assert_eq!(
            build_vescpkg_fob_args(
                "contact-replay",
                &["fixture.json".to_owned(), "--json".to_owned()]
            ),
            vec![
                "run",
                "-q",
                "-p",
                "vescpkg-fob",
                "--",
                "contact-replay",
                "fixture.json",
                "--json",
            ]
        );
        assert_eq!(
            build_vescpkg_fob_args("contact-score", &["capture.csv".to_owned()]),
            vec![
                "run",
                "-q",
                "-p",
                "vescpkg-fob",
                "--",
                "contact-score",
                "capture.csv",
            ]
        );
    }

    #[cfg(unix)]
    #[test]
    fn fob_contact_forwarders_preserve_cwd_args_and_exit_status() {
        let root = repo_root().expect("repo root");
        let temp = TempDir::new("xtask-fob-forwarder").expect("temp dir");
        let log_path = temp.path().join("invocations.log");
        let script_path = temp.path().join("fake-cargo.sh");
        let script = format!(
            "#!/bin/sh\nprintf '%s\\n' \"$PWD\" \"$*\" > \"{}\"\nfor arg in \"$@\"; do\n  if [ \"$arg\" = \"--fail\" ]; then\n    exit 2\n  fi\ndone\n",
            log_path.display()
        );
        std::fs::write(&script_path, script).expect("write fake cargo script");
        let mut perms = std::fs::metadata(&script_path)
            .expect("script metadata")
            .permissions();
        perms.set_mode(0o755);
        std::fs::set_permissions(&script_path, perms).expect("chmod fake cargo script");

        run_vescpkg_fob_with(
            script_path.as_os_str(),
            &root,
            "contact-replay",
            &["--help".to_owned()],
        )
        .expect("zero exit status should succeed");
        let recorded = std::fs::read_to_string(&log_path).expect("read recorded invocation");
        let mut lines = recorded.lines();
        let recorded_cwd = lines.next().expect("recorded cwd");
        let recorded_args = lines.next().expect("recorded args");
        assert_eq!(
            std::fs::canonicalize(recorded_cwd).expect("canonical recorded cwd"),
            std::fs::canonicalize(&root).expect("canonical root")
        );
        assert_eq!(
            recorded_args,
            "run -q -p vescpkg-fob -- contact-replay --help"
        );

        let err = run_vescpkg_fob_with(
            script_path.as_os_str(),
            &root,
            "contact-score",
            &["--fail".to_owned()],
        )
        .expect_err("non-zero exit status should propagate");
        assert!(err.contains("failed with"), "unexpected error: {err}");
    }
}
