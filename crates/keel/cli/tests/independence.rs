//! Integration tests proving standalone package-companion independence.

#![deny(warnings, clippy::pedantic)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::env::consts::EXE_SUFFIX;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::OnceLock;

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn cargo_vescpkg_bin(root: &Path) -> PathBuf {
    static BIN: OnceLock<PathBuf> = OnceLock::new();
    BIN.get_or_init(|| {
        let out = Command::new(env!("CARGO"))
            .current_dir(root)
            .args([
                "build",
                "--quiet",
                "-p",
                "cargo-vescpkg",
                "--bin",
                "cargo-vescpkg",
                "--message-format=json",
            ])
            .output()
            .expect("build cargo-vescpkg binary");
        assert!(
            out.status.success(),
            "failed to build cargo-vescpkg binary:\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8(out.stdout).expect("utf8 cargo json output");
        for line in stdout.lines() {
            let Ok(value) = serde_json::from_str::<serde_json::Value>(line) else {
                continue;
            };
            if value.get("reason").and_then(serde_json::Value::as_str) == Some("compiler-artifact")
                && value
                    .pointer("/target/name")
                    .and_then(serde_json::Value::as_str)
                    == Some("cargo-vescpkg")
                && let Some(exe) = value.get("executable").and_then(serde_json::Value::as_str)
            {
                return PathBuf::from(exe);
            }
        }
        panic!("cargo-vescpkg executable path not found in cargo build JSON output");
    })
    .clone()
}

fn make_executable(path: &Path) {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mut permissions = fs::metadata(path).expect("binary metadata").permissions();
        permissions.set_mode(0o755);
        fs::set_permissions(path, permissions).expect("set executable permissions");
    }
    #[cfg(not(unix))]
    {
        let _ = path;
    }
}

fn compile_thirdparty_binary(bin_dir: &Path) -> PathBuf {
    let source_dir = tempfile::tempdir().expect("create thirdparty source dir");
    let source_path = source_dir.path().join("vescpkg_thirdparty.rs");
    let source = r#"
use std::env;
use std::io::{self, Write};
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("--help") {
        println!("vescpkg-thirdparty 0.1.0\nUsage: vescpkg-thirdparty [OPTIONS] [ARGS]...");
        return ExitCode::SUCCESS;
    }
    if args.first().map(String::as_str) == Some("--fail") {
        let detail = args.get(1).map_or("boom", String::as_str);
        eprintln!("thirdparty stderr: {detail}");
        return ExitCode::from(23);
    }
    for (idx, arg) in args.iter().enumerate() {
        println!("arg[{idx}]={arg}");
    }
    let _ = io::stdout().flush();
    eprintln!("thirdparty-diag: count={}", args.len());
    ExitCode::SUCCESS
}
"#;
    fs::write(&source_path, source).expect("write thirdparty source");

    let exe_path = bin_dir.join(format!("vescpkg-thirdparty{EXE_SUFFIX}"));
    let rustc = std::env::var_os("RUSTC").unwrap_or_else(|| "rustc".into());
    let compiled = Command::new(rustc)
        .arg("--edition")
        .arg("2024")
        .arg(&source_path)
        .arg("-o")
        .arg(&exe_path)
        .output()
        .expect("invoke rustc for thirdparty companion");
    assert!(
        compiled.status.success(),
        "rustc failed for vescpkg-thirdparty:\n{}",
        String::from_utf8_lossy(&compiled.stderr)
    );
    make_executable(&exe_path);
    exe_path
}

fn run_with_path(program: &Path, args: &[&str], path_dir: &Path) -> Output {
    Command::new(program)
        .args(args)
        .env("PATH", path_dir)
        .output()
        .expect("run command with isolated PATH")
}

fn assert_matches_direct(
    cargo_vescpkg: &Path,
    direct_bin: &Path,
    path_dir: &Path,
    cargo_args: &[&str],
    direct_args: &[&str],
) -> Output {
    let expected = Command::new(direct_bin)
        .args(direct_args)
        .output()
        .expect("run direct companion");
    let actual = run_with_path(cargo_vescpkg, cargo_args, path_dir);
    assert_eq!(
        actual.status.code(),
        expected.status.code(),
        "exit status mismatch for {cargo_args:?}; stderr:\n{}",
        String::from_utf8_lossy(&actual.stderr)
    );
    assert_eq!(
        actual.stdout, expected.stdout,
        "stdout mismatch for {cargo_args:?}"
    );
    assert_eq!(
        actual.stderr, expected.stderr,
        "stderr mismatch for {cargo_args:?}"
    );
    actual
}

fn assert_help_matches_direct(
    cargo_vescpkg: &Path,
    direct_bin: &Path,
    path_dir: &Path,
    cargo_args: &[&str],
    direct_args: &[&str],
    expected_usage: &str,
) {
    let output =
        assert_matches_direct(cargo_vescpkg, direct_bin, path_dir, cargo_args, direct_args);
    assert!(output.status.success());
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains(expected_usage),
        "expected {expected_usage:?} in stdout: {stdout:?}\nstderr: {:?}",
        String::from_utf8_lossy(&output.stderr)
    );
}

fn assert_keel_companion_dispatch(cargo_vescpkg: &Path, keel_bin: &Path, path_dir: &Path) {
    let cases: &[(&[&str], &[&str], &str)] = &[
        (
            &["vescpkg", "keel", "timing", "--help"],
            &["timing", "--help"],
            "Usage: vescpkg-keel timing",
        ),
        (
            &["vescpkg", "keel", "status", "--help"],
            &["status", "--help"],
            "Usage: vescpkg-keel status",
        ),
        (
            &["vescpkg", "keel-status", "--help"],
            &["status", "--help"],
            "Usage: vescpkg-keel status",
        ),
        (
            &["vescpkg", "keel-config", "--help"],
            &["config", "--help"],
            "Usage: vescpkg-keel config",
        ),
        (
            &["vescpkg", "keel-trace", "--help"],
            &["trace", "--help"],
            "Usage: vescpkg-keel trace",
        ),
        (
            &["vescpkg", "keel-timing", "--help"],
            &["timing", "--help"],
            "Usage: vescpkg-keel timing",
        ),
    ];
    for &(cargo_args, direct_args, expected_usage) in cases {
        assert_help_matches_direct(
            cargo_vescpkg,
            keel_bin,
            path_dir,
            cargo_args,
            direct_args,
            expected_usage,
        );
    }
}

#[test]
fn dispatches_keel_and_unrelated_thirdparty_companions_without_modifying_cargo_vescpkg() {
    let root = workspace_root();
    let cargo_vescpkg = cargo_vescpkg_bin(&root);
    let bin_dir = tempfile::tempdir().expect("create isolated PATH bin dir");

    let keel_bin = bin_dir.path().join(format!("vescpkg-keel{EXE_SUFFIX}"));
    fs::copy(env!("CARGO_BIN_EXE_vescpkg-keel"), &keel_bin).expect("copy vescpkg-keel binary");
    make_executable(&keel_bin);

    let thirdparty_bin = compile_thirdparty_binary(bin_dir.path());

    // 1. Dispatch `cargo vescpkg keel ...` and legacy dashed `cargo vescpkg keel-*`.
    assert_keel_companion_dispatch(&cargo_vescpkg, &keel_bin, bin_dir.path());

    // 2. Dispatch an unrelated compiled third-party executable in PATH.
    let tp_help = assert_matches_direct(
        &cargo_vescpkg,
        &thirdparty_bin,
        bin_dir.path(),
        &["vescpkg", "thirdparty", "--help"],
        &["--help"],
    );
    assert!(tp_help.status.success());
    assert!(String::from_utf8_lossy(&tp_help.stdout).contains("vescpkg-thirdparty 0.1.0"));

    let tp_spaces = assert_matches_direct(
        &cargo_vescpkg,
        &thirdparty_bin,
        bin_dir.path(),
        &["vescpkg", "thirdparty", "alpha beta", "two  spaces"],
        &["alpha beta", "two  spaces"],
    );
    assert!(tp_spaces.status.success());
    assert_eq!(tp_spaces.stdout, b"arg[0]=alpha beta\narg[1]=two  spaces\n");
    assert_eq!(tp_spaces.stderr, b"thirdparty-diag: count=2\n");

    let out_dir = tempfile::tempdir().expect("create redirected output dir");
    let redirected_path = out_dir.path().join("stdout.txt");
    let redirected_file = fs::File::create(&redirected_path).expect("create stdout target");
    let redirected = Command::new(&cargo_vescpkg)
        .args(["vescpkg", "thirdparty", "row one", "row two"])
        .env("PATH", bin_dir.path())
        .stdout(Stdio::from(redirected_file))
        .stderr(Stdio::piped())
        .output()
        .expect("run thirdparty with redirected stdout");
    assert!(redirected.status.success());
    assert_eq!(
        fs::read_to_string(&redirected_path).expect("read redirected stdout"),
        "arg[0]=row one\narg[1]=row two\n"
    );
    assert_eq!(redirected.stderr, b"thirdparty-diag: count=2\n");

    let tp_fail = assert_matches_direct(
        &cargo_vescpkg,
        &thirdparty_bin,
        bin_dir.path(),
        &["vescpkg", "thirdparty", "--fail", "bad input"],
        &["--fail", "bad input"],
    );
    assert_eq!(tp_fail.status.code(), Some(23));
    assert!(
        tp_fail.stdout.is_empty(),
        "unexpected stdout: {}",
        String::from_utf8_lossy(&tp_fail.stdout)
    );
    assert_eq!(tp_fail.stderr, b"thirdparty stderr: bad input\n");

    // 3. `cargo vescpkg extensions --json` discovers both active companions.
    let ext = run_with_path(
        &cargo_vescpkg,
        &["vescpkg", "extensions", "--json"],
        bin_dir.path(),
    );
    assert!(ext.status.success());
    let ext_json: serde_json::Value =
        serde_json::from_slice(&ext.stdout).expect("parse extensions JSON");
    let companions = ext_json["companions"].as_array().expect("companions array");
    for (ns, path) in [("keel", &keel_bin), ("thirdparty", &thirdparty_bin)] {
        let entry = companions
            .iter()
            .find(|item| item["namespace"].as_str() == Some(ns))
            .unwrap_or_else(|| panic!("missing companion `{ns}` in extensions inventory"));
        assert_eq!(
            entry["active"].as_str(),
            Some(path.to_string_lossy().as_ref())
        );
    }
}

fn workspace_normal_closure(
    deps_by_pkg: &BTreeMap<String, Vec<(String, Option<String>)>>,
    root_pkg: &str,
) -> BTreeSet<String> {
    let mut visited = BTreeSet::new();
    let mut queue = VecDeque::from([root_pkg.to_owned()]);
    while let Some(current) = queue.pop_front() {
        let Some(deps) = deps_by_pkg.get(&current) else {
            continue;
        };
        for (dep_name, kind) in deps {
            if kind.is_none()
                && deps_by_pkg.contains_key(dep_name)
                && visited.insert(dep_name.clone())
            {
                queue.push_back(dep_name.clone());
            }
        }
    }
    visited
}

#[test]
fn workspace_dependency_graph_keeps_firmware_client_and_cli_decoupled() {
    let root = workspace_root();
    let output = Command::new(env!("CARGO"))
        .current_dir(&root)
        .args(["metadata", "--no-deps", "--format-version", "1"])
        .output()
        .expect("run cargo metadata");
    assert!(
        output.status.success(),
        "cargo metadata failed:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metadata: serde_json::Value =
        serde_json::from_slice(&output.stdout).expect("parse cargo metadata JSON");
    let packages = metadata["packages"]
        .as_array()
        .expect("cargo metadata packages array");

    let mut deps_by_pkg: BTreeMap<String, Vec<(String, Option<String>)>> = BTreeMap::new();
    for pkg in packages {
        let name = pkg["name"].as_str().expect("package name").to_owned();
        let deps = pkg["dependencies"]
            .as_array()
            .expect("package dependencies")
            .iter()
            .map(|dep| {
                (
                    dep["name"].as_str().expect("dep name").to_owned(),
                    dep["kind"].as_str().map(str::to_owned),
                )
            })
            .collect();
        deps_by_pkg.insert(name, deps);
    }

    let keel_direct = deps_by_pkg
        .get("keel")
        .expect("missing workspace package `keel`");
    assert!(
        !keel_direct
            .iter()
            .any(|(dep, _)| dep == "vescpkg-keel" || dep == "vescpkg-client"),
        "keel firmware crate must not depend on vescpkg-keel or vescpkg-client: {keel_direct:?}"
    );
    let keel_normal = workspace_normal_closure(&deps_by_pkg, "keel");
    assert!(
        !keel_normal.contains("vescpkg-keel") && !keel_normal.contains("vescpkg-client"),
        "keel normal workspace dependencies must not reach vescpkg-keel or vescpkg-client: {keel_normal:?}"
    );

    let client_direct = deps_by_pkg
        .get("vescpkg-client")
        .expect("missing workspace package `vescpkg-client`");
    assert!(
        !client_direct.iter().any(|(dep, _)| {
            dep == "cargo-vescpkg" || dep.starts_with("keel") || dep.starts_with("float-out-boy")
        }),
        "vescpkg-client must not depend on cargo-vescpkg, keel*, or float-out-boy*: {client_direct:?}"
    );
    let client_normal = workspace_normal_closure(&deps_by_pkg, "vescpkg-client");
    assert!(
        !client_normal.iter().any(|dep| {
            dep == "cargo-vescpkg" || dep.starts_with("keel") || dep.starts_with("float-out-boy")
        }),
        "vescpkg-client normal workspace dependencies must not reach cargo-vescpkg, keel*, or float-out-boy*: {client_normal:?}"
    );

    let cli_direct = deps_by_pkg
        .get("cargo-vescpkg")
        .expect("missing workspace package `cargo-vescpkg`");
    assert!(
        !cli_direct
            .iter()
            .any(|(dep, _)| dep == "keel-protocol" || dep == "float-out-boy-protocol"),
        "cargo-vescpkg must not depend on keel-protocol or float-out-boy-protocol: {cli_direct:?}"
    );
}
