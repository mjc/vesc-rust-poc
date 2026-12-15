#![doc = "Integration tests for external companion command dispatch."]
#![cfg(unix)]

use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::os::unix::fs::PermissionsExt;
use std::process::{Command, Output, Stdio};

struct Fixture {
    _directory: tempfile::TempDir,
    executable: std::path::PathBuf,
}

impl Fixture {
    fn new(name: &str, body: &str) -> Self {
        let directory = tempfile::tempdir().expect("create fixture directory");
        let executable = directory.path().join(format!("vescpkg-{name}"));
        fs::write(&executable, format!("#!/bin/sh\n{body}\n")).expect("write fixture");
        let mut permissions = fs::metadata(&executable)
            .expect("fixture metadata")
            .permissions();
        permissions.set_mode(0o755);
        fs::set_permissions(&executable, permissions).expect("make fixture executable");
        Self {
            _directory: directory,
            executable,
        }
    }

    fn command(&self, program: &str) -> Command {
        let mut command = Command::new(program);
        command.env("PATH", self._directory.path());
        command
    }

    fn direct(&self) -> Command {
        Command::new(&self.executable)
    }
}

fn cargo(args: &[&str], fixture: &Fixture, input: &[u8]) -> Output {
    let mut command = fixture.command(env!("CARGO_BIN_EXE_cargo-vescpkg"));
    command
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = command.spawn().expect("start cargo-vescpkg");
    child
        .stdin
        .take()
        .expect("stdin pipe")
        .write_all(input)
        .expect("write stdin");
    child.wait_with_output().expect("wait for cargo-vescpkg")
}

#[test]
fn forwards_arguments_streams_and_status_like_direct_invocation() {
    let fixture = Fixture::new(
        "sample",
        "printf 'csv:%s\\n' \"$*\"; IFS= read -r line; printf '%s\\n' \"$line\"; printf 'fixture stderr\\n' >&2; exit 23",
    );
    let args = ["one two", "--", "--help"];
    let mut direct = fixture.direct();
    direct
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = direct.spawn().expect("start direct fixture");
    child
        .stdin
        .take()
        .expect("stdin pipe")
        .write_all(b"input\n")
        .expect("write input");
    let expected = child.wait_with_output().expect("wait for direct fixture");
    let actual = cargo(
        &["vescpkg", "sample", "one two", "--", "--help"],
        &fixture,
        b"input\n",
    );
    assert_eq!(actual.stdout, expected.stdout);
    assert_eq!(actual.stderr, expected.stderr);
    assert_eq!(actual.status.code(), expected.status.code());
}

#[test]
fn forwards_non_utf8_arguments() {
    let fixture = Fixture::new("bytes", "printf '%s' \"$1\"");
    let argument = OsString::from_vec(vec![b'x', 0xff, b'y']);
    let mut command = fixture.command(env!("CARGO_BIN_EXE_cargo-vescpkg"));
    let output = command
        .arg("bytes")
        .arg(argument)
        .output()
        .expect("run companion");
    assert!(output.status.success());
    assert_eq!(output.stdout, [b'x', 0xff, b'y']);
}

#[test]
fn sends_companion_stdout_to_a_redirected_csv_file() {
    let fixture = Fixture::new("csv", "IFS= read -r line; printf 'row,%s\\n' \"$line\"");
    let directory = tempfile::tempdir().expect("create output directory");
    let csv = directory.path().join("output.csv");
    let file = fs::File::create(&csv).expect("create redirected output");
    let mut command = fixture.command(env!("CARGO_BIN_EXE_cargo-vescpkg"));
    command
        .arg("csv")
        .stdin(Stdio::piped())
        .stdout(Stdio::from(file));
    let mut child = command.spawn().expect("start cargo-vescpkg");
    child
        .stdin
        .take()
        .expect("stdin pipe")
        .write_all(b"sample,42\n")
        .expect("write CSV input");
    assert!(child.wait().expect("wait for cargo-vescpkg").success());
    assert_eq!(
        fs::read(csv).expect("read redirected CSV"),
        b"row,sample,42\n"
    );
}

#[test]
fn propagates_signal_status() {
    let fixture = Fixture::new("signal", "kill -TERM $$");
    let output = cargo(&["signal"], &fixture, b"");
    assert_eq!(output.status.code(), Some(128 + 15));
}

#[test]
fn reports_missing_companions_on_stderr() {
    let directory = tempfile::tempdir().expect("create empty PATH directory");
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .arg("absent")
        .env("PATH", directory.path())
        .output()
        .expect("run cargo-vescpkg");
    assert!(!output.status.success());
    assert!(output.stdout.is_empty());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("vescpkg-absent"));
    assert!(stderr.contains("install it"));
    assert!(stderr.contains("PATH"));
}

#[test]
fn rejects_invalid_names_and_does_not_fall_through_for_broken_builtins() {
    let directory = tempfile::tempdir().expect("create marker directory");
    let marker = directory.path().join("fell-through");
    let fixture = Fixture::new("build", &format!("printf ran > '{}'", marker.display()));
    for name in ["../escape", "Upper", "a/b", "Upper-name", "sample-", "a--b"] {
        let output = cargo(&[name], &fixture, b"");
        assert!(!output.status.success());
        assert!(String::from_utf8_lossy(&output.stderr).contains("not a valid companion"));
    }
    let output = cargo(&["build", "--bad-flag"], &fixture, b"");
    assert!(!output.status.success());
    assert!(!String::from_utf8_lossy(&output.stderr).contains("fell through"));
    assert!(!marker.exists());
}

fn write_package(root: &std::path::Path, directory: &str, name: &str) {
    let package = root.join(directory);
    fs::create_dir_all(package.join("src/bin")).unwrap();
    fs::write(package.join("Cargo.toml"), format!("[package]\nname = \"{directory}\"\nversion = \"0.1.0\"\nedition = \"2021\"\n[[bin]]\nname = \"{name}\"\npath = \"src/bin/main.rs\"\n")).unwrap();
    fs::write(
        package.join("src/bin/main.rs"),
        "fn main() { println!(\"local companion: {}\", std::env::args().nth(1).unwrap_or_default()); }\n",
    )
    .unwrap();
}

fn local_workspace(members: &[&str], target_name: &str) -> tempfile::TempDir {
    let root = tempfile::tempdir().unwrap();
    fs::write(
        root.path().join("Cargo.toml"),
        format!(
            "[workspace]\nmembers = [{}]\nresolver = \"2\"\n",
            members
                .iter()
                .map(|m| format!("\"{m}\""))
                .collect::<Vec<_>>()
                .join(",")
        ),
    )
    .unwrap();
    for member in members {
        write_package(root.path(), member, target_name);
    }
    root
}

#[test]
fn builds_and_runs_explicit_local_workspace_companion() {
    let workspace = local_workspace(&["companion"], "vescpkg-keel");
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .current_dir(workspace.path())
        .env("CARGO_TARGET_DIR", workspace.path().join("target"))
        .args(["--local", "keel", "hello"])
        .output()
        .expect("run local workspace companion");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(output.stdout, b"local companion: hello\n");
}

#[test]
fn malformed_local_dispatch_fails_without_running_a_path_companion() {
    let fixture = Fixture::new("sample", "printf ran");
    for args in [
        &["--local"][..],
        &["--local", "--help"],
        &["--local", "bad-name"],
    ] {
        let output = cargo(args, &fixture, b"");
        assert!(!output.status.success());
        assert!(output.stdout.is_empty());
        assert!(!String::from_utf8_lossy(&output.stderr).contains("ran"));
    }
}

#[test]
fn local_companion_reports_missing_and_ambiguous_workspace_targets() {
    let missing = local_workspace(&["other"], "vescpkg-other");
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .current_dir(missing.path())
        .env("CARGO_TARGET_DIR", missing.path().join("target"))
        .args(["vescpkg", "--local", "missing"])
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(
        String::from_utf8_lossy(&output.stderr)
            .contains("no binary target named `vescpkg-missing`")
    );

    let ambiguous = local_workspace(&["first", "second"], "vescpkg-same");
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .current_dir(ambiguous.path())
        .env("CARGO_TARGET_DIR", ambiguous.path().join("target"))
        .args(["--local", "same"])
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(
        String::from_utf8_lossy(&output.stderr)
            .contains("ambiguous binary targets named `vescpkg-same`")
    );
}

#[test]
fn extensions_lists_active_shadowed_and_non_executable_files() {
    let first = tempfile::tempdir().unwrap();
    let second = tempfile::tempdir().unwrap();
    let active = first.path().join("vescpkg-keel");
    let shadowed = second.path().join("vescpkg-keel");
    let inert = first.path().join("vescpkg-fob");
    fs::write(&active, "#!/bin/sh\n").unwrap();
    fs::write(&shadowed, "#!/bin/sh\n").unwrap();
    fs::write(&inert, "not executable").unwrap();
    for path in [&active, &shadowed] {
        let mut permissions = fs::metadata(path).unwrap().permissions();
        permissions.set_mode(0o755);
        fs::set_permissions(path, permissions).unwrap();
    }
    let path = std::env::join_paths([first.path(), second.path()]).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .args(["extensions", "--json"])
        .env("PATH", path)
        .output()
        .unwrap();
    assert!(output.status.success());
    let value: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    let keel = value["companions"]
        .as_array()
        .unwrap()
        .iter()
        .find(|item| item["namespace"] == "keel")
        .unwrap();
    assert_eq!(keel["active"], active.display().to_string());
    assert_eq!(keel["shadowed"][0], shadowed.display().to_string());
    let fob = value["companions"]
        .as_array()
        .unwrap()
        .iter()
        .find(|item| item["namespace"] == "fob")
        .unwrap();
    assert_eq!(fob["non_executable"][0], inert.display().to_string());
    assert!(
        value["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|item| item.as_str().unwrap().contains("shadowed"))
    );
}

use std::os::unix::ffi::OsStringExt;

#[test]
fn forwards_dashed_legacy_subcommands_to_the_namespace_companion() {
    let fixture = Fixture::new("sample", r#"printf '<%s>\n' "$@""#);
    let output = cargo(&["sample-deploy", "--device", "board"], &fixture, b"");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(output.stdout, b"<deploy>\n<--device>\n<board>\n");
}

#[test]
fn missing_dashed_companion_names_the_executable_and_install_path() {
    let directory = tempfile::tempdir().expect("create empty PATH directory");
    let output = Command::new(env!("CARGO_BIN_EXE_cargo-vescpkg"))
        .arg("sample-deploy")
        .env("PATH", directory.path())
        .output()
        .expect("run cargo-vescpkg");
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("vescpkg-sample"));
    assert!(stderr.contains("install it"));
    assert!(stderr.contains("PATH"));
}

#[test]
fn default_features_have_no_product_protocol_dependencies() {
    let output = Command::new(env!("CARGO"))
        .args(["tree", "--manifest-path"])
        .arg(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("Cargo.toml"))
        .args(["--edges", "normal", "--prefix", "none"])
        .output()
        .expect("run cargo tree");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let dependencies = String::from_utf8_lossy(&output.stdout);
    assert!(!dependencies.contains("keel-protocol"), "{dependencies}");
    assert!(
        !dependencies.contains("float-out-boy-protocol"),
        "{dependencies}"
    );
}
