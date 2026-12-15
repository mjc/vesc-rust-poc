use std::ffi::{OsStr, OsString};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

#[derive(Debug)]
pub(super) struct Discovery {
    pub companions: Vec<Companion>,
    pub warnings: Vec<String>,
}

#[derive(Debug)]
pub(super) struct Companion {
    pub namespace: String,
    pub active: Option<PathBuf>,
    pub shadowed: Vec<PathBuf>,
    pub non_executable: Vec<PathBuf>,
}

pub(super) fn discover(path: Option<&OsStr>) -> Discovery {
    let mut companions: std::collections::BTreeMap<String, Companion> = Default::default();
    let mut warnings = Vec::new();
    if let Some(path) = path {
        for directory in std::env::split_paths(path) {
            let Ok(entries) = fs::read_dir(&directory) else {
                continue;
            };
            let mut entries = entries
                .flatten()
                .map(|entry| entry.path())
                .collect::<Vec<_>>();
            entries.sort();
            for candidate in entries {
                let Some(file) = candidate.file_name().and_then(OsStr::to_str) else {
                    continue;
                };
                let Some(namespace) = file.strip_prefix("vescpkg-").filter(|s| valid_namespace(s))
                else {
                    continue;
                };
                let Ok(metadata) = fs::metadata(&candidate) else {
                    continue;
                };
                if !metadata.is_file() {
                    continue;
                }
                let companion =
                    companions
                        .entry(namespace.to_owned())
                        .or_insert_with(|| Companion {
                            namespace: namespace.to_owned(),
                            active: None,
                            shadowed: Vec::new(),
                            non_executable: Vec::new(),
                        });
                if is_executable_file(&candidate) {
                    if companion.active.is_none() {
                        companion.active = Some(candidate);
                    } else {
                        companion.shadowed.push(candidate);
                    }
                } else {
                    companion.non_executable.push(candidate.clone());
                    warnings.push(format!(
                        "warning: {} exists but is not executable",
                        candidate.display()
                    ));
                }
            }
        }
    }
    for companion in companions.values() {
        if !companion.shadowed.is_empty() {
            warnings.push(format!(
                "warning: `{}` is shadowed by {}; later PATH entries: {}",
                companion.namespace,
                companion
                    .active
                    .as_ref()
                    .map_or_else(|| "no executable".to_owned(), |p| p.display().to_string()),
                companion
                    .shadowed
                    .iter()
                    .map(|p| p.display().to_string())
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
    }
    Discovery {
        companions: companions.into_values().collect(),
        warnings,
    }
}

pub(super) fn run_discovery(json: bool) -> ExitCode {
    let discovery = discover(std::env::var_os("PATH").as_deref());
    if json {
        match serde_json::to_string_pretty(&json_value(&discovery)) {
            Ok(output) => println!("{output}"),
            Err(error) => {
                eprintln!("cargo vescpkg: could not encode extension inventory: {error}");
                return ExitCode::FAILURE;
            }
        }
    } else if discovery.companions.is_empty() {
        println!("No vescpkg companions found on PATH.");
    } else {
        for companion in &discovery.companions {
            match &companion.active {
                Some(path) => println!("{}: {}", companion.namespace, path.display()),
                None => println!("{}: missing executable", companion.namespace),
            }
            for path in &companion.shadowed {
                println!("  shadowed: {}", path.display());
            }
            for path in &companion.non_executable {
                println!("  warning: not executable: {}", path.display());
            }
        }
    }
    if !json {
        for warning in &discovery.warnings {
            eprintln!("{warning}");
        }
    }
    ExitCode::SUCCESS
}

fn json_value(discovery: &Discovery) -> serde_json::Value {
    serde_json::json!({
        "companions": discovery.companions.iter().map(|companion| serde_json::json!({
            "namespace": &companion.namespace,
            "active": companion.active.as_ref().map(|path| path.display().to_string()),
            "shadowed": companion.shadowed.iter().map(|path| path.display().to_string()).collect::<Vec<_>>(),
            "non_executable": companion.non_executable.iter().map(|path| path.display().to_string()).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
        "warnings": &discovery.warnings,
    })
}

/// Forward an unknown dashed command to its namespace companion.
pub(super) fn run_legacy(command: &OsStr, args: &[OsString]) -> ExitCode {
    let Some(command) = command.to_str() else {
        eprintln!("cargo vescpkg: companion command must be valid UTF-8");
        return ExitCode::FAILURE;
    };
    if valid_namespace(command) {
        return run(OsStr::new(command), args);
    }
    let Some((namespace, subcommand)) = command.split_once('-') else {
        eprintln!("cargo vescpkg: not a valid companion namespace or dashed command");
        return ExitCode::FAILURE;
    };
    if !valid_namespace(namespace) || subcommand.is_empty() || subcommand.starts_with('-') {
        eprintln!("cargo vescpkg: not a valid companion namespace or dashed command");
        return ExitCode::FAILURE;
    }
    let mut forwarded = Vec::with_capacity(args.len() + 1);
    forwarded.push(OsString::from(subcommand));
    forwarded.extend_from_slice(args);
    run(OsStr::new(namespace), &forwarded)
}

/// Try to run an external companion for a validated namespace.
pub(super) fn run(name: &OsStr, args: &[OsString]) -> ExitCode {
    let Some(name) = name.to_str().filter(|name| valid_namespace(name)) else {
        eprintln!("cargo vescpkg: not a valid companion namespace");
        return ExitCode::FAILURE;
    };
    let executable_name = format!("vescpkg-{name}");
    let discovery = discover(std::env::var_os("PATH").as_deref());
    let Some(executable) = discovery
        .companions
        .iter()
        .find(|c| c.namespace == name)
        .and_then(|c| c.active.as_ref())
    else {
        let detail = discovery
            .companions
            .iter()
            .find(|c| c.namespace == name)
            .map(|c| {
                format!(
                    "; found only non-executable files: {}",
                    c.non_executable
                        .iter()
                        .map(|p| p.display().to_string())
                        .collect::<Vec<_>>()
                        .join(", ")
                )
            })
            .unwrap_or_default();
        eprintln!(
            "cargo vescpkg: companion `{executable_name}` was not found on PATH{detail}; install it or add its local bin directory to PATH"
        );
        return ExitCode::FAILURE;
    };
    match Command::new(executable).args(args).status() {
        Ok(status) => exit_code(status),
        Err(error) => {
            eprintln!("cargo vescpkg: could not launch `{executable_name}`: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn valid_namespace(name: &str) -> bool {
    let mut characters = name.bytes();
    characters
        .next()
        .is_some_and(|first| first.is_ascii_lowercase())
        && characters.all(|character| character.is_ascii_lowercase() || character.is_ascii_digit())
}

pub(super) fn run_local(name: &OsStr, args: &[OsString]) -> ExitCode {
    let Some(name) = name.to_str().filter(|name| valid_namespace(name)) else {
        eprintln!("cargo vescpkg: --local requires a valid lowercase namespace");
        return ExitCode::FAILURE;
    };
    let target_name = format!("vescpkg-{name}");
    let metadata = match Command::new("cargo")
        .args(["metadata", "--no-deps", "--format-version", "1"])
        .output()
    {
        Ok(output) if output.status.success() => output,
        Ok(output) => {
            eprintln!(
                "cargo vescpkg: cargo metadata failed: {}",
                String::from_utf8_lossy(&output.stderr)
            );
            return ExitCode::FAILURE;
        }
        Err(error) => {
            eprintln!("cargo vescpkg: could not run cargo metadata: {error}");
            return ExitCode::FAILURE;
        }
    };
    let value: serde_json::Value = match serde_json::from_slice(&metadata.stdout) {
        Ok(value) => value,
        Err(error) => {
            eprintln!("cargo vescpkg: could not parse cargo metadata: {error}");
            return ExitCode::FAILURE;
        }
    };
    let matches = value["packages"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|package| {
            let manifest = package["manifest_path"].as_str()?;
            let binary = package["targets"].as_array()?.iter().any(|target| {
                target["name"] == target_name
                    && target["kind"]
                        .as_array()
                        .is_some_and(|kinds| kinds.iter().any(|kind| kind == "bin"))
            });
            binary.then(|| PathBuf::from(manifest))
        })
        .collect::<Vec<_>>();
    if matches.is_empty() {
        eprintln!("cargo vescpkg: workspace has no binary target named `{target_name}`");
        return ExitCode::FAILURE;
    }
    if matches.len() > 1 {
        eprintln!(
            "cargo vescpkg: workspace has ambiguous binary targets named `{target_name}`: {}",
            matches
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>()
                .join(", ")
        );
        return ExitCode::FAILURE;
    }
    let build = match Command::new("cargo")
        .args(["build", "--manifest-path"])
        .arg(&matches[0])
        .args(["--bin", &target_name, "--message-format=json"])
        .output()
    {
        Ok(output) => output,
        Err(error) => {
            eprintln!("cargo vescpkg: could not build `{target_name}`: {error}");
            return ExitCode::FAILURE;
        }
    };
    let mut executable = None;
    for line in build.stdout.split(|byte| *byte == b'\n') {
        if let Ok(message) = serde_json::from_slice::<serde_json::Value>(line)
            && message["reason"] == "compiler-artifact"
            && message["target"]["name"] == target_name
        {
            executable = message["executable"].as_str().map(PathBuf::from);
        }
    }
    if !build.status.success() {
        eprint!("{}", String::from_utf8_lossy(&build.stderr));
        return ExitCode::FAILURE;
    }
    let Some(executable) = executable else {
        eprintln!("cargo vescpkg: cargo build did not report executable for `{target_name}`");
        return ExitCode::FAILURE;
    };
    match Command::new(executable).args(args).status() {
        Ok(status) => exit_code(status),
        Err(error) => {
            eprintln!("cargo vescpkg: could not launch local `{target_name}`: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(unix)]
fn is_executable_file(path: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    fs::metadata(path)
        .map(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
        .unwrap_or(false)
}
#[cfg(not(unix))]
fn is_executable_file(path: &Path) -> bool {
    fs::metadata(path).map(|m| m.is_file()).unwrap_or(false)
}

#[cfg(unix)]
fn exit_code(status: std::process::ExitStatus) -> ExitCode {
    use std::os::unix::process::ExitStatusExt;
    match status.code() {
        Some(code) => ExitCode::from(u8::try_from(code).unwrap_or(1)),
        None => ExitCode::from(
            status
                .signal()
                .and_then(|s| u8::try_from(128 + s).ok())
                .unwrap_or(1),
        ),
    }
}
#[cfg(not(unix))]
fn exit_code(status: std::process::ExitStatus) -> ExitCode {
    ExitCode::from(
        status
            .code()
            .and_then(|code| u8::try_from(code).ok())
            .unwrap_or(1),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn accepts_only_lowercase_ascii_names() {
        for name in ["a", "keel", "fob2", "z0"] {
            assert!(valid_namespace(name));
        }
        for name in ["", "A", "a-b", "a.b", "a/b", "a\\b", "-a", "é"] {
            assert!(!valid_namespace(name));
        }
    }

    #[cfg(unix)]
    #[test]
    fn enumerates_active_shadowed_and_non_executable_candidates() {
        use std::os::unix::fs::PermissionsExt;
        let root = tempfile::tempdir().unwrap();
        let first = root.path().join("first");
        let second = root.path().join("second");
        fs::create_dir_all(&first).unwrap();
        fs::create_dir_all(&second).unwrap();
        let active = first.join("vescpkg-keel");
        let shadowed = second.join("vescpkg-keel");
        let inert = first.join("vescpkg-fob");
        fs::write(&active, "").unwrap();
        fs::write(&shadowed, "").unwrap();
        fs::write(&inert, "").unwrap();
        for path in [&active, &shadowed] {
            let mut p = fs::metadata(path).unwrap().permissions();
            p.set_mode(0o755);
            fs::set_permissions(path, p).unwrap();
        }
        let discovery = discover(Some(
            std::env::join_paths([&first, &second]).unwrap().as_os_str(),
        ));
        let keel = discovery
            .companions
            .iter()
            .find(|c| c.namespace == "keel")
            .unwrap();
        assert_eq!(keel.active.as_deref(), Some(active.as_path()));
        assert_eq!(keel.shadowed, [shadowed]);
        let fob = discovery
            .companions
            .iter()
            .find(|c| c.namespace == "fob")
            .unwrap();
        assert!(fob.active.is_none());
        assert_eq!(fob.non_executable, [inert]);
        assert!(discovery.warnings.iter().any(|w| w.contains("shadowed")));
        assert!(
            discovery
                .warnings
                .iter()
                .any(|w| w.contains("not executable"))
        );
        let json = json_value(&discovery);
        assert!(json["companions"][0]["namespace"].is_string());
        assert!(
            json["companions"][0]["active"].is_null()
                || json["companions"][0]["active"].is_string()
        );
        assert!(json["warnings"].is_array());
    }
}
