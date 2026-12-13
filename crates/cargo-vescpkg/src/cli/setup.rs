use std::fs;
use std::io::Write;
use std::process::{Command, ExitCode};

use super::{SetupArgs, UpgradeArgs, doctor, init};

pub(super) fn run(args: SetupArgs) -> ExitCode {
    let inputs = doctor::probe();
    let install_target = args.install_rust_target && inputs.target_core.is_err();
    let mut report = doctor::report(inputs);
    if install_target {
        match Command::new("rustup")
            .args(["target", "add", crate::build::VESC_TARGET])
            .status()
        {
            Ok(status) if status.success() => report = doctor::report(doctor::probe()),
            Ok(status) => eprintln!("rustup target installation failed with {status}"),
            Err(error) => eprintln!("could not run rustup: {error}"),
        }
    }
    print!("{}", report.output);
    if report.ready {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

pub(super) fn run_upgrade(args: UpgradeArgs) -> ExitCode {
    match upgrade(&args) {
        Ok(message) => {
            println!("{message}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg upgrade failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn upgrade(args: &UpgradeArgs) -> Result<String, String> {
    let path = match args.manifest_path.clone() {
        Some(path) => path,
        None => locate_manifest()?,
    };
    let manifest =
        fs::read_to_string(&path).map_err(|error| format!("{}: {error}", path.display()))?;
    let original_permissions = fs::metadata(&path)
        .map_err(|error| format!("{}: {error}", path.display()))?
        .permissions();
    let target = args.revision.as_deref().unwrap_or(init::SDK_REV);
    if !is_git_revision(target) {
        return Err("SDK revision must contain exactly 40 hexadecimal characters".into());
    }

    let mut pin = None;
    let mut dependency_lines = Vec::new();
    let mut sdk_dependency_count = 0;
    let mut support_dependency_count = 0;
    for (index, line) in manifest.lines().enumerate() {
        let trimmed = line.trim_start();
        let sdk_dependency = trimmed.starts_with("vescpkg-rs = {");
        let support_dependency = trimmed.starts_with("vescpkg-build-support = {");
        if sdk_dependency || support_dependency {
            if trimmed.contains("path =") {
                return Err("manifest uses a local SDK path; upgrade leaves local SDK dependencies unchanged".into());
            }
            if trimmed.contains("github.com/mjc/vesc-rust-poc.git") {
                sdk_dependency_count += usize::from(sdk_dependency);
                support_dependency_count += usize::from(support_dependency);
                let revision = extract_revision(trimmed).ok_or_else(|| {
                    "found an SDK Git dependency without a valid `rev` pin".to_owned()
                })?;
                if pin.is_some_and(|existing| existing != revision) {
                    return Err(
                        "SDK dependencies have different revisions; update them manually".into(),
                    );
                }
                pin = Some(revision.to_owned());
                dependency_lines.push(index);
            }
        }
    }
    if dependency_lines.len() != 2 || sdk_dependency_count != 1 || support_dependency_count != 1 {
        return Err("expected exactly the generated `vescpkg-rs` and `vescpkg-build-support` Git dependencies".into());
    }
    let current = pin
        .as_deref()
        .ok_or_else(|| "manifest has no generated SDK Git pins".to_owned())?;
    if current == target {
        return Ok(format!("SDK dependencies are already pinned to {target}"));
    }
    if args.revision.is_none()
        && current != "6a71918284f2c593c8948b340205f905559afb19"
        && current != "f652b396d535fb6325464db6029d94bdfef1a304"
    {
        return Err(format!(
            "refusing to replace unrecognized SDK pin {current}; pass --revision <40-hex-revision> to select a pin explicitly"
        ));
    }

    let updated = replace_pins(&manifest, &dependency_lines, current, target)?;
    let parent = path.parent().unwrap_or_else(|| std::path::Path::new("."));
    let mut temporary = tempfile::NamedTempFile::new_in(parent)
        .map_err(|error| format!("{}: {error}", parent.display()))?;
    temporary
        .write_all(updated.as_bytes())
        .map_err(|error| format!("{}: {error}", temporary.path().display()))?;
    temporary
        .as_file()
        .set_permissions(original_permissions)
        .map_err(|error| format!("{}: {error}", temporary.path().display()))?;
    let latest =
        fs::read_to_string(&path).map_err(|error| format!("{}: {error}", path.display()))?;
    if latest != manifest {
        return Err(
            "manifest changed while preparing the SDK pin update; run upgrade again".into(),
        );
    }
    temporary
        .persist(&path)
        .map_err(|error| format!("{}: {}", path.display(), error.error))?;
    Ok(format!(
        "Updated SDK dependency pins from {current} to {target} in {}",
        path.display()
    ))
}

fn locate_manifest() -> Result<std::path::PathBuf, String> {
    let output = Command::new("cargo")
        .args(["locate-project", "--message-format", "plain"])
        .output()
        .map_err(|error| format!("failed to locate Cargo manifest: {error}"))?;
    if !output.status.success() {
        return Err(format!(
            "failed to locate Cargo manifest: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    Ok(std::path::PathBuf::from(
        String::from_utf8_lossy(&output.stdout).trim(),
    ))
}

fn replace_pins(
    manifest: &str,
    dependency_lines: &[usize],
    current: &str,
    target: &str,
) -> Result<String, String> {
    let mut replaced = 0;
    let lines = manifest
        .lines()
        .enumerate()
        .map(|(index, line)| {
            if dependency_lines.contains(&index) {
                let old = format!("rev = \"{current}\"");
                if !line.contains(&old) {
                    return Err("SDK dependency changed while preparing the update".to_owned());
                }
                replaced += 1;
                Ok(line.replace(&old, &format!("rev = \"{target}\"")))
            } else {
                Ok(line.to_owned())
            }
        })
        .collect::<Result<Vec<_>, _>>()?;
    if replaced != 2 {
        return Err("expected exactly two SDK pins to replace".to_owned());
    }
    let mut updated = lines.join("\n");
    if manifest.ends_with('\n') {
        updated.push('\n');
    }
    Ok(updated)
}

fn extract_revision(dependency: &str) -> Option<&str> {
    let start = dependency.find("rev = \"")? + "rev = \"".len();
    let revision = &dependency[start..];
    let end = revision.find('"')?;
    let revision = &revision[..end];
    is_git_revision(revision).then_some(revision)
}

fn is_git_revision(revision: &str) -> bool {
    revision.len() == 40 && revision.bytes().all(|byte| byte.is_ascii_hexdigit())
}

#[cfg(test)]
mod tests {
    use super::{extract_revision, is_git_revision, replace_pins};

    #[test]
    fn replaces_only_the_two_sdk_dependency_pins() {
        let manifest = "[dependencies]\nvescpkg-rs = { git = \"https://github.com/mjc/vesc-rust-poc.git\", rev = \"6a71918284f2c593c8948b340205f905559afb19\" }\nother = { git = \"https://example.invalid/repo\", rev = \"6a71918284f2c593c8948b340205f905559afb19\" }\n\n[build-dependencies]\nvescpkg-build-support = { git = \"https://github.com/mjc/vesc-rust-poc.git\", rev = \"6a71918284f2c593c8948b340205f905559afb19\" }\n";
        let updated = replace_pins(
            manifest,
            &[1, 5],
            "6a71918284f2c593c8948b340205f905559afb19",
            "f652b396d535fb6325464db6029d94bdfef1a304",
        )
        .expect("replace pins");
        assert!(updated.contains("other = { git = \"https://example.invalid/repo\", rev = \"6a71918284f2c593c8948b340205f905559afb19\" }"));
        assert_eq!(
            updated
                .matches("rev = \"f652b396d535fb6325464db6029d94bdfef1a304\"")
                .count(),
            2
        );
    }

    #[test]
    fn revision_parser_requires_a_full_hash() {
        assert!(is_git_revision("f652b396d535fb6325464db6029d94bdfef1a304"));
        assert!(!is_git_revision("main"));
        assert_eq!(extract_revision("git = \"url\", rev = \"short\""), None);
    }
}
