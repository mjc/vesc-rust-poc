use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use super::{InitArgs, InitTemplate};

pub(super) const SDK_REV: &str = "8eb07248069ec83a18dc386de31e4dec894d8a3a";

pub(super) fn run_init(args: &InitArgs) -> ExitCode {
    if args.list_templates {
        print!("{}", template_listing());
        return ExitCode::SUCCESS;
    }
    match initialize(
        &args.path,
        args.name.as_deref(),
        args.sdk_path.as_deref(),
        args.template,
    ) {
        Ok(path) => {
            println!("Created VESC Rust package at {}", path.display());
            println!("Try the package on your computer");
            println!(
                "  cd '{}'",
                path.display().to_string().replace('\'', "'\\''")
            );
            match args.template {
                InitTemplate::Starter => println!("  cargo run -- ping"),
                InitTemplate::Monitor => println!("  cargo run -- 1200 0 900"),
                InitTemplate::Dashboard => {
                    println!("  cargo run -- --vescpkg-preview-metadata");
                    println!("  cargo vescpkg simulate --scenario hill-climb --samples 20");
                }
            }
            println!("  cargo test");
            println!("To change the behavior, edit src/app.rs and run the tests again.");
            println!("Build the STM32 package");
            println!("  cargo vescpkg doctor");
            println!("  cargo vescpkg build");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("cargo vescpkg init failed: {error}");
            ExitCode::from(1)
        }
    }
}

fn template_listing() -> &'static str {
    "Available templates:\n\
     starter    Host tests; message handler; no settings, typed context, simulator, or preview.\n\
     monitor    Host tests; settings; typed context; messaging; simulator; preview.\n\
     dashboard  Host tests; settings; typed context; messaging; simulator; preview.\n"
}

struct ProjectSource {
    dependencies: &'static str,
    sdk_features: &'static str,
    main: &'static str,
    app: &'static str,
    firmware: &'static str,
    readme: &'static str,
}

impl InitTemplate {
    fn source(self) -> ProjectSource {
        match self {
            Self::Starter => ProjectSource {
                dependencies: "target.thumbv7em-none-eabihf.dependencies",
                sdk_features: "",
                main: include_str!("../../templates/src/main.rs"),
                app: include_str!("../../templates/src/app.rs"),
                firmware: include_str!("../../templates/src/firmware.rs"),
                readme: include_str!("../../templates/README.md.in"),
            },
            Self::Monitor => ProjectSource {
                dependencies: "dependencies",
                sdk_features: ", features = [\"config-derive\"]",
                main: include_str!("../../templates/monitor/main.rs"),
                app: include_str!("../../templates/monitor/app.rs"),
                firmware: include_str!("../../templates/monitor/firmware.rs"),
                readme: include_str!("../../templates/monitor/README.md.in"),
            },
            Self::Dashboard => ProjectSource {
                dependencies: "dependencies",
                sdk_features: ", features = [\"config-derive\"]",
                main: include_str!("../../templates/dashboard/main.rs"),
                app: include_str!("../../templates/dashboard/app.rs"),
                firmware: include_str!("../../templates/dashboard/firmware.rs"),
                readme: include_str!("../../templates/dashboard/README.md.in"),
            },
        }
    }
}

fn initialize(
    root: &Path,
    requested_name: Option<&str>,
    sdk_path: Option<&Path>,
    template: InitTemplate,
) -> Result<PathBuf, String> {
    let root = absolute_target(root)?;
    if root.exists() {
        if !root.is_dir() {
            return Err(format!("{} is not a directory", root.display()));
        }
        if fs::read_dir(&root)
            .map_err(|error| error.to_string())?
            .next()
            .is_some()
        {
            return Err(format!(
                "refusing to initialize non-empty directory {}",
                root.display()
            ));
        }
    }

    let inferred = root
        .file_name()
        .and_then(|name| name.to_str())
        .ok_or_else(|| format!("cannot infer package name from {}", root.display()))?;
    let package_name = requested_name.unwrap_or(inferred);
    let crate_name = crate_name(package_name)?;
    let display_name = package_name.replace(['-', '_'], " ");
    let (sdk, support) = if let Some(path) = sdk_path {
        let sdk_root = path
            .canonicalize()
            .map_err(|error| format!("SDK path {}: {error}", path.display()))?;
        let dependency = |name: &str| {
            let dir = sdk_root.join("crates").join(name);
            if !dir.join("Cargo.toml").is_file() {
                return Err(format!("missing SDK manifest in {}", dir.display()));
            }
            let path = dir.to_str().ok_or("SDK path must be valid UTF-8")?;
            Ok(format!("path = {}", serde_json::Value::from(path)))
        };
        (
            dependency("vescpkg-rs")?,
            dependency("vescpkg-build-support")?,
        )
    } else {
        let source =
            format!(r#"git = "https://github.com/mjc/vesc-rust-poc.git", rev = "{SDK_REV}""#);
        (source.clone(), source)
    };
    let source = template.source();
    let manifest = include_str!("../../templates/Cargo.toml.in")
        .replace("{{crate_name}}", &crate_name)
        .replace("{{display_name}}", &display_name)
        .replace("{{dependencies}}", source.dependencies)
        .replace("{{sdk_features}}", source.sdk_features)
        .replace("{{sdk}}", &sdk)
        .replace("{{support}}", &support);
    let files = [
        ("Cargo.toml", manifest),
        (".gitignore", "/target/\n".to_owned()),
        (
            ".cargo/config.toml",
            include_str!("../../templates/cargo-config.toml.in").to_owned(),
        ),
        (
            "build.rs",
            include_str!("../../templates/build.rs").to_owned(),
        ),
        ("src/main.rs", source.main.to_owned()),
        ("src/firmware.rs", source.firmware.to_owned()),
        ("src/app.rs", source.app.to_owned()),
        (
            "README.md",
            source.readme.replace("{{display_name}}", &display_name),
        ),
        (
            "package/code.lisp",
            include_str!("../../templates/package/code.lisp").to_owned(),
        ),
    ];

    fs::create_dir_all(&root).map_err(|error| error.to_string())?;
    for (relative, contents) in files {
        let destination = root.join(relative);
        let parent = destination.parent().ok_or("invalid generated file path")?;
        fs::create_dir_all(parent).map_err(|error| error.to_string())?;
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&destination)
            .map_err(|error| format!("{}: {error}", destination.display()))?;
        file.write_all(contents.as_bytes())
            .map_err(|error| format!("{}: {error}", destination.display()))?;
    }
    root.canonicalize()
        .map_err(|error| format!("{}: {error}", root.display()))
}

fn crate_name(name: &str) -> Result<String, String> {
    let normalized = name.to_ascii_lowercase().replace([' ', '_'], "-");
    if matches!(
        normalized.as_str(),
        "" | "build" | "deps" | "examples" | "incremental"
    ) || normalized.starts_with(|character: char| character.is_ascii_digit())
        || normalized.starts_with('-')
        || normalized.ends_with('-')
        || !normalized.chars().all(|character| {
            character.is_ascii_lowercase() || character.is_ascii_digit() || character == '-'
        })
    {
        return Err(format!("`{name}` is not a valid Cargo package name"));
    }
    Ok(normalized)
}

fn absolute_target(path: &Path) -> Result<PathBuf, String> {
    let absolute = if path.is_absolute() {
        path.to_owned()
    } else {
        std::env::current_dir()
            .map_err(|error| error.to_string())?
            .join(path)
    };
    if fs::symlink_metadata(&absolute).is_ok_and(|metadata| metadata.file_type().is_symlink()) {
        return Err(format!(
            "refusing to initialize through symlink {}",
            absolute.display()
        ));
    }
    if absolute.exists() {
        absolute.canonicalize().map_err(|error| error.to_string())
    } else {
        Ok(absolute)
    }
}

#[cfg(test)]
mod tests {
    use std::fs;

    use tempfile::tempdir;

    use super::{InitTemplate, SDK_REV, initialize, run_init, template_listing};
    use crate::cli::InitArgs;

    #[test]
    fn template_listing_describes_all_templates_without_filesystem_access() {
        let listing = template_listing();
        for name in ["starter", "monitor", "dashboard"] {
            assert!(listing.contains(name));
        }
        assert!(listing.contains("Host tests"));
        assert!(listing.contains("settings"));
        assert!(listing.contains("typed context"));
        assert!(listing.contains("messaging"));
        assert!(listing.contains("simulator"));
        assert!(listing.contains("preview"));
    }

    #[test]
    fn list_templates_succeeds_without_creating_the_requested_path() {
        let temp = tempdir().expect("temp dir");
        let target = temp.path().join("nonexistent-project");
        let status = run_init(&InitArgs {
            path: target.clone(),
            name: None,
            sdk_path: None,
            template: InitTemplate::Starter,
            list_templates: true,
        });
        assert_eq!(status, std::process::ExitCode::SUCCESS);
        assert!(!target.exists());
    }

    #[test]
    fn initializes_a_standalone_package_with_pinned_sdk_and_workspace_boundary() {
        let temp = tempdir().expect("temp dir");
        let target = temp.path().join("my-board");
        initialize(&target, None, None, InitTemplate::Starter).expect("initialize package");
        let manifest = fs::read_to_string(target.join("Cargo.toml")).expect("manifest");
        assert!(manifest.contains("[workspace]"));
        assert!(manifest.contains(&format!("rev = \"{SDK_REV}\"")));
        assert!(target.join("package/code.lisp").is_file());
        assert!(target.join(".cargo/config.toml").is_file());
        assert!(target.join("src/app.rs").is_file());
    }

    #[test]
    fn initializes_a_host_first_application_and_readme_without_asset_placeholders() {
        let temp = tempdir().expect("temp dir");
        let target = temp.path().join("my-board");
        initialize(&target, None, None, InitTemplate::Starter).expect("initialize package");

        assert!(target.join("README.md").is_file());
        assert!(target.join("src/app.rs").is_file());
        assert!(!target.join("package/README.md").exists());
        assert!(!target.join("package/assets/README.txt").exists());
    }

    #[test]
    fn monitor_template_initializes_with_pinned_sdk_without_local_paths() {
        let temp = tempdir().expect("temp dir");
        let target = temp.path().join("my-monitor");
        initialize(&target, None, None, InitTemplate::Monitor).expect("initialize monitor");
        let manifest = fs::read_to_string(target.join("Cargo.toml")).expect("manifest");
        assert!(manifest.contains(SDK_REV));
        assert!(!manifest.contains("path = "));
        assert!(target.join("src/firmware.rs").is_file());
    }

    #[test]
    fn dashboard_template_contains_host_preview_simulation_and_typed_message_support() {
        let temp = tempdir().expect("temp dir");
        let target = temp.path().join("dashboard");
        initialize(&target, None, None, InitTemplate::Dashboard).expect("initialize dashboard");

        let manifest = fs::read_to_string(target.join("Cargo.toml")).expect("manifest");
        let app = fs::read_to_string(target.join("src/app.rs")).expect("dashboard app");
        let main = fs::read_to_string(target.join("src/main.rs")).expect("dashboard main");
        assert!(manifest.contains("config-derive"));
        assert!(app.contains("#[derive(vescpkg_rs::VescConfig)]"));
        assert!(app.contains("#[derive(Debug, PartialEq, VescMessage)]"));
        assert!(app.contains("record_telemetry"));
        assert!(main.contains("run_settings_preview_cli"));
        assert!(main.contains("run_simulation_cli"));
    }

    #[test]
    fn rejects_invalid_names_before_creating_files() {
        let temp = tempdir().unwrap();
        let target = temp.path().join("untouched");
        for name in [
            "",
            " ",
            "123",
            "_",
            "_-x",
            "bad\n",
            "a/b",
            "bad\"name",
            "build",
        ] {
            assert!(
                initialize(&target, Some(name), None, InitTemplate::Starter).is_err(),
                "{name:?}"
            );
            assert!(!target.exists());
        }
        assert!(initialize(&target, None, Some(temp.path()), InitTemplate::Starter).is_err());
        assert!(!target.exists());
    }

    #[test]
    fn refuses_non_empty_directories_without_overwriting_their_files() {
        let temp = tempdir().expect("temp dir");
        let target = temp.path().join("occupied");
        fs::create_dir(&target).expect("target dir");
        fs::write(target.join("keep.txt"), "keep").expect("existing file");
        assert!(initialize(&target, Some("example"), None, InitTemplate::Starter).is_err());
        assert_eq!(
            fs::read_to_string(target.join("keep.txt")).expect("preserved"),
            "keep"
        );
    }

    #[test]
    fn writes_absolute_local_sdk_dependencies() {
        let temp = tempdir().expect("temp dir");
        let sdk = temp.path().join("sdk");
        fs::create_dir_all(sdk.join("crates/vescpkg-rs")).expect("sdk crate");
        fs::create_dir_all(sdk.join("crates/vescpkg-build-support")).expect("support crate");
        fs::write(sdk.join("crates/vescpkg-rs/Cargo.toml"), "[package]").expect("SDK manifest");
        fs::write(
            sdk.join("crates/vescpkg-build-support/Cargo.toml"),
            "[package]",
        )
        .expect("support manifest");
        let target = temp.path().join("package");
        initialize(&target, Some("example"), Some(&sdk), InitTemplate::Starter)
            .expect("initialize");
        let manifest = fs::read_to_string(target.join("Cargo.toml")).expect("manifest");
        assert!(manifest.contains(sdk.join("crates/vescpkg-rs").to_str().expect("utf8 path")));
        assert!(
            manifest.contains(
                sdk.join("crates/vescpkg-build-support")
                    .to_str()
                    .expect("utf8 path")
            )
        );
    }

    #[cfg(unix)]
    #[test]
    fn refuses_symlink_targets() {
        use std::os::unix::fs::symlink;

        let temp = tempdir().expect("temp dir");
        let actual = temp.path().join("actual");
        let link = temp.path().join("linked");
        fs::create_dir(&actual).expect("actual dir");
        symlink(&actual, &link).expect("symlink");
        assert!(initialize(&link, Some("example"), None, InitTemplate::Starter).is_err());
        assert_eq!(
            fs::read_dir(actual).expect("actual remains empty").count(),
            0
        );
    }
}
