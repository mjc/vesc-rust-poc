use std::path::PathBuf;

use crate::package_format::PackageCompression;

use super::PackageBuildPlan;
use crate::cli::{BuildArgs, Command, ElfAuditArgs, SizeReportInput};

fn selected_args() -> BuildArgs {
    BuildArgs {
        package: "vesc-rust-poc".to_owned(),
        manifest_path: Some(PathBuf::from("Cargo.toml")),
        target: "thumbv7em-none-eabihf".to_owned(),
        profile: "release".to_owned(),
        features: Some("feature-a,feature-b".to_owned()),
        compression: PackageCompression::Fast,
    }
}

#[test]
fn build_deploy_control_loop_deploy_and_size_report_share_the_build_selection() {
    let build = PackageBuildPlan::from_build_args(selected_args());
    let deploy = PackageBuildPlan::from_build_args(selected_args());
    let control_loop_deploy = PackageBuildPlan::from_build_args(selected_args());
    let Command::SizeReport(args) = super::super::parse_args([
        "cargo-vescpkg",
        "size-report",
        "-p",
        "vesc-rust-poc",
        "--manifest-path",
        "Cargo.toml",
        "--target",
        "thumbv7em-none-eabihf",
        "--profile",
        "release",
        "--features",
        "feature-a,feature-b",
        "--compression",
        "fast",
        "--build",
    ])
    .expect("parse size-report selection") else {
        panic!("expected size-report command");
    };
    let compression = args.compression;
    let SizeReportInput::PackageBuild {
        package,
        manifest_path,
        target,
        profile,
        features,
        build: should_build,
    } = args.try_into_input().expect("valid size-report selection")
    else {
        panic!("expected Cargo package selection");
    };
    assert!(should_build);
    let size_report = PackageBuildPlan::from_size_report_selection(
        package,
        manifest_path,
        target,
        profile,
        features,
        compression,
    );

    assert_eq!(build, deploy);
    assert_eq!(build, control_loop_deploy);
    assert_eq!(build, size_report);
    assert_eq!(
        build.cargo_options().expect("Cargo build plan").compression,
        PackageCompression::Fast
    );
}

#[test]
fn elf_audit_uses_the_shared_package_selection_plan() {
    let audit = ElfAuditArgs {
        package: "vesc-rust-poc".to_owned(),
        manifest_path: Some(PathBuf::from("tools/Cargo.toml")),
        elf: None,
        target: "thumbv7em-none-eabihf".to_owned(),
        profile: "release".to_owned(),
        features: Some("feature-a,feature-b".to_owned()),
        no_builtins: true,
        deny_panic: true,
    };

    let plan = PackageBuildPlan::from_audit_args(&audit);
    let options = plan.cargo_options().expect("Cargo audit plan");

    assert_eq!(options.package, audit.package);
    assert_eq!(options.target, audit.target);
    assert_eq!(options.profile, audit.profile);
    assert_eq!(options.manifest_path, audit.manifest_path);
    assert_eq!(options.features, audit.features);
}

#[test]
fn explicit_size_report_artifacts_resolve_through_package_plan() {
    use crate::cli::ExplicitArtifacts;
    use crate::size_report::VescpkgInput;

    let expected_archive = PathBuf::from("device.vescpkg");
    let compare = PathBuf::from("upstream.vescpkg");
    let cases = [
        (
            ExplicitArtifacts::Elf(PathBuf::from("device.elf")),
            Some(PathBuf::from("device.elf")),
            None,
            VescpkgInput::None,
        ),
        (
            ExplicitArtifacts::Vescpkg(expected_archive.clone()),
            None,
            Some(compare.clone()),
            VescpkgInput::Required {
                path: expected_archive.clone(),
                compare_path: Some(compare.clone()),
            },
        ),
        (
            ExplicitArtifacts::ElfAndVescpkg {
                elf: PathBuf::from("device.elf"),
                vescpkg: expected_archive.clone(),
            },
            Some(PathBuf::from("device.elf")),
            Some(compare.clone()),
            VescpkgInput::Required {
                path: expected_archive,
                compare_path: Some(compare.clone()),
            },
        ),
    ];

    for (artifacts, elf_path, compare_arg, vescpkg) in cases {
        let (plan, build_first) = PackageBuildPlan::from_size_report_input(
            SizeReportInput::Explicit {
                package: "explicit-input".to_owned(),
                artifacts,
            },
            PackageCompression::Fast,
        );
        assert!(!build_first);

        let request = plan
            .size_report_request(None, build_first, compare_arg, 12, PackageCompression::Fast)
            .expect("explicit artifact report request");

        assert_eq!(request.elf_path, elf_path);
        assert_eq!(request.vescpkg, vescpkg);
        assert_eq!(request.top_symbols_limit, 12);
        assert_eq!(request.compression, PackageCompression::Fast);
    }

    let (elf_only_plan, build_first) = PackageBuildPlan::from_size_report_input(
        SizeReportInput::Explicit {
            package: "explicit-input".to_owned(),
            artifacts: ExplicitArtifacts::Elf(PathBuf::from("device.elf")),
        },
        PackageCompression::Fast,
    );
    let compare_err = elf_only_plan
        .size_report_request(
            None,
            build_first,
            Some(compare),
            12,
            PackageCompression::Fast,
        )
        .expect_err("--compare with --elf only must fail");
    assert!(compare_err.contains("--compare"), "{compare_err}");
}

#[test]
fn watch_auto_install_is_opt_in_and_follows_a_successful_build() {
    use std::cell::Cell;

    let installed = Cell::new(false);
    let archive = PathBuf::from("target/package.vescpkg");
    let result = super::build_then_maybe_install(
        false,
        || Ok(archive.clone()),
        |_| {
            installed.set(true);
            Ok(())
        },
    )
    .expect("build-only watch cycle");
    assert_eq!(result, archive);
    assert!(!installed.get());

    let built = Cell::new(false);
    let installed_path = std::cell::RefCell::new(None);
    let result = super::build_then_maybe_install(
        true,
        || {
            built.set(true);
            Ok(archive.clone())
        },
        |path| {
            assert!(built.get());
            *installed_path.borrow_mut() = Some(path.to_path_buf());
            Ok(())
        },
    )
    .expect("auto-install watch cycle");
    assert_eq!(result, archive);
    assert_eq!(*installed_path.borrow(), Some(archive));
}

#[test]
fn watch_does_not_install_when_build_fails() {
    use std::cell::Cell;

    let installed = Cell::new(false);
    let result = super::build_then_maybe_install(
        true,
        || Err("native build failed".to_owned()),
        |_| {
            installed.set(true);
            Ok(())
        },
    );
    assert_eq!(
        result,
        Err(super::WatchCycleError::Build(
            "native build failed".to_owned()
        ))
    );
    assert!(!installed.get());
}

#[test]
fn watch_snapshot_tracks_package_inputs_and_ignores_generated_targets() {
    let root = tempfile::tempdir().expect("watch workspace");
    let source = root.path().join("src/main.rs");
    let generated = root.path().join("target/generated.bin");
    std::fs::create_dir_all(source.parent().expect("source parent")).expect("source directory");
    std::fs::create_dir_all(generated.parent().expect("target parent")).expect("target directory");
    std::fs::write(&source, "fn main() {}\n").expect("source file");

    let before =
        super::InputSnapshot::capture(&[root.path().to_path_buf()]).expect("initial snapshot");
    std::fs::write(&generated, "build artifact").expect("generated file");
    let with_target = super::InputSnapshot::capture(&[root.path().to_path_buf()])
        .expect("snapshot excludes target");
    assert_eq!(before, with_target);

    std::fs::write(&source, "fn main() { println!(\"changed\"); }\n").expect("updated source");
    let after =
        super::InputSnapshot::capture(&[root.path().to_path_buf()]).expect("updated snapshot");
    assert_ne!(with_target, after);

    std::fs::remove_file(&source).expect("remove source input");
    let removed = super::InputSnapshot::capture(&[root.path().to_path_buf()])
        .expect("removed input snapshot");
    assert_ne!(after, removed);
}

#[test]
fn invalid_package_resolution_fails_without_device_access() {
    let mut args = selected_args();
    args.package = "package-that-does-not-exist".to_owned();
    let plan = PackageBuildPlan::from_build_args(args);
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");

    let error = plan.resolve_artifacts(&root, false).unwrap_err();

    assert!(error.to_string().contains("package-that-does-not-exist"));
}

#[test]
fn inspect_reports_decoded_package_payloads_and_description() {
    use crate::package_format::{VescPackageInput, build_vesc_package};

    let root = tempfile::tempdir().expect("temporary package directory");
    let descriptor = r#"
        import QtQuick 2.15
        Item {
            property string pkgName: "Inspect Fixture"
            property string pkgDescriptionMd: "README.md"
            property string pkgLisp: "code.lisp"
            property string pkgQml: "app.qml"
            property bool pkgQmlIsFullscreen: true
            property string pkgOutput: "inspect.vescpkg"
        }
    "#;
    let archive = build_vesc_package(&VescPackageInput {
        name: "Inspect Fixture",
        description_md: "Fixture description",
        lisp_source: "(print \"ready\")\n",
        lisp_editor_path: root.path(),
        qml_file: "Item {}",
        pkg_desc_qml: descriptor,
        qml_is_fullscreen: true,
    })
    .expect("build fixture package");
    let path = root.path().join("inspect.vescpkg");
    std::fs::write(&path, archive).expect("write fixture package");
    let plan = PackageBuildPlan::from_inspect_archive(path.clone());
    let (inspected_path, package) = plan.inspect_archive().expect("inspect archive");
    assert_eq!(inspected_path, path);

    let report = super::package_inspection_json(&package, &path);

    assert_eq!(report["name"], "Inspect Fixture");
    assert_eq!(report["description"], "Fixture description");
    assert!(report["lisp_data_bytes"].as_u64().unwrap_or_default() > 0);
    assert_eq!(report["qml"]["fullscreen"], true);
    assert_eq!(report["qml"]["source_bytes"], "Item {}".len());

    let text = super::package_inspection_text(&package, &path);
    assert!(text.contains("Description: Fixture description\n"));
    assert!(text.contains("QML: 7 bytes (fullscreen)\n"));
}
