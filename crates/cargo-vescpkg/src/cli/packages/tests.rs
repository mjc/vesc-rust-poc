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
    assert_eq!(build.compression(), PackageCompression::Fast);
}

#[test]
fn elf_audit_uses_the_shared_package_selection_plan() {
    let audit = ElfAuditArgs {
        package: "vesc-rust-poc".to_owned(),
        elf: None,
        target: "thumbv7em-none-eabihf".to_owned(),
        profile: "release".to_owned(),
        no_builtins: true,
        deny_panic: true,
    };

    let plan = PackageBuildPlan::from_audit_args(&audit);

    assert_eq!(plan.options.package, audit.package);
    assert_eq!(plan.options.target, audit.target);
    assert_eq!(plan.options.profile, audit.profile);
    assert_eq!(plan.options.manifest_path, None);
    assert_eq!(plan.options.features, None);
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
fn inspect_json_reports_decoded_package_payloads_and_qml_mode() {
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
    let package = crate::package_install::read_package_from_path(&path).expect("decode package");

    let report = super::package_inspection_json(&package, &path);

    assert_eq!(report["name"], "Inspect Fixture");
    assert_eq!(report["description"], "Fixture description");
    assert!(report["lisp_data_bytes"].as_u64().unwrap_or_default() > 0);
    assert_eq!(report["qml"]["fullscreen"], true);
    assert_eq!(report["qml"]["source_bytes"], "Item {}".len());
}
