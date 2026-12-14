use std::path::PathBuf;

use crate::package_format::PackageCompression;

use super::PackageBuildPlan;
use crate::cli::BuildArgs;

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
    let size_report = PackageBuildPlan::from_selection(
        "vesc-rust-poc".to_owned(),
        Some(PathBuf::from("Cargo.toml")),
        "thumbv7em-none-eabihf".to_owned(),
        "release".to_owned(),
        Some("feature-a,feature-b".to_owned()),
        PackageCompression::Fast,
    );

    assert_eq!(build, deploy);
    assert_eq!(build, control_loop_deploy);
    assert_eq!(build, size_report);
    assert_eq!(build.compression(), PackageCompression::Fast);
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
