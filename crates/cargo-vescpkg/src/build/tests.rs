use super::{
    BuildOptions, PackageCompression, PackageMetadata, PayloadKind, VESC_TARGET,
    VESCPKG_IN_BUILD_SCRIPT_ENV, build_package_bytes, cargo_build_command,
    cargo_build_command_with_target_dir, cargo_message_artifacts, command_failure_message,
    package_elf_path, package_slug, package_watch_roots, select_package, stage_generated_assets,
    staged_artifacts_match_stamp, sync_staged_directory, validate_descriptor_fullscreen,
    validate_target, write_build_stamp,
};
use crate::package::Package;
use crate::package_wire::parse_vescpkg;
use serde_json::json;
use std::fs;
use std::path::Path;

#[test]
fn package_slug_matches_existing_artifact_names() {
    assert_eq!(package_slug("A minimal package"), "A-minimal-package");
}

#[test]
fn rejects_non_vesc_build_targets() {
    let error = validate_target("aarch64-apple-darwin").expect_err("host target");

    assert_eq!(
        error.to_string(),
        "unsupported VESC package target `aarch64-apple-darwin`"
    );
}

#[test]
fn accepts_the_vesc_build_target() {
    assert!(validate_target("thumbv7em-none-eabihf").is_ok());
}

#[test]
fn package_watch_roots_include_workspace_metadata_and_selected_local_crate() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir.join("../..");
    let expected_workspace = root.canonicalize().expect("workspace root");
    let expected_package = manifest_dir.canonicalize().expect("package root");
    let options = BuildOptions {
        package: "cargo-vescpkg".to_owned(),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Fast,
    };

    let roots = package_watch_roots(&root, &options).expect("Cargo watch roots");

    assert!(roots.contains(&expected_workspace.join("Cargo.toml")));
    assert!(roots.contains(&expected_package));
}

#[test]
fn preserves_rendered_cargo_diagnostics() {
    let stdout =
        br#"{"reason":"compiler-message","message":{"rendered":"error[E0308]: mismatched types\n"}}
{"reason":"build-finished","success":false}
"#;

    assert_eq!(
        command_failure_message(stdout, b"error: could not compile `broken`"),
        "error[E0308]: mismatched types\n"
    );
}

#[test]
fn stages_generated_qml_and_lisp_imports() {
    let temp = tempfile::tempdir().expect("tempdir");
    let generated = temp.path().join("generated");
    let output = temp.path().join("output");
    std::fs::create_dir_all(&generated).expect("generated directory");
    std::fs::create_dir_all(&output).expect("output directory");
    std::fs::write(generated.join("ui.qml"), "Item {}\n").expect("QML");
    std::fs::write(generated.join("bms.lisp"), "(define bms true)\n").expect("BMS Lisp");

    stage_generated_assets(&generated, &output).expect("stage assets");

    assert_eq!(
        std::fs::read_to_string(output.join("ui.qml")).expect("staged QML"),
        "Item {}\n"
    );
    assert_eq!(
        std::fs::read_to_string(output.join("bms.lisp")).expect("staged BMS Lisp"),
        "(define bms true)\n"
    );
}

#[test]
fn stages_nested_generated_assets() {
    let temp = tempfile::tempdir().expect("tempdir");
    let generated = temp.path().join("generated");
    let output = temp.path().join("output");
    std::fs::create_dir_all(generated.join("lib/config")).expect("generated directory");
    std::fs::create_dir_all(&output).expect("output directory");
    std::fs::write(generated.join("lib/config/defaults.lisp"), "(define x 1)\n")
        .expect("nested Lisp");

    stage_generated_assets(&generated, &output).expect("stage assets");

    assert_eq!(
        std::fs::read_to_string(output.join("lib/config/defaults.lisp"))
            .expect("staged nested Lisp"),
        "(define x 1)\n"
    );
}

#[test]
fn generated_assets_cannot_replace_the_native_payload() {
    let temp = tempfile::tempdir().expect("tempdir");
    let generated = temp.path().join("generated");
    let output = temp.path().join("output");
    std::fs::create_dir_all(generated.join("src")).expect("generated directory");
    std::fs::create_dir_all(output.join("src")).expect("output directory");
    std::fs::write(generated.join("src/package_lib.bin"), b"asset").expect("asset payload");
    std::fs::write(output.join("src/package_lib.bin"), b"native").expect("native payload");

    let error = stage_generated_assets(&generated, &output).expect_err("reserved payload");

    assert!(error.to_string().contains("src/package_lib.bin"));
    assert_eq!(
        std::fs::read(output.join("src/package_lib.bin")).expect("native payload"),
        b"native"
    );
}

#[test]
fn selects_any_single_binary_package_from_cargo_metadata() {
    let metadata = json!({
        "packages": [{
            "name": "minimal-package",
            "id": "path+file:///tmp/minimal-package#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "minimal-package", "kind": ["bin"]}],
            "metadata": {"vescpkg": {"name": "Minimal package"}}
        }]
    });

    let package = select_package(&metadata, "minimal-package").expect("package metadata");

    assert_eq!(package.name, "minimal-package");
    assert_eq!(package.target_name, "minimal-package");
    assert_eq!(package.display_name, "Minimal package");
    assert_eq!(package.payload_kind, PayloadKind::Binary);
    assert!(package.audit_builtins);
    assert!(!package.deny_panic);
}

#[test]
fn parses_explicit_audit_builtins_opt_out_and_deny_panic_metadata() {
    let metadata = json!({
        "packages": [{
            "name": "minimal-package",
            "id": "path+file:///tmp/minimal-package#0.1.0",
            "version": "0.1.0",
            "targets": [{"name": "minimal-package", "kind": ["bin"]}],
            "metadata": {"vescpkg": {"audit-builtins": false, "deny-panic": true}}
        }]
    });

    let package = select_package(&metadata, "minimal-package").expect("package metadata");
    assert!(!package.audit_builtins);
    assert!(package.deny_panic);
}

#[test]
fn package_audit_policy_is_shared_between_build_and_cli_overrides() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        target_name: "fixture".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: true,
        deny_panic: false,
    };

    assert_eq!(
        package.audit_options(None, false),
        crate::elf_audit::AuditOptions {
            audit_builtins: true,
            strict_writable_and_got: true,
            deny_panic: false,
        }
    );
    assert_eq!(
        package.audit_options(Some(false), true),
        crate::elf_audit::AuditOptions {
            audit_builtins: false,
            strict_writable_and_got: true,
            deny_panic: true,
        }
    );
}

#[test]
fn selects_a_staticlib_package_from_cargo_metadata() {
    let metadata = json!({
        "packages": [{
            "name": "static-package",
            "id": "path+file:///tmp/static-package#0.1.0",
            "version": "0.1.0",
            "targets": [{
                "name": "static_package",
                "kind": ["lib"],
                "crate_types": ["staticlib"]
            }],
            "metadata": {"vescpkg": {
                "name": "Static package",
                "version": "1.2.1",
                "qml-fullscreen": true
            }}
        }]
    });

    let package = select_package(&metadata, "static-package").expect("package metadata");

    assert_eq!(package.payload_kind, PayloadKind::Staticlib);
    assert_eq!(package.version, "1.2.1");
    assert!(package.qml_fullscreen);
}

#[test]
fn builds_and_decodes_a_fullscreen_qml_package() {
    let temp = tempfile::tempdir().expect("tempdir");
    std::fs::write(temp.path().join("ui.qml"), "import QtQuick 2.15\nItem {}\n")
        .expect("QML fixture");
    std::fs::write(
        temp.path().join("pkgdesc.qml"),
        "Item {\n\
                 property string pkgDescriptionMd: \"README.md\"\n\
                 property string pkgLisp: \"code.lisp\"\n\
                 property string pkgQml: \"ui.qml\"\n\
                 property bool pkgQmlIsFullscreen: true\n\
                 property string pkgOutput: \"Fullscreen-fixture-0.1.0.vescpkg\"\n\
             }\n",
    )
    .expect("descriptor fixture");
    std::fs::write(temp.path().join("README.md"), "fixture\n").expect("README fixture");
    std::fs::write(temp.path().join("code.lisp"), "(print \"fixture\")\n").expect("Lisp fixture");
    std::fs::create_dir(temp.path().join("src")).expect("payload directory");
    std::fs::write(temp.path().join("src/package_lib.bin"), b"native").expect("payload fixture");
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        target_name: "fixture".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Fullscreen fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: true,
        audit_builtins: false,
        deny_panic: false,
    };

    let bytes = build_package_bytes(
        &package,
        "Fullscreen-fixture-0.1.0",
        temp.path(),
        PackageCompression::Fast,
    )
    .expect("build package");
    let decoded = Package::from_bytes(&bytes).expect("decode package");

    assert!(decoded.qml_app_ui.expect("QML app UI").mode.is_fullscreen());
}

#[test]
fn archive_embeds_a_descriptor_matching_its_staged_files() {
    let temp = tempfile::tempdir().expect("tempdir");
    for (name, contents) in [
        ("README.md", "# Test Package\n"),
        (
            "code.lisp",
            "(import \"src/package_lib.bin\" 'package-lib)\n",
        ),
        ("ui.qml", "import QtQuick 2.15\nItem {}\n"),
        (
            "pkgdesc.qml",
            "import QtQuick 2.15\n\
                 Item {\n\
                     property string pkgName: \"Fixture Pkg\"\n\
                     property string pkgDescriptionMd: \"README.md\"\n\
                     property string pkgLisp: \"code.lisp\"\n\
                     property string pkgQml: \"ui.qml\"\n\
                     property bool pkgQmlIsFullscreen: false\n\
                     property string pkgOutput: \"Fixture-Pkg-0.1.0.vescpkg\"\n\
                     function isCompatible(fwRxParams) { return true; }\n\
                 }\n",
        ),
    ] {
        std::fs::write(temp.path().join(name), contents).expect("package fixture");
    }
    std::fs::create_dir(temp.path().join("src")).expect("payload directory");
    std::fs::write(temp.path().join("src/package_lib.bin"), b"native").expect("payload fixture");
    let package = PackageMetadata {
        id: "fixture-pkg".to_owned(),
        name: "vesc-example-fixture-pkg".to_owned(),
        target_name: "vesc-example-fixture-pkg".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture Pkg".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
    };

    let bytes = build_package_bytes(
        &package,
        "Fixture-Pkg-0.1.0",
        temp.path(),
        PackageCompression::Fast,
    )
    .expect("build package");
    let descriptor = parse_vescpkg(&bytes)
        .expect("decode package")
        .into_iter()
        .find(|field| field.key == "pkgDescQml")
        .map(|field| String::from_utf8(field.value).expect("UTF-8 descriptor"))
        .expect("embedded descriptor");

    assert!(descriptor.contains("pkgDescriptionMd: \"README.md\""));
    assert!(descriptor.contains("pkgLisp: \"code.lisp\""));
    assert!(descriptor.contains("pkgQml: \"ui.qml\""));
    assert!(descriptor.contains("pkgOutput: \"Fixture-Pkg-0.1.0.vescpkg\""));
    assert!(descriptor.contains("function isCompatible"));
}

#[test]
fn rejects_conflicting_fullscreen_metadata_and_descriptor() {
    let error = validate_descriptor_fullscreen("property bool pkgQmlIsFullscreen: true\n", false)
        .expect_err("contradictory descriptor");

    assert!(error.to_string().contains("Cargo metadata"));
}

#[test]
fn rejects_descriptor_paths_that_do_not_match_the_staged_artifact() {
    let temp = tempfile::tempdir().expect("tempdir");
    std::fs::write(temp.path().join("code.lisp"), "(print \"fixture\")\n").expect("Lisp fixture");
    std::fs::write(
        temp.path().join("pkgdesc.qml"),
        "Item {\n\
                 property string pkgDescriptionMd: \"README.md\"\n\
                 property string pkgLisp: \"code.lisp\"\n\
                 property string pkgQml: \"\"\n\
                 property string pkgOutput: \"Fixture-0.1.0.vescpkg\"\n\
             }\n",
    )
    .expect("descriptor fixture");
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        target_name: "fixture".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
    };

    let error = build_package_bytes(
        &package,
        "Fixture-0.1.0",
        temp.path(),
        PackageCompression::Fast,
    )
    .expect_err("stale descriptor path");

    assert!(
        error
            .to_string()
            .contains("pkgDescriptionMd names absent staged file `README.md`")
    );
}

#[test]
fn staticlib_build_uses_cargo_rustc_without_overriding_configured_flags() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        target_name: "fixture".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Staticlib,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
    };
    let options = BuildOptions {
        package: "fixture".to_owned(),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Fast,
    };

    let command =
        cargo_build_command(Path::new("/repo"), &options, &package).expect("Cargo command");
    let args = command
        .get_args()
        .map(|arg| arg.to_string_lossy().into_owned())
        .collect::<Vec<_>>();
    let env = command
        .get_envs()
        .map(|(name, value)| (name.to_owned(), value.map(ToOwned::to_owned)))
        .collect::<Vec<_>>();

    assert_eq!(args.first().map(String::as_str), Some("rustc"));
    assert!(args.iter().any(|arg| arg == "--lib"));
    assert!(args.ends_with(&[
        "--".to_owned(),
        "-C".to_owned(),
        "relocation-model=pic".to_owned(),
    ]));
    assert!(env.is_empty());
}

#[test]
fn binary_build_uses_pic_for_the_selected_cargo_target() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "fixture".to_owned(),
        target_name: "fixture-bin".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Fixture".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
    };
    let options = BuildOptions {
        package: "fixture".to_owned(),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Fast,
    };

    let command =
        cargo_build_command(Path::new("/repo"), &options, &package).expect("Cargo command");
    let args = command
        .get_args()
        .map(|arg| arg.to_string_lossy().into_owned())
        .collect::<Vec<_>>();

    assert_eq!(args.first().map(String::as_str), Some("rustc"));
    assert!(args.windows(2).any(|args| args == ["--bin", "fixture-bin"]));
    assert!(args.ends_with(&[
        "--".to_owned(),
        "-C".to_owned(),
        "relocation-model=pic".to_owned(),
    ]));
}

#[test]
fn rejects_a_version_that_is_not_one_path_component() {
    let metadata = json!({
        "packages": [{
            "name": "static-package",
            "id": "path+file:///tmp/static-package#0.1.0",
            "version": "0.1.0",
            "targets": [{
                "name": "static_package",
                "kind": ["lib"],
                "crate_types": ["staticlib"]
            }],
            "metadata": {"vescpkg": {"version": "../../outside"}}
        }]
    });

    let error = select_package(&metadata, "static-package").expect_err("unsafe version");

    assert!(error.to_string().contains("version"));
}

#[test]
fn selects_only_matching_build_artifacts() {
    let package = PackageMetadata {
        id: "path+file:///tmp/minimal-package#0.1.0".to_owned(),
        name: "minimal-package".to_owned(),
        target_name: "minimal-package".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Minimal package".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
    };
    let artifact = json!({
        "reason": "compiler-artifact",
        "package_id": "path+file:///tmp/minimal-package#0.1.0",
        "target": {"name": "minimal-package", "kind": ["bin"]},
        "executable": "/tmp/minimal-package"
    });
    let build_script = json!({
        "reason": "build-script-executed",
        "package_id": "path+file:///tmp/minimal-package#0.1.0",
        "out_dir": "/tmp/out"
    });
    let unrelated = json!({
        "reason": "compiler-artifact",
        "package_id": "path+file:///tmp/other#0.1.0",
        "target": {"name": "minimal-package", "kind": ["bin"]},
        "executable": "/tmp/other"
    });

    assert_eq!(
        cargo_message_artifacts(&artifact, &package),
        (Some("/tmp/minimal-package".into()), None)
    );
    assert_eq!(
        cargo_message_artifacts(&build_script, &package),
        (None, Some("/tmp/out".into()))
    );
    assert_eq!(cargo_message_artifacts(&unrelated, &package), (None, None));
}

#[test]
fn selects_staticlib_archive_from_build_artifacts() {
    let package = PackageMetadata {
        id: "path+file:///tmp/static-package#0.1.0".to_owned(),
        name: "static-package".to_owned(),
        target_name: "static_package".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Static package".to_owned(),
        payload_kind: PayloadKind::Staticlib,
        qml_fullscreen: false,
        audit_builtins: false,
        deny_panic: false,
    };
    let artifact = json!({
        "reason": "compiler-artifact",
        "package_id": "path+file:///tmp/static-package#0.1.0",
        "target": {
            "name": "static_package",
            "kind": ["lib"],
            "crate_types": ["staticlib"]
        },
        "filenames": ["/tmp/libstatic_package.a"]
    });

    assert_eq!(
        cargo_message_artifacts(&artifact, &package),
        (Some("/tmp/libstatic_package.a".into()), None)
    );
}

#[test]
fn bundled_build_support_linker_script_matches_canonical_scripts() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut checked = 0usize;
    for relative in [
        "../vescpkg-build-support/vescpkg-link.ld",
        "../../examples/vescpkg-link.ld",
    ] {
        let candidate = manifest_dir.join(relative);
        assert!(
            candidate.is_file(),
            "canonical linker script must exist at {}",
            candidate.display()
        );
        assert_eq!(
            vescpkg_build_support::LINKER_SCRIPT,
            std::fs::read(&candidate).expect("read canonical linker script")
        );
        checked += 1;
    }
    assert_eq!(checked, 2);
}

#[test]
fn staged_artifacts_stamp_requires_matching_elf_and_options() {
    let dir = tempfile::tempdir().expect("temp dir");
    let output_dir = dir.path().join("pkg-0.1.0");
    fs::create_dir_all(&output_dir).expect("output dir");
    let elf_path = dir.path().join("pkg.elf");
    fs::write(&elf_path, b"elf-v1").expect("write elf");

    let options = BuildOptions {
        package: "pkg".to_owned(),
        manifest_path: None,
        target: "thumbv7em-none-eabihf".to_owned(),
        profile: "release".to_owned(),
        features: Some("beta, alpha".to_owned()),
        compression: PackageCompression::Fast,
    };
    assert!(!staged_artifacts_match_stamp(
        &output_dir,
        "pkg",
        &options,
        &elf_path,
    ));

    write_build_stamp(&output_dir, "pkg", &options, &elf_path).expect("write stamp");
    assert!(staged_artifacts_match_stamp(
        &output_dir,
        "pkg",
        &options,
        &elf_path,
    ));

    let reordered_features = BuildOptions {
        features: Some("alpha beta".to_owned()),
        ..options.clone()
    };
    assert!(staged_artifacts_match_stamp(
        &output_dir,
        "pkg",
        &reordered_features,
        &elf_path,
    ));

    let different_features = BuildOptions {
        features: Some("gamma".to_owned()),
        ..options.clone()
    };
    assert!(!staged_artifacts_match_stamp(
        &output_dir,
        "pkg",
        &different_features,
        &elf_path,
    ));

    let different_profile = BuildOptions {
        profile: "dev".to_owned(),
        ..options.clone()
    };
    assert!(!staged_artifacts_match_stamp(
        &output_dir,
        "pkg",
        &different_profile,
        &elf_path,
    ));

    fs::write(&elf_path, b"elf-v2").expect("overwrite elf");
    assert!(!staged_artifacts_match_stamp(
        &output_dir,
        "pkg",
        &options,
        &elf_path,
    ));
}

#[test]
fn package_elf_prefers_verified_nested_build_over_stale_direct_build() {
    let dir = tempfile::tempdir().expect("temp dir");
    let output_dir = dir.path().join("pkg-0.1.0");
    fs::create_dir_all(&output_dir).expect("output dir");
    let elf_path = dir
        .path()
        .join("vescpkg-target/thumbv7em-none-eabihf/release/pkg");
    fs::create_dir_all(elf_path.parent().expect("elf parent")).expect("elf parent dir");
    fs::write(&elf_path, b"elf-bytes").expect("write elf");

    let options = BuildOptions {
        package: "pkg".to_owned(),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Zopfli,
    };
    write_build_stamp(&output_dir, "pkg", &options, &elf_path).expect("write stamp");
    let relative = std::path::Path::new("thumbv7em-none-eabihf/release/pkg");
    let direct = dir.path().join(relative);
    fs::create_dir_all(direct.parent().unwrap()).unwrap();
    fs::write(&direct, b"old direct build").unwrap();
    let resolve = || package_elf_path(dir.path(), relative, &output_dir, "pkg", &options);
    assert_eq!(resolve(), elf_path);
    fs::write(&elf_path, b"mutated-elf").expect("mutate elf");
    assert_eq!(resolve(), direct);
}

#[test]
fn nested_build_script_command_isolates_target_dir_and_rustflags() {
    let package = PackageMetadata {
        id: "fixture".to_owned(),
        name: "keel".to_owned(),
        target_name: "keel".to_owned(),
        version: "0.1.0".to_owned(),
        display_name: "Keel".to_owned(),
        payload_kind: PayloadKind::Binary,
        qml_fullscreen: false,
        audit_builtins: true,
        deny_panic: false,
    };
    let options = BuildOptions {
        package: "keel".to_owned(),
        manifest_path: None,
        target: VESC_TARGET.to_owned(),
        profile: "release".to_owned(),
        features: None,
        compression: PackageCompression::Zopfli,
    };
    let nested = Path::new("/tmp/outer/vescpkg-target");
    let command =
        cargo_build_command_with_target_dir(Path::new("/repo"), &options, &package, Some(nested))
            .expect("nested command");
    let envs = command
        .get_envs()
        .map(|(k, v)| {
            (
                k.to_string_lossy().into_owned(),
                v.map(|val| val.to_string_lossy().into_owned()),
            )
        })
        .collect::<Vec<_>>();
    assert!(envs.contains(&(
        "CARGO_TARGET_DIR".to_owned(),
        Some(nested.display().to_string()),
    )));
    assert!(envs.contains(&(VESCPKG_IN_BUILD_SCRIPT_ENV.to_owned(), Some("1".to_owned()),)));
    assert!(envs.contains(&("CARGO_ENCODED_RUSTFLAGS".to_owned(), None)));
    assert!(envs.contains(&("RUSTFLAGS".to_owned(), None)));
    assert!(envs.contains(&("CARGO_MAKEFLAGS".to_owned(), None)));
}

#[test]
fn sync_staged_directory_preserves_unchanged_output_and_replaces_changed_output() {
    let root = tempfile::tempdir().expect("temp root");
    let output_dir = root.path().join("Keel-0.1.0");

    let stage1 = tempfile::tempdir_in(root.path()).expect("stage1");
    fs::write(stage1.path().join("Keel-0.1.0.vescpkg"), b"v1").expect("write v1");
    sync_staged_directory(stage1, &output_dir, root.path()).expect("initial sync");
    assert_eq!(
        fs::read(output_dir.join("Keel-0.1.0.vescpkg")).expect("read v1"),
        b"v1"
    );

    let mtime_v1 = fs::metadata(output_dir.join("Keel-0.1.0.vescpkg"))
        .expect("v1 metadata")
        .modified()
        .expect("v1 mtime");
    std::thread::sleep(std::time::Duration::from_millis(50));

    let stage2 = tempfile::tempdir_in(root.path()).expect("stage2");
    fs::write(stage2.path().join("Keel-0.1.0.vescpkg"), b"v1").expect("write identical v1");
    sync_staged_directory(stage2, &output_dir, root.path()).expect("idempotent sync");
    let mtime_same = fs::metadata(output_dir.join("Keel-0.1.0.vescpkg"))
        .expect("same metadata")
        .modified()
        .expect("same mtime");
    assert_eq!(mtime_v1, mtime_same);

    let stage3 = tempfile::tempdir_in(root.path()).expect("stage3");
    fs::write(stage3.path().join("Keel-0.1.0.vescpkg"), b"v2").expect("write v2");
    sync_staged_directory(stage3, &output_dir, root.path()).expect("update sync");
    assert_eq!(
        fs::read(output_dir.join("Keel-0.1.0.vescpkg")).expect("read v2"),
        b"v2"
    );
}
