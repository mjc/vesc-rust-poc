use std::path::{Path, PathBuf};

use super::{
    BuildArgs, CheckArgs, Command, DeployArgs, DeviceArgs, PackageCompression, PackageEraseArgs,
    PackageInstallArgs, PackagePackArgs, parse_args,
};

#[test]
fn command_reference_inventories_every_clap_subcommand() {
    let reference = include_str!("../../../../docs/cargo-vescpkg-command.md");
    let cmd = <super::Cli as clap::CommandFactory>::command();
    let subcommands: Vec<_> = cmd
        .get_subcommands()
        .filter(|sub| sub.get_name() != "help")
        .collect();
    assert!(!subcommands.is_empty());
    for sub in subcommands {
        let name = sub.get_name();
        let row = format!("| `{name}` |");
        assert!(
            reference.contains(&row),
            "command reference is missing `{row}`"
        );
    }
}

#[test]
fn parse_args_builds_typed_package_options() {
    let command = parse_args([
        "cargo-vescpkg",
        "build",
        "--package",
        "minimal-package",
        "--target",
        "thumbv7em-none-eabihf",
    ])
    .expect("parse build command");

    let Command::Build(args) = command else {
        panic!("expected build command");
    };
    assert_eq!(args.package.as_deref(), Some("minimal-package"));
    assert_eq!(args.target, "thumbv7em-none-eabihf");
    assert_eq!(args.profile, "release");
    assert_eq!(args.compression, PackageCompression::Zopfli);

    let Command::Build(fast_args) = parse_args([
        "cargo-vescpkg",
        "build",
        "-p",
        "minimal-package",
        "--compression",
        "fast",
    ])
    .expect("parse fast build command") else {
        panic!("expected build command");
    };
    assert_eq!(fast_args.compression, PackageCompression::Fast);
}

#[test]
fn parses_contract_show_with_json_flag() {
    let Command::Contract(args) =
        parse_args(["cargo-vescpkg", "contract", "show", "image.elf", "--json"])
            .expect("contract show parses")
    else {
        panic!("expected Contract");
    };
    assert_eq!(
        args.command,
        super::ContractSubcommand::Show {
            elf: PathBuf::from("image.elf"),
            json: true
        }
    );
}

#[test]
fn parse_args_builds_check_options_with_defaults_and_overrides() {
    let Command::Check(defaults) = parse_args(["cargo-vescpkg", "check"]).expect("parse check")
    else {
        panic!("expected check command");
    };
    assert_eq!(
        defaults,
        CheckArgs {
            package: None,
            manifest_path: None,
            target: "thumbv7em-none-eabihf".to_owned(),
            profile: "release".to_owned(),
            features: None,
            skip_host_tests: false,
            size: false,
        }
    );

    let Command::Check(args) = parse_args([
        "cargo-vescpkg",
        "check",
        "-p",
        "demo",
        "--manifest-path",
        "demo/Cargo.toml",
        "--features",
        "alpha,beta",
        "--skip-host-tests",
        "--size",
    ])
    .expect("parse configured check") else {
        panic!("expected check command");
    };
    assert_eq!(args.package.as_deref(), Some("demo"));
    assert_eq!(args.manifest_path, Some(PathBuf::from("demo/Cargo.toml")));
    assert_eq!(args.features.as_deref(), Some("alpha,beta"));
    assert!(args.skip_host_tests);
    assert!(args.size);
}

#[test]
fn check_host_test_command_forwards_manifest_package_and_features() {
    let args = CheckArgs {
        package: Some("demo".to_owned()),
        manifest_path: Some(PathBuf::from("alternate/Cargo.toml")),
        target: "thumbv7em-none-eabihf".to_owned(),
        profile: "release".to_owned(),
        features: Some("alpha,beta".to_owned()),
        skip_host_tests: false,
        size: false,
    };
    let command = super::check::host_test_command(Path::new("/workspace"), &args, "demo");
    let arguments: Vec<_> = command
        .get_args()
        .map(|argument| argument.to_string_lossy())
        .collect();

    assert_eq!(
        arguments,
        [
            "test",
            "--manifest-path",
            "alternate/Cargo.toml",
            "--package",
            "demo",
            "--features",
            "alpha,beta"
        ]
    );
    assert_eq!(command.get_current_dir(), Some(Path::new("/workspace")));
}

#[test]
fn parse_args_supports_wave_four_cli_flags() {
    let Command::Preview(long) =
        parse_args(["cargo-vescpkg", "preview", "--overwrite"]).expect("preview overwrite parses")
    else {
        panic!("expected Preview");
    };
    assert!(long.overwrite);
    let Command::Preview(short) =
        parse_args(["cargo-vescpkg", "preview", "-f"]).expect("preview -f parses")
    else {
        panic!("expected Preview");
    };
    assert!(short.overwrite);

    let Command::Simulate(args) = parse_args(["cargo-vescpkg", "simulate", "--list-scenarios"])
        .expect("simulate list scenarios parses")
    else {
        panic!("expected Simulate");
    };
    assert!(args.list_scenarios);
    let Command::Check(args) =
        parse_args(["cargo-vescpkg", "check", "--size"]).expect("check size parses")
    else {
        panic!("expected Check");
    };
    assert!(args.size);
}

#[test]
fn parses_wave_five_cli_arguments() {
    let Command::Inspect(args) = parse_args(["cargo-vescpkg", "inspect", "foo.vescpkg", "--json"])
        .expect("inspect json parses")
    else {
        panic!("expected Inspect")
    };
    assert_eq!(args.path, PathBuf::from("foo.vescpkg"));
    assert!(args.json);

    let Command::Preview(args) = parse_args([
        "cargo-vescpkg",
        "preview",
        "--messages-output",
        "package/messages.js",
    ])
    .expect("preview messages output parses") else {
        panic!("expected Preview")
    };
    assert_eq!(
        args.messages_output,
        Some(PathBuf::from("package/messages.js"))
    );

    let Command::Simulate(args) = parse_args([
        "cargo-vescpkg",
        "simulate",
        "--set",
        "a=1",
        "--compare-set",
        "a=2",
    ])
    .expect("simulate overrides parse") else {
        panic!("expected Simulate")
    };
    assert_eq!(args.set, ["a=1"]);
    assert_eq!(args.compare_set, ["a=2"]);
}

#[test]
fn parse_args_accepts_standalone_build_and_init_arguments() {
    assert!(parse_args(["cargo-vescpkg", "build"]).is_ok());
    let Command::Init(args) = parse_args([
        "cargo-vescpkg",
        "init",
        "demo",
        "--name",
        "Demo Package",
        "--sdk-path",
        "/repo",
        "--template",
        "monitor",
    ])
    .expect("parse init") else {
        panic!("expected init command");
    };
    assert_eq!(args.path, PathBuf::from("demo"));
    assert_eq!(args.name.as_deref(), Some("Demo Package"));
    assert_eq!(args.sdk_path, Some(PathBuf::from("/repo")));
    assert_eq!(args.template, super::InitTemplate::Monitor);

    let dashboard = parse_args([
        "cargo-vescpkg",
        "init",
        "dashboard",
        "--template",
        "dashboard",
    ])
    .unwrap();
    let Command::Init(args) = dashboard else {
        panic!("expected init command");
    };
    assert_eq!(args.template, super::InitTemplate::Dashboard);
    assert!(parse_args(["cargo-vescpkg", "init", "--template", "other"]).is_err());

    let Command::Init(list) =
        parse_args(["cargo-vescpkg", "init", "--list-templates"]).expect("parse template listing")
    else {
        panic!("expected init command");
    };
    assert!(list.list_templates);
}

#[test]
fn parse_args_accepts_the_developer_toolchain_doctor() {
    assert!(matches!(
        parse_args(["cargo-vescpkg", "doctor"]),
        Ok(Command::Doctor)
    ));
}

#[test]
fn parse_args_accepts_the_cargo_subcommand_shim() {
    let command = parse_args([
        "cargo-vescpkg",
        "vescpkg",
        "build",
        "--package",
        "minimal-package",
    ])
    .expect("parse Cargo subcommand invocation");

    assert!(matches!(command, Command::Build(_)));
}

#[test]
fn parse_args_supports_elf_audit_options() {
    let command = parse_args([
        "cargo-vescpkg",
        "elf-audit",
        "-p",
        "float-out-boy",
        "--no-builtins",
    ])
    .expect("parse elf-audit command");

    let Command::ElfAudit(args) = command else {
        panic!("expected elf-audit command");
    };
    assert_eq!(args.package, "float-out-boy");
    assert!(args.no_builtins);
    assert!(args.elf.is_none());
}

#[test]
fn parse_args_builds_a_typed_custom_app_data_probe() {
    let command = parse_args([
        "cargo-vescpkg",
        "custom-app-data",
        "101,0,2",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse custom app-data probe");

    let Command::CustomAppData(args) = command else {
        panic!("expected custom app-data command");
    };
    assert_eq!(args.payload, [101, 0, 2]);
    assert_eq!(args.device.device_name.as_deref(), Some("VESC BLE UART"));
}

#[test]
fn parse_args_builds_a_read_only_custom_config_probe() {
    let command = parse_args([
        "cargo-vescpkg",
        "custom-config",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse custom-config probe");

    let Command::CustomConfig(args) = command else {
        panic!("expected custom-config command");
    };
    assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
}

#[test]
fn parse_args_builds_a_fixed_audio_beep_probe() {
    let command = parse_args(["cargo-vescpkg", "audio-beep", "--device", "VESC BLE UART"])
        .expect("parse audio-beep probe");

    let Command::AudioBeep(args) = command else {
        panic!("expected audio-beep command");
    };
    assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
}

#[test]
fn parse_args_builds_a_read_only_lisp_stats_probe() {
    let command = parse_args(["cargo-vescpkg", "lisp-stats", "--device", "VESC BLE UART"])
        .expect("parse Lisp stats probe");

    let Command::LispStats(args) = command else {
        panic!("expected Lisp stats command");
    };
    assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
}

#[test]
fn parse_args_builds_a_read_only_firmware_values_probe() {
    let command = parse_args([
        "cargo-vescpkg",
        "firmware-values",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse firmware values probe");

    let Command::FirmwareValues(args) = command else {
        panic!("expected firmware values command");
    };
    assert_eq!(args.device_name.as_deref(), Some("VESC BLE UART"));
}

#[test]
fn parse_args_accepts_fob_log_with_no_parameters() {
    let command = parse_args(["cargo-vescpkg", "fob-log"]).expect("parse no-arg FOB log");

    let Command::FobLog(args) = command else {
        panic!("expected FOB log command");
    };
    assert_eq!(args.output, None);
    assert_eq!(args.samples.get(), 100);
    assert_eq!(args.interval_ms.get(), 100);
    assert_eq!(args.device.device_name, None);
    assert_eq!(args.device.address, None);
}

#[test]
fn parse_args_builds_a_bounded_fob_log() {
    let command = parse_args([
        "cargo-vescpkg",
        "fob-log",
        "ride.csv",
        "--samples",
        "12",
        "--interval-ms",
        "50",
    ])
    .expect("parse FOB log");

    let Command::FobLog(args) = command else {
        panic!("expected FOB log command");
    };
    assert_eq!(args.output, Some(PathBuf::from("ride.csv")));
    assert_eq!(args.samples.get(), 12);
    assert_eq!(args.interval_ms.get(), 50);
}

#[test]
fn parse_args_builds_a_read_only_firmware_imu_probe() {
    let command = parse_args(["cargo-vescpkg", "firmware-imu", "--device", "VESC BLE UART"])
        .expect("parse firmware IMU probe");

    let Command::FirmwareImu(args) = command else {
        panic!("expected firmware IMU command");
    };
    assert_eq!(args.set_live, None);
    assert!(!args.store);
    assert_eq!(args.device.device_name.as_deref(), Some("VESC BLE UART"));
}

#[test]
fn parse_args_builds_a_live_only_firmware_imu_update() {
    let command = parse_args([
        "cargo-vescpkg",
        "firmware-imu",
        "--set-live",
        "0.4",
        "0.0",
        "0.1",
    ])
    .expect("parse live firmware IMU update");

    let Command::FirmwareImu(args) = command else {
        panic!("expected firmware IMU command");
    };
    assert_eq!(args.set_live, Some(vec![0.4, 0.0, 0.1]));
    assert!(!args.store);
}

#[test]
fn parse_args_requires_values_for_a_stored_firmware_imu_update() {
    assert!(parse_args(["cargo-vescpkg", "firmware-imu", "--store"]).is_err());
    let command = parse_args([
        "cargo-vescpkg",
        "firmware-imu",
        "--set-live",
        "2.0",
        "0.2",
        "0.3",
        "--store",
    ])
    .expect("parse stored firmware IMU update");
    let Command::FirmwareImu(args) = command else {
        panic!("expected firmware IMU command");
    };
    assert!(args.store);
}

#[test]
fn parse_args_maps_commands_and_shared_device_flags() {
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "loopback",
            "--device",
            "Floatwheel PintV",
            "--address",
            "AA:BB:CC:DD:EE:FF",
        ])
        .expect("loopback"),
        Command::Probe(DeviceArgs {
            device_name: Some("Floatwheel PintV".to_owned()),
            address: Some("AA:BB:CC:DD:EE:FF".to_owned()),
            port: None,
            usb: false,
        })
    );
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "control-loop",
            "--device",
            "Floatwheel PintV",
        ])
        .expect("control-loop"),
        Command::ControlLoopProbe(DeviceArgs {
            device_name: Some("Floatwheel PintV".to_owned()),
            address: None,
            port: None,
            usb: false,
        })
    );
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "control-loop-deploy",
            "-p",
            "vesc-example-control-loop-smoke",
            "--device",
            "Floatwheel PintV",
        ])
        .expect("control-loop-deploy"),
        Command::ControlLoopDeploy(DeployArgs {
            build: BuildArgs {
                package: Some("vesc-example-control-loop-smoke".to_owned()),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Zopfli,
            },
            device: DeviceArgs {
                device_name: Some("Floatwheel PintV".to_owned()),
                address: None,
                port: None,
                usb: false,
            },
            skip_qml: false,
            plain_progress: false,
        })
    );
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "control-loop-deploy",
            "-p",
            "vesc-example-control-loop-smoke",
            "--skip-qml",
        ])
        .expect("control-loop-deploy skip-qml"),
        Command::ControlLoopDeploy(DeployArgs {
            build: BuildArgs {
                package: Some("vesc-example-control-loop-smoke".to_owned()),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Zopfli,
            },
            device: DeviceArgs {
                device_name: None,
                address: None,
                port: None,
                usb: false,
            },
            skip_qml: true,
            plain_progress: false,
        })
    );
}

#[test]
fn parse_args_uses_clap_errors_for_invalid_commands() {
    assert_eq!(
        parse_args(["cargo-vescpkg"])
            .expect_err("missing subcommand")
            .kind(),
        clap::error::ErrorKind::DisplayHelpOnMissingArgumentOrSubcommand
    );
    assert_eq!(
        parse_args(["cargo-vescpkg", "spoon"])
            .expect_err("unknown subcommand")
            .kind(),
        clap::error::ErrorKind::InvalidSubcommand
    );
    assert_eq!(
        parse_args(["cargo-vescpkg", "erase-package", "--force"])
            .expect_err("unknown argument")
            .kind(),
        clap::error::ErrorKind::UnknownArgument
    );
}

#[test]
fn parse_args_maps_probe_and_package_commands() {
    for flag in ["-o", "--output"] {
        assert_eq!(
            parse_args([
                "cargo-vescpkg",
                "package-pack",
                "pkgdesc.qml",
                flag,
                "out/refloat.vescpkg",
            ])
            .expect("package pack"),
            Command::PackagePack(PackagePackArgs {
                descriptor_path: "pkgdesc.qml".into(),
                output: Some("out/refloat.vescpkg".into()),
                reduce_lisp: false,
                compression: PackageCompression::Zopfli,
            })
        );
    }
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "package-pack",
            "pkgdesc.qml",
            "--reduce-lisp",
            "--compression",
            "fast",
        ])
        .expect("package pack reduce lisp"),
        Command::PackagePack(PackagePackArgs {
            descriptor_path: "pkgdesc.qml".into(),
            output: None,
            reduce_lisp: true,
            compression: PackageCompression::Fast,
        })
    );
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "package-install",
            "foo.vescpkg",
            "--address",
            "AA:BB:CC:DD:EE:FF",
            "--skip-qml",
            "--compression",
            "fast",
        ])
        .expect("package install"),
        Command::PackageInstall(PackageInstallArgs {
            package_path: "foo.vescpkg".into(),
            device: DeviceArgs {
                device_name: None,
                address: Some("AA:BB:CC:DD:EE:FF".to_owned()),
                port: None,
                usb: false,
            },
            skip_qml: true,
            compression: PackageCompression::Fast,
            plain_progress: false,
        })
    );
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "erase-package",
            "--device",
            "VESC BLE UART",
            "--no-preflight",
        ])
        .expect("erase package"),
        Command::ErasePackage(PackageEraseArgs {
            device: DeviceArgs {
                device_name: Some("VESC BLE UART".to_owned()),
                address: None,
                port: None,
                usb: false,
            },
            no_preflight: true,
            plain_progress: false,
        })
    );
}

#[test]
fn parse_args_maps_deploy_package_and_device_flags() {
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "deploy",
            "-p",
            "vesc-example-loopback",
            "--device",
            "VESC BLE UART",
        ])
        .expect("deploy package"),
        Command::Deploy(DeployArgs {
            build: BuildArgs {
                package: Some("vesc-example-loopback".to_owned()),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Zopfli,
            },
            device: DeviceArgs {
                device_name: Some("VESC BLE UART".to_owned()),
                address: None,
                port: None,
                usb: false,
            },
            skip_qml: false,
            plain_progress: false,
        })
    );
    assert_eq!(
        parse_args([
            "cargo-vescpkg",
            "deploy",
            "-p",
            "vesc-example-loopback",
            "--skip-qml",
            "--compression",
            "fast",
            "--plain-progress",
        ])
        .expect("deploy skip-qml"),
        Command::Deploy(DeployArgs {
            build: BuildArgs {
                package: Some("vesc-example-loopback".to_owned()),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Fast,
            },
            device: DeviceArgs {
                device_name: None,
                address: None,
                port: None,
                usb: false,
            },
            skip_qml: true,
            plain_progress: true,
        })
    );
    let Command::PackageInstall(install_plain) = parse_args([
        "cargo-vescpkg",
        "package-install",
        "foo.vescpkg",
        "--plain-progress",
    ])
    .expect("package-install --plain-progress") else {
        panic!("expected PackageInstall");
    };
    assert!(install_plain.plain_progress);
    let Command::ErasePackage(erase_plain) =
        parse_args(["cargo-vescpkg", "erase-package", "--plain-progress"])
            .expect("erase-package --plain-progress")
    else {
        panic!("expected ErasePackage");
    };
    assert!(erase_plain.plain_progress);
}

#[test]
fn parse_args_allows_package_inference_for_build_only() {
    let Command::Build(args) = parse_args(["cargo-vescpkg", "build"]).expect("infer package")
    else {
        panic!("expected Build");
    };
    assert_eq!(args.package, None);
    for command in ["deploy", "control-loop-deploy"] {
        let error = parse_args(["cargo-vescpkg", command, "--usb"]).unwrap_err();
        assert_eq!(
            error.kind(),
            clap::error::ErrorKind::MissingRequiredArgument
        );
        assert!(error.to_string().contains("--package"));
    }
}

#[test]
fn parse_args_supports_size_report_options() {
    let Command::SizeReport(args) = parse_args([
        "cargo-vescpkg",
        "size-report",
        "-p",
        "float-out-boy",
        "--build",
        "--compare",
        "upstream-refloat.vescpkg",
        "--top",
        "15",
        "--json",
    ])
    .expect("size-report flags parse") else {
        panic!("expected SizeReport command");
    };
    assert_eq!(args.package, "float-out-boy");
    assert!(args.build);
    assert_eq!(
        args.compare,
        Some(PathBuf::from("upstream-refloat.vescpkg"))
    );
    assert_eq!(args.top, 15);
    assert!(args.json);
    assert_eq!(args.compression, PackageCompression::Zopfli);

    let Command::SizeReport(fast_args) =
        parse_args(["cargo-vescpkg", "size-report", "--compression", "fast"])
            .expect("size-report fast compression parses")
    else {
        panic!("expected SizeReport command");
    };
    assert_eq!(fast_args.compression, PackageCompression::Fast);

    assert!(
        parse_args([
            "cargo-vescpkg",
            "size-report",
            "--build",
            "--elf",
            "foo.elf",
        ])
        .is_err(),
        "--build must conflict with --elf"
    );
    assert!(
        parse_args([
            "cargo-vescpkg",
            "size-report",
            "--features",
            "foo",
            "--vescpkg",
            "bar.vescpkg",
        ])
        .is_err(),
        "--features must conflict with --vescpkg"
    );
}
