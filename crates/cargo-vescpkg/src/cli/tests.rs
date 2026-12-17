use std::path::PathBuf;

use clap::Parser;

use super::doctor::DoctorArgs;
use super::init::{InitArgs, NewArgs, PackageTemplate, SdkSourceArgs};
use super::{
    BuildArgs, Command, DeployArgs, DeviceArgs, InspectArgs, PackageCompression, PackageEraseArgs,
    PackageInstallArgs, PackagePackArgs, discovery::ScanOutputFormat, parse_args,
};

#[test]
fn command_reference_inventories_every_clap_subcommand() {
    let reference = include_str!("../../../../docs/cargo-vescpkg-command.md");
    let mut cmd = <super::Cli as clap::CommandFactory>::command();
    cmd.build();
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
        assert_nested_leaf_commands_are_documented(sub, name, reference);
    }
}

fn assert_nested_leaf_commands_are_documented(
    command: &clap::Command,
    parent_path: &str,
    reference: &str,
) {
    let subcommands: Vec<_> = command
        .get_subcommands()
        .filter(|sub| sub.get_name() != "help")
        .collect();
    if subcommands.is_empty() {
        return;
    }

    for subcommand in subcommands {
        let path = format!("{parent_path} {}", subcommand.get_name());
        let children: Vec<_> = subcommand
            .get_subcommands()
            .filter(|sub| sub.get_name() != "help")
            .collect();
        if children.is_empty() {
            let row = format!("| `{path}` |");
            assert!(
                reference.contains(&row),
                "command reference is missing `{row}`"
            );
        } else {
            assert_nested_leaf_commands_are_documented(subcommand, &path, reference);
        }
    }
}

#[test]
fn extensions_is_a_documented_json_capable_command() {
    let Command::Extensions(args) =
        parse_args(["cargo-vescpkg", "extensions", "--json"]).expect("parse extensions inventory")
    else {
        panic!("expected extensions");
    };
    assert!(args.json);
    assert!(parse_args(["cargo-vescpkg", "extensions", "--unknown"]).is_err());
}

#[test]
fn local_companion_switch_cannot_be_parsed_as_a_builtin_option() {
    for args in [
        vec!["cargo-vescpkg", "build", "--local", "sample"],
        vec!["cargo-vescpkg", "extensions", "--local", "sample"],
    ] {
        assert!(parse_args(args).is_err());
    }
    assert!(!super::extensions::valid_namespace("bad-name"));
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
    assert_eq!(args.package, "minimal-package");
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
fn parse_args_builds_package_check_with_cargo_build_options() {
    let Command::Check(args) = parse_args([
        "cargo-vescpkg",
        "check",
        "-p",
        "minimal-package",
        "--manifest-path",
        "packages/minimal/Cargo.toml",
        "--features",
        "feature-a,feature-b",
        "--compression",
        "fast",
    ])
    .expect("parse check command") else {
        panic!("expected check command");
    };

    assert_eq!(args.package, "minimal-package");
    assert_eq!(
        args.manifest_path,
        Some(PathBuf::from("packages/minimal/Cargo.toml"))
    );
    assert_eq!(args.features.as_deref(), Some("feature-a,feature-b"));
    assert_eq!(args.target, "thumbv7em-none-eabihf");
    assert_eq!(args.profile, "release");
    assert_eq!(args.compression, PackageCompression::Fast);
}

#[test]
fn parse_args_builds_host_only_package_inspection() {
    let command = parse_args([
        "cargo-vescpkg",
        "inspect",
        "release/package.vescpkg",
        "--json",
    ])
    .expect("parse inspect command");
    let Command::Inspect(InspectArgs { package, json }) = command else {
        panic!("expected inspect command");
    };
    assert_eq!(package, PathBuf::from("release/package.vescpkg"));
    assert!(json);
}

#[test]
fn parse_args_supports_new_and_init_package_commands() {
    let Command::New(NewArgs { name, path, sdk }) = parse_args([
        "cargo-vescpkg",
        "new",
        "my-package",
        "--path",
        "packages/my-package",
        "--template",
        "worker",
        "--sdk-path",
        "../vesc-rust-poc",
    ])
    .expect("parse new command") else {
        panic!("expected new command");
    };
    assert_eq!(name, "my-package");
    assert_eq!(path, Some(PathBuf::from("packages/my-package")));
    assert_eq!(
        sdk,
        SdkSourceArgs {
            template: PackageTemplate::Worker,
            sdk_path: Some(PathBuf::from("../vesc-rust-poc")),
            sdk_git: None,
            sdk_rev: None,
            sdk_branch: None,
            sdk_tag: None,
        }
    );

    let Command::Init(InitArgs { path, name, sdk }) = parse_args([
        "cargo-vescpkg",
        "init",
        "existing-dir",
        "--name",
        "existing-package",
        "--template",
        "monitor",
        "--sdk-git",
        "https://example.invalid/vesc-rust-poc.git",
        "--sdk-rev",
        "abc1234",
    ])
    .expect("parse init command") else {
        panic!("expected init command");
    };
    assert_eq!(path, Some(PathBuf::from("existing-dir")));
    assert_eq!(name.as_deref(), Some("existing-package"));
    assert_eq!(
        sdk,
        SdkSourceArgs {
            template: PackageTemplate::Monitor,
            sdk_path: None,
            sdk_git: Some("https://example.invalid/vesc-rust-poc.git".to_owned()),
            sdk_rev: Some("abc1234".to_owned()),
            sdk_branch: None,
            sdk_tag: None,
        }
    );

    assert_eq!(
        parse_args(["cargo-vescpkg", "doctor", "--json"]).expect("parse doctor"),
        Command::Doctor(DoctorArgs { json: true })
    );
    assert!(matches!(
        parse_args(["cargo-vescpkg", "audit", "-p", "demo"]).expect("parse audit alias"),
        Command::ElfAudit(_)
    ));
    assert!(matches!(
        parse_args(["cargo-vescpkg", "size", "-p", "demo"]).expect("parse size alias"),
        Command::SizeReport(_)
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
fn parse_args_builds_a_bounded_device_scan() {
    let Command::Scan(defaults) =
        parse_args(["cargo-vescpkg", "scan"]).expect("parse default scan command")
    else {
        panic!("expected scan command");
    };
    assert_eq!(defaults.timeout_ms, 3000);
    assert_eq!(defaults.format, ScanOutputFormat::Human);

    let Command::Scan(jsonl) = parse_args([
        "cargo-vescpkg",
        "scan",
        "--timeout-ms",
        "12000",
        "--format",
        "jsonl",
    ])
    .expect("parse customized scan command") else {
        panic!("expected scan command");
    };
    assert_eq!(jsonl.timeout_ms, 12000);
    assert_eq!(jsonl.format, ScanOutputFormat::Jsonl);

    let Command::Scan(json) = parse_args([
        "cargo-vescpkg",
        "scan",
        "--format",
        "json",
        "--timeout-ms",
        "100",
    ])
    .expect("parse lower-bound scan command") else {
        panic!("expected scan command");
    };
    assert_eq!(json.timeout_ms, 100);
    assert_eq!(json.format, ScanOutputFormat::Json);
}

#[test]
fn parse_args_rejects_unbounded_or_invalid_scan_options() {
    for timeout in ["0", "99", "60001", "65536"] {
        assert!(
            parse_args(["cargo-vescpkg", "scan", "--timeout-ms", timeout]).is_err(),
            "timeout {timeout} should be rejected"
        );
    }
    assert!(parse_args(["cargo-vescpkg", "scan", "--format", "yaml"]).is_err());
}

#[test]
fn parse_args_supports_elf_audit_options() {
    let command = parse_args([
        "cargo-vescpkg",
        "elf-audit",
        "-p",
        "vesc-example-float-out-boy",
        "--manifest-path",
        "tools/Cargo.toml",
        "--features",
        "feature-a,feature-b",
        "--no-builtins",
        "--deny-panic",
    ])
    .expect("parse elf-audit command");

    let Command::ElfAudit(args) = command else {
        panic!("expected elf-audit command");
    };
    assert_eq!(args.package, "vesc-example-float-out-boy");
    assert_eq!(args.manifest_path, Some("tools/Cargo.toml".into()));
    assert_eq!(args.features.as_deref(), Some("feature-a,feature-b"));
    assert!(args.no_builtins);
    assert!(args.deny_panic);
    assert!(args.elf.is_none());

    for conflicting in [
        [
            "cargo-vescpkg",
            "elf-audit",
            "--elf",
            "a.elf",
            "--manifest-path",
            "Cargo.toml",
        ],
        [
            "cargo-vescpkg",
            "elf-audit",
            "--elf",
            "a.elf",
            "--features",
            "foo",
        ],
        [
            "cargo-vescpkg",
            "elf-audit",
            "--elf",
            "a.elf",
            "--target",
            "thumbv7em-none-eabihf",
        ],
        [
            "cargo-vescpkg",
            "elf-audit",
            "--elf",
            "a.elf",
            "--profile",
            "dev",
        ],
    ] {
        assert_eq!(
            parse_args(conflicting)
                .expect_err("--elf must conflict with Cargo build selection flags")
                .kind(),
            clap::error::ErrorKind::ArgumentConflict
        );
    }
}

#[test]
fn parse_args_requires_explicit_watch_auto_install_and_accepts_run_actions() {
    let Command::Watch(watch) = parse_args([
        "cargo-vescpkg",
        "watch",
        "-p",
        "example-package",
        "--poll-interval-ms",
        "250",
    ])
    .expect("parse build-only watch") else {
        panic!("expected watch command");
    };
    assert!(!watch.auto_install);
    assert_eq!(watch.poll_interval_ms.get(), 250);

    let Command::Watch(auto_install) = parse_args([
        "cargo-vescpkg",
        "watch",
        "-p",
        "example-package",
        "--auto-install",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse auto-install watch") else {
        panic!("expected watch command");
    };
    assert!(auto_install.auto_install);

    let Command::Run(start) =
        parse_args(["cargo-vescpkg", "run", "start", "--device", "VESC BLE UART"])
            .expect("parse explicit package start")
    else {
        panic!("expected run command");
    };
    assert_eq!(start.action, super::LispRunAction::Start);

    let Command::Run(stop) =
        parse_args(["cargo-vescpkg", "run", "stop", "--device", "VESC BLE UART"])
            .expect("parse explicit package stop")
    else {
        panic!("expected run command");
    };
    assert_eq!(stop.action, super::LispRunAction::Stop);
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
    assert_eq!(
        args.device.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );
}

#[test]
fn parse_args_groups_package_app_data_and_keeps_flat_compatibility_command() {
    let grouped = parse_args([
        "cargo-vescpkg",
        "device",
        "message",
        "app-data",
        "101,0,2",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse grouped package app-data message");
    let Command::Device(device) = grouped else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Message(message) = device.command else {
        panic!("expected device message command");
    };
    let super::DeviceMessageCommand::AppData(args) = message.command else {
        panic!("expected app-data message command");
    };
    assert_eq!(args.payload, [101, 0, 2]);
    let grouped_target = args.device.try_into_target();
    assert_eq!(
        grouped_target,
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );

    let Command::CustomAppData(legacy) = parse_args([
        "cargo-vescpkg",
        "custom-app-data",
        "101,0,2",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse legacy custom-app-data command") else {
        panic!("expected legacy CustomAppData command");
    };
    assert_eq!(legacy.payload, args.payload);
    assert_eq!(legacy.device.try_into_target(), grouped_target);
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
    assert_eq!(args.index, 0);
    assert_eq!(args.output, None);
    assert_eq!(
        args.device.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );

    let Command::CustomConfig(indexed) = parse_args([
        "cargo-vescpkg",
        "custom-config",
        "--index",
        "7",
        "--output",
        "config-7.bin",
        "--usb",
    ])
    .expect("parse indexed custom-config export") else {
        panic!("expected custom-config command");
    };
    assert_eq!(indexed.index, 7);
    assert_eq!(
        indexed.output.as_deref(),
        Some(std::path::Path::new("config-7.bin"))
    );
    assert_eq!(
        indexed.device.try_into_target(),
        Ok(super::DeviceTarget::Usb)
    );
}

#[test]
fn parse_args_groups_custom_config_read_and_preserves_flat_alias() {
    let grouped = parse_args([
        "cargo-vescpkg",
        "device",
        "config",
        "custom",
        "read",
        "--index",
        "7",
        "-o",
        "config-7.bin",
        "--usb",
    ])
    .expect("parse grouped custom config read");
    let Command::Device(device) = grouped else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Config(config) = device.command else {
        panic!("expected device config command");
    };
    let super::DeviceConfigCommand::Custom(custom) = config.command else {
        panic!("expected custom config command");
    };
    let super::DeviceCustomConfigCommand::Read(args) = custom.command;
    assert_eq!(args.index, 7);
    assert_eq!(
        args.output.as_deref(),
        Some(std::path::Path::new("config-7.bin"))
    );
    let grouped_target = args.device.try_into_target();
    assert_eq!(grouped_target, Ok(super::DeviceTarget::Usb));

    let Command::CustomConfig(legacy) = parse_args([
        "cargo-vescpkg",
        "custom-config",
        "--index",
        "7",
        "-o",
        "config-7.bin",
        "--usb",
    ])
    .expect("parse legacy custom-config command") else {
        panic!("expected legacy CustomConfig command");
    };
    assert_eq!(legacy.index, args.index);
    assert_eq!(legacy.output, args.output);
    assert_eq!(legacy.device.try_into_target(), grouped_target);
}

#[test]
fn custom_config_help_and_reference_describe_atomic_output_replacement() {
    let mut cli = <super::Cli as clap::CommandFactory>::command();
    cli.build();
    let help = cli
        .find_subcommand_mut("custom-config")
        .expect("custom-config subcommand")
        .render_help()
        .to_string();
    let reference = include_str!("../../../../docs/cargo-vescpkg-command.md");

    assert!(help.contains("-o, --output <OUTPUT>"), "{help}");
    assert!(help.contains("existing files are overwritten"), "{help}");
    assert!(reference.contains("`-o, --output <PATH>`"));
    assert!(reference.contains("atomically replaces an existing destination"));
}

#[test]
fn parse_args_builds_a_fixed_audio_beep_probe() {
    let command = parse_args(["cargo-vescpkg", "audio-beep", "--device", "VESC BLE UART"])
        .expect("parse audio-beep probe");

    let Command::AudioBeep(args) = command else {
        panic!("expected audio-beep command");
    };
    assert_eq!(
        args.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );
}

#[test]
fn parse_args_builds_a_read_only_lisp_stats_probe() {
    let command = parse_args(["cargo-vescpkg", "lisp-stats", "--device", "VESC BLE UART"])
        .expect("parse Lisp stats probe");

    let Command::LispStats(args) = command else {
        panic!("expected Lisp stats command");
    };
    assert_eq!(
        args.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );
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
    assert_eq!(
        args.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );
}

#[test]
fn parse_args_groups_firmware_identity_values_and_lisp_stats() {
    let identity = parse_args(["cargo-vescpkg", "device", "firmware", "identity", "--usb"])
        .expect("parse grouped firmware identity");
    let Command::Device(device) = identity else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Firmware(firmware) = device.command else {
        panic!("expected device firmware command");
    };
    let super::DeviceFirmwareCommand::Identity(args) = firmware.command else {
        panic!("expected firmware identity command");
    };
    assert_eq!(args.try_into_target(), Ok(super::DeviceTarget::Usb));

    let values = parse_args([
        "cargo-vescpkg",
        "device",
        "firmware",
        "values",
        "--port",
        "/dev/ttyUSB0",
    ])
    .expect("parse grouped firmware values");
    let Command::Device(device) = values else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Firmware(firmware) = device.command else {
        panic!("expected device firmware command");
    };
    let super::DeviceFirmwareCommand::Values(args) = firmware.command else {
        panic!("expected firmware values command");
    };
    assert_eq!(
        args.try_into_target(),
        Ok(super::DeviceTarget::SerialPort("/dev/ttyUSB0".to_owned()))
    );

    let stats = parse_args([
        "cargo-vescpkg",
        "device",
        "firmware",
        "lisp-stats",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse grouped Lisp stats");
    let Command::Device(device) = stats else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Firmware(firmware) = device.command else {
        panic!("expected device firmware command");
    };
    let super::DeviceFirmwareCommand::LispStats(args) = firmware.command else {
        panic!("expected Lisp stats command");
    };
    assert_eq!(
        args.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );
}

#[test]
fn parse_args_builds_explicit_raw_message_exchange() {
    let command = parse_args([
        "cargo-vescpkg",
        "device",
        "message",
        "raw",
        "--command",
        "201",
        "--payload",
        "1,2,255",
        "--reply-command",
        "202",
        "--timeout-ms",
        "750",
        "--usb",
    ])
    .expect("parse raw message exchange");
    let Command::Device(device) = command else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Message(message) = device.command else {
        panic!("expected device message command");
    };
    let super::DeviceMessageCommand::Raw(args) = message.command else {
        panic!("expected raw message command");
    };
    assert_eq!(args.command, 201);
    assert_eq!(args.payload, [1, 2, 255]);
    assert_eq!(args.reply_command, Some(202));
    assert_eq!(args.timeout_ms, 750);
    assert_eq!(args.device.try_into_target(), Ok(super::DeviceTarget::Usb));

    assert!(
        parse_args([
            "cargo-vescpkg",
            "device",
            "message",
            "raw",
            "--command",
            "1",
            "--timeout-ms",
            "0",
            "--usb",
        ])
        .is_err()
    );
}

#[test]
fn firmware_identity_help_names_the_controller_uuid() {
    let mut cli = <super::Cli as clap::CommandFactory>::command();
    cli.build();
    let help = cli
        .find_subcommand_mut("device")
        .expect("device command")
        .find_subcommand_mut("firmware")
        .expect("firmware command")
        .find_subcommand_mut("identity")
        .expect("identity command")
        .render_help()
        .to_string();
    let reference = include_str!("../../../../docs/cargo-vescpkg-command.md");

    assert!(help.contains("controller UUID"), "{help}");
    assert!(!help.contains("firmware UUID"), "{help}");
    assert!(reference.contains("and controller UUID"));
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
    assert_eq!(
        args.device.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );
}

#[test]
fn parse_args_exposes_firmware_imu_under_device_config_and_keeps_legacy_name() {
    let grouped = parse_args([
        "cargo-vescpkg",
        "device",
        "config",
        "imu",
        "--set-live",
        "0.4",
        "0.0",
        "0.1",
        "--store",
        "--device",
        "VESC BLE UART",
    ])
    .expect("parse grouped firmware IMU config");
    let Command::Device(device) = grouped else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Config(config) = device.command else {
        panic!("expected device config command");
    };
    let super::DeviceConfigCommand::Imu(args) = config.command else {
        panic!("expected device config IMU command");
    };
    assert_eq!(args.set_live, Some(vec![0.4, 0.0, 0.1]));
    assert!(args.store);
    assert_eq!(
        args.device.try_into_target(),
        Ok(super::DeviceTarget::Ble(super::BleSelector::Name(
            "VESC BLE UART".to_owned()
        )))
    );

    let legacy = parse_args([
        "cargo-vescpkg",
        "firmware-imu",
        "--set-live",
        "0.4",
        "0.0",
        "0.1",
        "--store",
    ])
    .expect("parse legacy firmware IMU command");
    let Command::FirmwareImu(legacy_args) = legacy else {
        panic!("expected legacy firmware IMU command");
    };
    assert_eq!(legacy_args.set_live, Some(vec![0.4, 0.0, 0.1]));
    assert!(legacy_args.store);
}

#[test]
fn parse_args_groups_qml_read_under_device_and_preserves_legacy_alias() {
    let grouped = parse_args([
        "cargo-vescpkg",
        "device",
        "qml",
        "read",
        "--vescpkg",
        "firmware-ui.vescpkg",
        "--output",
        "firmware-ui.qml",
        "--usb",
    ])
    .expect("parse grouped QML read");
    let Command::Device(device) = grouped else {
        panic!("expected device command");
    };
    let super::DeviceCommand::Qml(qml) = device.command else {
        panic!("expected device qml command");
    };
    let super::DeviceQmlCommand::Read(args) = qml.command;
    assert_eq!(
        args.vescpkg.as_deref(),
        Some(std::path::Path::new("firmware-ui.vescpkg"))
    );
    assert_eq!(
        args.output.as_deref(),
        Some(std::path::Path::new("firmware-ui.qml"))
    );
    assert_eq!(args.device.try_into_target(), Ok(super::DeviceTarget::Usb));

    let Command::QmlRead(legacy) = parse_args([
        "cargo-vescpkg",
        "qml-read",
        "--vescpkg",
        "firmware-ui.vescpkg",
        "--usb",
    ])
    .expect("parse legacy qml-read alias") else {
        panic!("expected legacy QmlRead command");
    };
    assert_eq!(
        legacy.vescpkg.as_deref(),
        Some(std::path::Path::new("firmware-ui.vescpkg"))
    );
    assert_eq!(
        legacy.device.try_into_target(),
        Ok(super::DeviceTarget::Usb)
    );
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
            can_id: None,
            device_profile: None,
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
            can_id: None,
            device_profile: None,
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
                package: "vesc-example-control-loop-smoke".to_owned(),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Zopfli,
            },
            device: DeviceArgs {
                can_id: None,
                device_profile: None,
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
                package: "vesc-example-control-loop-smoke".to_owned(),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Zopfli,
            },
            device: DeviceArgs {
                can_id: None,
                device_profile: None,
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
fn legacy_companion_fallback_only_accepts_unknown_top_level_commands() {
    let built_in_nested_error =
        ["cargo-vescpkg", "device", "config", "imuu"].map(std::ffi::OsString::from);
    let nested_error = super::Cli::try_parse_from(built_in_nested_error.iter())
        .expect_err("misspelled nested command is a Clap error");
    assert_eq!(
        nested_error.kind(),
        clap::error::ErrorKind::InvalidSubcommand
    );
    assert_eq!(
        super::legacy_dispatch_name(&built_in_nested_error),
        None,
        "a typo below the built-in device command must stay a Clap error"
    );

    let unknown_top_level = ["cargo-vescpkg", "keel-status"].map(std::ffi::OsString::from);
    let top_level_error = super::Cli::try_parse_from(unknown_top_level.iter())
        .expect_err("unknown top-level companion command is an invalid subcommand");
    assert_eq!(
        top_level_error.kind(),
        clap::error::ErrorKind::InvalidSubcommand
    );
    assert_eq!(
        super::legacy_dispatch_name(&unknown_top_level),
        Some(std::ffi::OsStr::new("keel-status"))
    );

    for args in [
        ["cargo-vescpkg", "help", "device", "config", "imuu"].as_slice(),
        ["cargo-vescpkg", "help", "bogus"].as_slice(),
    ] {
        let args = args
            .iter()
            .map(std::ffi::OsString::from)
            .collect::<Vec<_>>();
        let error = super::Cli::try_parse_from(args.iter())
            .expect_err("invalid generated-help target is a Clap error");
        assert_eq!(error.kind(), clap::error::ErrorKind::InvalidSubcommand);
        assert_eq!(
            super::legacy_dispatch_name(&args),
            None,
            "generated help must not be treated as a companion command"
        );
    }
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
                can_id: None,
                device_profile: None,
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
                can_id: None,
                device_profile: None,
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
                package: "vesc-example-loopback".to_owned(),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Zopfli,
            },
            device: DeviceArgs {
                can_id: None,
                device_profile: None,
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
                package: "vesc-example-loopback".to_owned(),
                manifest_path: None,
                target: "thumbv7em-none-eabihf".to_owned(),
                profile: "release".to_owned(),
                features: None,
                compression: PackageCompression::Fast,
            },
            device: DeviceArgs {
                can_id: None,
                device_profile: None,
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
fn parse_args_requires_a_package() {
    assert_eq!(
        parse_args(["cargo-vescpkg", "build"])
            .expect_err("missing package")
            .kind(),
        clap::error::ErrorKind::MissingRequiredArgument
    );
}

#[test]
fn parse_args_supports_size_report_options() {
    let Command::SizeReport(args) = parse_args([
        "cargo-vescpkg",
        "size-report",
        "-p",
        "vesc-example-float-out-boy",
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
    assert_eq!(args.package, "vesc-example-float-out-boy");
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

#[test]
fn device_args_parse_to_explicit_routes() {
    use super::{BleSelector, DeviceTarget, parse_args};

    let Command::Probe(named) = parse_args([
        "cargo-vescpkg",
        "loopback",
        "--device",
        "VESC BLE UART",
        "--address",
        "AA:BB",
    ])
    .expect("parse named BLE route") else {
        panic!("expected loopback command");
    };
    assert_eq!(
        named.clone().try_into_target().expect("valid BLE selector"),
        DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: "VESC BLE UART".to_owned(),
            address: "AA:BB".to_owned(),
        })
    );
    let loopback_target = named
        .try_into_loopback_target()
        .expect("convert combined BLE selector");
    assert_eq!(loopback_target.device_name_hint(), "VESC BLE UART");
    assert_eq!(loopback_target.address(), Some("AA:BB"));
    assert!(loopback_target.requires_name_and_address());

    let Command::Probe(name_only) = parse_args(["cargo-vescpkg", "loopback", "--device", "VESC"])
        .expect("parse BLE name route")
    else {
        panic!("expected loopback command");
    };
    assert_eq!(
        name_only.try_into_target(),
        Ok(DeviceTarget::Ble(BleSelector::Name("VESC".to_owned())))
    );

    let Command::Probe(address_only) =
        parse_args(["cargo-vescpkg", "loopback", "--address", "AA:BB"])
            .expect("parse BLE address route")
    else {
        panic!("expected loopback command");
    };
    assert_eq!(
        address_only.try_into_target(),
        Ok(DeviceTarget::Ble(BleSelector::Address("AA:BB".to_owned())))
    );

    let Command::Probe(port) = parse_args(["cargo-vescpkg", "loopback", "--port", "/dev/ttyUSB0"])
        .expect("parse serial route")
    else {
        panic!("expected loopback command");
    };
    assert_eq!(
        port.try_into_target().expect("valid serial route"),
        DeviceTarget::SerialPort("/dev/ttyUSB0".to_owned())
    );

    let Command::Probe(usb) =
        parse_args(["cargo-vescpkg", "loopback", "--usb"]).expect("parse USB route")
    else {
        panic!("expected loopback command");
    };
    assert_eq!(
        usb.try_into_target().expect("valid USB route"),
        DeviceTarget::Usb
    );

    let Command::Probe(auto) =
        parse_args(["cargo-vescpkg", "loopback"]).expect("parse automatic route")
    else {
        panic!("expected loopback command");
    };
    assert_eq!(
        auto.try_into_target().expect("valid auto route"),
        DeviceTarget::Auto
    );
    assert!(
        parse_args([
            "cargo-vescpkg",
            "loopback",
            "--device",
            "VESC",
            "--port",
            "/dev/tty",
        ])
        .is_err()
    );
}

#[test]
fn size_report_input_distinguishes_build_and_explicit_files() {
    use super::{ExplicitArtifacts, SizeReportInput, parse_args};

    let Command::SizeReport(build) =
        parse_args(["cargo-vescpkg", "size-report", "--build"]).expect("parse build size report")
    else {
        panic!("expected size-report command");
    };
    assert!(matches!(
        build.try_into_input().expect("valid build input"),
        SizeReportInput::PackageBuild { build: true, .. }
    ));

    let Command::SizeReport(elf) = parse_args([
        "cargo-vescpkg",
        "size-report",
        "--elf",
        "target/device.elf",
        "--compare",
        "base.vescpkg",
    ])
    .expect("parse explicit ELF report") else {
        panic!("expected size-report command");
    };
    assert_eq!(
        elf.try_into_input().expect("valid ELF input"),
        SizeReportInput::Explicit {
            package: "vesc-example-float-out-boy".to_owned(),
            artifacts: ExplicitArtifacts::Elf("target/device.elf".into()),
        }
    );

    let Command::SizeReport(archive) = parse_args([
        "cargo-vescpkg",
        "size-report",
        "--vescpkg",
        "target/device.vescpkg",
    ])
    .expect("parse explicit archive report") else {
        panic!("expected size-report command");
    };
    assert_eq!(
        archive.try_into_input().expect("valid archive input"),
        SizeReportInput::Explicit {
            package: "vesc-example-float-out-boy".to_owned(),
            artifacts: ExplicitArtifacts::Vescpkg("target/device.vescpkg".into()),
        }
    );

    let Command::SizeReport(both) = parse_args([
        "cargo-vescpkg",
        "size-report",
        "--elf",
        "device.elf",
        "--vescpkg",
        "device.vescpkg",
    ])
    .expect("parse explicit ELF and archive report") else {
        panic!("expected size-report command");
    };
    assert_eq!(
        both.try_into_input()
            .expect("valid combined explicit input"),
        SizeReportInput::Explicit {
            package: "vesc-example-float-out-boy".to_owned(),
            artifacts: ExplicitArtifacts::ElfAndVescpkg {
                elf: "device.elf".into(),
                vescpkg: "device.vescpkg".into(),
            },
        }
    );
    assert!(
        parse_args([
            "cargo-vescpkg",
            "size-report",
            "--build",
            "--elf",
            "device.elf"
        ])
        .is_err()
    );
}

#[test]
fn motion_log_requires_a_fresh_destination_and_nonzero_count() {
    let args = ["cargo-vescpkg", "motion-log", "--device", "VESC BLE UART"];
    assert!(parse_args(args).is_err());
    let with_file = args.into_iter().chain(["--output", "session.csv"]);
    assert!(parse_args(with_file.clone().chain(["--samples", "0"])).is_err());
    assert!(parse_args(with_file.chain(["--samples", "5"])).is_ok());
}

#[test]
fn loopback_parses_unicast_can_id_and_rejects_broadcast() {
    let Command::Probe(device) = parse_args([
        "cargo",
        "vescpkg",
        "loopback",
        "--port",
        "/dev/ttyACM0",
        "--can-id",
        "42",
    ])
    .expect("loopback via CAN") else {
        panic!("expected loopback");
    };
    assert_eq!(device.port.as_deref(), Some("/dev/ttyACM0"));
    assert_eq!(
        device.can_id,
        Some(vescpkg_client::CanNodeId::try_new(42).expect("unicast"))
    );
    assert!(parse_args(["cargo", "vescpkg", "loopback", "--usb", "--can-id", "255"]).is_err());
}

fn run_profile_command(store_str: &str, extra: &[&str]) -> Result<String, String> {
    let mut argv = vec!["cargo-vescpkg", "device", "profile", "--store", store_str];
    argv.extend_from_slice(extra);
    let Command::Device(dev) = parse_args(argv).expect("parse device profile") else {
        panic!("expected Device");
    };
    let super::DeviceCommand::Profile(profile_args) = dev.command else {
        panic!("expected DeviceCommand::Profile");
    };
    super::profiles::execute_profile_command(profile_args)
}

#[test]
fn device_profile_round_trips_can_route() {
    let temp_dir = tempfile::tempdir().expect("tempdir");
    let store_path = temp_dir.path().join("profiles.json");
    let store_str = store_path.to_str().expect("utf8 store path");
    let run_profile = |extra: &[&str]| run_profile_command(store_str, extra);
    let route = "serial:/dev/ttyACM0,can_id=17";
    let added = run_profile(&[
        "add",
        "secondary",
        "--port",
        "/dev/ttyACM0",
        "--can-id",
        "17",
    ])
    .expect("add CAN profile");
    assert!(added.contains(route));
    let listed = run_profile(&["list"]).expect("list CAN profile");
    assert!(
        listed
            .lines()
            .any(|line| line.starts_with("secondary") && line.contains(route))
    );
    let shown = run_profile(&["show", "secondary"]).expect("show CAN profile");
    assert!(shown.contains(route));
    let resolved = run_profile(&["resolve", "secondary", "--json"]).expect("resolve CAN profile");
    let resolved: serde_json::Value = serde_json::from_str(&resolved).expect("resolve JSON");
    assert_eq!(resolved["route"], route);
    assert_eq!(resolved["target_label"], "/dev/ttyACM0 → CAN 17");
}

#[test]
fn device_profile_cli_lifecycle_and_deploy_coexistence() {
    let temp_dir = tempfile::tempdir().expect("tempdir");
    let store_path = temp_dir.path().join("profiles.json");
    let store_str = store_path.to_str().expect("utf8 store path");

    // Deploy accepts Cargo --profile alongside --device-profile without Clap flag collision.
    let deploy_cmd = parse_args([
        "cargo-vescpkg",
        "deploy",
        "-p",
        "vesc-example-loopback",
        "--profile",
        "release",
        "--device-profile",
        "pintv",
    ])
    .expect("deploy with --profile and --device-profile");
    let Command::Deploy(deploy) = deploy_cmd else {
        panic!("expected Deploy");
    };
    assert_eq!(deploy.build.profile, "release");
    assert_eq!(deploy.device.device_profile.as_deref(), Some("pintv"));

    // Conflicting route + --device-profile is rejected at parse time.
    assert!(
        parse_args([
            "cargo-vescpkg",
            "deploy",
            "-p",
            "vesc-example-loopback",
            "--device-profile",
            "pintv",
            "--usb",
        ])
        .is_err()
    );

    let run_profile = |extra: &[&str]| run_profile_command(store_str, extra);

    let added = run_profile(&[
        "add",
        "PintV",
        "--device",
        "VESC BLE UART",
        "--address",
        "AA:BB:CC:DD:EE:FF",
        "--hw-name",
        "ADV200",
        "--controller-uuid",
        "00112233445566778899aabb",
        "--default",
    ])
    .expect("add PintV");
    assert!(added.contains("Added device profile `PintV`"));

    let listed = run_profile(&["list", "--json"]).expect("list --json");
    let parsed_list: serde_json::Value = serde_json::from_str(&listed).expect("valid json");
    assert_eq!(parsed_list["schema_version"], 1);
    assert_eq!(parsed_list["profiles"].as_array().map(Vec::len), Some(1));
    let stable_id = parsed_list["profiles"][0]["id"]
        .as_str()
        .expect("id")
        .to_owned();

    let renamed = run_profile(&["rename", "pintv", "shop-board"]).expect("rename");
    assert!(renamed.contains(&stable_id));

    let shown = run_profile(&["show", &stable_id, "--json"]).expect("show by id");
    let parsed_show: serde_json::Value = serde_json::from_str(&shown).expect("valid show json");
    assert_eq!(parsed_show["name"], "shop-board");
    assert_eq!(parsed_show["hw_name"], "ADV200");

    let resolved = run_profile(&["resolve", "shop-board", "--json"]).expect("resolve");
    let parsed_res: serde_json::Value = serde_json::from_str(&resolved).expect("valid resolve");
    assert_eq!(parsed_res["target_label"], "AA:BB:CC:DD:EE:FF");

    // Stale serial port check fails explicitly before session opening.
    run_profile(&[
        "add",
        "stale-usb",
        "--port",
        "/vescpkg-nonexistent-serial-port-cli-test",
    ])
    .expect("add stale-usb");
    let stale_err = run_profile(&["resolve", "stale-usb", "--check-path"])
        .expect_err("stale serial port must error");
    assert!(stale_err.contains("is stale"), "got: {stale_err}");

    let removed = run_profile(&["remove", "shop-board"]).expect("remove");
    assert!(removed.contains("Removed device profile `shop-board`"));
}

#[test]
fn parse_args_supports_device_monitor_formats_and_bounds() {
    let Command::Device(device_cmd) = parse_args([
        "cargo-vescpkg",
        "device",
        "monitor",
        "--format",
        "jsonl",
        "--interval-ms",
        "100",
        "--samples",
        "5",
        "--output",
        "telemetry.jsonl",
        "--usb",
    ])
    .expect("parse device monitor") else {
        panic!("expected Device command");
    };
    let super::DeviceCommand::Monitor(monitor) = device_cmd.command else {
        panic!("expected DeviceCommand::Monitor");
    };
    assert_eq!(monitor.format, super::MonitorFormat::Jsonl);
    assert_eq!(monitor.interval_ms, 100);
    assert_eq!(monitor.samples, Some(std::num::NonZeroU16::new(5).unwrap()));
    assert_eq!(monitor.output, Some(PathBuf::from("telemetry.jsonl")));
    assert!(monitor.device.usb);

    assert!(
        parse_args(["cargo-vescpkg", "device", "monitor", "--interval-ms", "10"]).is_err(),
        "interval below 50 ms must be rejected"
    );
}

#[test]
fn device_can_scan_and_appconf_subcommands_parse() {
    let Command::Device(can_cmd) = parse_args([
        "cargo-vescpkg",
        "device",
        "can",
        "scan",
        "--port",
        "/dev/ttyACM0",
        "--json",
    ])
    .expect("parse device can scan") else {
        panic!("expected Device command");
    };
    let super::DeviceCommand::Can(can) = can_cmd.command else {
        panic!("expected DeviceCommand::Can");
    };
    let super::can::DeviceCanCommand::Scan(scan) = can.command;
    assert_eq!(scan.device.port.as_deref(), Some("/dev/ttyACM0"));
    assert!(scan.json);

    let Command::Device(app_cmd) = parse_args([
        "cargo-vescpkg",
        "device",
        "config",
        "appconf",
        "patch",
        "--usb",
        "--can-id",
        "42",
        "--set",
        "controller_id=12",
        "--dry-run",
        "--mode",
        "store-requested",
        "--json",
    ])
    .expect("parse device config appconf patch") else {
        panic!("expected Device command");
    };
    let super::DeviceCommand::Config(cfg) = app_cmd.command else {
        panic!("expected DeviceCommand::Config");
    };
    let super::DeviceConfigCommand::AppConf(app) = cfg.command else {
        panic!("expected DeviceConfigCommand::AppConf");
    };
    let super::appconf::DeviceAppConfCommand::Patch(patch) = app.command else {
        panic!("expected DeviceAppConfCommand::Patch");
    };
    assert!(patch.device.usb);
    assert_eq!(
        patch.device.can_id(),
        Some(vescpkg_client::CanNodeId::try_new(42).expect("valid can id"))
    );
    assert_eq!(patch.assignments, vec!["controller_id=12".to_owned()]);
    assert!(patch.dry_run);
    assert_eq!(patch.mode, super::appconf::CliWriteMode::StoreRequested);
    assert!(patch.json);

    assert!(
        parse_args([
            "cargo-vescpkg",
            "device",
            "config",
            "appconf",
            "verify-persistence",
            "--expected",
            "expected.json",
            "--reboot",
            "--post-reboot",
        ])
        .is_err(),
        "--reboot and --post-reboot must conflict"
    );
}
