use crate::cli::{Command, parse_args};

#[test]
fn custom_config_export_preserves_response_bytes_exactly() {
    let directory = tempfile::tempdir().expect("temporary export directory");
    let path = directory.path().join("custom-config.bin");
    let response = [0x00, 0x7f, 0x80, 0xff];

    super::write_custom_config_export(&path, &response).expect("write raw config response");

    assert_eq!(
        std::fs::read(path).expect("read raw config export"),
        response
    );
}

#[test]
fn firmware_imu_outcome_distinguishes_ram_acceptance_from_store_ack() {
    assert_eq!(super::firmware_imu_outcome(false, false), "read only");
    assert_eq!(super::firmware_imu_outcome(true, false), "accepted in RAM");
    assert_eq!(
        super::firmware_imu_outcome(true, true),
        "store request acknowledged; live readback matches"
    );
}

#[test]
fn parse_args_maps_serial_port_and_usb_flags_and_rejects_ble_conflicts() {
    let Command::PackageInstall(install_port) = parse_args([
        "cargo-vescpkg",
        "package-install",
        "foo.vescpkg",
        "--port",
        "/dev/cu.usbmodem303",
    ])
    .expect("package-install with --port") else {
        panic!("expected PackageInstall");
    };
    assert_eq!(
        install_port
            .device
            .try_into_target()
            .expect("valid install port")
            .into_loopback_target(),
        super::loopback::LoopbackTarget::serial_port("/dev/cu.usbmodem303")
    );

    let Command::Deploy(deploy_usb) = parse_args([
        "cargo-vescpkg",
        "deploy",
        "-p",
        "vesc-example-loopback",
        "--usb",
    ])
    .expect("deploy with --usb") else {
        panic!("expected Deploy");
    };
    assert_eq!(
        deploy_usb
            .device
            .try_into_target()
            .expect("valid deploy USB")
            .into_loopback_target(),
        super::loopback::LoopbackTarget::usb()
    );

    for conflicting in [
        vec![
            "cargo-vescpkg",
            "loopback",
            "--port",
            "/dev/cu.usbmodem303",
            "--usb",
        ],
        vec![
            "cargo-vescpkg",
            "loopback",
            "--port",
            "/dev/cu.usbmodem303",
            "--device",
            "VESC",
        ],
        vec![
            "cargo-vescpkg",
            "loopback",
            "--port",
            "/dev/cu.usbmodem303",
            "--address",
            "AA:BB",
        ],
        vec!["cargo-vescpkg", "loopback", "--usb", "--device", "VESC"],
        vec!["cargo-vescpkg", "loopback", "--usb", "--address", "AA:BB"],
        vec!["cargo-vescpkg", "loopback", "--device", "VESC", "--usb"],
        vec![
            "cargo-vescpkg",
            "loopback",
            "--device",
            "VESC",
            "--port",
            "/dev/ttyUSB0",
        ],
        vec![
            "cargo-vescpkg",
            "loopback",
            "--address",
            "AA:BB",
            "--port",
            "/dev/ttyUSB0",
        ],
    ] {
        assert_eq!(
            parse_args(conflicting)
                .expect_err("serial selectors conflict with each other and BLE selectors")
                .kind(),
            clap::error::ErrorKind::ArgumentConflict
        );
    }
    assert_eq!(
        super::format_target_summary(&super::loopback::LoopbackTarget::serial_port(
            "/dev/cu.usbmodem303"
        )),
        "port=/dev/cu.usbmodem303"
    );
    assert_eq!(
        super::format_target_summary(&super::loopback::LoopbackTarget::usb()),
        "transport=usb"
    );
    assert_eq!(
        super::format_target_summary(&super::loopback::LoopbackTarget::named("Floatwheel PintV")),
        "device=Floatwheel PintV service=vesc-loopback-service"
    );
}
