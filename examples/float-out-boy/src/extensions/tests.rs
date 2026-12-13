use super::{
    FirmwareVersion, package_extension_descriptors, record_float_out_boy_firmware_version,
};
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::sample_all_data_payloads;
use vescpkg_rs::LispValue;
use vescpkg_rs::test_support::{FirmwareTest, TestExtensionRegistry, TestPackage};

#[test]
fn extension_table_lists_official_float_out_boy_loader_extensions() {
    let mut descriptors = package_extension_descriptors().into_iter();
    let names = [
        vescpkg_rs::extension_name!("ext-set-fw-version"),
        vescpkg_rs::extension_name!("ext-bms"),
    ];
    assert_eq!(descriptors.len(), names.len());
    assert_eq!(
        descriptors
            .next()
            .map(vescpkg_rs::ExtensionDescriptor::name),
        Some(names[0])
    );
    assert_eq!(
        descriptors
            .next()
            .map(vescpkg_rs::ExtensionDescriptor::name),
        Some(names[1])
    );
    assert!(descriptors.next().is_none());
}

#[test]
fn package_lifecycle_registers_official_float_out_boy_loader_extensions() {
    let registry = TestExtensionRegistry::accepting();
    let names = [
        vescpkg_rs::extension_name!("ext-set-fw-version"),
        vescpkg_rs::extension_name!("ext-bms"),
    ];
    let package = TestPackage::<crate::FloatOutBoyPackage>::start_with(|start| {
        let mut started = start
            .install_runtime_state(FloatOutBoyPackageState::new(sample_all_data_payloads()))?;
        for (descriptor, name) in package_extension_descriptors().into_iter().zip(names) {
            assert_eq!(
                registry
                    .register_stateful(&mut started, [descriptor])
                    .map(|registration| (registration.registered(), registration.is_complete())),
                Ok((1, true))
            );
            assert_eq!(registry.last_registered_name(), Some(name.as_str()));
        }
        Ok(started)
    })
    .expect("install state and register extensions");

    assert_eq!(registry.registration_count(), names.len());
    assert!(package.stop());
}

#[test]
fn ext_set_fw_version_records_three_decoded_components() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    // Float Out Boy v1.2.1 stores firmware version only when `argn > 2` at
    // `third_party/float-out-boy/src/main.c:2306-2310`; shorter calls still return true at
    // `third_party/float-out-boy/src/main.c:2311`.
    record_float_out_boy_firmware_version(&mut state, &[6, 5]);
    assert_eq!(state.recorded_firmware_version(), None);

    record_float_out_boy_firmware_version(&mut state, &[6, 2, 0]);
    assert_eq!(
        state.recorded_firmware_version(),
        Some(FirmwareVersion::new(6, 2, 0))
    );
}

#[test]
fn registered_loader_extensions_dispatch_through_float_out_boy_package() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("Float Out Boy package must start in host tests");

    assert_eq!(firmware.registered_extension_count(), 2);
    assert_eq!(
        package.dispatch_extension(
            "ext-set-fw-version",
            &[
                LispValue::from_i32(6),
                LispValue::from_i32(6),
                LispValue::from_i32(0),
            ],
        ),
        Some(LispValue::true_value())
    );
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::recorded_firmware_version),
        Some(Some(FirmwareVersion::new(6, 6, 0)))
    );
    assert_eq!(package.dispatch_extension("ext-unknown", &[]), None);
    assert!(package.stop());
}
