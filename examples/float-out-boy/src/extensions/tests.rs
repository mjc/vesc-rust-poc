use super::package_extension_descriptors;
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::sample_all_data_payloads;
use vescpkg_rs::test_support::{TestExtensionRegistry, TestPackage};

#[test]
fn extension_table_lists_float_out_boy_loader_extensions() {
    let mut descriptors = package_extension_descriptors().into_iter();
    let names = [
        vescpkg_rs::extension_name!("ext-bms"),
        vescpkg_rs::extension_name!("ext-set-regen-cut"),
    ];
    assert_eq!(descriptors.len(), names.len());
    for expected in names {
        assert_eq!(
            descriptors
                .next()
                .map(vescpkg_rs::ExtensionDescriptor::name),
            Some(expected)
        );
    }
    assert!(descriptors.next().is_none());
}

#[test]
fn package_lifecycle_registers_float_out_boy_loader_extensions() {
    let registry = TestExtensionRegistry::accepting();
    let names = [
        vescpkg_rs::extension_name!("ext-bms"),
        vescpkg_rs::extension_name!("ext-set-regen-cut"),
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
    .expect("register extensions");

    assert_eq!(registry.registration_count(), names.len());
    assert!(package.stop());
}
#[test]
fn ext_set_regen_cut_records_valid_thresholds_and_ignores_invalid() {
    use vescpkg_rs::StatefulLbmExtension as _;

    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    assert_eq!(state.recorded_regen_cut_thresholds(), None);

    let invalid = [
        vescpkg_rs::LispValue::from_i32(75),
        vescpkg_rs::LispValue::from_i32(74),
    ];
    assert_eq!(
        super::ExtSetRegenCut::call(&mut state, vescpkg_rs::LispArgs::from_values(&invalid)),
        vescpkg_rs::LispValue::true_value()
    );
    assert_eq!(state.recorded_regen_cut_thresholds(), None);

    let valid = [
        vescpkg_rs::LispValue::from_i32(74),
        vescpkg_rs::LispValue::from_i32(76),
    ];
    assert_eq!(
        super::ExtSetRegenCut::call(&mut state, vescpkg_rs::LispArgs::from_values(&valid)),
        vescpkg_rs::LispValue::true_value()
    );
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((
            vescpkg_rs::prelude::Voltage::from_volts(74.0),
            vescpkg_rs::prelude::Voltage::from_volts(76.0)
        ))
    );

    state.record_regen_cut_thresholds(
        vescpkg_rs::prelude::Voltage::from_volts(74.25),
        vescpkg_rs::prelude::Voltage::from_volts(75.5),
    );
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((
            vescpkg_rs::prelude::Voltage::from_volts(74.25),
            vescpkg_rs::prelude::Voltage::from_volts(75.5)
        ))
    );

    let disabled = [
        vescpkg_rs::LispValue::from_i32(0),
        vescpkg_rs::LispValue::from_i32(0),
    ];
    assert_eq!(
        super::ExtSetRegenCut::call(&mut state, vescpkg_rs::LispArgs::from_values(&disabled)),
        vescpkg_rs::LispValue::true_value()
    );
    assert_eq!(state.recorded_regen_cut_thresholds(), None);
}
