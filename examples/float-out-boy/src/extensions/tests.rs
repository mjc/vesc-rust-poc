use super::package_extension_descriptors;
use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::sample_all_data_payloads;
use vescpkg_rs::test_support::{TestExtensionRegistry, TestPackage};

#[test]
fn extension_table_lists_float_out_boy_loader_extensions() {
    let mut descriptors = package_extension_descriptors().into_iter();
    let names = [vescpkg_rs::extension_name!("ext-bms")];
    assert_eq!(descriptors.len(), names.len());
    assert_eq!(
        descriptors
            .next()
            .map(vescpkg_rs::ExtensionDescriptor::name),
        Some(names[0])
    );
    assert!(descriptors.next().is_none());
}

#[test]
fn package_lifecycle_registers_float_out_boy_loader_extensions() {
    let registry = TestExtensionRegistry::accepting();
    let names = [vescpkg_rs::extension_name!("ext-bms")];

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
