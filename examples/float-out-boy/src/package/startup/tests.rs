use crate::package::FloatOutBoyPackageState;
use crate::package::test_support::sample_all_data_payloads;
use vescpkg_rs::test_support::{FirmwareTest, TestPackage, is_package_state_installed};

fn assert_no_runtime_state() {
    assert!(!is_package_state_installed::<FloatOutBoyPackageState>());
}

#[test]
fn startup_state_install_rejects_null_loader_metadata_without_runtime_slot() {
    let _firmware = FirmwareTest::new();
    let start = vescpkg_rs::test_support::package_start_without_loader();

    assert!(super::install_float_out_boy_package_state(start).is_err());
    // C map: upstream writes `info->stop_fun` and `info->arg` at
    // `third_party/float-out-boy/src/main.c:2431-2432`; without loader metadata,
    // Rust must fail closed and keep custom-config state unreachable.
    assert_no_runtime_state();
}

#[test]
fn package_start_installs_typed_float_out_boy_state_for_handler_retrieval() {
    let _firmware = FirmwareTest::new();
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let package = TestPackage::<crate::FloatOutBoyPackage>::start_with(|start| {
        let mut started = start.install_runtime_state(state)?;
        assert_eq!(
            started.with_runtime_state(FloatOutBoyPackageState::all_data_payloads),
            sample_all_data_payloads()
        );
        Ok(started)
    })
    .expect("install state");
    // C map: Float Out Boy stores `Data *` in `info->arg` at
    // `third_party/float-out-boy/src/main.c:2432`; app-data/custom-config paths
    // recover package state through the same loader metadata boundary.
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::all_data_payloads),
        Some(sample_all_data_payloads())
    );
    assert!(package.stop());
    assert_no_runtime_state();
}

#[test]
fn package_start_installs_float_out_boy_state_before_callbacks_like_float_out_boy_startup() {
    let firmware = FirmwareTest::new();
    firmware.set_data_recorder_buffer_len(None);
    let mut expected = FloatOutBoyPackageState::default();
    expected.initialize_data_recorder(None);
    let package = firmware
        .start_package_with::<crate::FloatOutBoyPackage>(|start| {
            let mut started = super::install_float_out_boy_package_state(start)?;
            assert!(started.with_runtime_state(|state| *state == expected));
            Ok(started)
        })
        .expect("install startup state");
    // Upstream sets `info->stop_fun` and `info->arg` at `third_party/float-out-boy/src/main.c:2431-2432`,
    // before registering custom config/app-data/extensions at `third_party/float-out-boy/src/main.c:2455-2459`.
    assert!(package.is_state_installed());
    assert!(package.stop());
    assert_no_runtime_state();
}

#[test]
fn seed_startup_config_from_eeprom_exposes_persisted_bms_before_extension_init() {
    let firmware = FirmwareTest::new();

    let mut persisted = crate::config::FloatOutBoyConfigImage::defaults();
    assert!(
        persisted
            .editor()
            .set(crate::config::FloatOutBoyBmsConfig::ENABLED_FIELD, true)
    );
    let image = crate::package::state::float_out_boy_eeprom_image(&persisted);
    firmware
        .with_effects(|effects| effects.eeprom().write_bytes(&image))
        .expect("write eeprom");

    let package = firmware
        .start_package_with::<crate::FloatOutBoyPackage>(|start| {
            let mut started = super::install_float_out_boy_package_state(start)?;
            super::seed_startup_config_from_eeprom(&mut started);
            assert!(started.with_runtime_state(|state| state.serialized_config.bms().enabled()));
            Ok(started)
        })
        .expect("install and seed startup config");
    assert_eq!(
        package.with_state(|state| state.serialized_config.bms().enabled()),
        Some(true)
    );
    assert!(package.stop());
    assert_no_runtime_state();
}

#[test]
fn seed_startup_config_from_eeprom_ignores_untagged_refloat_eeprom() {
    let firmware = FirmwareTest::new();

    let mut refloat_like = crate::config::FloatOutBoyConfigImage::defaults();
    assert!(
        refloat_like
            .editor()
            .set(crate::config::FloatOutBoyBmsConfig::ENABLED_FIELD, true)
    );
    let mut image = crate::package::state::float_out_boy_eeprom_image(&refloat_like);
    image[crate::package::state::FLOAT_OUT_BOY_EEPROM_TAG_OFFSET..].fill(0);
    firmware
        .with_effects(|effects| effects.eeprom().write_bytes(&image))
        .expect("write eeprom");

    let package = firmware
        .start_package_with::<crate::FloatOutBoyPackage>(|start| {
            let mut started = super::install_float_out_boy_package_state(start)?;
            super::seed_startup_config_from_eeprom(&mut started);
            assert!(!started.with_runtime_state(|state| state.serialized_config.bms().enabled()));
            Ok(started)
        })
        .expect("install and seed startup config");
    assert_eq!(
        package.with_state(|state| state.serialized_config.bms().enabled()),
        Some(false)
    );
    assert!(package.stop());
    assert_no_runtime_state();
}
