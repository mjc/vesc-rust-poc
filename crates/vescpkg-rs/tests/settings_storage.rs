//! Integration tests for explicit validated-settings storage.
#![cfg(all(feature = "config-derive", feature = "test-support"))]

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{NvmCapacity, NvmOffset, Settings, SettingsStorageError, VescConfig};

#[derive(Debug, PartialEq, VescConfig)]
struct Fake {
    #[vesc(default = 1, min = 0, max = 20)]
    value: u8,
}

fn region(firmware: &FirmwareTest) -> vescpkg_rs::NvmRegion<'_> {
    firmware
        .effects()
        .nvm()
        .with_capacity(NvmCapacity::from_usize(Settings::<Fake>::STORAGE_LEN).unwrap())
        .region(
            NvmOffset::new(0),
            NvmCapacity::from_usize(Settings::<Fake>::STORAGE_LEN).unwrap(),
        )
        .unwrap()
}

#[test]
fn save_and_load_use_the_explicit_nvm_region() {
    let firmware = FirmwareTest::new();
    let mut saved = Settings::<Fake>::default();
    saved.replace(Fake { value: 17 }).unwrap();
    saved.save(region(&firmware)).unwrap();

    let mut loaded = Settings::<Fake>::default();
    loaded.load(region(&firmware)).unwrap();
    assert_eq!(loaded.value, 17);
    assert_eq!(loaded.as_bytes(), saved.as_bytes());
}

#[test]
fn corrupted_nvm_does_not_change_active_settings() {
    let firmware = FirmwareTest::new();
    let nvm = firmware
        .effects()
        .nvm()
        .with_capacity(NvmCapacity::from_usize(Settings::<Fake>::STORAGE_LEN).unwrap());
    let mut saved = Settings::<Fake>::default();
    saved.replace(Fake { value: 8 }).unwrap();
    saved.save(region(&firmware)).unwrap();
    nvm.write(
        NvmOffset::from_usize(Settings::<Fake>::STORAGE_LEN - 1).unwrap(),
        &[0xff],
    )
    .unwrap();

    let mut loaded = Settings::<Fake>::default();
    assert_eq!(
        loaded.load(region(&firmware)),
        Err(SettingsStorageError::ChecksumMismatch)
    );
    assert_eq!(loaded.value, 1);
}

struct StoredApp {
    settings: Settings<Fake>,
    requested_save: bool,
}

impl vescpkg_rs::VescApp for StoredApp {
    fn start() -> Self {
        Self {
            settings: Settings::default(),
            requested_save: false,
        }
    }

    fn load_settings(&mut self, nvm: vescpkg_rs::NvmEffects<'_>) {
        // A blank region leaves the generated defaults in place.
        let _ = self.settings.load_at(nvm, NvmOffset::new(32));
    }

    fn save_settings(&self, nvm: vescpkg_rs::NvmEffects<'_>) {
        if self.requested_save {
            self.settings.save_at(nvm, NvmOffset::new(32)).unwrap();
        }
    }
}

vescpkg_rs::vesc_app!(
    StoredPackage,
    state = StoredApp,
    config = (settings, Fake),
    library
);

#[test]
fn a_package_only_persists_explicitly_requested_changes_and_restores_before_callbacks() {
    let firmware = FirmwareTest::new();
    for (previous, next, save) in [(1, 14, false), (1, 7, true), (7, 19, false), (7, 1, false)] {
        let package = firmware.start_package::<StoredPackage>().unwrap();
        assert_eq!(
            package.current_custom_config::<StoredPackage, 5>(),
            Some(Fake { value: previous }.encode().unwrap())
        );
        let image = Fake { value: next }.encode().unwrap();
        assert_eq!(
            package.set_custom_config::<StoredPackage, 5>(&image),
            Some(Ok(()))
        );
        package
            .with_state_mut(|app| app.requested_save = save)
            .unwrap();
        assert!(package.stop());
    }
}
