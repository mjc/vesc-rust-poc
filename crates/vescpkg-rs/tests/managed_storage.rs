#![cfg(feature = "test-support")]
//! Managed storage firmware integration tests.

use vescpkg_rs::{
    FlushPermission, ManagedStorage, ManagedStorageError, NvmCapacity, NvmOffset,
    test_support::FirmwareTest,
};

#[test]
fn dual_slot_recovery_migration_and_failed_flush_preserve_pending_data() {
    let fixture = FirmwareTest::new();
    fixture.with_effects(|effects| {
        let firmware = effects.firmware();
        let nvm = firmware.capabilities().nvm().expect("NVM capability");
        let capacity = NvmCapacity::from_usize(ManagedStorage::<8>::STORAGE_LEN).unwrap();
        let region = nvm
            .with_capacity(NvmCapacity::new(256).unwrap())
            .with_effects(effects)
            .region(NvmOffset::new(160), capacity)
            .unwrap();

        let mut first = ManagedStorage::<8>::new(1);
        assert!(first.set(1, b"safe").unwrap());
        assert!(first.flush(region, FlushPermission::explicit()).unwrap());
        assert!(!first.set(1, b"safe").unwrap());
        assert!(!first.flush(region, FlushPermission::explicit()).unwrap());

        let mut newer = ManagedStorage::<8>::new(1);
        newer.set(1, b"newer").unwrap();
        newer.flush(region, FlushPermission::explicit()).unwrap();
        region.write(NvmOffset::new(20 + 8 + 16), &[0; 4]).unwrap();
        let mut recovered = ManagedStorage::<8>::new(1);
        recovered
            .load_with_migration(region, 1, |_, _, _| None)
            .unwrap();
        assert_eq!(recovered.data(), b"safe");

        let mut source = ManagedStorage::<8>::new(1);
        source.set(1, b"old").unwrap();
        source.flush(region, FlushPermission::explicit()).unwrap();
        let mut target = ManagedStorage::<8>::new(9);
        assert_eq!(
            target.load_with_migration(region, 2, |_, _, _| None),
            Err(ManagedStorageError::UnsupportedVersion(1))
        );
        assert_eq!(target.version(), 9);
        assert!(!target.is_dirty());
        target
            .load_with_migration(region, 2, |version, old, new| {
                assert_eq!(version, 1);
                new[..old.len()].copy_from_slice(old);
                Some(old.len())
            })
            .unwrap();
        assert_eq!(target.data(), b"old");
        assert!(target.is_dirty());

        fixture.set_nvm_supported(false);
        assert!(target.flush(region, FlushPermission::explicit()).is_err());
        assert!(target.is_dirty());
        fixture.set_nvm_supported(true);
        assert!(target.flush(region, FlushPermission::explicit()).unwrap());
        assert!(!target.is_dirty());

        let mut latest = ManagedStorage::<8>::new(2);
        latest
            .load_with_migration(region, 2, |_, _, _| None)
            .unwrap();
        assert_eq!(latest.data(), b"old");
    });
}
