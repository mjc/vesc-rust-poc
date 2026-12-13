#![cfg(feature = "test-support")]

//! Integration tests for the typed byte-addressed NVM capability.

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{NvmCapacity, NvmError, NvmOffset};

#[test]
fn nvm_round_trips_a_checked_byte_range_and_wipes_it() {
    let firmware = FirmwareTest::new();
    let nvm = firmware.effects().nvm();
    let offset = NvmOffset::new(12);
    let expected = [1, 2, 3, 4];

    nvm.write(offset, &expected).expect("NVM write succeeds");

    let mut actual = [0; 4];
    nvm.read(offset, &mut actual).expect("NVM read succeeds");
    assert_eq!(actual, expected);

    nvm.wipe().expect("NVM wipe succeeds");
    actual.fill(0xff);
    nvm.read(offset, &mut actual).expect("NVM read after wipe");
    assert_eq!(actual, [0; 4]);
}

#[test]
fn nvm_rejects_ranges_that_overflow_the_firmware_offset() {
    let firmware = FirmwareTest::new();
    let mut bytes = [0; 2];

    assert_eq!(
        firmware
            .effects()
            .nvm()
            .read(NvmOffset::new(u32::MAX), &mut bytes),
        Err(NvmError::InvalidRange)
    );
}

#[test]
fn nvm_reports_firmware_operation_failures() {
    let firmware = FirmwareTest::new();
    firmware.fail_nvm_operations();
    let offset = NvmOffset::new(0);
    let mut bytes = [0; 1];

    assert_eq!(
        firmware.effects().nvm().read(offset, &mut bytes),
        Err(NvmError::FirmwareFailure)
    );
    assert_eq!(
        firmware.effects().nvm().write(offset, &bytes),
        Err(NvmError::FirmwareFailure)
    );
    assert_eq!(
        firmware.effects().nvm().wipe(),
        Err(NvmError::FirmwareFailure)
    );
}

#[test]
fn nvm_reports_when_firmware_does_not_expose_the_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_nvm_supported(false);
    let mut bytes = [0; 1];

    assert_eq!(
        firmware.effects().nvm().read(NvmOffset::new(0), &mut bytes),
        Err(NvmError::Unsupported)
    );
    assert_eq!(firmware.effects().nvm().wipe(), Err(NvmError::Unsupported));
}

#[test]
fn nvm_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_nvm_available(false);
    let offset = NvmOffset::new(0);
    let mut bytes = [0; 1];

    assert_eq!(
        firmware.effects().nvm().read(offset, &mut bytes),
        Err(NvmError::Unsupported)
    );
    assert_eq!(
        firmware.effects().nvm().write(offset, &bytes),
        Err(NvmError::Unsupported)
    );
    assert_eq!(firmware.effects().nvm().wipe(), Err(NvmError::Unsupported));
}

#[test]
fn nvm_capacity_bounds_are_checked_before_dispatch() {
    let firmware = FirmwareTest::new();
    let nvm = firmware.nvm().with_capacity(NvmCapacity::new(16).unwrap());
    let mut bytes = [0; 2];

    assert_eq!(nvm.capacity().unwrap().get(), 16);
    assert_eq!(NvmCapacity::from_usize(16).unwrap().get(), 16);
    assert!(NvmCapacity::new(0).is_none());
    assert_eq!(
        nvm.read(firmware.effects(), NvmOffset::new(15), &mut bytes),
        Err(NvmError::OutOfBounds)
    );
    assert_eq!(
        nvm.write(firmware.effects(), NvmOffset::new(15), &bytes),
        Err(NvmError::OutOfBounds)
    );
}

#[test]
fn nvm_host_conversions_preserve_firmware_width() {
    assert_eq!(NvmOffset::from_usize(12), Some(NvmOffset::new(12)));
    assert_eq!(NvmCapacity::from_usize(16), NvmCapacity::new(16));
    assert_eq!(NvmOffset::from_usize(usize::MAX), None);
    assert_eq!(NvmCapacity::from_usize(usize::MAX), None);
}

#[test]
fn nvm_region_uses_relative_offsets_and_preserves_adjacent_bytes() {
    let firmware = FirmwareTest::new();
    let nvm = firmware
        .effects()
        .nvm()
        .with_capacity(NvmCapacity::new(32).unwrap());
    let original = [0xA1; 32];
    nvm.write(NvmOffset::new(0), &original)
        .expect("seed NVM bytes");

    let region = nvm
        .region(NvmOffset::new(8), NvmCapacity::new(8).unwrap())
        .expect("region fits configured NVM");
    let payload = [1, 2, 3];
    region
        .write(NvmOffset::new(2), &payload)
        .expect("write relative to region");
    let nested = region
        .region(NvmOffset::new(1), NvmCapacity::new(4).unwrap())
        .expect("nested region fits parent");
    nested
        .write(NvmOffset::new(1), &[9])
        .expect("write relative to nested region");

    let mut actual = [0; 32];
    nvm.read(NvmOffset::new(0), &mut actual)
        .expect("read complete NVM");
    assert_eq!(&actual[..10], &[0xA1; 10]);
    assert_eq!(&actual[10..13], &[9, 2, 3]);
    assert_eq!(&actual[13..], &[0xA1; 19]);

    let mut relative = [0; 3];
    region
        .read(NvmOffset::new(2), &mut relative)
        .expect("read relative to region");
    assert_eq!(relative, [9, 2, 3]);
}

#[test]
fn nvm_regions_refuse_parent_and_region_boundary_violations() {
    let firmware = FirmwareTest::new();
    let nvm = firmware
        .effects()
        .nvm()
        .with_capacity(NvmCapacity::new(16).unwrap());
    let capacity = NvmCapacity::new(8).unwrap();

    assert_eq!(
        nvm.region(NvmOffset::new(9), capacity).err(),
        Some(NvmError::OutOfBounds)
    );
    assert_eq!(
        nvm.region(NvmOffset::new(u32::MAX), NvmCapacity::new(1).unwrap())
            .err(),
        Some(NvmError::InvalidRange)
    );

    let region = nvm
        .region(NvmOffset::new(4), capacity)
        .expect("region fits configured NVM");
    let mut bytes = [0; 2];
    assert_eq!(
        region.read(NvmOffset::new(7), &mut bytes),
        Err(NvmError::OutOfBounds)
    );
    assert_eq!(
        region.write(NvmOffset::new(7), &bytes),
        Err(NvmError::OutOfBounds)
    );

    let nested = region
        .region(NvmOffset::new(2), NvmCapacity::new(3).unwrap())
        .expect("nested region fits parent");
    assert_eq!(
        nested
            .region(NvmOffset::new(2), NvmCapacity::new(2).unwrap())
            .err(),
        Some(NvmError::OutOfBounds)
    );
}

#[test]
fn nvm_regions_propagate_firmware_failures() {
    let firmware = FirmwareTest::new();
    let region = firmware
        .effects()
        .nvm()
        .region(NvmOffset::new(2), NvmCapacity::new(4).unwrap())
        .expect("unbounded parent can define a region");
    firmware.fail_nvm_operations();

    let mut bytes = [0; 1];
    assert_eq!(
        region.read(NvmOffset::new(0), &mut bytes),
        Err(NvmError::FirmwareFailure)
    );
    assert_eq!(
        region.write(NvmOffset::new(0), &bytes),
        Err(NvmError::FirmwareFailure)
    );
}
