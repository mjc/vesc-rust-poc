//! Integration tests for typed custom-EEPROM byte images.
#![cfg(feature = "test-support")]

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    DeferredPersistence, DeferredPersistenceStatus, EepromError, EepromWord, EepromWordOffset,
    PersistedLoadOutcome,
};

#[test]
fn deferred_persistence_reports_the_state_of_the_latest_value() {
    let mut state = DeferredPersistence::default();
    assert_eq!(state.status(), DeferredPersistenceStatus::Clean);
    assert_eq!(state.requested_revision(), 0);
    assert_eq!(state.stored_revision(), None);

    assert_eq!(state.request(1, false), None);
    assert_eq!(state.requested_revision(), 1);
    assert_eq!(state.status(), DeferredPersistenceStatus::Pending);
    assert_eq!(state.begin_pending(true), Some(1));
    assert_eq!(state.status(), DeferredPersistenceStatus::Writing);

    assert_eq!(state.request(2, true), None);
    assert_eq!(
        state.status(),
        DeferredPersistenceStatus::WritingWithPending
    );
    state.finish(1, true);
    assert_eq!(state.stored_revision(), Some(1));
    assert_eq!(state.status(), DeferredPersistenceStatus::Pending);
    assert_eq!(state.begin_pending(true), Some(2));
    state.finish(2, false);
    assert_eq!(state.stored_revision(), Some(1));
    assert_eq!(state.status(), DeferredPersistenceStatus::Failed);

    state.retry_failed();
    assert_eq!(state.status(), DeferredPersistenceStatus::Pending);
    assert_eq!(state.begin_pending(true), Some(2));
    state.finish(2, true);
    assert_eq!(state.stored_revision(), Some(2));
    assert_eq!(state.status(), DeferredPersistenceStatus::Clean);
}

#[test]
fn deferred_persistence_keeps_the_latest_value_and_retries_failures() {
    let mut state = DeferredPersistence::default();

    assert_eq!(state.request(1, false), None);
    assert_eq!(state.request(2, false), None);
    assert_eq!(state.begin_pending(true), Some(2));
    assert!(state.is_writing());

    assert_eq!(state.request(3, true), None);
    state.finish(2, true);
    assert_eq!(state.begin_pending(true), Some(3));
    state.finish(3, false);
    assert_eq!(state.begin_pending(true), None);

    state.retry_failed();
    assert_eq!(state.begin_pending(true), Some(3));
    state.supersede(4);
    state.finish(3, true);
    assert_eq!(state.begin_pending(true), Some(4));
}

#[test]
fn deferred_persistence_keeps_newer_pending_value_when_write_fails() {
    let mut state = DeferredPersistence::default();

    assert_eq!(state.request(2, true), Some(2));
    assert_eq!(state.request(3, true), None);
    state.finish(2, false);

    assert_eq!(state.begin_pending(true), Some(3));
}

#[test]
fn deferred_persistence_reads_exclude_writes_and_preserve_queued_values() {
    let mut state = DeferredPersistence::default();

    assert!(state.begin_read());
    assert!(!state.begin_read());
    assert_eq!(state.request(1, true), None);
    assert_eq!(state.begin_pending(true), None);
    assert!(state.has_pending());
    state.finish_read();
    assert_eq!(state.begin_pending(true), Some(1));
    assert!(state.is_writing());
    assert!(!state.begin_read());
    state.finish(1, true);

    assert_eq!(state.request(2, false), None);
    state.retry_failed();
    assert!(state.begin_read());
    assert!(state.has_pending());
    state.finish_read();
    assert_eq!(state.begin_pending(true), Some(2));
    state.finish(2, false);
    assert!(state.begin_read());
    assert_eq!(state.begin_pending(true), None);
    state.finish_read();
    state.retry_failed();
    assert_eq!(state.begin_pending(true), Some(2));
}

#[test]
fn deferred_persistence_read_lock_does_not_clear_failed_or_pending_values() {
    let mut state = DeferredPersistence::default();
    assert_eq!(state.request(7, false), None);
    assert!(state.begin_read());
    state.finish_read();
    assert_eq!(state.begin_pending(true), Some(7));
    state.finish(7, false);
    assert!(state.begin_read());
    state.finish_read();
    state.retry_failed();
    assert_eq!(state.begin_pending(true), Some(7));
}

#[test]
fn drop_pending_clears_queued_follow_up_without_clearing_active_write() {
    let mut state = DeferredPersistence::default();

    assert_eq!(state.request(1, false), None);
    state.drop_pending();
    assert_eq!(state.begin_pending(true), None);

    assert_eq!(state.request(2, true), Some(2));
    assert_eq!(state.request(3, true), None);
    state.drop_pending();
    assert!(state.is_writing());
    state.finish(2, true);
    assert_eq!(state.begin_pending(true), None);
}

#[test]
fn validated_image_reads_distinguish_persisted_invalid_and_missing_data() {
    let firmware = FirmwareTest::new();
    let eeprom = firmware.effects().eeprom();
    let decode = |image: &[u8; 8]| (image[0] == 1).then_some(image[4]);

    let missing = eeprom.read_validated_or_default(decode);
    assert_eq!(
        missing.outcome(),
        PersistedLoadOutcome::DefaultAfterReadFailure
    );
    assert_eq!(*missing.value(), 0);

    assert!(eeprom.write_image(&[1, 2, 3, 4, 5, 6, 7, 8]).is_ok());
    let persisted = eeprom.read_validated_or_default(decode);
    assert_eq!(persisted.outcome(), PersistedLoadOutcome::Persisted);
    assert_eq!(*persisted.value(), 5);

    assert!(eeprom.write_image(&[0; 8]).is_ok());
    let invalid = eeprom.read_validated_or_default(decode);
    assert_eq!(
        invalid.outcome(),
        PersistedLoadOutcome::DefaultAfterInvalidImage
    );
    assert_eq!(*invalid.value(), 0);
}

#[test]
fn signature_committed_prefix_writes_zero_pad_the_fixed_image() {
    let firmware = FirmwareTest::new();
    let eeprom = firmware.eeprom().with_effects(firmware.effects());

    assert!(
        eeprom
            .write_signature_committed_prefix::<8>(&[1, 2, 3, 4, 5])
            .is_ok()
    );
    assert_eq!(eeprom.read_image::<8>(), Ok([1, 2, 3, 4, 5, 0, 0, 0]));
    assert_eq!(
        eeprom.write_signature_committed_prefix::<8>(&[0; 9]),
        Err(EepromError::ImageTooLong)
    );
}

#[test]
fn byte_image_round_trips_complete_and_partial_words() {
    let firmware = FirmwareTest::new();
    let expected = [1, 2, 3, 4, 5, 6];

    let eeprom = firmware.effects().eeprom();
    assert!(eeprom.write_bytes(&expected).is_ok());
    assert_eq!(
        eeprom.read(EepromWordOffset::from_index(1)),
        Some(EepromWord::from_le_bytes([5, 6, 0, 0]))
    );

    let mut actual = [0; 6];
    assert!(eeprom.read_bytes(&mut actual).is_ok());
    assert_eq!(actual, expected);
}

#[test]
fn byte_image_operations_report_missing_reads_and_failed_writes() {
    let firmware = FirmwareTest::new();
    let mut bytes = [0; 4];
    let eeprom = firmware.effects().eeprom();
    assert_eq!(eeprom.read_bytes(&mut bytes), Err(EepromError::Missing));

    let failed = EepromWordOffset::from_index(1);
    firmware.fail_eeprom_write(failed);
    assert_eq!(
        eeprom.write_bytes(&[1, 2, 3, 4, 5]),
        Err(EepromError::FirmwareRejected)
    );
    assert_eq!(eeprom.read(failed), None);
}

#[test]
fn byte_image_read_reports_interrupted_image_without_erasing_prefix() {
    let firmware = FirmwareTest::new();
    let first = EepromWordOffset::from_index(100);
    let eeprom = firmware.effects().eeprom();
    assert!(
        eeprom
            .write(first, EepromWord::from_le_bytes([1, 2, 3, 4]))
            .is_ok()
    );

    let mut bytes = [0xaa; 8];
    assert_eq!(
        eeprom.read_bytes_at(first, &mut bytes),
        Err(EepromError::Missing)
    );
    assert_eq!(&bytes[..4], &[1, 2, 3, 4]);
    assert_eq!(&bytes[4..], &[0xaa; 4]);
}

#[test]
fn eeprom_words_round_trip_supported_scalar_codecs() {
    assert_eq!(EepromWord::from_u32(0xfeed_beef).to_u32(), 0xfeed_beef);
    assert_eq!(EepromWord::from_i32(-42).to_i32(), -42);
    assert_eq!(
        EepromWord::from_f32(12.5).to_f32().to_bits(),
        12.5_f32.to_bits()
    );
}

#[test]
fn byte_images_can_start_at_an_explicit_word_address() {
    let firmware = FirmwareTest::new();
    let start = EepromWordOffset::from_index(3);

    let eeprom = firmware.effects().eeprom();
    assert!(eeprom.write_bytes_at(start, &[9, 8, 7, 6, 5]).is_ok());
    let mut bytes = [0; 5];
    assert!(eeprom.read_bytes_at(start, &mut bytes).is_ok());
    assert_eq!(bytes, [9, 8, 7, 6, 5]);
}

#[test]
fn typed_offsets_round_trip_a_signature_prefixed_image() {
    let firmware = FirmwareTest::new();
    let signature = EepromWordOffset::from_index(7);
    let image = [0xca, 0xfe, 0xba, 0xbe, 1, 2, 3, 4, 5];

    let eeprom = firmware.effects().eeprom();
    assert!(eeprom.write_image_at(signature, &image).is_ok());
    assert_eq!(eeprom.read_image_at::<9>(signature), Ok(image));
}

#[test]
fn signature_committed_image_invalidates_before_payload_and_commits_last() {
    let firmware = FirmwareTest::new();
    let image = [0xca, 0xfe, 0xba, 0xbe, 1, 2, 3, 4, 5];
    let eeprom = firmware.effects().eeprom();

    assert!(eeprom.write_signature_committed_image(&image).is_ok());
    assert_eq!(eeprom.read_image::<9>(), Ok(image));

    firmware.fail_eeprom_write(EepromWordOffset::from_index(2));
    assert_eq!(
        eeprom.write_signature_committed_image(&[1, 2, 3, 4, 5, 6, 7, 8, 9]),
        Err(EepromError::FirmwareRejected)
    );
    assert_eq!(
        eeprom.read(EepromWordOffset::from_index(0)),
        Some(EepromWord::from_u32(0))
    );
    assert_eq!(
        eeprom.write_signature_committed_image(&[1, 2, 3]),
        Err(EepromError::ImageTooShort)
    );
}

#[test]
fn fixed_size_image_reads_are_owned_and_report_missing_words() {
    let firmware = FirmwareTest::new();
    let start = EepromWordOffset::from_index(3);
    let image = [9, 8, 7, 6, 5];

    let eeprom = firmware.effects().eeprom();
    assert!(eeprom.write_image_at(start, &image).is_ok());
    assert_eq!(eeprom.read_image_at::<5>(start), Ok(image));
    assert_eq!(eeprom.read_image::<5>(), Err(EepromError::Missing));
}

#[test]
fn typed_offset_conversion_rejects_an_abi_overflow() {
    let firmware = FirmwareTest::new();
    let offset = EepromWordOffset::from_index(i32::MAX as usize + 1);
    let mut image = [0; 4];

    let eeprom = firmware.effects().eeprom();
    assert_eq!(
        eeprom.read_image_at::<4>(offset),
        Err(EepromError::AddressOverflow)
    );
    assert_eq!(
        eeprom.read_bytes_at(offset, &mut image),
        Err(EepromError::AddressOverflow)
    );
}

#[test]
fn eeprom_offset_rejects_indices_outside_the_signed_abi_range() {
    let firmware = FirmwareTest::new();
    assert_eq!(
        firmware
            .effects()
            .eeprom()
            .read(EepromWordOffset::from_index(usize::MAX)),
        None
    );
}
