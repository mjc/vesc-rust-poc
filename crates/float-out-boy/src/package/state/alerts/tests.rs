use super::{FAULT_NAME_MAX_BYTES, IMU_TIMEOUT_ALERT_ID, bounded_fault_name};
use vescpkg_rs::prelude::{FirmwareFault, FirmwareFaultId, TimestampTicks};
use vescpkg_rs::{FIRMWARE_FAULT_ALERT_ID, FirmwareFaultHistory};

#[test]
fn imu_timeout_alert_uses_second_mask_bit_and_logs_transitions() {
    let mut history = FirmwareFaultHistory::<20>::default();

    history.record_alert(IMU_TIMEOUT_ALERT_ID, true, TimestampTicks::from_ticks(10));
    history.record_alert(IMU_TIMEOUT_ALERT_ID, true, TimestampTicks::from_ticks(11));
    assert_eq!(history.active_alert_mask(), 0b10);
    assert!(!history.fatal_error());

    history.update(
        FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet),
        TimestampTicks::from_ticks(12),
        true,
    );
    assert_eq!(history.active_alert_mask(), 0b11);
    assert!(history.fatal_error());

    history.record_alert(IMU_TIMEOUT_ALERT_ID, false, TimestampTicks::from_ticks(15));
    assert_eq!(history.active_alert_mask(), 0b01);

    let mut records = Vec::new();
    history.for_each_record_since(TimestampTicks::from_ticks(0), |record| {
        records.push((record.id, record.active));
        true
    });
    assert_eq!(
        records,
        [
            (IMU_TIMEOUT_ALERT_ID, true),
            (FIRMWARE_FAULT_ALERT_ID, true),
            (IMU_TIMEOUT_ALERT_ID, false),
        ]
    );
}

#[test]
fn fault_names_match_refloats_fifty_byte_wire_limit() {
    let long_name = [b'X'; FAULT_NAME_MAX_BYTES + 1];

    assert_eq!(bounded_fault_name(b"SHORT"), b"SHORT");
    assert_eq!(
        bounded_fault_name(&long_name),
        &long_name[..FAULT_NAME_MAX_BYTES],
    );
}

#[test]
fn fault_names_drop_refloats_firmware_prefix() {
    assert_eq!(
        bounded_fault_name(b"FAULT_CODE_OVER_VOLTAGE"),
        b"OVER_VOLTAGE",
    );
}
