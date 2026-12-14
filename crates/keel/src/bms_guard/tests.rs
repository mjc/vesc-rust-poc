use super::*;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{BmsSample, LispArgs, LispValue, TimestampTicks, VescSeconds};

fn sample(low: f32, high: f32, cell_temp: i32, bms_temp: i32) -> BmsSample {
    BmsSample::try_from_telemetry(low, high, 20, cell_temp, bms_temp, 0.0)
        .expect("valid test sample")
}

#[test]
fn decodes_six_lisp_bms_arguments() {
    let _firmware = FirmwareTest::new();
    let values = [
        LispValue::from_f32(3.1),
        LispValue::from_f32(4.2),
        LispValue::from_i32(-2),
        LispValue::from_i32(43),
        LispValue::from_i32(55),
        LispValue::from_f32(0.5),
    ];
    let args = LispArgs::from_values(&values);
    assert_eq!(
        bms_sample_from_lisp_args(&args),
        BmsSample::try_from_telemetry(3.1, 4.2, -2, 43, 55, 0.5)
    );
}

#[test]
fn rejects_missing_extra_and_invalid_lisp_bms_arguments() {
    let _firmware = FirmwareTest::new();
    let valid = [
        LispValue::from_f32(3.1),
        LispValue::from_f32(4.2),
        LispValue::from_i32(-2),
        LispValue::from_i32(43),
        LispValue::from_i32(55),
        LispValue::from_f32(0.5),
    ];
    assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&valid[..5])).is_none());
    assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&valid)).is_some());

    let mut extra = [LispValue::nil(); 7];
    extra[..6].copy_from_slice(&valid);
    assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&extra)).is_none());

    let invalid = [
        LispValue::from_f32(f32::NAN),
        LispValue::from_f32(4.2),
        LispValue::from_i32(-2),
        LispValue::from_i32(43),
        LispValue::from_i32(55),
        LispValue::from_f32(0.5),
    ];
    assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&invalid)).is_none());
}

#[test]
fn remains_inactive_without_a_smart_bms_sample() {
    let mut guard = BmsGuard::new();
    assert_eq!(guard.status().availability(), BmsAvailability::Disabled);
    for tick in [0, 3_000, 60_000] {
        assert_eq!(
            guard.refresh(TimestampTicks::from_ticks(tick)),
            BmsStatus::default()
        );
    }
}

#[test]
fn reports_inclusive_cell_voltage_limits_and_temperature_fault() {
    let now = TimestampTicks::from_ticks(1_000);

    let mut high = BmsGuard::new();
    high.record_sample(sample(3.5, 4.30, 20, 20), now);
    assert!(high.refresh(now).hv_alert());

    let mut low = BmsGuard::new();
    low.record_sample(sample(2.80, 4.0, 20, 20), now);
    assert!(low.refresh(now).lv_alert());

    let mut hot = BmsGuard::new();
    hot.record_sample(sample(3.5, 4.0, 20, 60), now);
    assert!(hot.refresh(now).over_temp());
}

#[test]
fn reports_connection_timeout_after_startup_grace() {
    let mut guard = BmsGuard::new();
    guard.enable(TimestampTicks::from_ticks(0));
    assert_eq!(guard.status().availability(), BmsAvailability::Grace);
    guard.record_sample(
        sample(3.5, 4.0, 20, 20).with_message_age(VescSeconds::from_seconds(6.0)),
        TimestampTicks::from_ticks(0),
    );
    let fresh = guard.refresh(TimestampTicks::from_ticks(29_999));
    assert!(fresh.is_available());
    assert!(!fresh.warning_active());
    let timed_out = guard.refresh(TimestampTicks::from_ticks(30_001));
    assert_eq!(timed_out.availability(), BmsAvailability::TimedOut);
    assert!(timed_out.connection_lost());
    assert!(!timed_out.warning_active());
    assert!(!timed_out.hv_alert() && !timed_out.lv_alert() && !timed_out.over_temp());
}

#[test]
fn grace_availability_does_not_create_battery_warnings() {
    let mut guard = BmsGuard::new();
    guard.enable(TimestampTicks::from_ticks(0));
    let grace = guard.refresh(TimestampTicks::from_ticks(1));
    assert_eq!(grace.availability(), BmsAvailability::Grace);
    assert_eq!(grace.availability(), BmsAvailability::Grace);
    assert!(!grace.is_available());
    assert!(!grace.warning_active());
    assert!(!grace.hv_alert() && !grace.lv_alert() && !grace.over_temp());
}
