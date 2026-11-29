use super::FloatOutBoyPackageState;
use super::frequency_tracker::*;
use crate::package::test_support::sample_all_data_payloads;
use vescpkg_rs::prelude::{Ratio, SampleRate, TimestampTicks, VescSeconds};

#[test]
fn firmware_602_zero_imu_rate_uses_refloat_settling_seed() {
    assert_eq!(
        imu_start_frequency(SampleRate::from_hertz(0.0)),
        SampleRate::from_hertz(620.0),
    );
    assert_eq!(
        imu_start_frequency(SampleRate::from_hertz(833.0)),
        SampleRate::from_hertz(833.0),
    );
}

#[test]
fn imu_frequency_change_updates_balance_filter_accel_smoothing_and_recorder() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    state.initialize_frequency_tracking(
        SampleRate::from_hertz(620.0),
        TimestampTicks::from_ticks(0),
    );
    let initial = state.balance_filter_accel_smoothing.0;

    for _ in 0..500 {
        state
            .frequency_trackers
            .imu
            .update(VescSeconds::from_seconds(1.0 / 250.0));
    }
    state.check_frequency_tracking(true, TimestampTicks::from_ticks(5_001));
    state.check_frequency_tracking(true, TimestampTicks::from_ticks(10_002));
    state.check_frequency_tracking(true, TimestampTicks::from_ticks(15_003));

    let expected = Ratio::from_ratio(vescpkg_rs::ema_alpha(
        vescpkg_rs::prelude::Frequency::from_hertz(8.0),
        state.frequency_trackers.imu.filter_frequency(),
    ))
    .unwrap();
    assert_eq!(state.balance_filter_accel_smoothing.0, expected);
    assert!(state.balance_filter_accel_smoothing.0 > initial);
}
