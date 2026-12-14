use super::ExtBms;
use crate::config::{BmsConfig, FLOAT_OUT_BOY_DEFAULT_CONFIG, FloatOutBoyConfigImage};
use crate::package::REFLOAT_BMS_POLICY;
use crate::package::test_support::sample_all_data_payloads;
use crate::package::{FloatOutBoyCustomConfig, FloatOutBoyPackageState};
use vescpkg_rs::test_support::{FirmwareTest, TestCallbackContext};
use vescpkg_rs::{
    BmsFaults, BmsMonitoring, BmsSample, BmsStartupGrace, BmsTemperature, BmsThresholds,
};
use vescpkg_rs::{LispArgs, LispValue, StatefulLbmExtension, TimestampTicks, VescSeconds, Voltage};

fn sample() -> BmsSample {
    BmsSample::new(
        Voltage::from_volts(2.8),
        Voltage::from_volts(4.1),
        BmsTemperature::from_degrees_celsius(-2),
        BmsTemperature::from_degrees_celsius(43),
        BmsTemperature::from_degrees_celsius(55),
        VescSeconds::from_seconds(0.2),
    )
}

fn thresholds() -> BmsThresholds {
    BmsThresholds::try_new(
        Voltage::from_volts(2.7),
        Voltage::from_volts(4.3),
        Voltage::from_volts(0.2),
        BmsTemperature::from_degrees_celsius(0),
        BmsTemperature::from_degrees_celsius(45),
        BmsTemperature::from_degrees_celsius(60),
    )
    .expect("test BMS thresholds are valid")
}

fn enabled_state() -> FloatOutBoyPackageState {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut config = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    // The pinned cutoff order places `bms.enabled` after the final haptic
    // field and before the BMS thresholds.
    config[271] = 1;
    assert!(TestCallbackContext::new(&mut state)
        .set_custom_config::<FloatOutBoyCustomConfig, { crate::config::FLOAT_OUT_BOY_CONFIG_LEN }>(
            &config
        )
        .is_ok());
    state
}

fn encoded_sample() -> [LispValue; 6] {
    [
        LispValue::from_i32(3),
        LispValue::from_i32(4),
        LispValue::from_i32(-2),
        LispValue::from_i32(43),
        LispValue::from_i32(55),
        LispValue::from_i32(1),
    ]
}

fn decoded_integer_sample() -> BmsSample {
    BmsSample::new(
        Voltage::from_volts(3.0),
        Voltage::from_volts(4.0),
        BmsTemperature::from_degrees_celsius(-2),
        BmsTemperature::from_degrees_celsius(43),
        BmsTemperature::from_degrees_celsius(55),
        VescSeconds::from_seconds(1.0),
    )
}

#[test]
fn default_bms_thresholds_decode_like_float_out_boy_generated_config() {
    let config = FloatOutBoyConfigImage::defaults();

    assert_eq!(config.bms().thresholds(), thresholds());
}

#[test]
fn serialized_bms_enabled_flag_selects_disabled_or_enabled_monitoring_config() {
    let disabled = FloatOutBoyConfigImage::defaults();
    assert_eq!(disabled.bms().monitoring_config(), BmsConfig::Disabled);

    let mut enabled_bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    enabled_bytes[271] = 1;
    let enabled = FloatOutBoyConfigImage::from_serialized(&enabled_bytes)
        .expect("enabled Float Out Boy config is valid");
    assert_eq!(
        enabled.bms().monitoring_config(),
        BmsConfig::Enabled(thresholds())
    );
}

#[test]
fn bms_thresholds_decode_exact_generated_offsets_and_signed_temperatures() {
    let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    bytes[272..274].copy_from_slice(&[0x0c, 0x1c]);
    bytes[274..276].copy_from_slice(&[0x10, 0x68]);
    bytes[276..278].copy_from_slice(&[0x00, 0x96]);
    bytes[278] = 50;
    bytes[279] = 0xf6;
    bytes[280] = 70;
    let config =
        FloatOutBoyConfigImage::from_serialized(&bytes).expect("valid Float Out Boy config");

    assert_eq!(
        config.bms().thresholds(),
        BmsThresholds::try_new(
            Voltage::from_volts(3.1),
            Voltage::from_volts(4.2),
            Voltage::from_volts(0.15),
            BmsTemperature::from_degrees_celsius(-10),
            BmsTemperature::from_degrees_celsius(50),
            BmsTemperature::from_degrees_celsius(70),
        )
        .expect("decoded test BMS thresholds are valid")
    );
}

#[test]
fn disabled_bms_clears_every_fault_like_float_out_boy_bms_update() {
    let mut monitoring = BmsMonitoring::disabled();
    monitoring.ingest_sample(sample());
    let faults = monitoring.refresh(TimestampTicks::from_ticks(0), thresholds());

    assert_eq!(faults, BmsFaults::empty());
}

#[test]
fn stale_bms_after_startup_timeout_reports_connection_only() {
    let stale = BmsSample::new(
        Voltage::from_volts(2.6),
        Voltage::from_volts(4.4),
        BmsTemperature::from_degrees_celsius(-1),
        BmsTemperature::from_degrees_celsius(46),
        BmsTemperature::from_degrees_celsius(61),
        VescSeconds::from_seconds(6.0),
    );

    let faults = BmsFaults::evaluate(
        stale,
        thresholds(),
        BmsStartupGrace::Elapsed,
        REFLOAT_BMS_POLICY(),
    );

    assert_eq!(faults, BmsFaults::CONNECTION);
}

#[test]
fn stale_placeholder_during_startup_grace_suppresses_every_telemetry_fault() {
    let stale = BmsSample::new(
        Voltage::ZERO,
        Voltage::ZERO,
        BmsTemperature::from_degrees_celsius(-100),
        BmsTemperature::from_degrees_celsius(100),
        BmsTemperature::from_degrees_celsius(100),
        VescSeconds::from_seconds(6.0),
    );

    let faults = BmsFaults::evaluate(
        stale,
        thresholds(),
        BmsStartupGrace::Active,
        REFLOAT_BMS_POLICY(),
    );

    assert_eq!(faults, BmsFaults::empty());
}

#[test]
fn stale_bms_during_startup_grace_suppresses_telemetry_faults() {
    let stale = BmsSample::new(
        Voltage::from_volts(2.6),
        Voltage::from_volts(4.4),
        BmsTemperature::from_degrees_celsius(-1),
        BmsTemperature::from_degrees_celsius(46),
        BmsTemperature::from_degrees_celsius(61),
        VescSeconds::from_seconds(6.0),
    );

    let faults = BmsFaults::evaluate(
        stale,
        thresholds(),
        BmsStartupGrace::Active,
        REFLOAT_BMS_POLICY(),
    );

    assert_eq!(faults, BmsFaults::empty());
}

#[test]
fn placeholder_at_exact_message_timeout_is_still_evaluated_as_fresh() {
    let at_timeout = BmsSample::new(
        Voltage::ZERO,
        Voltage::ZERO,
        BmsTemperature::from_degrees_celsius(0),
        BmsTemperature::from_degrees_celsius(0),
        BmsTemperature::from_degrees_celsius(0),
        VescSeconds::from_seconds(5.0),
    );

    let faults = BmsFaults::evaluate(
        at_timeout,
        thresholds(),
        BmsStartupGrace::Elapsed,
        REFLOAT_BMS_POLICY(),
    );

    assert_eq!(faults, BmsFaults::CELL_UNDER_VOLTAGE);
}

#[test]
fn bms_threshold_crossings_set_every_float_out_boy_fault() {
    let sample = BmsSample::new(
        Voltage::from_volts(2.6),
        Voltage::from_volts(4.4),
        BmsTemperature::from_degrees_celsius(-1),
        BmsTemperature::from_degrees_celsius(46),
        BmsTemperature::from_degrees_celsius(61),
        VescSeconds::ZERO,
    );

    let faults = BmsFaults::evaluate(
        sample,
        thresholds(),
        BmsStartupGrace::Active,
        REFLOAT_BMS_POLICY(),
    );

    for fault in [
        BmsFaults::BMS_OVER_TEMPERATURE,
        BmsFaults::CELL_OVER_VOLTAGE,
        BmsFaults::CELL_UNDER_VOLTAGE,
        BmsFaults::CELL_OVER_TEMPERATURE,
        BmsFaults::CELL_UNDER_TEMPERATURE,
        BmsFaults::CELL_BALANCE,
    ] {
        assert!(faults.contains(fault));
    }
    assert!(!faults.contains(BmsFaults::CONNECTION));
    assert_eq!(BmsFaults::all().bits(), 0x7f);
}

#[test]
fn equal_or_disabled_bms_thresholds_do_not_fault() {
    let sample = BmsSample::new(
        Voltage::from_volts(3.0),
        Voltage::from_volts(4.0),
        BmsTemperature::from_degrees_celsius(-20),
        BmsTemperature::from_degrees_celsius(80),
        BmsTemperature::from_degrees_celsius(80),
        VescSeconds::ZERO,
    );
    let thresholds = BmsThresholds::try_new(
        Voltage::from_volts(3.0),
        Voltage::from_volts(4.0),
        Voltage::from_volts(1.0),
        BmsTemperature::from_degrees_celsius(0),
        BmsTemperature::from_degrees_celsius(0),
        BmsTemperature::from_degrees_celsius(0),
    )
    .expect("equal test BMS thresholds are valid");

    let faults = BmsFaults::evaluate(
        sample,
        thresholds,
        BmsStartupGrace::Active,
        REFLOAT_BMS_POLICY(),
    );

    assert_eq!(faults, BmsFaults::empty());
}

#[test]
fn bms_state_starts_like_float_out_boy_bms_init() {
    let state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    assert_eq!(
        state.bms_sample_for_test(),
        BmsSample::with_startup_age(REFLOAT_BMS_POLICY().startup_sample_age())
    );
}

#[test]
fn bms_state_records_one_typed_lisp_poll_sample() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let sample = sample();

    state.record_bms_sample(sample);

    assert_eq!(state.bms_sample_for_test(), sample);
}

#[test]
fn ext_bms_returns_nil_when_bms_integration_is_disabled() {
    // Float Out Boy returns `d->float_conf.bms.enabled` at
    // `third_party/float-out-boy/src/main.c:2319-2331`.
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let args = LispArgs::empty();
    let nil = LispValue::nil();
    let value = ExtBms::call(&mut state, args);

    assert_eq!(value, nil);
}

#[test]
fn ext_bms_returns_true_when_bms_integration_is_enabled() {
    let _firmware = FirmwareTest::new();
    let mut state = enabled_state();

    let value = ExtBms::call(&mut state, LispArgs::empty());

    assert_eq!(value, LispValue::true_value());
}

#[test]
fn ext_bms_complete_sample_replaces_every_field_atomically() {
    let _firmware = FirmwareTest::new();
    let mut state = enabled_state();
    let values = encoded_sample();

    let value = ExtBms::call(&mut state, LispArgs::from_values(&values));

    assert_eq!(value, LispValue::true_value());
    assert_eq!(state.bms_sample_for_test(), decoded_integer_sample());
}

#[test]
fn ext_bms_short_calls_do_not_partially_replace_the_sample() {
    let _firmware = FirmwareTest::new();
    let values = encoded_sample();
    for len in 0..6 {
        let mut state = enabled_state();
        let before = state.bms_sample_for_test();

        let value = ExtBms::call(&mut state, LispArgs::from_values(&values[..len]));

        assert_eq!(value, LispValue::true_value());
        assert_eq!(state.bms_sample_for_test(), before, "argument count {len}");
    }
}

#[test]
fn ext_bms_ignores_extra_arguments_like_refloat() {
    let _firmware = FirmwareTest::new();
    let mut state = enabled_state();
    let sample_values = encoded_sample();
    let mut values = [LispValue::nil(); 7];
    values[..6].copy_from_slice(&sample_values);

    let value = ExtBms::call(&mut state, LispArgs::from_values(&values));

    assert_eq!(value, LispValue::true_value());
    assert_eq!(state.bms_sample_for_test(), decoded_integer_sample());
}

#[test]
fn bms_sample_rejects_non_finite_numeric_inputs() {
    for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(
            BmsSample::try_from_telemetry(invalid, 4.1, -2, 43, 55, 0.2),
            None
        );
        assert_eq!(
            BmsSample::try_from_telemetry(2.8, invalid, -2, 43, 55, 0.2),
            None
        );
        assert_eq!(
            BmsSample::try_from_telemetry(2.8, 4.1, -2, 43, 55, invalid),
            None
        );
    }
}

#[test]
fn bms_sample_accepts_finite_numeric_extremes() {
    assert_eq!(
        BmsSample::try_from_telemetry(f32::MIN, f32::MAX, i32::MIN, i32::MAX, i32::MIN, f32::MAX,),
        Some(BmsSample::new(
            Voltage::from_volts(f32::MIN),
            Voltage::from_volts(f32::MAX),
            BmsTemperature::from_degrees_celsius(i32::MIN),
            BmsTemperature::from_degrees_celsius(i32::MAX),
            BmsTemperature::from_degrees_celsius(i32::MIN),
            VescSeconds::from_seconds(f32::MAX),
        ))
    );
}

#[test]
fn ext_bms_invalid_type_leaves_the_sample_unchanged() {
    let _firmware = FirmwareTest::new();
    let mut state = enabled_state();
    let before = state.bms_sample_for_test();
    let mut values = encoded_sample();
    values[0] = LispValue::nil();

    let value = ExtBms::call(&mut state, LispArgs::from_values(&values));

    assert_eq!(value, LispValue::true_value());
    assert_eq!(state.bms_sample_for_test(), before);
}

#[test]
fn ext_bms_disabled_complete_call_does_not_replace_the_sample() {
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let before = state.bms_sample_for_test();
    let values = encoded_sample();

    let value = ExtBms::call(&mut state, LispArgs::from_values(&values));

    assert_eq!(value, LispValue::nil());
    assert_eq!(state.bms_sample_for_test(), before);
}

#[test]
fn registered_ext_bms_dispatches_through_float_out_boy_package() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<crate::FloatOutBoyPackage>()
        .expect("Float Out Boy package must start in host tests");
    assert_eq!(firmware.registered_extension_count(), 2);

    let before = package
        .with_state(FloatOutBoyPackageState::bms_sample_for_test)
        .expect("package state must be installed");
    assert_eq!(
        package.dispatch_extension("ext-bms", &encoded_sample()),
        Some(LispValue::boolean(false))
    );
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::bms_sample_for_test),
        Some(before)
    );

    let mut config = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[271] = 1;
    assert_eq!(package.dispatch_custom_config_set(&config), Some(true));
    assert_eq!(
        package.dispatch_extension("ext-bms", &encoded_sample()),
        Some(LispValue::true_value())
    );
    assert_eq!(
        package.with_state(FloatOutBoyPackageState::bms_sample_for_test),
        Some(decoded_integer_sample())
    );
    assert!(package.stop());
}

#[test]
fn ext_bms_disable_and_reenable_preserve_the_last_sample_like_refloat() {
    let _firmware = FirmwareTest::new();
    let mut state = enabled_state();
    let values = encoded_sample();
    assert_eq!(
        ExtBms::call(&mut state, LispArgs::from_values(&values)),
        LispValue::true_value()
    );
    let recorded = state.bms_sample_for_test();

    let mut config = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    assert!(TestCallbackContext::new(&mut state)
        .set_custom_config::<FloatOutBoyCustomConfig, { crate::config::FLOAT_OUT_BOY_CONFIG_LEN }>(
            &config
        )
        .is_ok());
    assert_eq!(
        ExtBms::call(&mut state, LispArgs::empty()),
        LispValue::nil()
    );
    assert_eq!(state.bms_sample_for_test(), recorded);

    config[271] = 1;
    assert!(TestCallbackContext::new(&mut state)
        .set_custom_config::<FloatOutBoyCustomConfig, { crate::config::FLOAT_OUT_BOY_CONFIG_LEN }>(
            &config
        )
        .is_ok());
    assert_eq!(
        ExtBms::call(&mut state, LispArgs::empty()),
        LispValue::true_value()
    );
    assert_eq!(state.bms_sample_for_test(), recorded);
}

#[test]
fn runtime_bms_connection_fault_uses_float_out_boy_startup_timer_boundary() {
    let _firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut config = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[271] = 1;
    assert!(TestCallbackContext::new(&mut state)
        .set_custom_config::<FloatOutBoyCustomConfig, { crate::config::FLOAT_OUT_BOY_CONFIG_LEN }>(
            &config
        )
        .is_ok());

    state.refresh_bms_runtime_state(TimestampTicks::from_ticks(10_000));
    assert_eq!(state.bms_faults_for_test(), BmsFaults::empty());

    state.refresh_bms_runtime_state(TimestampTicks::from_ticks(60_000));
    assert_eq!(state.bms_faults_for_test(), BmsFaults::empty());

    state.refresh_bms_runtime_state(TimestampTicks::from_ticks(60_001));
    assert_eq!(state.bms_faults_for_test(), BmsFaults::CONNECTION);
}

#[test]
fn runtime_bms_sample_age_includes_time_since_last_push() {
    let _firmware = FirmwareTest::new();
    let mut state = enabled_state();
    let fresh = BmsSample::new(
        Voltage::from_volts(3.9),
        Voltage::from_volts(4.0),
        BmsTemperature::from_degrees_celsius(20),
        BmsTemperature::from_degrees_celsius(30),
        BmsTemperature::from_degrees_celsius(35),
        VescSeconds::from_seconds(0.2),
    );
    state.record_bms_sample(fresh);

    state.refresh_bms_runtime_state(TimestampTicks::from_ticks(0));
    assert_eq!(state.bms_faults_for_test(), BmsFaults::empty());

    state.refresh_bms_runtime_state(TimestampTicks::from_ticks(50_001));
    assert_eq!(state.bms_faults_for_test(), BmsFaults::CONNECTION);

    state.record_bms_sample(fresh);
    state.refresh_bms_runtime_state(TimestampTicks::from_ticks(50_002));
    assert_eq!(state.bms_faults_for_test(), BmsFaults::empty());
}
