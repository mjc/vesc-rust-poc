use super::super::*;
use super::{
    calibrated_trail_config, phase3_freefall_imu_sample, phase3_running_state,
    phase3_test_firmware, phase3_with_motor_state, step_phase3_ticks, step_phase3_ticks_dt,
};
use crate::package::threads::tick_float_out_boy_main_thread_with;
use crate::trail::{TrailConfigV1, TrailMode, VehicleSpeed};
use vescpkg_rs::*;

#[track_caller]
fn assert_early_hv_pushback(state: &FloatOutBoyPackageState, expected_active: bool) {
    let adj = state.all_data_payloads().ride_state().setpoint_adjustment();
    if expected_active {
        assert_eq!(adj, FloatOutBoySetpointAdjustment::PushbackHighVoltage);
        assert!(state.trail_early_hv_status.is_active());
    } else {
        assert_ne!(adj, FloatOutBoySetpointAdjustment::PushbackHighVoltage);
        assert!(!state.trail_early_hv_status.is_active());
    }
}

#[test]
fn phase3_early_hv_pushback_engages_before_hard_hv_and_recovers_cleanly() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.20, 74.7);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: false,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let early_threshold_v = hard_hv_v - 2.0;
    let hysteresis_band_v = early_threshold_v - 0.25;
    let early_v = hard_hv_v - 0.8;
    let recovered_v = hard_hv_v - 4.5;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(early_v)));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, false);

    // Flush Voc below the hysteresis floor before enabling, then cruise inside
    // [early_threshold_v - 0.5, early_threshold_v] for 0.6 s to verify debounce stays fresh.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(recovered_v)));
    step_phase3_ticks(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        100,
    );
    state.trail_config.early_hv_pushback_enable = true;
    state.trail_active_config = state.trail_config;
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hysteresis_band_v)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(
        early_threshold_v + 0.1,
    )));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, false);

    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(early_v)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 40);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees() > 0.05);
    assert!(state.trail_bounds.i_min_motor.as_amps() <= -50.0);

    // Dipping into [early_threshold_v - 0.5, early_threshold_v] holds pushback latched cleanly.
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hysteresis_band_v)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 80);
    assert_early_hv_pushback(&state, true);

    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(recovered_v)));
    step_phase3_ticks(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        600,
    );
    assert_early_hv_pushback(&state, false);
    assert!(state.runtime_board_setpoint.as_degrees().abs() < 0.05);
}

#[test]
fn phase3_early_hv_does_not_mask_cell_under_voltage_during_tight_regen() {
    let firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -2.0, 0.20, 68.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let mut config = crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[190] = 1;
    assert!(crate::package::set_float_out_boy_custom_config_for_test(
        &mut state, &config
    ));
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(30.0)),
        InputCurrent::new(Current::from_amps(-0.5)),
    );
    state
        .bms
        .initialize_start_epoch(TimestampTicks::from_ticks(0));
    state.record_bms_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(2.0, 3.2, 25, 25, 30, 0.0)
            .expect("finite BMS sample"),
    );
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert!(
        state
            .bms_faults_for_test()
            .contains(vescpkg_rs::BmsFaults::CELL_UNDER_VOLTAGE)
    );
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
    assert!(!state.trail_early_hv_status.is_active());
}

#[test]
fn phase3_early_hv_timer_isolated_from_duty_gate_preemption_and_hard_hv() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.03, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.03,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let early_threshold_v = hard_hv_v - 2.0;
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Dwell 0.6 s in the lower half of the Early HV band while duty <= 0.05; timer stays reset.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(
        early_threshold_v + 0.1,
    )));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, false);

    // Enabling duty > 0.05 starts a fresh 0.5 s Early HV debounce instead of instant tiltback.
    firmware = firmware.with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_500.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.5)),
        TotalMotorCurrent::new(Current::from_amps(-10.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.20)),
    );
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert!(state.all_data_payloads().duty_cycle().ratio().as_ratio() > 0.05);
    assert_early_hv_pushback(&state, false);

    // Holding duty > 0.05 in the lower band engages Early HV after 0.5 s while keeping Hard HV fresh.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, true);
    let setpoint_before_hard_crossing = state.runtime_board_setpoint.as_degrees();

    // Crossing just above Hard HV (< +1 V) preserves active Early HV tiltback instead of
    // unwinding to zero while keeping stock Hard HV's own 0.5 s debounce timer fresh.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.2)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees() >= setpoint_before_hard_crossing - 1.0e-3);
    assert!(!state.high_voltage_ticks.older_than(
        TimestampTicks::from_ticks(tick_ms),
        VescSeconds::from_seconds(0.5)
    ));

    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(!state.trail_early_hv_status.is_active());
}

#[test]
fn phase3_hard_hv_exit_holds_early_hv_without_debounce_unwind() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Enter Hard HV immediately (> +1 V above Hard HV threshold).
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 1.1)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 5);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(!state.trail_early_hv_status.is_active());

    // Easing back from Hard HV into the lower hysteresis band below the immediate threshold
    // (volt_frac < 0.5 and estimator settled below early_threshold_v + 0.5*span) must stay
    // active purely via PostHardHvHold without resetting for 0.5 s or dropping setpoint toward 0.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 2.2)));
    // Settle estimator cleanly into the hysteresis band while verifying each tick holds pushback.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 10),
    );
    assert!(
        state
            .trail_voc_est
            .is_some_and(|v_oc| v_oc.as_volts() < hard_hv_v - 1.5),
        "expected estimator below immediate band, got {:?}",
        state.trail_voc_est
    );
    let setpoint_before_drop = state.runtime_board_setpoint.as_degrees().abs();
    assert_early_hv_pushback(&state, true);
    // One more tick strictly below immediate threshold must preserve tiltback and not sag.
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees().abs() >= setpoint_before_drop);

    // Dropping well below the hysteresis clear voltage releases Early HV cleanly.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.5)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 40),
    );
    assert_early_hv_pushback(&state, false);
}

#[test]
fn phase3_early_hv_triggers_before_esc_regen_cutoff_and_derates_margin() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -2.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let cut_start_v = hard_hv_v - 4.0;
    let cut_end_v = hard_hv_v - 2.5;
    state.record_regen_cut_thresholds(
        Voltage::from_volts(cut_start_v),
        Voltage::from_volts(cut_end_v),
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-20.0)),
    );
    // Verify the shortened voltage band triggers inside [cut_start_v, cut_end_v) well before
    // zero-regen cut_end_v (1.5 V span -> cut_start_v + 0.9 V sits at 60% of the cut span).
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(cut_start_v + 0.9)));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_early_hv_pushback(&state, true);

    // Near cut_end_v (zero regen remaining) stays active as well.
    firmware =
        firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(cut_end_v - 0.05)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_early_hv_pushback(&state, true);
}

#[test]
fn phase3_early_hv_debounce_does_not_suppress_active_speed_pushback() {
    let mut firmware = phase3_test_firmware(2_500.0, 5.0, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10),
        ));
    });
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(
        hard_hv_v - 2.0 + 0.1,
    )));
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackSpeed
    );
    assert!(!state.trail_early_hv_status.is_active());

    // Continuing through the 0.5 s Early HV debounce promotes speed pushback cleanly to Early HV.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, true);
}

fn step_phase3_regen_ticks(
    state: &mut FloatOutBoyPackageState,
    firmware: vescpkg_rs::test_support::FirmwareTest,
    (erpm, v_mps, i_dir_a, i_batt_a, duty): (f32, f32, f32, f32, f32),
    sample: vescpkg_rs::ImuReadSample,
    pitch: Angle,
    tick_ms: &mut u32,
    count: usize,
) -> vescpkg_rs::test_support::FirmwareTest {
    let firmware = phase3_with_motor_state(firmware, erpm, v_mps, i_dir_a, i_batt_a, duty);
    step_phase3_ticks(state, &firmware, sample, pitch, tick_ms, count);
    firmware
}

#[test]
fn phase3_early_hv_detects_unexposed_esc_regen_cutoff_on_stock_fw() {
    let mut firmware = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.15,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let pitch = Angle::from_degrees(8.0);
    let sample = crate::package::test_support::stationary_imu_sample(pitch);
    for _ in 0..500 {
        state.update_balance_filter(sample);
    }
    let mut tick_ms = 1_000_u32;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 45);

    // Healthy braking (-10 A, -5 A), negative-I_batt mismatch (-1 A, -2 A), and sustained
    // motoring current (positive directional or battery current) must all stay inactive.
    for (i_dir, i_batt, count) in [
        (-10.0, -5.0, 40),
        (-1.0, -2.0, 40),
        (8.0, 3.0, 40),
        (8.0, 0.0, 40),
        (-1.0, 3.0, 40),
    ] {
        firmware = step_phase3_regen_ticks(
            &mut state,
            firmware,
            (3_500.0, 7.0, i_dir, i_batt, 0.35),
            sample,
            pitch,
            &mut tick_ms,
            count,
        );
        assert_early_hv_pushback(&state, false);
    }

    // 58 ms mismatch (< 60 ms; 1st sample arms dwell at 0 + 29*2ms = 58 ms) -> 2 ms
    // interruption -> 58 ms mismatch stays inactive; +2 ms engages.
    for (i_dir, i_batt, count) in [(-1.0, 0.0, 30), (-1.0, -2.0, 1), (-1.0, 0.0, 30)] {
        firmware = step_phase3_regen_ticks(
            &mut state,
            firmware,
            (3_500.0, 7.0, i_dir, i_batt, 0.35),
            sample,
            pitch,
            &mut tick_ms,
            count,
        );
        assert_early_hv_pushback(&state, false);
    }
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, true);

    // Restoring healthy braking while still at duty 0.35 clears Early HV cleanly.
    let zero_sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    for _ in 0..500 {
        state.update_balance_filter(zero_sample);
    }
    let _ = step_phase3_regen_ticks(
        &mut state,
        firmware,
        (3_500.0, 7.0, -10.0, -5.0, 0.35),
        zero_sample,
        Angle::ZERO,
        &mut tick_ms,
        600,
    );
    assert_early_hv_pushback(&state, false);
    assert!(state.runtime_board_setpoint.as_degrees().abs() < 0.05);
}

#[test]
fn phase3_early_hv_regen_cutoff_handles_reverse_travel() {
    let mut rev_fw = phase3_test_firmware(-3_500.0, -7.0, 10.0, -5.0, 0.15, 70.0);
    let mut rev_state = phase3_running_state(
        &rev_fw,
        0.15,
        TrailConfigV1 {
            gains_enable: false,
            airborne_iq_cap_enable: false,
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        rev_state.serialized_config.high_voltage_threshold(),
        rev_state.motor_config.battery_cell_count,
    )
    .as_volts();
    let rev_sample = crate::package::test_support::stationary_imu_sample(Angle::from_degrees(-8.0));
    for _ in 0..500 {
        rev_state.update_balance_filter(rev_sample);
    }
    let mut tick_ms = 1_000_u32;
    rev_fw = rev_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    step_phase3_ticks(
        &mut rev_state,
        &rev_fw,
        rev_sample,
        Angle::from_degrees(-8.0),
        &mut tick_ms,
        45,
    );
    // Gentle reverse braking (`iq = +3 A`, `i_batt = -0.5 A`): must NOT false-trigger.
    rev_fw = phase3_with_motor_state(rev_fw, -3_500.0, -7.0, 3.0, -0.5, 0.35);
    step_phase3_ticks(
        &mut rev_state,
        &rev_fw,
        rev_sample,
        Angle::from_degrees(-8.0),
        &mut tick_ms,
        40,
    );
    assert_early_hv_pushback(&rev_state, false);

    // Reverse ESC regen cutoff (`iq = +1 A`, `i_batt = 0 A` for >= 60 ms): DOES trigger.
    rev_fw = phase3_with_motor_state(rev_fw, -3_500.0, -7.0, 1.0, 0.0, 0.35);
    step_phase3_ticks(
        &mut rev_state,
        &rev_fw,
        rev_sample,
        Angle::from_degrees(-8.0),
        &mut tick_ms,
        35,
    );
    assert_early_hv_pushback(&rev_state, true);
}

#[test]
fn phase3_early_hv_regen_cutoff_excluded_in_freefall_when_enabled_alone() {
    let mut air_fw = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut air_state = phase3_running_state(
        &air_fw,
        0.15,
        TrailConfigV1 {
            gains_enable: false,
            airborne_iq_cap_enable: false,
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        air_state.serialized_config.high_voltage_threshold(),
        air_state.motor_config.battery_cell_count,
    )
    .as_volts();
    air_fw = air_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    let ground_sample =
        crate::package::test_support::stationary_imu_sample(Angle::from_degrees(8.0));
    air_fw.set_imu_acceleration(ground_sample.acceleration());
    for _ in 0..500 {
        air_state.update_balance_filter(ground_sample);
    }
    let mut tick_ms = 1_000_u32;
    let pitch = Angle::from_degrees(8.0);
    step_phase3_ticks(
        &mut air_state,
        &air_fw,
        ground_sample,
        pitch,
        &mut tick_ms,
        45,
    );

    // Prime 58 ms of grounded mismatch, then simulate VESC's exact liftoff race:
    // main-loop `imu` sees the first low-g (or non-finite) sample while the fast latch
    // still contains a grounded sample recorded before the next callback cycle.
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let nan_accel = vescpkg_rs::ImuAcceleration::from_axes(
        vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(f32::NAN)),
        vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::from_g(0.0)),
        vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(1.0)),
    );
    for (boundary_accel, expect_active) in [
        (phase3_freefall_imu_sample().acceleration(), false),
        (nan_accel, false),
        (ground_sample.acceleration(), true),
    ] {
        air_fw.set_imu_acceleration(ground_sample.acceleration());
        air_fw = step_phase3_regen_ticks(
            &mut air_state,
            air_fw,
            (3_500.0, 7.0, -1.0, 0.0, 0.35),
            ground_sample,
            pitch,
            &mut tick_ms,
            30,
        );
        assert_early_hv_pushback(&air_state, false);

        tick_ms += 20;
        air_state.handle_imu_control_sample_with_inputs(
            ground_sample,
            pitch,
            Angle::ZERO,
            &air_fw.motor(),
            TimestampTicks::from_ticks(tick_ms),
        );
        air_fw.set_imu_acceleration(boundary_accel);
        let _ = tick_float_out_boy_main_thread_with(
            &mut air_state,
            &air_fw.telemetry(),
            &air_fw.imu(),
            &air_fw.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(tick_ms),
        );
        assert_early_hv_pushback(&air_state, expect_active);
    }

    // Continuing freefall confirms `InAir` and keeps Early HV suppressed.
    air_fw.set_imu_acceleration(phase3_freefall_imu_sample().acceleration());
    step_phase3_ticks(
        &mut air_state,
        &air_fw,
        phase3_freefall_imu_sample(),
        pitch,
        &mut tick_ms,
        35,
    );
    assert_eq!(
        air_state.trail_landing_output.phase,
        crate::trail::LandingPhase::InAir
    );
    assert_early_hv_pushback(&air_state, false);
}

#[test]
fn phase3_low_voltage_ignores_nan_battery_voltage() {
    let firmware = phase3_test_firmware(1_500.0, 3.5, 0.0, 0.0, 0.20, f32::NAN);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: false,
            ..TrailConfigV1::DEFAULT
        },
    );
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_ne!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
}

#[test]
fn phase3_post_vibration_drive_cap_clamps_motor_tone_during_airborne_cap() {
    let firmware = phase3_test_firmware(2_000.0, 4.0, 15.0, 8.0, 0.30, 74.7);
    let mut state = phase3_running_state(
        &firmware,
        0.30,
        TrailConfigV1 {
            airborne_iq_cap_enable: true,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let freefall_sample = phase3_freefall_imu_sample();
    let mut tick_ms = 1_000_u32;
    step_phase3_ticks(
        &mut state,
        &firmware,
        freefall_sample,
        Angle::ZERO,
        &mut tick_ms,
        25,
    );
    assert!(state.trail_unloaded_guard_output.airborne_cap_active);
    let cap_a = state.trail_bounds.i_max_motor.as_amps();
    assert!((10.0..=20.0).contains(&cap_a));

    // Request current near the cap with a strong +15 A motor tone pulse; apply_motor_control
    // must clamp the final post-tone drive command to `trail_bounds.i_max_motor`.
    state.motor_control.play_tone(
        vescpkg_rs::Frequency::from_hertz(250.0),
        MotorCurrent::new(Current::from_amps(15.0)),
        vescpkg_rs::SampleRate::from_hertz(1_000.0),
    );
    state.motor_control.set_tone_phase_for_test(2, 1);
    state.request_motor_current(MotorCurrent::new(Current::from_amps(cap_a - 2.0)));
    assert!(state.apply_motor_control(
        &firmware.motor(),
        FloatOutBoyRunState::Running,
        TimestampTicks::from_ticks(tick_ms),
    ));
    let emitted_a = firmware.commanded_current().current().as_amps();
    assert!(
        emitted_a <= cap_a + 1.0e-4,
        "post-tone current {emitted_a} A exceeded airborne drive cap {cap_a} A"
    );
}

#[test]
fn phase3_startup_trail_config_load_does_not_clobber_runtime_update() {
    let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let stale_cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        hv_margin_v: 1.5,
        ..TrailConfigV1::DEFAULT
    };
    let stale_eeprom = vescpkg_rs::test_support::with_firmware_effects(|effects| {
        assert!(crate::trail::store_persisted_trail_config(
            effects, &stale_cfg
        ));
        crate::trail::load_persisted_trail_config(effects)
    });

    let mut state = FloatOutBoyPackageState::default();
    let runtime_cfg = TrailConfigV1 {
        mode: TrailMode::TrailFeel,
        early_hv_pushback_enable: true,
        hv_margin_v: 3.0,
        ..TrailConfigV1::DEFAULT
    };
    let payload = runtime_cfg.encode();
    let prepared = state.prepare_trail_config_update(&payload, TimestampTicks::from_ticks(1_000));
    assert_eq!(prepared.config, runtime_cfg);
    assert_ne!(
        prepared.disposition,
        crate::package::state::TrailConfigUpdateDisposition::RejectedInvalidPayload
    );

    assert!(!state.apply_persisted_trail_config_if_current(&stale_eeprom, 0));
    assert_eq!(state.trail_config(), runtime_cfg);
}

#[test]
fn phase3_low_regen_limit_alone_debounces_and_negative_duty_engages_early_hv() {
    let firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Low regen limit (`eff_regen_max_a <= 1.0 && i_batt < -0.5`) alone at nominal voltage
    // debounces instead of jumping to immediate tiltback on the first ticks.
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, false);

    // Holding the low regen limit past the 0.5 s debounce engages Early HV cleanly.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, true);
    drop(firmware);

    // Separately verify that reverse firmware duty (`mc_get_duty_cycle_now() == -0.20`)
    // filters through `.magnitude()` into a positive `duty_cycle > 0.05` from zero init
    // and passes both Early HV and Hard HV gates with Hard HV precedence intact.
    let neg_fw = phase3_test_firmware(-1_500.0, -3.5, 10.0, 0.0, -0.20, hard_hv_v - 0.5);
    let mut neg_state = phase3_running_state(
        &neg_fw,
        0.0,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let mut neg_tick_ms = 1_000_u32;
    step_phase3_ticks_dt(
        &mut neg_state,
        &neg_fw,
        sample,
        Angle::ZERO,
        &mut neg_tick_ms,
        (100, 80),
    );
    assert!(
        neg_state
            .all_data_payloads()
            .duty_cycle()
            .ratio()
            .as_ratio()
            > 0.05
    );
    assert_early_hv_pushback(&neg_state, true);

    let neg_hard_fw =
        neg_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 1.5)));
    step_phase3_ticks(
        &mut neg_state,
        &neg_hard_fw,
        sample,
        Angle::ZERO,
        &mut neg_tick_ms,
        2,
    );
    assert_eq!(
        neg_state
            .all_data_payloads()
            .ride_state()
            .setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(!neg_state.trail_early_hv_status.is_active());
}

#[test]
fn phase3_hard_hv_window_yields_to_cell_low_voltage_and_retains_early_hv_angle() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let mut config = crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG;
    config[190] = 1;
    assert!(crate::package::set_float_out_boy_custom_config_for_test(
        &mut state, &config
    ));
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Ramp Early HV well past 25% of full HV tiltback angle (volt_frac = 0.8 -> 85% target).
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 0.4)));
    step_phase3_ticks(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        900,
    );
    assert_early_hv_pushback(&state, true);
    let full_hv_deg = state
        .serialized_config
        .high_voltage_pushback_angle()
        .as_degrees();
    let pre_hard_angle = state.runtime_board_setpoint.as_degrees();
    assert!(
        pre_hard_angle > full_hv_deg * 0.25 + 0.5,
        "expected Early HV setpoint {pre_hard_angle} > 25% of {full_hv_deg} + 0.5 deg"
    );

    // Crossing just above Hard HV (< +1 V) even when `early.frac` drops to 0.0 (`hv_margin_v = 0`)
    // must retain at least the active Early HV angle instead of dropping back toward 25% of full
    // HV tiltback during the 0.5 s debounce window.
    state.trail_config.hv_margin_v = 0.0;
    state.trail_active_config.hv_margin_v = 0.0;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.2)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_early_hv_pushback(&state, true);
    assert!(
        state.runtime_board_setpoint.as_degrees() >= pre_hard_angle - 1.0e-3,
        "Hard HV debounce window unwound Early HV angle from {pre_hard_angle} to {}",
        state.runtime_board_setpoint.as_degrees()
    );

    // A simultaneous BMS cell undervoltage fault during the Hard HV 0.5 s debounce window
    // must preempt Early HV continuation so PushbackLowVoltage wins.
    state
        .bms
        .initialize_start_epoch(TimestampTicks::from_ticks(0));
    state.record_bms_sample(
        vescpkg_rs::BmsSample::try_from_telemetry(2.0, 3.2, 25, 25, 30, 0.0)
            .expect("finite BMS sample"),
    );
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackLowVoltage
    );
}

#[test]
fn phase3_immediate_early_hv_tiltback_promotes_over_speed_pushback() {
    let mut firmware = phase3_test_firmware(2_500.0, 5.0, -10.0, 0.0, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10),
        ));
    });
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Enter active PushbackSpeed first.
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 15);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackSpeed
    );

    // Jumping into the upper half of the Early HV band (volt_frac >= 0.5) triggers immediate
    // Early HV tiltback, which must promote over active speed pushback right away.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, true);
}

#[test]
fn phase3_regen_starvation_disabled_when_cutoff_thresholds_known_and_resets_on_gap() {
    let mut firmware = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.15,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = crate::package::state::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let pitch = Angle::from_degrees(8.0);
    let sample = crate::package::test_support::stationary_imu_sample(pitch);
    for _ in 0..500 {
        state.update_balance_filter(sample);
    }
    let mut tick_ms = 1_000_u32;
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 45);

    // 1) An unsampled gap > 25 ms (`elapsed = 0.040 s`) resets the 60 ms regen-starved dwell
    //    instead of counting the gap toward continuous starvation.
    firmware = phase3_with_motor_state(firmware, 3_500.0, 7.0, -1.0, 0.0, 0.35);
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 20);
    assert_early_hv_pushback(&state, false);
    tick_ms += 400;
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    let snapshot = crate::package::state::snapshot_motor_runtime(&firmware.telemetry());
    let _ = state.refresh_main_loop_runtime_state_elapsed(
        &snapshot,
        &firmware.imu(),
        &firmware.motor(),
        (adc, adc),
        TimestampTicks::from_ticks(tick_ms),
        VescSeconds::from_seconds(0.040),
    );
    assert_early_hv_pushback(&state, false);
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 20);
    assert_early_hv_pushback(&state, false);

    // 2) Once valid ESC regen-cutoff thresholds are known, inferred regen-starvation dwell is
    //    disabled well below cut_start_v.
    state.record_regen_cut_thresholds(
        Voltage::from_volts(hard_hv_v - 2.0),
        Voltage::from_volts(hard_hv_v - 0.5),
    );
    step_phase3_ticks(&mut state, &firmware, sample, pitch, &mut tick_ms, 50);
    assert_early_hv_pushback(&state, false);
}

#[test]
fn phase3_voltage_jump_above_hard_hv_engages_immediate_early_hv_and_zero_angle_keeps_telemetry() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -5.0, 0.25, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.25,
        TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            ..TrailConfigV1::DEFAULT
        },
    );
    let hard_hv_v = super::super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Settle below Early HV so both timers are freshly reset.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 10);
    assert_early_hv_pushback(&state, false);

    // Jump directly into (hard_hv_v, hard_hv_v + 1.0] before 0.5 s Hard HV debounce expires:
    // Early HV must engage immediately rather than being suppressed for 0.5 s.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);

    // Zero high_voltage_pushback_angle configured from an Inactive state must still activate
    // Early HV telemetry and adjustment when entering the HV band cleanly.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 30),
    );
    assert_early_hv_pushback(&state, false);
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::HIGH_VOLTAGE_PUSHBACK_ANGLE_FIELD,
            Angle::ZERO,
        ));
    });
    let setpoint_before_zero_hv = state.runtime_board_setpoint.as_degrees().abs();
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);
    assert!(state.runtime_board_setpoint.as_degrees().abs() <= setpoint_before_zero_hv);
}

#[test]
fn phase3_hard_hv_window_honors_elapsed_early_hv_debounce() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    let hard_hv_v = super::super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Start low-regen-limit Early HV debounce below Hard HV for 0.40 s (< 0.50 s).
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 20),
    );
    assert_early_hv_pushback(&state, false);

    // Climb into the Hard HV debounce window (hard_hv_v, hard_hv_v + 1.0]. With hv_margin_v == 0.0,
    // Early HV remains in EarlyHvTrigger::Debouncing, so crossing 0.50 s on trail_early_hv_ticks
    // (~0.16 s later, well before the 0.50 s Hard HV timer expires) must engage tiltback.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 8),
    );
    assert_early_hv_pushback(&state, true);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );
    assert!(
        state.runtime_board_setpoint.as_degrees().abs() > 0.0,
        "elapsed Early HV debounce must drive non-zero tiltback inside the Hard HV window"
    );
}

#[test]
fn phase3_hv_margin_zero_preserves_esc_regen_cutoff_ramp_and_nan_voltage_clears_early_hv() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = super::super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    state.record_regen_cut_thresholds(
        Voltage::from_volts(hard_hv_v - 4.0),
        Voltage::from_volts(hard_hv_v - 2.0),
    );
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Even with hv_margin_v == 0.0, a known ESC regen-cutoff band below Hard HV must still
    // compute non-zero volt_frac and trigger immediate Early HV near cut_end_v.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 2.2)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);

    // Non-finite bus voltage must clear Early HV hysteresis rather than pinning it indefinitely.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(f32::NAN)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, false);
}

#[test]
fn phase3_hard_hv_debounce_preserves_hv_alert_over_speed_pushback() {
    let mut firmware = phase3_test_firmware(2_500.0, 5.0, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    crate::package::test_support::edit_config(&mut state, |config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::SPEED_PUSHBACK_THRESHOLD_FIELD,
            vescpkg_rs::WireByte::new(10),
        ));
    });
    let hard_hv_v = super::super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);
    let mut tick_ms = 1_000_u32;

    // Above hard_hv_v inside the 0.5 s Hard HV debounce window while speed exceeds threshold
    // and Early HV is also debouncing: Hard HV must keep precedence (adjustment None, HV alert)
    // instead of yielding to speed pushback.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v + 0.5)));
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 5);
    assert_eq!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(
        state.all_data_payloads().beep_reason(),
        crate::protocol::FloatOutBoyBeepReason::HighVoltage
    );
}

#[test]
fn phase3_first_running_tick_and_hard_hv_handoff_preserve_debounce_and_retained_angle() {
    let mut firmware = phase3_test_firmware(1_500.0, 3.5, -10.0, -1.5, 0.20, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    state.motor_config.battery_current_limits = DirectionalCurrentLimits::new(
        InputCurrent::new(Current::from_amps(40.0)),
        InputCurrent::new(Current::from_amps(-0.8)),
    );
    let hard_hv_v = super::super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    let sample = crate::package::test_support::stationary_imu_sample(Angle::ZERO);

    // 1) Even when starting at a large system timestamp on the very first Running tick with a
    // low regen limit, Early HV must wait 0.5 s rather than treating timestamp 0 as elapsed.
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 4.0)));
    let mut tick_ms = 50_000_u32;
    step_phase3_ticks(&mut state, &firmware, sample, Angle::ZERO, &mut tick_ms, 1);
    assert_early_hv_pushback(&state, false);
    assert_ne!(
        state.all_data_payloads().ride_state().setpoint_adjustment(),
        FloatOutBoySetpointAdjustment::PushbackHighVoltage
    );

    // After 0.52 s of sustained Running ticks, debounce completes and engages Early HV.
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        sample,
        Angle::ZERO,
        &mut tick_ms,
        (200, 26),
    );
    assert_early_hv_pushback(&state, true);
    drop(firmware);

    // 2) After Hard HV commands full angle, dropping into the Early HV hysteresis band must
    // not step the target angle down below the retained Hard HV angle before hysteresis clears.
    let mut handoff_fw = phase3_test_firmware(1_500.0, 3.5, -10.0, -2.0, 0.20, 74.7);
    let mut handoff_state = phase3_running_state(
        &handoff_fw,
        0.20,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 2.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let full_hv_deg = handoff_state
        .serialized_config
        .high_voltage_pushback_angle()
        .as_degrees();
    let handoff_hard_v = super::super::imu_runtime::pack_voltage_threshold(
        handoff_state.serialized_config.high_voltage_threshold(),
        handoff_state.motor_config.battery_cell_count,
    )
    .as_volts();
    let mut h_ticks = 1_000_u32;
    handoff_fw =
        handoff_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(handoff_hard_v + 1.2)));
    step_phase3_ticks_dt(
        &mut handoff_state,
        &handoff_fw,
        sample,
        Angle::ZERO,
        &mut h_ticks,
        (200, 150),
    );
    let retained_hard_hv_deg = handoff_state.runtime_board_setpoint.as_degrees().abs();
    assert!(
        retained_hard_hv_deg > full_hv_deg * 0.45,
        "expected Hard HV pushback > 45% of {full_hv_deg}, got {retained_hard_hv_deg}"
    );

    // Step below Hard HV into Early HV hysteresis where scale alone (~0.29 * full_hv_deg) is
    // strictly below the retained Hard HV angle.
    handoff_fw =
        handoff_fw.with_input_voltage(InputVoltage::new(Voltage::from_volts(handoff_hard_v - 1.9)));
    step_phase3_ticks_dt(
        &mut handoff_state,
        &handoff_fw,
        sample,
        Angle::ZERO,
        &mut h_ticks,
        (200, 10),
    );
    assert_early_hv_pushback(&handoff_state, true);
    assert!(
        handoff_state.runtime_board_setpoint.as_degrees().abs() >= retained_hard_hv_deg - 0.05,
        "retained Hard HV angle must prevent downward slew during Early HV handoff: got {} vs {}",
        handoff_state.runtime_board_setpoint.as_degrees(),
        retained_hard_hv_deg
    );
}

#[test]
fn phase3_regen_cutoff_dwell_starts_on_first_qualifying_sample_and_resets_on_motor_config_change() {
    let mut firmware = phase3_test_firmware(3_500.0, 7.0, -10.0, -5.0, 0.15, 70.0);
    let mut state = phase3_running_state(
        &firmware,
        0.15,
        TrailConfigV1 {
            early_hv_pushback_enable: true,
            hv_margin_v: 0.0,
            r_pack_default_ohm: 0.0,
            ..calibrated_trail_config(TrailMode::TrailFeel)
        },
    );
    let hard_hv_v = super::super::imu_runtime::pack_voltage_threshold(
        state.serialized_config.high_voltage_threshold(),
        state.motor_config.battery_cell_count,
    )
    .as_volts();
    firmware = firmware.with_input_voltage(InputVoltage::new(Voltage::from_volts(hard_hv_v - 3.5)));

    // Command strong braking via pitch >= 8 deg so balance loop demands < -8 A in travel direction,
    // starting with non-qualifying samples then a 20 ms step to the first qualifying sample.
    let pitch = Angle::from_degrees(8.0);
    let pitch_sample = crate::package::test_support::stationary_imu_sample(pitch);
    for _ in 0..500 {
        state.update_balance_filter(pitch_sample);
    }
    firmware = phase3_with_motor_state(firmware, 3_500.0, 7.0, -10.0, -5.0, 0.35);
    let mut tick_ms = 1_000_u32;
    step_phase3_ticks(
        &mut state,
        &firmware,
        pitch_sample,
        pitch,
        &mut tick_ms,
        125,
    );
    assert_early_hv_pushback(&state, false);

    // First qualifying sample (i_batt collapsed to 0) starts dwell at 0.0 s without crediting the
    // preceding 20 ms step.
    firmware = phase3_with_motor_state(firmware, 3_500.0, 7.0, -1.0, 0.0, 0.35);
    step_phase3_ticks_dt(
        &mut state,
        &firmware,
        pitch_sample,
        pitch,
        &mut tick_ms,
        (200, 1),
    );
    assert_early_hv_pushback(&state, false);

    // Consecutive 2 ms qualifying samples totaling 58 ms (29 ticks * 2 ms) must still stay
    // inactive, then reaching >= 60 ms dwell engages Early HV.
    step_phase3_ticks(&mut state, &firmware, pitch_sample, pitch, &mut tick_ms, 29);
    assert_early_hv_pushback(&state, false);
    step_phase3_ticks(&mut state, &firmware, pitch_sample, pitch, &mut tick_ms, 2);
    assert_early_hv_pushback(&state, true);

    // Unrelated motor-config edits (e.g. resistance) must preserve recorded LispBM
    // regen-cut thresholds; battery-config changes invalidate them until re-polled.
    state.record_regen_cut_thresholds(Voltage::from_volts(66.0), Voltage::from_volts(68.0));
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((Voltage::from_volts(66.0), Voltage::from_volts(68.0)))
    );
    let unchanged = state.motor_config;
    state.finish_aux_motor_config_refresh(unchanged, TimestampTicks::from_ticks(2_000));
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((Voltage::from_volts(66.0), Voltage::from_volts(68.0)))
    );

    let mut resistance_only = unchanged;
    resistance_only.foc_motor_r =
        vescpkg_rs::Resistance::from_ohms(resistance_only.foc_motor_r.as_ohms() + 0.01);
    state.finish_aux_motor_config_refresh(resistance_only, TimestampTicks::from_ticks(7_000));
    assert_eq!(
        state.recorded_regen_cut_thresholds(),
        Some((Voltage::from_volts(66.0), Voltage::from_volts(68.0)))
    );

    let mut battery_edited = resistance_only;
    battery_edited.battery_cell_count = Some(BatteryCellCount::try_new(20).expect("20s"));
    state.finish_aux_motor_config_refresh(battery_edited, TimestampTicks::from_ticks(12_000));
    assert_eq!(state.recorded_regen_cut_thresholds(), None);
}
