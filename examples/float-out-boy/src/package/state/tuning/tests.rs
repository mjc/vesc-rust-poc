use super::{
    FULL_RES_RUNTIME_RULES, FULL_RES_RUNTIME_TUNE_LEN, FULL_RES_RUNTIME_TUNE_OFFSET,
    edit_full_res_runtime_tune, tune_angle_from, tune_booster_current, tune_brake_gain,
    tune_torque_tilt_strength,
};
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_DEFAULT_CONFIG, FloatOutBoyConfigEditor,
    FloatOutBoyConfigImage,
};
use vescpkg_rs::{Angle, Current, MotorCurrent, PidScale, RateCurrentGain, WireByte};

#[test]
fn tune_nibble_keeps_exact_endpoints_without_primitive_conversions() {
    assert_eq!(WireByte::low_nibble(0xF0), WireByte::new(0));
    assert_eq!(WireByte::high_nibble(0xF0), WireByte::new(15));
    assert_eq!(
        tune_angle_from(WireByte::new(0), Angle::from_degrees(5.0)),
        Angle::from_degrees(5.0),
    );
    assert_eq!(
        tune_angle_from(WireByte::new(15), Angle::from_degrees(5.0)),
        Angle::from_degrees(20.0),
    );
    assert_eq!(
        tune_booster_current(WireByte::new(0)),
        MotorCurrent::new(Current::ZERO),
    );
    assert_eq!(
        tune_booster_current(WireByte::new(15)),
        MotorCurrent::new(Current::from_amps(38.0)),
    );
    assert_eq!(
        WireByte::new(9).divided(10.0, 0.0, RateCurrentGain::new),
        RateCurrentGain::new(9.0 / 10.0),
    );
    assert_eq!(
        tune_torque_tilt_strength(WireByte::new(9)),
        PidScale::new((9.0 / 10.0) * 0.3),
    );
    assert_eq!(
        tune_brake_gain(WireByte::new(6)),
        PidScale::new((6.0 + 1.0) / 10.0),
    );
}

fn full_res_payload(words: [u16; 34]) -> [u8; FULL_RES_RUNTIME_TUNE_LEN] {
    let mut payload = [0; FULL_RES_RUNTIME_TUNE_LEN];
    for (index, word) in words.into_iter().enumerate() {
        let offset = FULL_RES_RUNTIME_TUNE_OFFSET + index * 2;
        payload[offset..offset + 2].copy_from_slice(&word.to_be_bytes());
    }
    payload
}

#[test]
fn full_res_runtime_tune_applies_and_clamps_values() {
    assert_eq!(FULL_RES_RUNTIME_RULES.len(), 34);

    let mut words = [100_u16; 34];
    words[0] = 900; // Angle P: max 60.0.
    words[16] = 0; // Turn tilt start ERPM: min 100.
    words[17] = 20_000; // Turn tilt ERPM boost: max 10,000.
    words[18] = 0; // Turn tilt boost end: min 100.
    words[19] = 0; // Yaw aggregate: min 50.
    let payload = full_res_payload(words);
    let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    edit_full_res_runtime_tune(
        &mut FloatOutBoyConfigEditor::from_bytes(&mut bytes),
        &payload,
    );

    let mut config = FloatOutBoyConfigImage::defaults();
    let config_bytes: &[u8; FLOAT_OUT_BOY_CONFIG_LEN] = &bytes;
    config.copy_from_bytes(config_bytes);
    let balance = config.balance();
    assert_f32_eq!(balance.kp().effective_amps_per_degree(), 60.0);
    assert_f32_eq!(
        balance
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute(),
        100.0
    );
    assert_eq!(balance.turn_tilt_erpm_boost(), 10_000);
    assert_f32_eq!(
        balance
            .turn_tilt_erpm_boost_end()
            .as_revolutions_per_minute(),
        100.0
    );
    assert_f32_eq!(balance.turn_tilt_yaw_aggregate().as_degrees(), 50.0);
}

#[test]
fn full_res_tune_decodes_signed_big_endian_turn_tilt_before_clamping() {
    for (raw, expected) in [
        (-3_001_i16, -30.0),
        (-3_000, -30.0),
        (-125, -1.25),
        (3_000, 30.0),
        (3_001, 30.0),
    ] {
        let mut words = [0; 34];
        words[14] = u16::from_be_bytes(raw.to_be_bytes());
        let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
        edit_full_res_runtime_tune(
            &mut FloatOutBoyConfigEditor::from_bytes(&mut bytes),
            &full_res_payload(words),
        );
        let mut config = FloatOutBoyConfigImage::defaults();
        config.copy_from_bytes(&bytes);
        assert_f32_eq!(config.balance().turn_tilt_strength().value(), expected);
    }
}

#[test]
fn full_res_runtime_tune_ignores_incomplete_override_block() {
    let mut payload = vec![0; FULL_RES_RUNTIME_TUNE_LEN - 1];
    payload[FULL_RES_RUNTIME_TUNE_OFFSET..].fill(0xff);
    let mut bytes = FLOAT_OUT_BOY_DEFAULT_CONFIG;
    let original_kp = FloatOutBoyConfigImage::defaults()
        .balance()
        .kp()
        .effective_amps_per_degree();

    edit_full_res_runtime_tune(
        &mut FloatOutBoyConfigEditor::from_bytes(&mut bytes),
        &payload,
    );

    let mut config = FloatOutBoyConfigImage::defaults();
    config.copy_from_bytes(&bytes);
    assert_f32_eq!(
        config.balance().kp().effective_amps_per_degree(),
        original_kp
    );
}
