use super::{
    FULL_RES_RUNTIME_RULES, FULL_RES_RUNTIME_TUNE_LEN, FULL_RES_RUNTIME_TUNE_OFFSET, FullResRule,
    edit_full_res_runtime_tune, tune_angle_from, tune_booster_current, tune_brake_gain,
    tune_torque_tilt_strength,
};
use crate::config::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage,
    FloatOutBoyFilterConfig as H, TorqueTiltStrength,
};
use vescpkg_rs::prelude::{Angle, Current};
use vescpkg_rs::{CustomConfigScaledValue, MotorCurrent, PidScale, RateCurrentGain, WireByte};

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
        TorqueTiltStrength::new((9.0 / 10.0) * 0.3),
    );
    assert_eq!(
        tune_brake_gain(WireByte::new(6)),
        PidScale::new((6.0 + 1.0) / 10.0),
    );
}

fn build_full_res_payload(values: &[u16; 34]) -> [u8; FULL_RES_RUNTIME_TUNE_LEN] {
    let mut payload = [0_u8; FULL_RES_RUNTIME_TUNE_LEN];
    for (idx, value) in values.iter().enumerate() {
        let start = FULL_RES_RUNTIME_TUNE_OFFSET + idx * 2;
        payload[start..start + 2].copy_from_slice(&value.to_be_bytes());
    }
    payload
}

#[test]
fn full_res_runtime_rules_cover_exact_94_byte_span() {
    assert_eq!(FULL_RES_RUNTIME_RULES.len(), 34);
    assert_eq!(FULL_RES_RUNTIME_TUNE_OFFSET, 26);
    assert_eq!(FULL_RES_RUNTIME_TUNE_LEN, 94);
}

fn apply_full_res_words(words: &[u16; 34]) -> FloatOutBoyConfigImage {
    let mut image = FloatOutBoyConfigImage::defaults();
    let mut bytes = *image.as_bytes();
    edit_full_res_runtime_tune(
        &mut FloatOutBoyConfigEditor::from_bytes(&mut bytes),
        &build_full_res_payload(words),
    );
    image.copy_from_bytes(&bytes);
    image
}

fn assert_min_clamped_values(min_clamped_img: &FloatOutBoyConfigImage) {
    let min_b = min_clamped_img.balance();
    let min_f = min_clamped_img.filter();
    assert_f32_eq!(min_b.kp().effective_amps_per_degree(), 0.0);
    assert_f32_eq!(min_f.mahony_kp().value(), 0.2);
    assert_f32_eq!(min_b.kp_brake().value(), 0.2);
    assert_f32_eq!(min_b.turn_tilt_strength().value(), -30.0);
    assert_f32_eq!(
        min_b
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute(),
        100.0
    );
    assert_eq!(min_b.turn_tilt_erpm_boost(), 0);
    assert_f32_eq!(
        min_b.turn_tilt_erpm_boost_end().as_revolutions_per_minute(),
        100.0
    );
    assert_f32_eq!(min_b.turn_tilt_yaw_aggregate().as_degrees(), 50.0);
    assert_f32_eq!(min_b.atr_amps_accel_ratio().encode_scaled(), 5.0);
    assert_f32_eq!(min_b.atr_amps_decel_ratio().encode_scaled(), 4.0);
    assert_f32_eq!(min_b.brake_tilt_lingering().encode_scaled(), 1.0);
    assert_f32_eq!(
        H::MAHONY_KP_FIELD
            .read(min_clamped_img)
            .map(vescpkg_rs::MahonyPitchGain::value)
            .unwrap_or_default(),
        0.2
    );
    assert_f32_eq!(
        B::ATR_SPEED_BOOST_FIELD
            .read(min_clamped_img)
            .map(|v| v.boost_for_erpm(
                vescpkg_rs::Rpm::from_revolutions_per_minute(10_000.0),
                vescpkg_rs::Rpm::from_revolutions_per_minute(3_000.0)
            ))
            .unwrap_or_default(),
        -1.0
    );
}

fn assert_max_clamped_values(max_clamped_img: &FloatOutBoyConfigImage) {
    let max_b = max_clamped_img.balance();
    let max_f = max_clamped_img.filter();
    assert_f32_eq!(max_b.kp().effective_amps_per_degree(), 60.0);
    assert_f32_eq!(max_b.kp2().as_amps_per_degree_per_second(), 3.0);
    assert_f32_eq!(max_b.ki().as_amps_per_degree_per_tick(), 0.3);
    assert_f32_eq!(max_b.ki_limit().current().as_amps(), 500.0);
    assert_f32_eq!(max_f.mahony_kp().value(), 3.0);
    assert_f32_eq!(max_f.mahony_kp_roll().value(), 3.0);
    assert_f32_eq!(
        max_b
            .torque_tilt_filter_on_speed_limit()
            .as_degrees_per_second(),
        100.0
    );
    assert_f32_eq!(
        max_b
            .torque_tilt_filter_off_speed_limit()
            .as_degrees_per_second(),
        100.0
    );
    assert_f32_eq!(max_b.turn_tilt_strength().value(), 30.0);
    assert_f32_eq!(
        max_b
            .turn_tilt_start_erpm()
            .rpm()
            .as_revolutions_per_minute(),
        10_000.0
    );
    assert_eq!(max_b.turn_tilt_erpm_boost(), 10_000);
    assert_f32_eq!(
        max_b.turn_tilt_erpm_boost_end().as_revolutions_per_minute(),
        50_000.0
    );
    assert_f32_eq!(max_b.turn_tilt_yaw_aggregate().as_degrees(), 180.0);
    assert_f32_eq!(max_b.atr_strength_up().value(), 3.5);
    assert_f32_eq!(max_b.atr_strength_down().value(), 3.5);
    assert_f32_eq!(
        max_b.atr_filter_on_speed_limit().as_degrees_per_second(),
        100.0
    );
    assert_f32_eq!(
        max_b.atr_filter_off_speed_limit().as_degrees_per_second(),
        100.0
    );
    assert_f32_eq!(max_b.brake_tilt_strength().value(), 20.0);
    assert_f32_eq!(max_b.brake_tilt_lingering().encode_scaled(), 5.0);
}

#[test]
fn full_res_runtime_tune_clamps_every_field_to_settings_xml_bounds() {
    let mut below = [0_u16; 34];
    let mut above = [0_u16; 34];
    let mut exact_min = [0_u16; 34];
    let mut exact_max = [0_u16; 34];
    for (idx, rule) in FULL_RES_RUNTIME_RULES.iter().enumerate() {
        match *rule {
            FullResRule::I16 { min, max, .. } => {
                below[idx] = i16::MIN.cast_unsigned();
                above[idx] = i16::MAX.cast_unsigned();
                exact_min[idx] = min.cast_unsigned();
                exact_max[idx] = max.cast_unsigned();
            }
            FullResRule::U16 { min, max, .. } => {
                below[idx] = u16::MIN;
                above[idx] = u16::MAX;
                exact_min[idx] = min;
                exact_max[idx] = max;
            }
            FullResRule::U8FromU16 { min, max, .. } => {
                below[idx] = u16::MIN;
                above[idx] = u16::MAX;
                exact_min[idx] = u16::from(min);
                exact_max[idx] = u16::from(max);
            }
        }
    }

    let min_clamped_img = apply_full_res_words(&below);
    assert_eq!(min_clamped_img, apply_full_res_words(&exact_min));
    assert_min_clamped_values(&min_clamped_img);

    let max_clamped_img = apply_full_res_words(&above);
    assert_eq!(max_clamped_img, apply_full_res_words(&exact_max));
    assert_max_clamped_values(&max_clamped_img);
}

#[test]
fn full_res_runtime_tune_ignores_93_byte_payload() {
    let baseline = FloatOutBoyConfigImage::defaults();
    let mut bytes = *baseline.as_bytes();
    let short = [0xFF_u8; FULL_RES_RUNTIME_TUNE_LEN - 1];
    edit_full_res_runtime_tune(&mut FloatOutBoyConfigEditor::from_bytes(&mut bytes), &short);
    assert_eq!(&bytes, baseline.as_bytes());
}
