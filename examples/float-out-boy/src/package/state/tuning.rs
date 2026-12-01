use super::{FloatOutBoyAppDataCommand, FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor,
    FloatOutBoyConfigImage as C, FloatOutBoyFaultConfig as F, FloatOutBoyFilterConfig as H,
    FloatOutBoyMotorControlConfig as M, FloatOutBoyStartupConfig as S, reset_tune_defaults,
};
#[cfg(test)]
use vescpkg_rs::prelude::{AngleDegrees, Current, MotorCurrent, PidScale, WireByte};
use vescpkg_rs::{CustomConfigRawField, TimestampTicks};

#[cfg(test)]
fn tune_angle_from(value: WireByte, base: AngleDegrees) -> AngleDegrees {
    base + AngleDegrees::from_degrees(f32::from(value.as_u8()))
}

#[cfg(test)]
fn tune_booster_current(value: WireByte) -> MotorCurrent {
    MotorCurrent::new(match value.as_u8() {
        0 => Current::ZERO,
        value => Current::from_amps(f32::from(value) * 2.0 + 8.0),
    })
}

#[cfg(test)]
fn tune_brake_gain(value: WireByte) -> PidScale {
    WireByte::new(value.as_u8().saturating_add(1)).divided(10.0, 0.0, PidScale::new)
}

#[cfg(test)]
fn tune_torque_tilt_strength(value: WireByte) -> PidScale {
    value
        .divided(10.0, 0.0, PidScale::new)
        .scaled_by(PidScale::new(0.3))
}

#[derive(Clone, Copy)]
enum Extract {
    LowNibble,
    HighNibble,
    Byte,
    Low2Bits,
    AtrFilterOnBits,
    TurnStartErpmBits,
    High6Bits,
    AtrFilterOffBits,
    TiltConstSub100,
}

impl Extract {
    fn read(self, byte: u8) -> i32 {
        match self {
            Self::LowNibble => i32::from(byte & 0x0f),
            Self::HighNibble => i32::from(byte >> 4),
            Self::Byte => i32::from(byte),
            Self::Low2Bits => i32::from(byte & 0x03),
            Self::AtrFilterOnBits => i32::from((byte >> 4) & 0x03),
            Self::TurnStartErpmBits => i32::from((byte & 0x0f) >> 2),
            Self::High6Bits => i32::from(byte >> 2),
            Self::AtrFilterOffBits => i32::from(byte >> 6),
            Self::TiltConstSub100 => i32::from(byte).saturating_sub(100),
        }
    }
}

#[derive(Clone, Copy)]
struct LinearRule {
    field: CustomConfigRawField<2>,
    payload_idx: u8,
    extract: Extract,
    mul: i16,
    add: i16,
}

#[derive(Clone, Copy)]
struct ZeroLinearRule(LinearRule);

#[derive(Clone, Copy)]
struct FlagRule {
    field: CustomConfigRawField<1>,
    payload_idx: u8,
    mask: u8,
}

fn raw_i16(value: i32, mul: i16, add: i16) -> Option<i16> {
    value
        .checked_mul(i32::from(mul))
        .and_then(|scaled| scaled.checked_add(i32::from(add)))
        .and_then(|raw| i16::try_from(raw).ok())
}

fn raw_u16(value: i32, mul: i16, add: i16) -> Option<u16> {
    value
        .checked_mul(i32::from(mul))
        .and_then(|scaled| scaled.checked_add(i32::from(add)))
        .and_then(|raw| u16::try_from(raw).ok())
}

const PRIMARY_LINEAR_RULES: [LinearRule; 13] = [
    LinearRule {
        field: B::KP_FIELD.raw_field(),
        payload_idx: 0,
        extract: Extract::LowNibble,
        mul: 10,
        add: 150,
    },
    LinearRule {
        field: B::KP2_FIELD.raw_field(),
        payload_idx: 0,
        extract: Extract::HighNibble,
        mul: 10,
        add: 0,
    },
    LinearRule {
        field: B::BOOSTER_ANGLE_FIELD.raw_field(),
        payload_idx: 2,
        extract: Extract::LowNibble,
        mul: 100,
        add: 500,
    },
    LinearRule {
        field: B::BOOSTER_RAMP_FIELD.raw_field(),
        payload_idx: 2,
        extract: Extract::HighNibble,
        mul: 100,
        add: 200,
    },
    LinearRule {
        field: B::TURN_TILT_STRENGTH_FIELD.raw_field(),
        payload_idx: 3,
        extract: Extract::HighNibble,
        mul: 100,
        add: 0,
    },
    LinearRule {
        field: B::TURN_TILT_ANGLE_LIMIT_FIELD.raw_field(),
        payload_idx: 4,
        extract: Extract::Low2Bits,
        mul: 100,
        add: 200,
    },
    LinearRule {
        field: H::MAHONY_KP_FIELD.raw_field(),
        payload_idx: 4,
        extract: Extract::HighNibble,
        mul: 1_000,
        add: 15_000,
    },
    LinearRule {
        field: B::ATR_ANGLE_LIMIT_FIELD.raw_field(),
        payload_idx: 7,
        extract: Extract::LowNibble,
        mul: 100,
        add: 500,
    },
    LinearRule {
        field: B::ATR_TRANSITION_BOOST_FIELD.raw_field(),
        payload_idx: 8,
        extract: Extract::HighNibble,
        mul: 200,
        add: 1_000,
    },
    LinearRule {
        field: B::ATR_AMPS_ACCEL_RATIO_FIELD.raw_field(),
        payload_idx: 9,
        extract: Extract::LowNibble,
        mul: 100,
        add: 500,
    },
    LinearRule {
        field: B::ATR_AMPS_DECEL_RATIO_FIELD.raw_field(),
        payload_idx: 9,
        extract: Extract::HighNibble,
        mul: 100,
        add: 500,
    },
    LinearRule {
        field: B::BRAKE_TILT_STRENGTH_FIELD.raw_field(),
        payload_idx: 10,
        extract: Extract::LowNibble,
        mul: 100,
        add: 0,
    },
    LinearRule {
        field: B::BRAKE_TILT_LINGERING_FIELD.raw_field(),
        payload_idx: 10,
        extract: Extract::HighNibble,
        mul: 1_000,
        add: 0,
    },
];

const PRIMARY_ZERO_LINEAR_RULES: [ZeroLinearRule; 4] = [
    ZeroLinearRule(LinearRule {
        field: B::KI_LIMIT_FIELD.raw_field(),
        payload_idx: 1,
        extract: Extract::HighNibble,
        mul: 10,
        add: 190,
    }),
    ZeroLinearRule(LinearRule {
        field: B::BOOSTER_CURRENT_FIELD.raw_field(),
        payload_idx: 3,
        extract: Extract::LowNibble,
        mul: 200,
        add: 800,
    }),
    ZeroLinearRule(LinearRule {
        field: B::ATR_STRENGTH_UP_FIELD.raw_field(),
        payload_idx: 5,
        extract: Extract::LowNibble,
        mul: 100,
        add: 500,
    }),
    ZeroLinearRule(LinearRule {
        field: B::ATR_STRENGTH_DOWN_FIELD.raw_field(),
        payload_idx: 5,
        extract: Extract::HighNibble,
        mul: 100,
        add: 500,
    }),
];

const TURN_START_ERPM_RULES: [(CustomConfigRawField<2>, u8, Extract, i16, i16); 1] = [(
    B::TURN_TILT_START_ERPM_FIELD.raw_field(),
    4,
    Extract::TurnStartErpmBits,
    500,
    1_000,
)];

const ATR_SPEED_LIMIT_RULES: [LinearRule; 2] = [
    LinearRule {
        field: B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
        payload_idx: 7,
        extract: Extract::AtrFilterOnBits,
        mul: 100,
        add: 300,
    },
    LinearRule {
        field: B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        payload_idx: 7,
        extract: Extract::AtrFilterOffBits,
        mul: 100,
        add: 200,
    },
];

const TORQUE_LINEAR_RULES: [LinearRule; 5] = [
    LinearRule {
        field: B::ATR_THRESHOLD_UP_FIELD.raw_field(),
        payload_idx: 12,
        extract: Extract::LowNibble,
        mul: 50,
        add: 0,
    },
    LinearRule {
        field: B::ATR_THRESHOLD_DOWN_FIELD.raw_field(),
        payload_idx: 12,
        extract: Extract::HighNibble,
        mul: 50,
        add: 0,
    },
    LinearRule {
        field: B::TORQUE_TILT_ANGLE_LIMIT_FIELD.raw_field(),
        payload_idx: 14,
        extract: Extract::LowNibble,
        mul: 50,
        add: 0,
    },
    LinearRule {
        field: B::TORQUE_TILT_START_CURRENT_FIELD.raw_field(),
        payload_idx: 14,
        extract: Extract::HighNibble,
        mul: 100,
        add: 1_500,
    },
    LinearRule {
        field: B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        payload_idx: 15,
        extract: Extract::HighNibble,
        mul: 100,
        add: 300,
    },
];

const TORQUE_STRENGTH_RULES: [LinearRule; 2] = [
    LinearRule {
        field: B::TORQUE_TILT_STRENGTH_FIELD.raw_field(),
        payload_idx: 13,
        extract: Extract::LowNibble,
        mul: 30,
        add: 0,
    },
    LinearRule {
        field: B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(),
        payload_idx: 13,
        extract: Extract::HighNibble,
        mul: 30,
        add: 0,
    },
];

const TORQUE_ON_SPEED_OLD_RULE: LinearRule = LinearRule {
    field: B::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
    payload_idx: 15,
    extract: Extract::LowNibble,
    mul: 50,
    add: 0,
};

const TORQUE_ON_SPEED_NEW_RULE: LinearRule = LinearRule {
    mul: 100,
    add: 300,
    ..TORQUE_ON_SPEED_OLD_RULE
};

const BRAKE_LINEAR_RULES: [LinearRule; 2] = [
    LinearRule {
        field: B::KP_BRAKE_FIELD.raw_field(),
        payload_idx: 16,
        extract: Extract::LowNibble,
        mul: 10,
        add: 10,
    },
    LinearRule {
        field: B::KP2_BRAKE_FIELD.raw_field(),
        payload_idx: 16,
        extract: Extract::HighNibble,
        mul: 10,
        add: 0,
    },
];

const TILT_FLAG_RULES: [FlagRule; 1] = [FlagRule {
    field: C::DUTY_BEEP_ENABLED_FIELD.raw_field(),
    payload_idx: 0,
    mask: 0x01,
}];

const TILT_LINEAR_RULES: [LinearRule; 3] = [
    LinearRule {
        field: C::DUTY_PUSHBACK_THRESHOLD_FIELD.raw_field(),
        payload_idx: 2,
        extract: Extract::Byte,
        mul: 10,
        add: 0,
    },
    LinearRule {
        field: C::DUTY_PUSHBACK_ANGLE_FIELD.raw_field(),
        payload_idx: 3,
        extract: Extract::Byte,
        mul: 10,
        add: 0,
    },
    LinearRule {
        field: C::DUTY_PUSHBACK_SPEED_FIELD.raw_field(),
        payload_idx: 4,
        extract: Extract::Byte,
        mul: 10,
        add: 0,
    },
];

const OTHER_FLAG_RULES: [FlagRule; 7] = [
    FlagRule {
        field: C::BEEPER_ENABLED_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x02,
    },
    FlagRule {
        field: F::REVERSESTOP_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x04,
    },
    FlagRule {
        field: F::DUAL_SWITCH_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x08,
    },
    FlagRule {
        field: F::DARKRIDE_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x10,
    },
    FlagRule {
        field: S::DIRTY_LANDINGS_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x20,
    },
    FlagRule {
        field: S::SIMPLESTART_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x40,
    },
    FlagRule {
        field: S::PUSHSTART_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x80,
    },
];

const OTHER_LINEAR_RULES: [LinearRule; 4] = [
    LinearRule {
        field: S::SPEED_FIELD.raw_field(),
        payload_idx: 1,
        extract: Extract::Byte,
        mul: 100,
        add: 0,
    },
    LinearRule {
        field: S::PITCH_TOLERANCE_FIELD.raw_field(),
        payload_idx: 2,
        extract: Extract::Byte,
        mul: 10,
        add: 0,
    },
    LinearRule {
        field: S::ROLL_TOLERANCE_FIELD.raw_field(),
        payload_idx: 3,
        extract: Extract::Byte,
        mul: 100,
        add: 0,
    },
    LinearRule {
        field: M::BRAKE_CURRENT_FIELD.raw_field(),
        payload_idx: 4,
        extract: Extract::Byte,
        mul: 50,
        add: 0,
    },
];

const TILTBACK_CONSTANT_ANGLE_RULE: LinearRule = LinearRule {
    field: C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(),
    payload_idx: 6,
    extract: Extract::TiltConstSub100,
    mul: 500,
    add: 0,
};

const TILTBACK_VARIABLE_RATE_RULE: LinearRule = LinearRule {
    field: C::TILTBACK_VARIABLE_RATE_FIELD.raw_field(),
    payload_idx: 9,
    extract: Extract::Byte,
    mul: 10,
    add: 0,
};

const TILTBACK_CONSTANT_ERPM_RULES: [(CustomConfigRawField<2>, u8, Extract, i16, i16); 1] = [(
    C::TILTBACK_CONSTANT_ERPM_FIELD.raw_field(),
    8,
    Extract::Byte,
    100,
    0,
)];

const TILTBACK_VARIABLE_ERPM_RULES: [(CustomConfigRawField<2>, u8, Extract, i16, i16); 1] = [(
    C::TILTBACK_VARIABLE_ERPM_FIELD.raw_field(),
    11,
    Extract::Byte,
    100,
    0,
)];

const OTHER_OPTIONAL_FLAG_RULES: [FlagRule; 2] = [
    FlagRule {
        field: F::MOVING_FAULT_DISABLED_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x01,
    },
    FlagRule {
        field: C::FOOT_BEEP_ENABLED_FIELD.raw_field(),
        payload_idx: 0,
        mask: 0x02,
    },
];

const BOOSTER_LINEAR_RULES: [LinearRule; 4] = [
    LinearRule {
        field: B::BOOSTER_ANGLE_FIELD.raw_field(),
        payload_idx: 0,
        extract: Extract::LowNibble,
        mul: 100,
        add: 500,
    },
    LinearRule {
        field: B::BOOSTER_RAMP_FIELD.raw_field(),
        payload_idx: 0,
        extract: Extract::HighNibble,
        mul: 100,
        add: 200,
    },
    LinearRule {
        field: B::BRAKE_BOOSTER_ANGLE_FIELD.raw_field(),
        payload_idx: 2,
        extract: Extract::LowNibble,
        mul: 100,
        add: 500,
    },
    LinearRule {
        field: B::BRAKE_BOOSTER_RAMP_FIELD.raw_field(),
        payload_idx: 2,
        extract: Extract::HighNibble,
        mul: 100,
        add: 200,
    },
];

const BOOSTER_ZERO_LINEAR_RULES: [ZeroLinearRule; 2] = [
    ZeroLinearRule(LinearRule {
        field: B::BOOSTER_CURRENT_FIELD.raw_field(),
        payload_idx: 1,
        extract: Extract::LowNibble,
        mul: 200,
        add: 800,
    }),
    ZeroLinearRule(LinearRule {
        field: B::BRAKE_BOOSTER_CURRENT_FIELD.raw_field(),
        payload_idx: 3,
        extract: Extract::LowNibble,
        mul: 200,
        add: 800,
    }),
];

const SMOOTHING_FIELDS: [CustomConfigRawField<2>; 7] = [
    B::ATR_FILTER_TIME_CONSTANT_FIELD.raw_field(),
    B::ATR_FILTER_ON_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::ATR_FILTER_OFF_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::TORQUE_TILT_FILTER_TIME_CONSTANT_FIELD.raw_field(),
    B::TORQUE_TILT_FILTER_ON_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::TORQUE_TILT_FILTER_OFF_SPEED_TIME_CONSTANT_FIELD.raw_field(),
    B::TURN_TILT_FILTER_TIME_CONSTANT_FIELD.raw_field(),
];

fn apply_linear_rules(
    config: &mut FloatOutBoyConfigEditor<'_>,
    payload: &[u8],
    rules: &[LinearRule],
) -> bool {
    let mut updated = true;
    for rule in rules {
        if let Some(byte) = payload.get(usize::from(rule.payload_idx)) {
            let value = rule.extract.read(*byte);
            updated &= raw_i16(value, rule.mul, rule.add)
                .is_some_and(|raw| config.set_raw_i16(rule.field, raw));
        }
    }
    updated
}

fn apply_zero_linear_rules(
    config: &mut FloatOutBoyConfigEditor<'_>,
    payload: &[u8],
    rules: &[ZeroLinearRule],
) -> bool {
    let mut updated = true;
    for ZeroLinearRule(rule) in rules {
        if let Some(byte) = payload.get(usize::from(rule.payload_idx)) {
            let value = rule.extract.read(*byte);
            let raw = if value == 0 {
                Some(0)
            } else {
                raw_i16(value, rule.mul, rule.add)
            };
            updated &= raw.is_some_and(|raw| config.set_raw_i16(rule.field, raw));
        }
    }
    updated
}

fn apply_u16_rules(
    config: &mut FloatOutBoyConfigEditor<'_>,
    payload: &[u8],
    rules: &[(CustomConfigRawField<2>, u8, Extract, i16, i16)],
) -> bool {
    let mut updated = true;
    for (field, payload_idx, extract, mul, add) in rules {
        if let Some(byte) = payload.get(usize::from(*payload_idx)) {
            updated &= raw_u16(extract.read(*byte), *mul, *add)
                .is_some_and(|raw| config.set_raw_u16(*field, raw));
        }
    }
    updated
}

fn apply_flag_rules(
    config: &mut FloatOutBoyConfigEditor<'_>,
    payload: &[u8],
    rules: &[FlagRule],
) -> bool {
    let mut updated = true;
    for rule in rules {
        if let Some(byte) = payload.get(usize::from(rule.payload_idx)) {
            updated &= config.set_raw_u8(rule.field, u8::from(byte & rule.mask != 0));
        }
    }
    updated
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum PreparedTuneCommit {
    Defaults,
    Runtime { brake_tune: bool },
    Tilt,
    Other,
    Booster,
}

#[expect(
    clippy::verbose_bit_mask,
    reason = "Keep the protocol's low-nibble sign test explicit."
)]
fn edit_primary_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    if payload.len() < 12 {
        return true;
    }
    let mut updated = apply_linear_rules(config, payload, &PRIMARY_LINEAR_RULES);
    updated &= apply_zero_linear_rules(config, payload, &PRIMARY_ZERO_LINEAR_RULES);
    if let Some(integral) = payload.get(1) {
        let n = i32::from(integral & 0x0f);
        let raw = match n {
            0 => Some(0),
            1 => Some(500),
            _ => raw_i16(n.saturating_sub(1), 1_000, 0),
        };
        updated &= raw.is_some_and(|raw| config.set_raw_i16(B::KI_FIELD.raw_field(), raw));
    }
    if let Some(speed) = payload.get(6) {
        let amount = i32::from(speed >> 4);
        let multiplier = if speed & 0x0f == 0 { 500 } else { -500 };
        updated &= raw_i16(amount, multiplier, 0)
            .is_some_and(|raw| config.set_raw_i16(B::ATR_SPEED_BOOST_FIELD.raw_field(), raw));
    }
    updated &= apply_u16_rules(config, payload, &TURN_START_ERPM_RULES);
    let Some(speed_byte) = payload.get(7) else {
        return updated;
    };
    if speed_byte >> 4 == 0 {
        return updated;
    }
    let speeds_updated = apply_linear_rules(config, payload, &ATR_SPEED_LIMIT_RULES);
    updated && speeds_updated
}

fn edit_torque_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let Some([_, _, _, _]) = payload.get(12..16) else {
        return true;
    };
    let updated = apply_linear_rules(config, payload, &TORQUE_LINEAR_RULES);
    let strength_updated = apply_linear_rules(config, payload, &TORQUE_STRENGTH_RULES);
    let on_speed_rule = if payload.len() >= 19 {
        TORQUE_ON_SPEED_NEW_RULE
    } else {
        TORQUE_ON_SPEED_OLD_RULE
    };
    let on_speed_updated = apply_linear_rules(config, payload, &[on_speed_rule]);
    updated && strength_updated && on_speed_updated
}

fn edit_extended_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let Some([orientation, atr_speeds]) = payload.get(17..19) else {
        return true;
    };
    let mut updated = true;
    let roll_gain = orientation & 0x0f;
    if roll_gain > 0 {
        updated &= raw_i16(i32::from(roll_gain), 1_000, 10_000)
            .is_some_and(|raw| config.set_raw_i16(H::MAHONY_KP_ROLL_FIELD.raw_field(), raw));
    }
    let turn_start_angle = orientation >> 4;
    if turn_start_angle > 0 {
        updated &= raw_i16(i32::from(turn_start_angle), 100, 0)
            .is_some_and(|raw| config.set_raw_i16(B::TURN_TILT_START_ANGLE_FIELD.raw_field(), raw));
    }
    let atr_on = atr_speeds & 0x0f;
    let atr_off = atr_speeds >> 4;
    if atr_on > 0 && atr_off > 0 {
        updated &= raw_i16(i32::from(atr_on), 200, 0).is_some_and(|raw| {
            config.set_raw_i16(B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(), raw)
        });
        updated &= raw_i16(i32::from(atr_off), 200, 0).is_some_and(|raw| {
            config.set_raw_i16(B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(), raw)
        });
    }
    if let Some(smoothing) = payload.get(19..26) {
        for (raw, field) in smoothing.iter().zip(SMOOTHING_FIELDS) {
            updated &= raw_i16(i32::from((*raw).max(1)), 10, 0)
                .is_some_and(|raw| config.set_raw_i16(field, raw));
        }
    }
    updated
}

fn edit_brake_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let Some(_) = payload.get(16) else {
        return true;
    };
    apply_linear_rules(config, payload, &BRAKE_LINEAR_RULES)
}

fn edit_tilt_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [_, return_speed, _, _, _, optional @ ..] = payload else {
        return false;
    };

    let flags_updated = apply_flag_rules(config, payload, &TILT_FLAG_RULES);
    let values_updated = apply_linear_rules(config, payload, &TILT_LINEAR_RULES);
    let mut updated = flags_updated && values_updated;
    if *return_speed != 0 {
        updated &= raw_i16(i32::from(*return_speed), 10, 0)
            .is_some_and(|raw| config.set_raw_i16(C::TILTBACK_RETURN_SPEED_FIELD.raw_field(), raw));
    }
    if let Some(speed_pushback) = optional.first() {
        updated &= config.set_raw_u8(
            C::SPEED_PUSHBACK_THRESHOLD_FIELD.raw_field(),
            *speed_pushback,
        );
    }
    updated
}

fn edit_other_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [
        _,
        _,
        _,
        _,
        _,
        _,
        tilt_constant,
        nose_speed,
        _,
        _,
        variable_max,
        _,
        optional_input @ ..,
    ] = payload
    else {
        return false;
    };

    let flags_updated = apply_flag_rules(config, payload, &OTHER_FLAG_RULES);
    let linear_updated = apply_linear_rules(config, payload, &OTHER_LINEAR_RULES);
    let mut updated = flags_updated && linear_updated;
    if let Some(value) = payload.get(5) {
        updated &= config.set_raw_u8(S::CLICK_CURRENT_FIELD.raw_field(), *value);
    }

    if updated && (80..=120).contains(tilt_constant) {
        updated = apply_linear_rules(config, payload, &[TILTBACK_CONSTANT_ANGLE_RULE]);
        updated &= apply_u16_rules(config, payload, &TILTBACK_CONSTANT_ERPM_RULES);
        updated &= apply_linear_rules(config, payload, &[TILTBACK_VARIABLE_RATE_RULE]);
        let maximum = (*variable_max).min(200);
        let maximum_raw = if maximum > 100 {
            raw_i16(i32::from(maximum.saturating_sub(100)), -10, 0)
        } else {
            raw_i16(i32::from(maximum), 10, 0)
        };
        updated &= maximum_raw
            .is_some_and(|raw| config.set_raw_i16(C::TILTBACK_VARIABLE_MAX_FIELD.raw_field(), raw));
        updated &= apply_u16_rules(config, payload, &TILTBACK_VARIABLE_ERPM_RULES);
        if *nose_speed != 0 {
            updated &= raw_i16(i32::from(*nose_speed), 10, 0).is_some_and(|raw| {
                config.set_raw_i16(C::NOSE_ANGLING_SPEED_FIELD.raw_field(), raw)
            });
        }
    }

    if updated && let [input, _input_speed, ..] = optional_input {
        let remote_type = *input & 0x03;
        if remote_type <= 2 {
            updated = config.set_raw_u8(C::INPUT_TILT_REMOTE_TYPE_FIELD.raw_field(), remote_type);
            if remote_type != 0 {
                updated &= raw_i16(Extract::High6Bits.read(*input), 100, 0).is_some_and(|raw| {
                    config.set_raw_i16(C::INPUT_TILT_ANGLE_LIMIT_FIELD.raw_field(), raw)
                });
            }
        }
    }
    if let Some(flags) = optional_input.get(2).copied() {
        let flags_updated = apply_flag_rules(config, &[flags], &OTHER_OPTIONAL_FLAG_RULES);
        let parking_updated =
            config.set_raw_u8(M::PARKING_BRAKE_MODE_FIELD.raw_field(), (flags >> 2) & 0x03);
        updated = updated && flags_updated && parking_updated;
    }
    updated
}

fn edit_booster_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [_, _, _, _] = payload else {
        return false;
    };

    // C map: `cmd_booster` splits four bytes into low/high nibbles at
    // `third_party/float-out-boy/src/main.c:1448-1481`; current values use their low nibble.
    let updated = apply_linear_rules(config, payload, &BOOSTER_LINEAR_RULES);
    let current_updated = apply_zero_linear_rules(config, payload, &BOOSTER_ZERO_LINEAR_RULES);
    updated && current_updated
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn prepare_tune_config(
        config: &mut [u8; FLOAT_OUT_BOY_CONFIG_LEN],
        command: FloatOutBoyAppDataCommand,
        payload: &[u8],
    ) -> Option<PreparedTuneCommit> {
        if command == FloatOutBoyAppDataCommand::TuneDefaults {
            reset_tune_defaults(config);
            return Some(PreparedTuneCommit::Defaults);
        }

        let mut editor = FloatOutBoyConfigEditor::from_bytes(config);
        match command {
            FloatOutBoyAppDataCommand::RuntimeTune => {
                (edit_primary_runtime_tune(&mut editor, payload)
                    && edit_torque_runtime_tune(&mut editor, payload)
                    && edit_brake_runtime_tune(&mut editor, payload)
                    && edit_extended_runtime_tune(&mut editor, payload))
                .then_some(PreparedTuneCommit::Runtime {
                    brake_tune: payload.get(16).is_some(),
                })
            }
            FloatOutBoyAppDataCommand::TuneTilt => {
                edit_tilt_tune(&mut editor, payload).then_some(PreparedTuneCommit::Tilt)
            }
            FloatOutBoyAppDataCommand::TuneOther => {
                edit_other_tune(&mut editor, payload).then_some(PreparedTuneCommit::Other)
            }
            FloatOutBoyAppDataCommand::Booster => {
                edit_booster_tune(&mut editor, payload).then_some(PreparedTuneCommit::Booster)
            }
            _ => None,
        }
    }

    pub(in crate::package) fn commit_prepared_tune(
        &mut self,
        config: &[u8; FLOAT_OUT_BOY_CONFIG_LEN],
        commit: PreparedTuneCommit,
        now: TimestampTicks,
    ) {
        self.serialized_config.copy_from_bytes(config);
        if matches!(commit, PreparedTuneCommit::Runtime { brake_tune: true }) {
            self.alert_beeper(FloatOutBoyBeeperAlert::Long(1));
        }
        self.reconfigure_active_config();
        match commit {
            PreparedTuneCommit::Defaults
            | PreparedTuneCommit::Runtime { .. }
            | PreparedTuneCommit::Other => self.refresh_idle_epoch(now),
            PreparedTuneCommit::Tilt => self.alert_beeper(FloatOutBoyBeeperAlert::Short(3)),
            PreparedTuneCommit::Booster => self.alert_beeper(FloatOutBoyBeeperAlert::Short(1)),
        }
    }
}

#[cfg(test)]
mod tests;
