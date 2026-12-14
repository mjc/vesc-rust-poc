use super::{FloatOutBoyAppDataCommand, FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor,
    FloatOutBoyConfigImage as C, FloatOutBoyFaultConfig as F, FloatOutBoyFilterConfig as H,
    FloatOutBoyMotorControlConfig as M, FloatOutBoyStartupConfig as S, reset_tune_defaults,
};
#[cfg(test)]
use vescpkg_rs::prelude::{Angle, Current, MotorCurrent, PidScale, WireByte};
use vescpkg_rs::{CustomConfigRawField, TimestampTicks};

#[cfg(test)]
fn tune_angle_from(value: WireByte, base: Angle) -> Angle {
    base + Angle::from_degrees(f32::from(value.as_u8()))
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
    PercentByte,
    Low2Bits,
    AtrFilterOnBits,
    TurnStartErpmBits,
    High6Bits,
    AtrFilterOffBits,
    TiltConstSub100,
}

impl Extract {
    fn read(self, byte: u8) -> i16 {
        match self {
            Self::LowNibble => i16::from(byte & 0x0f),
            Self::HighNibble => i16::from(byte >> 4),
            Self::Byte => i16::from(byte),
            Self::PercentByte => i16::from(byte.min(100)),
            Self::Low2Bits => i16::from(byte & 0x03),
            Self::AtrFilterOnBits => i16::from((byte >> 4) & 0x03),
            Self::TurnStartErpmBits => i16::from((byte & 0x0f) >> 2),
            Self::High6Bits => i16::from(byte >> 2),
            Self::AtrFilterOffBits => i16::from(byte >> 6),
            Self::TiltConstSub100 => i16::from(byte).saturating_sub(100),
        }
    }
}

const ZERO_PASSTHROUGH_FLAG: u8 = 0x80;

#[derive(Clone, Copy)]
struct LinearRule {
    field: CustomConfigRawField<2>,
    payload_idx: u8,
    extract: Extract,
    mul_tens: u8,
    add_tens: u8,
}

impl LinearRule {
    const fn new(
        field: CustomConfigRawField<2>,
        payload_idx: u8,
        extract: Extract,
        mul: u16,
        add: u16,
    ) -> Self {
        assert!(mul.is_multiple_of(10) && mul / 10 <= 255);
        assert!(add.is_multiple_of(10) && add / 10 <= 255);
        let [mul_tens, ..] = (mul / 10).to_le_bytes();
        let [add_tens, ..] = (add / 10).to_le_bytes();
        Self {
            field,
            payload_idx,
            extract,
            mul_tens,
            add_tens,
        }
    }
}

#[derive(Clone, Copy)]
struct FlagRule {
    field: CustomConfigRawField<1>,
    payload_idx: u8,
    mask: u8,
}

fn set_linear_i16(
    config: &mut FloatOutBoyConfigEditor<'_>,
    field: CustomConfigRawField<2>,
    value: i16,
    mul: i16,
    add: i16,
) {
    let _ = config.set_raw_i16(field, value.saturating_mul(mul).saturating_add(add));
}

const PRIMARY_LINEAR_RULES: [LinearRule; 17] = [
    LinearRule::new(B::KP_FIELD.raw_field(), 0, Extract::LowNibble, 10, 150),
    LinearRule::new(B::KP2_FIELD.raw_field(), 0, Extract::HighNibble, 10, 0),
    LinearRule::new(
        B::BOOSTER_ANGLE_FIELD.raw_field(),
        2,
        Extract::LowNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::BOOSTER_RAMP_FIELD.raw_field(),
        2,
        Extract::HighNibble,
        100,
        200,
    ),
    LinearRule::new(
        B::TURN_TILT_STRENGTH_FIELD.raw_field(),
        3,
        Extract::HighNibble,
        100,
        0,
    ),
    LinearRule::new(
        B::TURN_TILT_ANGLE_LIMIT_FIELD.raw_field(),
        4,
        Extract::Low2Bits,
        100,
        200,
    ),
    LinearRule::new(
        B::ATR_ANGLE_LIMIT_FIELD.raw_field(),
        7,
        Extract::LowNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::ATR_TRANSITION_BOOST_FIELD.raw_field(),
        8,
        Extract::HighNibble,
        200,
        1_000,
    ),
    LinearRule::new(
        B::ATR_AMPS_ACCEL_RATIO_FIELD.raw_field(),
        9,
        Extract::LowNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::ATR_AMPS_DECEL_RATIO_FIELD.raw_field(),
        9,
        Extract::HighNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::BRAKE_TILT_STRENGTH_FIELD.raw_field(),
        10,
        Extract::LowNibble,
        100,
        0,
    ),
    LinearRule::new(
        B::BRAKE_TILT_LINGERING_FIELD.raw_field(),
        10,
        Extract::HighNibble,
        1_000,
        0,
    ),
    LinearRule::new(
        B::TURN_TILT_START_ERPM_FIELD.raw_field(),
        4,
        Extract::TurnStartErpmBits,
        500,
        1_000,
    ),
    LinearRule::new(
        B::KI_LIMIT_FIELD.raw_field(),
        1 | ZERO_PASSTHROUGH_FLAG,
        Extract::HighNibble,
        10,
        190,
    ),
    LinearRule::new(
        B::BOOSTER_CURRENT_FIELD.raw_field(),
        3 | ZERO_PASSTHROUGH_FLAG,
        Extract::LowNibble,
        200,
        800,
    ),
    LinearRule::new(
        B::ATR_STRENGTH_UP_FIELD.raw_field(),
        5 | ZERO_PASSTHROUGH_FLAG,
        Extract::LowNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::ATR_STRENGTH_DOWN_FIELD.raw_field(),
        5 | ZERO_PASSTHROUGH_FLAG,
        Extract::HighNibble,
        100,
        500,
    ),
];

const ATR_SPEED_LIMIT_RULES: [LinearRule; 2] = [
    LinearRule::new(
        B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
        7,
        Extract::AtrFilterOnBits,
        100,
        300,
    ),
    LinearRule::new(
        B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        7,
        Extract::AtrFilterOffBits,
        100,
        200,
    ),
];

const TORQUE_LINEAR_RULES: [LinearRule; 7] = [
    LinearRule::new(
        B::ATR_THRESHOLD_UP_FIELD.raw_field(),
        12,
        Extract::LowNibble,
        50,
        0,
    ),
    LinearRule::new(
        B::ATR_THRESHOLD_DOWN_FIELD.raw_field(),
        12,
        Extract::HighNibble,
        50,
        0,
    ),
    LinearRule::new(
        B::TORQUE_TILT_ANGLE_LIMIT_FIELD.raw_field(),
        14,
        Extract::LowNibble,
        50,
        0,
    ),
    LinearRule::new(
        B::TORQUE_TILT_START_CURRENT_FIELD.raw_field(),
        14,
        Extract::HighNibble,
        100,
        1_500,
    ),
    LinearRule::new(
        B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        15,
        Extract::HighNibble,
        100,
        300,
    ),
    LinearRule::new(
        B::TORQUE_TILT_STRENGTH_FIELD.raw_field(),
        13,
        Extract::LowNibble,
        30,
        0,
    ),
    LinearRule::new(
        B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(),
        13,
        Extract::HighNibble,
        30,
        0,
    ),
];

const BRAKE_LINEAR_RULES: [LinearRule; 2] = [
    LinearRule::new(
        B::KP_BRAKE_FIELD.raw_field(),
        16,
        Extract::LowNibble,
        10,
        10,
    ),
    LinearRule::new(
        B::KP2_BRAKE_FIELD.raw_field(),
        16,
        Extract::HighNibble,
        10,
        0,
    ),
];

const TILT_LINEAR_RULES: [LinearRule; 3] = [
    LinearRule::new(
        C::DUTY_PUSHBACK_THRESHOLD_FIELD.raw_field(),
        2,
        Extract::PercentByte,
        10,
        0,
    ),
    LinearRule::new(
        C::DUTY_PUSHBACK_ANGLE_FIELD.raw_field(),
        3,
        Extract::Byte,
        10,
        0,
    ),
    LinearRule::new(
        C::DUTY_PUSHBACK_SPEED_FIELD.raw_field(),
        4,
        Extract::Byte,
        10,
        0,
    ),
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
    LinearRule::new(S::SPEED_FIELD.raw_field(), 1, Extract::Byte, 100, 0),
    LinearRule::new(
        S::PITCH_TOLERANCE_FIELD.raw_field(),
        2,
        Extract::Byte,
        10,
        0,
    ),
    LinearRule::new(
        S::ROLL_TOLERANCE_FIELD.raw_field(),
        3,
        Extract::Byte,
        100,
        0,
    ),
    LinearRule::new(M::BRAKE_CURRENT_FIELD.raw_field(), 4, Extract::Byte, 50, 0),
];

const OTHER_TILTBACK_RULES: [LinearRule; 4] = [
    LinearRule::new(
        C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(),
        6,
        Extract::TiltConstSub100,
        500,
        0,
    ),
    LinearRule::new(
        C::TILTBACK_CONSTANT_ERPM_FIELD.raw_field(),
        8,
        Extract::Byte,
        100,
        0,
    ),
    LinearRule::new(
        C::TILTBACK_VARIABLE_RATE_FIELD.raw_field(),
        9,
        Extract::Byte,
        10,
        0,
    ),
    LinearRule::new(
        C::TILTBACK_VARIABLE_ERPM_FIELD.raw_field(),
        11,
        Extract::Byte,
        100,
        0,
    ),
];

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

const BOOSTER_LINEAR_RULES: [LinearRule; 6] = [
    LinearRule::new(
        B::BOOSTER_ANGLE_FIELD.raw_field(),
        0,
        Extract::LowNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::BOOSTER_RAMP_FIELD.raw_field(),
        0,
        Extract::HighNibble,
        100,
        200,
    ),
    LinearRule::new(
        B::BRAKE_BOOSTER_ANGLE_FIELD.raw_field(),
        2,
        Extract::LowNibble,
        100,
        500,
    ),
    LinearRule::new(
        B::BRAKE_BOOSTER_RAMP_FIELD.raw_field(),
        2,
        Extract::HighNibble,
        100,
        200,
    ),
    LinearRule::new(
        B::BOOSTER_CURRENT_FIELD.raw_field(),
        1 | ZERO_PASSTHROUGH_FLAG,
        Extract::LowNibble,
        200,
        800,
    ),
    LinearRule::new(
        B::BRAKE_BOOSTER_CURRENT_FIELD.raw_field(),
        3 | ZERO_PASSTHROUGH_FLAG,
        Extract::LowNibble,
        200,
        800,
    ),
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

const FULL_RES_RUNTIME_TUNE_OFFSET: usize = 26;
const FULL_RES_RUNTIME_TUNE_FIELD_COUNT: usize = 34;
const FULL_RES_RUNTIME_TUNE_LEN: usize =
    FULL_RES_RUNTIME_TUNE_OFFSET + FULL_RES_RUNTIME_TUNE_FIELD_COUNT * 2;

#[derive(Clone, Copy)]
struct FullResRange<T> {
    min: T,
    max: T,
}

impl<T: Copy + PartialOrd> FullResRange<T> {
    const fn new(min: T, max: T) -> Self {
        Self { min, max }
    }

    fn clamp(self, value: T) -> T {
        if value < self.min {
            self.min
        } else if value > self.max {
            self.max
        } else {
            value
        }
    }

    #[cfg(test)]
    fn handle(self, value: T, policy: RangeHandling) -> Option<T> {
        match policy {
            RangeHandling::Clamp => Some(self.clamp(value)),
            RangeHandling::Reject => {
                if value < self.min || value > self.max {
                    None
                } else {
                    Some(value)
                }
            }
        }
    }
}

#[cfg(test)]
#[derive(Clone, Copy)]
enum RangeHandling {
    Clamp,
    Reject,
}

#[derive(Clone, Copy)]
enum FullResRule {
    I16 {
        field: CustomConfigRawField<2>,
        range: FullResRange<i16>,
    },
    U16 {
        field: CustomConfigRawField<2>,
        range: FullResRange<u16>,
    },
    U8FromU16 {
        field: CustomConfigRawField<1>,
        range: FullResRange<u16>,
    },
}

impl FullResRule {
    const fn i16(field: CustomConfigRawField<2>, min: i16, max: i16) -> Self {
        assert!(min <= max);
        Self::I16 {
            field,
            range: FullResRange::new(min, max),
        }
    }

    const fn u16(field: CustomConfigRawField<2>, min: u16, max: u16) -> Self {
        assert!(min <= max);
        Self::U16 {
            field,
            range: FullResRange::new(min, max),
        }
    }

    const fn u8_from_u16(field: CustomConfigRawField<1>, min: u8, max: u8) -> Self {
        assert!(min <= max);
        Self::U8FromU16 {
            field,
            range: FullResRange::new(u16::from_le_bytes([min, 0]), u16::from_le_bytes([max, 0])),
        }
    }

    fn apply(self, config: &mut FloatOutBoyConfigEditor<'_>, raw: [u8; 2]) {
        match self {
            Self::I16 { field, range } => {
                let _ = config.set_raw_i16(field, range.clamp(i16::from_be_bytes(raw)));
            }
            Self::U16 { field, range } => {
                let _ = config.set_raw_u16(field, range.clamp(u16::from_be_bytes(raw)));
            }
            Self::U8FromU16 { field, range } => {
                if let Ok(byte) = u8::try_from(range.clamp(u16::from_be_bytes(raw))) {
                    let _ = config.set_raw_u8(field, byte);
                }
            }
        }
    }
}

const FULL_RES_RUNTIME_RULES: [FullResRule; FULL_RES_RUNTIME_TUNE_FIELD_COUNT] = [
    FullResRule::i16(B::KP_FIELD.raw_field(), 0, 600),
    FullResRule::i16(B::KP2_FIELD.raw_field(), 0, 300),
    FullResRule::i16(B::KI_FIELD.raw_field(), 0, 30_000),
    FullResRule::i16(B::KI_LIMIT_FIELD.raw_field(), 0, 5_000),
    FullResRule::i16(H::MAHONY_KP_FIELD.raw_field(), 2_000, 30_000),
    FullResRule::i16(H::MAHONY_KP_ROLL_FIELD.raw_field(), 0, 30_000),
    FullResRule::i16(B::KP_BRAKE_FIELD.raw_field(), 20, 300),
    FullResRule::i16(B::KP2_BRAKE_FIELD.raw_field(), 0, 300),
    FullResRule::i16(B::TORQUE_TILT_STRENGTH_FIELD.raw_field(), 0, 1_000),
    FullResRule::i16(B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(), 0, 1_000),
    FullResRule::i16(B::TORQUE_TILT_START_CURRENT_FIELD.raw_field(), 0, 10_000),
    FullResRule::i16(B::TORQUE_TILT_ANGLE_LIMIT_FIELD.raw_field(), 0, 3_000),
    FullResRule::i16(
        B::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
        0,
        10_000,
    ),
    FullResRule::i16(
        B::TORQUE_TILT_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
        0,
        10_000,
    ),
    FullResRule::i16(B::TURN_TILT_STRENGTH_FIELD.raw_field(), -3_000, 3_000),
    FullResRule::i16(B::TURN_TILT_ANGLE_LIMIT_FIELD.raw_field(), 0, 3_000),
    FullResRule::u16(B::TURN_TILT_START_ERPM_FIELD.raw_field(), 100, 10_000),
    FullResRule::u16(B::TURN_TILT_ERPM_BOOST_RAW_FIELD.raw_field(), 0, 10_000),
    FullResRule::u16(
        B::TURN_TILT_START_ERPM_BOOST_END_FIELD.raw_field(),
        100,
        50_000,
    ),
    FullResRule::u8_from_u16(B::TURN_TILT_YAW_AGGREGATE_FIELD.raw_field(), 50, 180),
    FullResRule::i16(B::TURN_TILT_START_ANGLE_FIELD.raw_field(), 0, 4_500),
    FullResRule::i16(B::ATR_STRENGTH_UP_FIELD.raw_field(), 0, 3_500),
    FullResRule::i16(B::ATR_STRENGTH_DOWN_FIELD.raw_field(), 0, 3_500),
    FullResRule::i16(B::ATR_THRESHOLD_UP_FIELD.raw_field(), 0, 500),
    FullResRule::i16(B::ATR_THRESHOLD_DOWN_FIELD.raw_field(), 0, 500),
    FullResRule::i16(B::ATR_SPEED_BOOST_FIELD.raw_field(), -10_000, 10_000),
    FullResRule::i16(B::ATR_ANGLE_LIMIT_FIELD.raw_field(), 0, 3_000),
    FullResRule::i16(B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(), 0, 10_000),
    FullResRule::i16(B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(), 0, 10_000),
    FullResRule::i16(B::ATR_TRANSITION_BOOST_FIELD.raw_field(), 1_000, 4_000),
    FullResRule::i16(B::ATR_AMPS_ACCEL_RATIO_FIELD.raw_field(), 500, 3_000),
    FullResRule::i16(B::ATR_AMPS_DECEL_RATIO_FIELD.raw_field(), 400, 3_000),
    FullResRule::i16(B::BRAKE_TILT_STRENGTH_FIELD.raw_field(), 0, 2_000),
    FullResRule::i16(B::BRAKE_TILT_LINGERING_FIELD.raw_field(), 1_000, 5_000),
];

fn apply_linear_rules(
    config: &mut FloatOutBoyConfigEditor<'_>,
    payload: &[u8],
    rules: &[LinearRule],
) {
    for rule in rules {
        let zero_passthrough = rule.payload_idx & ZERO_PASSTHROUGH_FLAG != 0;
        let idx = usize::from(rule.payload_idx & !ZERO_PASSTHROUGH_FLAG);
        if let Some(byte) = payload.get(idx) {
            let value = rule.extract.read(*byte);
            let raw = if zero_passthrough && value == 0 {
                0
            } else {
                value
                    .saturating_mul(i16::from(rule.mul_tens))
                    .saturating_add(i16::from(rule.add_tens))
                    .saturating_mul(10)
            };
            let _ = config.set_raw_i16(rule.field, raw);
        }
    }
}

fn apply_flag_rules(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8], rules: &[FlagRule]) {
    for rule in rules {
        if let Some(byte) = payload.get(usize::from(rule.payload_idx)) {
            let _ = config.set_raw_u8(rule.field, u8::from(byte & rule.mask != 0));
        }
    }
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
fn edit_primary_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    if payload.len() < 12 {
        return;
    }
    apply_linear_rules(config, payload, &PRIMARY_LINEAR_RULES);
    if let Some(byte) = payload.get(4) {
        set_linear_i16(
            config,
            H::MAHONY_KP_FIELD.raw_field(),
            i16::from(*byte >> 4),
            1_000,
            15_000,
        );
    }
    if let Some(integral) = payload.get(1) {
        let n = i16::from(integral & 0x0f);
        let raw = match n {
            0 => 0,
            1 => 500,
            _ => n.saturating_sub(1).saturating_mul(1_000),
        };
        let _ = config.set_raw_i16(B::KI_FIELD.raw_field(), raw);
    }
    if let Some(speed) = payload.get(6) {
        let amount = i16::from(speed >> 4);
        let multiplier = if speed & 0x0f == 0 { 500 } else { -500 };
        set_linear_i16(
            config,
            B::ATR_SPEED_BOOST_FIELD.raw_field(),
            amount,
            multiplier,
            0,
        );
    }
    if let Some(speed_byte) = payload.get(7)
        && speed_byte >> 4 != 0
    {
        apply_linear_rules(config, payload, &ATR_SPEED_LIMIT_RULES);
    }
}

fn edit_torque_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some([_, _, _, on_off]) = payload.get(12..16) else {
        return;
    };
    apply_linear_rules(config, payload, &TORQUE_LINEAR_RULES);
    let (mul, add) = if payload.len() >= 19 {
        (100, 300)
    } else {
        (50, 0)
    };
    set_linear_i16(
        config,
        B::TORQUE_TILT_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
        i16::from(on_off & 0x0f),
        mul,
        add,
    );
}

fn edit_extended_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some([orientation, atr_speeds]) = payload.get(17..19) else {
        return;
    };
    let roll_gain = orientation & 0x0f;
    if roll_gain > 0 {
        set_linear_i16(
            config,
            H::MAHONY_KP_ROLL_FIELD.raw_field(),
            i16::from(roll_gain),
            1_000,
            10_000,
        );
    }
    let turn_start_angle = orientation >> 4;
    if turn_start_angle > 0 {
        set_linear_i16(
            config,
            B::TURN_TILT_START_ANGLE_FIELD.raw_field(),
            i16::from(turn_start_angle),
            100,
            0,
        );
    }
    let atr_on = atr_speeds & 0x0f;
    let atr_off = atr_speeds >> 4;
    if atr_on > 0 && atr_off > 0 {
        set_linear_i16(
            config,
            B::ATR_FILTER_ON_SPEED_LIMIT_FIELD.raw_field(),
            i16::from(atr_on),
            200,
            0,
        );
        set_linear_i16(
            config,
            B::ATR_FILTER_OFF_SPEED_LIMIT_FIELD.raw_field(),
            i16::from(atr_off),
            200,
            0,
        );
    }
    if let Some(smoothing) = payload.get(19..26) {
        for (raw, field) in smoothing.iter().zip(SMOOTHING_FIELDS) {
            set_linear_i16(config, field, i16::from((*raw).max(1)), 10, 0);
        }
    }
}

fn edit_brake_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    if payload.get(16).is_some() {
        apply_linear_rules(config, payload, &BRAKE_LINEAR_RULES);
    }
}

fn edit_full_res_runtime_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) {
    let Some(full_res) = payload.get(FULL_RES_RUNTIME_TUNE_OFFSET..FULL_RES_RUNTIME_TUNE_LEN)
    else {
        return;
    };
    for (rule, bytes) in FULL_RES_RUNTIME_RULES
        .into_iter()
        .zip(full_res.chunks_exact(2))
    {
        if let Ok(raw) = <[u8; 2]>::try_from(bytes) {
            rule.apply(config, raw);
        }
    }
}

fn edit_tilt_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [flags, return_speed, _, _, _, optional @ ..] = payload else {
        return false;
    };

    let _ = config.set_raw_u8(
        C::DUTY_BEEP_ENABLED_FIELD.raw_field(),
        u8::from(flags & 0x01 != 0),
    );
    apply_linear_rules(config, payload, &TILT_LINEAR_RULES);
    if *return_speed != 0 {
        set_linear_i16(
            config,
            C::TILTBACK_RETURN_SPEED_FIELD.raw_field(),
            i16::from(*return_speed),
            10,
            0,
        );
    }
    if let Some(speed_pushback) = optional.first() {
        let _ = config.set_raw_u8(
            C::SPEED_PUSHBACK_THRESHOLD_FIELD.raw_field(),
            *speed_pushback,
        );
    }
    true
}

fn edit_other_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [
        _,
        _,
        _,
        _,
        _,
        click_current,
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

    apply_flag_rules(config, payload, &OTHER_FLAG_RULES);
    apply_linear_rules(config, payload, &OTHER_LINEAR_RULES);
    let _ = config.set_raw_u8(S::CLICK_CURRENT_FIELD.raw_field(), *click_current);

    if (80..=120).contains(tilt_constant) {
        apply_linear_rules(config, payload, &OTHER_TILTBACK_RULES);
        let maximum = (*variable_max).min(200);
        let (max_value, max_mul) = if maximum > 100 {
            (i16::from(maximum.saturating_sub(100)), -10)
        } else {
            (i16::from(maximum), 10)
        };
        set_linear_i16(
            config,
            C::TILTBACK_VARIABLE_MAX_FIELD.raw_field(),
            max_value,
            max_mul,
            0,
        );
        if *nose_speed != 0 {
            set_linear_i16(
                config,
                C::NOSE_ANGLING_SPEED_FIELD.raw_field(),
                i16::from(*nose_speed),
                10,
                0,
            );
        }
    }

    if let [input, _input_speed, ..] = optional_input {
        let remote_type = *input & 0x03;
        if remote_type <= 2 {
            let _ = config.set_raw_u8(C::INPUT_TILT_REMOTE_TYPE_FIELD.raw_field(), remote_type);
            if remote_type != 0 {
                set_linear_i16(
                    config,
                    C::INPUT_TILT_ANGLE_LIMIT_FIELD.raw_field(),
                    Extract::High6Bits.read(*input),
                    100,
                    0,
                );
            }
        }
    }
    if let Some(flags) = optional_input.get(2).copied() {
        apply_flag_rules(config, &[flags], &OTHER_OPTIONAL_FLAG_RULES);
        let pbmode = (flags >> 2) & 0x03;
        if pbmode <= 2 {
            let _ = config.set_raw_u8(M::PARKING_BRAKE_MODE_FIELD.raw_field(), pbmode);
        }
    }
    true
}

fn edit_booster_tune(config: &mut FloatOutBoyConfigEditor<'_>, payload: &[u8]) -> bool {
    let [_, _, _, _] = payload else {
        return false;
    };

    // C map: `cmd_booster` splits four bytes into low/high nibbles at
    // `third_party/float-out-boy/src/main.c:1448-1481`; current values use their low nibble.
    apply_linear_rules(config, payload, &BOOSTER_LINEAR_RULES);
    true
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
                edit_primary_runtime_tune(&mut editor, payload);
                edit_torque_runtime_tune(&mut editor, payload);
                edit_brake_runtime_tune(&mut editor, payload);
                edit_extended_runtime_tune(&mut editor, payload);
                edit_full_res_runtime_tune(&mut editor, payload);
                Some(PreparedTuneCommit::Runtime {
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
        match commit {
            PreparedTuneCommit::Defaults
            | PreparedTuneCommit::Runtime { .. }
            | PreparedTuneCommit::Other => {
                // Refloat `reconfigure(d)` updates filters/LED parameters in place
                // without tearing down LED hardware DMA.
                self.reconfigure_tune_config();
                self.refresh_idle_epoch(now);
            }
            // Refloat `cmd_runtime_tune_tilt` and `cmd_booster` update config fields
            // directly without calling `reconfigure(d)`.
            PreparedTuneCommit::Tilt => self.alert_beeper(FloatOutBoyBeeperAlert::Short(3)),
            PreparedTuneCommit::Booster => self.alert_beeper(FloatOutBoyBeeperAlert::Short(1)),
        }
    }
}

#[cfg(test)]
mod tests;
