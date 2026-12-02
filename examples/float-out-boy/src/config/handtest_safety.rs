use super::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F,
};
use vescpkg_rs::CustomConfigRawField;

const HANDTEST_RAW_OVERRIDES: [(CustomConfigRawField<2>, i16); 14] = [
    (B::KI_FIELD.raw_field(), 0),
    (B::KP_BRAKE_FIELD.raw_field(), 100),
    (B::KP2_BRAKE_FIELD.raw_field(), 100),
    (B::BOOSTER_ANGLE_FIELD.raw_field(), 10_000),
    (B::BRAKE_BOOSTER_ANGLE_FIELD.raw_field(), 10_000),
    (B::TORQUE_TILT_STRENGTH_FIELD.raw_field(), 0),
    (B::TORQUE_TILT_REGEN_STRENGTH_FIELD.raw_field(), 0),
    (B::ATR_STRENGTH_UP_FIELD.raw_field(), 0),
    (B::ATR_STRENGTH_DOWN_FIELD.raw_field(), 0),
    (B::TURN_TILT_STRENGTH_FIELD.raw_field(), 0),
    (C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(), 0),
    (C::TILTBACK_VARIABLE_RATE_FIELD.raw_field(), 0),
    (F::DELAY_PITCH_FIELD.raw_field(), 50),
    (F::DELAY_ROLL_FIELD.raw_field(), 50),
];

impl FloatOutBoyConfigEditor<'_> {
    pub(crate) fn apply_handtest_safety_overrides(&mut self) -> bool {
        // C map: HANDTEST temporarily clears these tune fields at
        // `third_party/float-out-boy/src/main.c:1431-1444`; the serialized offsets
        // follow `third_party/float-out-boy/src/conf/settings.xml:3943-3981`.
        let mut updated = true;
        for (field, raw) in HANDTEST_RAW_OVERRIDES {
            updated &= self.set_raw_i16(field, raw);
        }
        updated
    }
}
