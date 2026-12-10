use super::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F,
};
use vescpkg_rs::CustomConfigRawField;

const HANDTEST_RAW_OVERRIDES: [(CustomConfigRawField<2>, i16); 5] = [
    (B::KI_FIELD.raw_field(), 0),
    (C::TILTBACK_CONSTANT_ANGLE_FIELD.raw_field(), 0),
    (C::TILTBACK_VARIABLE_RATE_FIELD.raw_field(), 0),
    (F::DELAY_PITCH_FIELD.raw_field(), 50),
    (F::DELAY_ROLL_FIELD.raw_field(), 50),
];

impl FloatOutBoyConfigEditor<'_> {
    pub(crate) fn apply_handtest_safety_overrides(&mut self) {
        // C map: HANDTEST temporarily clears these tune fields at
        // `third_party/float-out-boy/src/main.c:1431-1444`; the serialized offsets
        // follow `third_party/float-out-boy/src/conf/settings.xml:3943-3981`.
        for (field, raw) in HANDTEST_RAW_OVERRIDES {
            let _ = self.set_raw_i16(field, raw);
        }
    }
}
