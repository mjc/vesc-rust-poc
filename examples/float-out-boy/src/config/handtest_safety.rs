use super::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigEditor, FloatOutBoyConfigImage as C,
    FloatOutBoyFaultConfig as F,
};
use vescpkg_rs::prelude::{AngleDegrees, IntegralCurrentGain, PidScale, VescSeconds};

impl FloatOutBoyConfigEditor<'_> {
    pub(crate) fn apply_handtest_safety_overrides(&mut self) -> bool {
        // C map: HANDTEST temporarily clears these tune fields at
        // `third_party/float-out-boy/src/main.c:1431-1444`; the serialized offsets
        // follow `third_party/float-out-boy/src/conf/settings.xml:3943-3981`.
        vescpkg_rs::set_custom_config_fields!(
            self;
            B::KI_FIELD => IntegralCurrentGain::new(0.0),
            B::KP_BRAKE_FIELD => PidScale::new(1.0),
            B::KP2_BRAKE_FIELD => PidScale::new(1.0),
            B::BOOSTER_ANGLE_FIELD => AngleDegrees::from_degrees(100.0),
            B::BRAKE_BOOSTER_ANGLE_FIELD => AngleDegrees::from_degrees(100.0),
            B::TORQUE_TILT_STRENGTH_FIELD => PidScale::new(0.0),
            B::TORQUE_TILT_REGEN_STRENGTH_FIELD => PidScale::new(0.0),
            B::ATR_STRENGTH_UP_FIELD => PidScale::new(0.0),
            B::ATR_STRENGTH_DOWN_FIELD => PidScale::new(0.0),
            B::TURN_TILT_STRENGTH_FIELD => PidScale::new(0.0),
            C::TILTBACK_CONSTANT_ANGLE_FIELD => AngleDegrees::ZERO,
            C::TILTBACK_VARIABLE_RATE_FIELD => PidScale::new(0.0),
            F::DELAY_PITCH_FIELD => VescSeconds::from_seconds(0.05),
            F::DELAY_ROLL_FIELD => VescSeconds::from_seconds(0.05),
        )
    }
}
