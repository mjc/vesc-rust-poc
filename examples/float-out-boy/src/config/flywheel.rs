use super::FloatOutBoyConfigEditor;
use super::{
    FloatOutBoyBalanceConfig as B, FloatOutBoyConfigImage as C, FloatOutBoyFaultConfig as F,
    FloatOutBoyMotorControlConfig as M, FloatOutBoyStartupConfig as S,
};
use vescpkg_rs::prelude::{
    AngleCurrentGain, AngleDegrees, AngularVelocity, RateCurrentGain, Ratio,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyFlywheelConfig {
    pub(crate) kp_raw: u8,
    pub(crate) kp2_raw: u8,
    pub(crate) duty_angle_raw: u8,
    pub(crate) duty_threshold_raw: u8,
    pub(crate) duty_speed_half_deg_s: u8,
    pub(crate) relaxed_roll: bool,
}

fn wire_or(raw: u8, scale: f32, default: f32) -> f32 {
    if raw == 0 {
        default
    } else {
        f32::from(raw) * scale
    }
}

fn raw_or(raw: u8, default: u8) -> i16 {
    i16::from(if raw == 0 { default } else { raw })
}

impl FloatOutBoyFlywheelConfig {
    pub(crate) fn kp(self) -> AngleCurrentGain {
        AngleCurrentGain::new(wire_or(self.kp_raw, 0.1, 8.0))
    }

    pub(crate) fn kp2(self) -> RateCurrentGain {
        RateCurrentGain::new(wire_or(self.kp2_raw, 0.01, 0.3))
    }

    pub(crate) fn duty_angle(self) -> AngleDegrees {
        AngleDegrees::from_degrees(wire_or(self.duty_angle_raw, 0.1, 2.0))
    }

    pub(crate) fn duty_threshold(self) -> Ratio {
        Ratio::from_ratio_const(wire_or(self.duty_threshold_raw, 0.01, 0.1))
    }

    pub(crate) fn duty_speed(self) -> AngularVelocity {
        AngularVelocity::from_degrees_per_second(f32::from(self.duty_speed_half_deg_s) * 0.5)
    }
}

impl FloatOutBoyConfigEditor<'_> {
    pub(crate) fn apply_flywheel_overrides(&mut self, config: FloatOutBoyFlywheelConfig) -> bool {
        let duty_speed_raw = i16::from(config.duty_speed_half_deg_s).saturating_mul(50);
        let raw_i16_writes = [
            (S::PITCH_TOLERANCE_FIELD.raw_field(), 20),
            (S::ROLL_TOLERANCE_FIELD.raw_field(), 2_500),
            (B::KP_FIELD.raw_field(), raw_or(config.kp_raw, 80)),
            (B::KP2_FIELD.raw_field(), raw_or(config.kp2_raw, 30)),
            (
                C::DUTY_PUSHBACK_ANGLE_FIELD.raw_field(),
                raw_or(config.duty_angle_raw, 20).saturating_mul(10),
            ),
            (
                C::DUTY_PUSHBACK_THRESHOLD_FIELD.raw_field(),
                raw_or(config.duty_threshold_raw.min(100), 10).saturating_mul(10),
            ),
            (C::DUTY_PUSHBACK_SPEED_FIELD.raw_field(), duty_speed_raw),
            (C::TILTBACK_RETURN_SPEED_FIELD.raw_field(), duty_speed_raw),
            (M::BRAKE_CURRENT_FIELD.raw_field(), 0),
            (C::TILTBACK_VARIABLE_MAX_FIELD.raw_field(), 0),
        ];
        let raw_u8_writes = [
            (F::PITCH_FIELD.raw_field(), 6),
            (
                F::ROLL_FIELD.raw_field(),
                if config.relaxed_roll { 90 } else { 35 },
            ),
            (F::DARKRIDE_FIELD.raw_field(), 0),
            (F::REVERSESTOP_FIELD.raw_field(), 0),
        ];
        let mut updated = self.apply_handtest_safety_overrides();
        for (field, raw) in raw_i16_writes {
            updated &= self.set_raw_i16(field, raw);
        }
        for (field, raw) in raw_u8_writes {
            updated &= self.set_raw_u8(field, raw);
        }
        updated
    }
}
