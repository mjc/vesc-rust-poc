use crate::config::FloatOutBoyConfigImage;
use crate::protocol::FloatOutBoyWheelSlipState;
use vescpkg_rs::prelude::{Angle, Rpm, VescSeconds};

fn clamp<T: PartialOrd>(value: T, min: T, max: T) -> T {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

fn nose_target(config: &FloatOutBoyConfigImage, erpm: Rpm) -> Angle {
    let abs_erpm = erpm.abs();
    let variable_max = config.tiltback_variable_max();
    let variable_rate = config.tiltback_variable();
    let variable_max_erpm = variable_rate.erpm_for_max_angle(variable_max);
    let variable_erpm = clamp(
        abs_erpm - config.tiltback_variable_erpm().rpm(),
        Rpm::ZERO,
        variable_max_erpm,
    );
    let mut target = variable_rate.angle_for_erpm(variable_erpm, variable_max) * erpm.signum();
    if abs_erpm > config.tiltback_constant_erpm().rpm() {
        target += config.tiltback_constant() * erpm.signum();
    }
    target
}

/// Speed-dependent nose angle, held during wheel slip.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct NoseAngling {
    nose: Angle,
}

impl NoseAngling {
    pub(super) fn advance(
        &mut self,
        config: &FloatOutBoyConfigImage,
        erpm: Rpm,
        wheelslip: FloatOutBoyWheelSlipState,
        elapsed: VescSeconds,
    ) -> Angle {
        if wheelslip == FloatOutBoyWheelSlipState::Detected {
            return self.nose;
        }
        self.nose = vescpkg_rs::slew_toward(
            self.nose,
            nose_target(config, erpm),
            vescpkg_rs::angle_step(config.nose_angling_speed(), elapsed),
        );
        self.nose
    }

    pub(super) const fn reset(&mut self) {
        self.nose = Angle::ZERO;
    }
}

#[cfg(test)]
mod tests;
