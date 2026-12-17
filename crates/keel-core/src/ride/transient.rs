//! Host-only transient correction for a rapidly changing rolling load.

use vescpkg_rs_units::{Acceleration, Angle, Current, Speed, VescSeconds};

use super::observer::{Assistance, ContactInput, ValidatedSample};

const TRANSIENT_PROPORTIONAL_AMPS_PER_DEG: f32 = 7.0;
const EQUILIBRIUM_GAIN: f32 = 6.0;
const EQUILIBRIUM_SLEW_AMPS_PER_S: f32 = 5.0;
const MAX_EQUILIBRIUM_ASSISTANCE: Current = Current::from_amps(55.0);
const SUPPORT_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(0.45);
const VERTICAL_UNLOADING_START: Acceleration = Acceleration::from_meters_per_second_squared(6.0);
const VERTICAL_UNLOADING_FULL: Acceleration = Acceleration::from_meters_per_second_squared(8.0);
const ROLLING_START: Speed = Speed::from_meters_per_second(1.0);
const ROLLING_FULL: Speed = Speed::from_meters_per_second(3.0);
const ROLLING_TAPER: Speed = Speed::from_meters_per_second(5.0);
const ROLLING_STOP: Speed = Speed::from_meters_per_second(6.0);

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct TransientSupport {
    equilibrium_baseline: Current,
    unloading: f32,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Corrections {
    pub(super) proportional: Current,
    pub(super) equilibrium: Current,
}

impl TransientSupport {
    #[must_use]
    pub(super) const fn new() -> Self {
        Self {
            equilibrium_baseline: Current::ZERO,
            unloading: 0.0,
        }
    }

    pub(super) fn update(
        &mut self,
        sample: ValidatedSample,
        equilibrium: Current,
        slip_active: bool,
        recovery_weight: f32,
        pitch_error: Angle,
        torque_scale: f32,
    ) -> Corrections {
        let dt = sample.dt;
        let decay = (dt / SUPPORT_DECAY_TIME).clamp(0.0, 1.0);
        self.unloading *= 1.0 - decay;
        let vertical_magnitude = sample.vertical.abs();
        let vertical_unloading = ((vertical_magnitude - VERTICAL_UNLOADING_START)
            / (VERTICAL_UNLOADING_FULL - VERTICAL_UNLOADING_START))
            .clamp(0.0, 1.0);
        self.unloading =
            self.unloading
                .max(vertical_unloading)
                .max(if slip_active { 1.0 } else { 0.0 });

        let assistance = match sample.contact {
            ContactInput::Active(Assistance::Active(factor)) => factor.clamp(0.0, 1.0),
            ContactInput::Active(Assistance::Off) | ContactInput::Released => 0.0,
        };
        let rolling_speed = sample.speed.abs();
        let rolling_ramp =
            ((rolling_speed - ROLLING_START) / (ROLLING_FULL - ROLLING_START)).clamp(0.0, 1.0);
        let rolling_taper =
            ((ROLLING_STOP - rolling_speed) / (ROLLING_STOP - ROLLING_TAPER)).clamp(0.0, 1.0);
        let loaded = 1.0 - self.unloading;
        let support_confidence = loaded * loaded * loaded;
        let share = rolling_ramp
            * rolling_taper
            * support_confidence
            * assistance
            * recovery_weight.clamp(0.0, 1.0);

        let max_baseline_step = Current::from_amps(EQUILIBRIUM_SLEW_AMPS_PER_S * dt.as_seconds());
        let baseline_error = equilibrium - self.equilibrium_baseline;
        self.equilibrium_baseline += baseline_error.clamp(-max_baseline_step, max_baseline_step);
        let lagging_equilibrium = (equilibrium - self.equilibrium_baseline).clamp(
            equilibrium.min(Current::ZERO),
            equilibrium.max(Current::ZERO),
        );
        let equilibrium_assistance = Current::from_amps(
            ((EQUILIBRIUM_GAIN - 1.0) * lagging_equilibrium.as_amps()).clamp(
                -MAX_EQUILIBRIUM_ASSISTANCE.as_amps(),
                MAX_EQUILIBRIUM_ASSISTANCE.as_amps(),
            ) * share,
        );
        let proportional_assistance = Current::from_amps(
            (TRANSIENT_PROPORTIONAL_AMPS_PER_DEG
                - super::thresholds::attitude::PROPORTIONAL_AMPS_PER_DEG)
                * pitch_error.as_degrees()
                * torque_scale
                * share,
        );

        Corrections {
            proportional: proportional_assistance,
            equilibrium: equilibrium_assistance,
        }
    }
}
