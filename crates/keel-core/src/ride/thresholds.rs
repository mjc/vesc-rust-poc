//! Ride controller thresholds and physical constants.

use vescpkg_rs_units::{Acceleration, Angle, Current, Frequency, Speed, VescSeconds};

pub(super) mod sample_envelope {
    use super::{Acceleration, Current, Speed};

    pub(in crate::ride) const MAX_PITCH_RAD: f32 = 0.27;
    pub(in crate::ride) const MAX_RATE_RAD_S: f32 = 12.0;
    pub(in crate::ride) const MAX_IQ: Current = Current::from_amps(150.0);
    pub(in crate::ride) const MAX_SPEED: Speed = Speed::from_meters_per_second(40.0);
    pub(in crate::ride) const MAX_VERTICAL: Acceleration =
        Acceleration::from_meters_per_second_squared(80.0);
}

pub(super) mod rolling_gate {
    use super::{Acceleration, Speed};

    pub(in crate::ride) const START_SPEED: Speed = Speed::from_meters_per_second(0.75);
    pub(in crate::ride) const FULL_SPEED: Speed = Speed::from_meters_per_second(1.75);
    pub(in crate::ride) const MAX_SPEED_STEP_ACCEL: Acceleration =
        Acceleration::from_meters_per_second_squared(15.0);
}

pub(super) mod bank {
    use super::Angle;

    pub(in crate::ride) const VERTICAL_CONFIDENCE_START: Angle = Angle::from_degrees(10.0);
    pub(in crate::ride) const VERTICAL_CONFIDENCE_END: Angle = Angle::from_degrees(25.0);
    pub(in crate::ride) const STABILITY_RATE_START_RAD_S: f32 = 0.25;
    pub(in crate::ride) const STABILITY_RATE_END_RAD_S: f32 = 0.60;
}

pub(super) mod slip {
    use super::{Acceleration, VescSeconds};

    pub(in crate::ride) const TRIGGER_WHEEL_ACCEL: Acceleration =
        Acceleration::from_meters_per_second_squared(12.0);
    pub(in crate::ride) const CLEAR_WHEEL_ACCEL: Acceleration =
        Acceleration::from_meters_per_second_squared(6.0);
    pub(in crate::ride) const SUPPORT_LOSS_ACCEL: Acceleration =
        Acceleration::from_meters_per_second_squared(-6.0);
    pub(in crate::ride) const REACQUIRE_HOLD: VescSeconds = VescSeconds::from_seconds(0.05);
}

pub(super) mod vertical_bias {
    use super::{Acceleration, Angle, VescSeconds};

    pub(in crate::ride) const MAX_WHEEL_ACCEL: Acceleration =
        Acceleration::from_meters_per_second_squared(4.0);
    pub(in crate::ride) const MAX_VERTICAL_ACCEL: Acceleration =
        Acceleration::from_meters_per_second_squared(4.0);
    pub(in crate::ride) const MAX_ROLL: Angle = Angle::from_degrees(10.0);
    pub(in crate::ride) const MAX_ROLL_RATE_RAD_S: f32 = 0.3;
    pub(in crate::ride) const TIME_CONSTANT: VescSeconds = VescSeconds::from_seconds(3.0);
    pub(in crate::ride) const MAX_ABS: Acceleration =
        Acceleration::from_meters_per_second_squared(2.0);
}

pub(super) mod observer {
    use super::VescSeconds;

    pub(in crate::ride) const TIME_CONSTANT: VescSeconds = VescSeconds::from_seconds(0.30);
    pub(in crate::ride) const MAX_GRADE_RATE_PER_S: f32 = 2.0;
    pub(in crate::ride) const MAX_EQUIVALENT_GRADE: f32 = 0.25;
    pub(in crate::ride) const AUTHORITY_SHARE: f32 = 0.70;
    pub(in crate::ride) const LEAD_HORIZON: VescSeconds = VescSeconds::from_seconds(0.012);
    pub(in crate::ride) const MAX_LEAD_GRADE: f32 = 0.05;
}

pub(super) mod attitude {
    use super::{Current, Frequency, VescSeconds};

    pub(in crate::ride) const REFERENCE_KT_NM_PER_A: f32 = 0.6075;
    pub(in crate::ride) const CENTER_SLEW_DEG_PER_S: f32 = 30.0;
    pub(in crate::ride) const PROPORTIONAL_AMPS_PER_DEG: f32 = 20.0;
    pub(in crate::ride) const RATE_AMPS_PER_DEG_PER_S: f32 = 0.6;
    pub(in crate::ride) const RATE_SOFT_START_AMPS_PER_S: f32 = 100.0;
    pub(in crate::ride) const RATE_MAX: Current = Current::from_amps(60.0);
    // Recovery gains and blend are simulated controller tuning, not physical constants.
    pub(in crate::ride) const RECOVERY_PROPORTIONAL_SCALE: f32 = 0.25;
    pub(in crate::ride) const RECOVERY_RATE_SCALE: f32 = 2.0;
    pub(in crate::ride) const RECOVERY_BLEND: VescSeconds = VescSeconds::from_seconds(0.45);
    pub(in crate::ride) const OUTPUT_CUTOFF: Frequency = Frequency::from_hertz(25.0);
}

pub(super) mod integral {
    pub(in crate::ride) const GAIN_PER_DEG_PER_S: f32 = 0.005 * 720.0;
    pub(in crate::ride) const MAX_REFERENCE_AMPS: f32 = 30.0;
    pub(in crate::ride) const AUTHORITY_SHARE: f32 = 0.70;
}
