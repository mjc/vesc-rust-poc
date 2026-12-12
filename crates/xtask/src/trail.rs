#![expect(
    dead_code,
    reason = "Shared firmware trail modules expose helpers consumed by other example subsystems."
)]

#[path = "../../../examples/float-out-boy/src/trail/math.rs"]
pub mod math;
pub use math::{all_finite, lpf_alpha, lpf_step, project_forward_horizontal, smoothstep_window};
pub mod physics {
    pub use super::math::{
        BoardSpeed, BodyAccelG, BodyLeverArmM, GRAVITY_M_S2, TravelDirection, Unitless,
        WorldAccelMps2, WorldFrame,
    };
    pub use vescpkg_rs::{BodyGyroRadS, Vec3};
}
pub mod experiments_imu {
    pub use super::math::LatchedLandingInterval;
}
pub mod checkpoint;
#[path = "../../../examples/float-out-boy/src/trail/contact.rs"]
pub mod contact;
#[path = "../../../examples/float-out-boy/src/trail/landing.rs"]
pub mod landing;
pub use float_out_boy_protocol::trail::WheelRadius;
pub use math::ImuOrientationSource;
pub use vescpkg_rs::prelude::{
    Acceleration, AccelerationG, PropulsionGain, Ratio, Speed, VescSeconds,
};
pub use vescpkg_rs::{DirectionalMotorCurrent, VehicleSpeed};
