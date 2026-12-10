use super::super::FloatOutBoyPackageState;
use super::ImuRuntimeSnapshot;
use super::protections::exceeds_low_voltage_sag_ratio;
use super::trail_step::online_id_roll_and_world_yaw_rate;
use vescpkg_rs::prelude::{AccelerationG, Angle, AngularVelocity, Current, Voltage};
use vescpkg_rs::{
    ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
    ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuOrientation, ImuQuaternion,
    ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ,
};

#[test]
fn low_voltage_sag_ratio_preserves_f32_division_rounding_at_threshold() {
    let current = Current::from_amps(37.705_772);
    assert!(!exceeds_low_voltage_sag_ratio(
        Voltage::from_volts(1.885_288_7),
        current
    ));
    assert!(exceeds_low_voltage_sag_ratio(
        Voltage::from_volts(1.885_289),
        current
    ));
}

#[test]
fn online_id_yaw_rate_uses_world_frame_not_body_z_when_pitched() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let half = 0.5 * 30.0_f32.to_radians();
    let pitched = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(half.cos()),
        ImuQuaternionX::new(0.0),
        ImuQuaternionY::new(half.sin()),
        ImuQuaternionZ::new(0.0),
    ));
    state.balance_filter = vescpkg_rs::AxisMahony::from_orientation(pitched);
    let imu = ImuRuntimeSnapshot {
        is_ready: true,
        pitch: Angle::from_degrees(30.0),
        roll: Angle::ZERO,
        yaw: Angle::ZERO,
        acceleration: ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::ZERO),
            ImuAccelerationY::new(AccelerationG::ZERO),
            ImuAccelerationZ::new(AccelerationG::ONE),
        ),
        angular_rate: ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(1.0)),
            ImuAngularRatePitch::new(AngularVelocity::ZERO),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
    };
    let yaw = online_id_roll_and_world_yaw_rate(&state, &imu, Angle::ZERO).1;
    assert!(
        (yaw.as_radians_per_second() + 0.5).abs() < 1.0e-5,
        "expected world yaw -0.5 rad/s from pitched roll rate, got {yaw:?}"
    );
}

#[test]
fn online_id_uses_active_aided_roll_when_shadow_ahrs_is_inactive() {
    let mut state =
        FloatOutBoyPackageState::new(crate::package::test_support::sample_all_data_payloads());
    let bank_deg = 22.5_f32;
    let half = 0.5 * bank_deg.to_radians();
    let rolled = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(half.cos()),
        ImuQuaternionX::new(half.sin()),
        ImuQuaternionY::new(0.0),
        ImuQuaternionZ::new(0.0),
    ));
    state.trail_active_ahrs_orientation = Some(
        crate::trail::KinematicsAidedOrientation::from_active_aided(rolled),
    );
    state.trail_shadow_ahrs_output.valid = false;
    let imu = ImuRuntimeSnapshot {
        is_ready: true,
        pitch: Angle::ZERO,
        roll: Angle::from_degrees(2.0),
        yaw: Angle::ZERO,
        acceleration: ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::ZERO),
            ImuAccelerationY::new(AccelerationG::ZERO),
            ImuAccelerationZ::new(AccelerationG::ONE),
        ),
        angular_rate: ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::ZERO),
            ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
    };
    let washed_out_phase_roll = Angle::from_degrees(2.0);
    let (roll, _) = online_id_roll_and_world_yaw_rate(&state, &imu, washed_out_phase_roll);
    assert!(
        (roll.as_degrees() - bank_deg).abs() < 1.0e-4,
        "expected active aided roll {bank_deg} deg, got {}",
        roll.as_degrees()
    );

    state.trail_active_ahrs_orientation = None;
    let (fallback_roll, _) = online_id_roll_and_world_yaw_rate(&state, &imu, washed_out_phase_roll);
    assert_eq!(fallback_roll, washed_out_phase_roll);
}
