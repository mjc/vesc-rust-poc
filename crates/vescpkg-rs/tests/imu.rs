#![cfg(feature = "test-support")]
#![allow(clippy::float_cmp)]
//! Integration coverage for typed firmware IMU vectors.

use vescpkg_rs::{
    Angle, ImuCalibrationError, ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX,
    ImuQuaternionY, ImuQuaternionZ, test_support::FirmwareTest,
};

#[test]
fn firmware_imu_exposes_vectors_and_derotated_samples() {
    let firmware = FirmwareTest::new();
    let imu = firmware.imu();
    assert!(!imu.is_ready());
    firmware.set_imu_ready(true);
    assert!(imu.is_ready());
    imu.set_yaw(Angle::from_radians(0.5));
    assert!((imu.yaw().as_radians() - 0.5).abs() < 1.0e-6);
    imu.set_yaw(Angle::from_radians(f32::NAN));
    imu.set_yaw(Angle::from_radians(f32::INFINITY));
    assert!((imu.yaw().as_radians() - 0.5).abs() < 1.0e-6);
    firmware.set_imu_attitude(
        Angle::from_radians(0.1),
        Angle::from_radians(-0.2),
        Angle::from_radians(0.3),
    );
    let rpy = imu.rpy();
    assert!((rpy.roll().as_radians() - 0.1).abs() < 1.0e-6);
    assert!((rpy.pitch().as_radians() + 0.2).abs() < 1.0e-6);
    assert!((rpy.yaw().as_radians() - 0.3).abs() < 1.0e-6);

    let first_orientation = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
        ImuQuaternionW::new(0.9),
        ImuQuaternionX::new(0.1),
        ImuQuaternionY::new(0.2),
        ImuQuaternionZ::new(0.3),
    ));
    firmware.set_imu_orientation(first_orientation);
    assert_eq!(imu.orientation(), first_orientation);
    firmware.set_imu_orientation(ImuOrientation::from_quaternion(
        ImuQuaternion::from_components(
            ImuQuaternionW::new(0.8),
            ImuQuaternionX::new(0.4),
            ImuQuaternionY::new(0.5),
            ImuQuaternionZ::new(0.6),
        ),
    ));
    assert_eq!(first_orientation.quaternion().w(), ImuQuaternionW::new(0.9));
    assert_ne!(imu.orientation(), first_orientation);

    let calibration = imu
        .calibrate(Angle::from_degrees(90.0))
        .expect("calibration snapshot");
    assert_eq!(calibration.roll().as_degrees(), 1.0);
    assert_eq!(calibration.pitch().as_degrees(), 2.0);
    assert_eq!(calibration.yaw().as_degrees(), 3.0);
    assert_eq!(
        calibration.acceleration_offset().map_axes(|x, y, z| [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]),
        [4.0, 5.0, 6.0]
    );
    assert_eq!(
        calibration.angular_rate_offset().map_axes(|x, y, z| [
            x.angular_velocity().as_degrees_per_second(),
            y.angular_velocity().as_degrees_per_second(),
            z.angular_velocity().as_degrees_per_second(),
        ]),
        [7.0, 8.0, 9.0]
    );
    assert_eq!(
        imu.acceleration().map_axes(|x, y, z| [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]),
        [1.0, 2.0, 3.0]
    );
    assert_eq!(
        imu.magnetic_field().map_axes(|x, y, z| [
            x.magnetic_flux_density().as_microteslas(),
            y.magnetic_flux_density().as_microteslas(),
            z.magnetic_flux_density().as_microteslas(),
        ]),
        [10.0, 20.0, 30.0]
    );
    assert_eq!(
        imu.derotated_acceleration().map_axes(|x, y, z| [
            x.acceleration().as_g(),
            y.acceleration().as_g(),
            z.acceleration().as_g(),
        ]),
        [4.0, 5.0, 6.0]
    );
    assert_eq!(
        imu.derotate_acceleration(imu.acceleration())
            .map_axes(|x, y, z| [
                x.acceleration().as_g(),
                y.acceleration().as_g(),
                z.acceleration().as_g(),
            ]),
        [4.0, 5.0, 6.0]
    );
    assert_eq!(
        imu.derotated_angular_rate().map_axes(|x, y, z| [
            x.angular_velocity().as_degrees_per_second(),
            y.angular_velocity().as_degrees_per_second(),
            z.angular_velocity().as_degrees_per_second(),
        ]),
        [7.0, 8.0, 9.0]
    );
}

#[test]
fn firmware_imu_rejects_non_finite_calibration_output() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_calibration_valid(false);

    assert_eq!(
        firmware.imu().calibrate(Angle::from_degrees(90.0)),
        Err(ImuCalibrationError::InvalidResult)
    );
}

#[test]
fn firmware_imu_rejects_non_finite_calibration_yaw() {
    assert_eq!(
        FirmwareTest::new()
            .imu()
            .calibrate(Angle::from_degrees(f32::NAN)),
        Err(ImuCalibrationError::InvalidYaw)
    );
}
