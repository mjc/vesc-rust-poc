use super::*;
use vescpkg_rs::test_support::{FirmwareTest, package_start_without_loader};

const GET: &[u8] = b"KEEL\x01\x00";
const SET: &[u8] = b"KEEL\x01\x01\x96\x00\x0a\x00\x2c\x01\xf1\xff";

fn assert_passive(firmware: &FirmwareTest) {
    assert_eq!(firmware.current_command_count(), 0);
    assert_eq!(firmware.brake_current_command_count(), 0);
    assert_eq!(firmware.duty_command_count(), 0);
    assert_eq!(firmware.reset_timeout_count(), 0);
    assert_eq!(firmware.current_off_delay_count(), 0);
    assert_eq!(firmware.eeprom_write_count(), 0);
    assert_eq!(firmware.float_setting_write_count(), 0);
    assert_eq!(firmware.thread_spawn_count(), 0);
}

#[test]
fn no_loader_fails_without_output() {
    let firmware = FirmwareTest::new();
    assert!(matches!(
        Keel::start(package_start_without_loader()),
        Err(PackageStartError::LoaderUnavailable)
    ));
    assert_passive(&firmware);
}

#[test]
fn read_configure_reject_and_reload_are_passive() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(false);
    let package = firmware.start_package::<Keel>().unwrap();
    let read = |bytes: &[u8]| package.app_data::<Diagnostics>(bytes).unwrap();
    assert_eq!(read(GET).reply().unwrap()[6], Sample::WAITING);
    firmware.set_imu_ready(true);
    firmware.set_clock_ticks(u32::MAX);
    assert_eq!(read(GET).reply().unwrap()[6], Sample::RAW);
    let applied = read(SET);
    let bytes = applied.reply().unwrap();
    assert_eq!(bytes.len(), 44);
    assert_eq!(&bytes[..8], b"KEEL\x01\x81\x02\x00");
    assert_eq!(&bytes[8..16], &SET[6..]);
    assert_eq!(&bytes[16..20], &u32::MAX.to_le_bytes());
    assert_eq!(&bytes[24..28], &2.5f32.to_le_bytes());
    assert_eq!(&bytes[36..40], &5.0f32.to_le_bytes());
    firmware.set_clock_ticks(1);
    for n in 0..SET.len() {
        assert!(read(&SET[..n]).reply().is_none());
    }
    for index in 0..6 {
        let mut bad = SET.to_vec();
        bad[index] ^= 0x40;
        assert!(read(&bad).reply().is_none());
    }
    let mut extra = SET.to_vec();
    extra.push(0);
    assert!(read(&extra).reply().is_none());
    let mut bad = SET.to_vec();
    bad[6] = 0;
    assert_eq!(read(&bad).reply().unwrap()[5], REJECTED);
    let status = read(GET);
    assert_eq!(&status.reply().unwrap()[8..16], &SET[6..]);
    assert_eq!(&status.reply().unwrap()[16..20], &1u32.to_le_bytes());
    assert!(package.stop());
    let fresh = firmware.start_package::<Keel>().unwrap();
    let outcome = fresh.app_data::<Diagnostics>(GET).unwrap();
    assert_eq!(&outcome.reply().unwrap()[8..16], &[0; 8]);
    assert!(fresh.stop());
    assert_passive(&firmware);
}

#[test]
fn unknown_firmware_fault_hides_measurements() {
    let firmware = FirmwareTest::new().with_firmware_fault(vescpkg_rs::FirmwareFault::Unknown);
    firmware.set_imu_ready(true);
    let package = firmware.start_package::<Keel>().unwrap();
    let outcome = package.app_data::<Diagnostics>(SET).unwrap();
    let reply = outcome.reply().unwrap();
    assert_eq!(reply[6], Sample::FAULT);
    assert_eq!(&reply[20..], &[0; 24]);
    package
        .imu_read::<Predict>(pitch_rate_imu_sample())
        .unwrap();
    let preview = package.app_data::<Diagnostics>(PREVIEW).unwrap();
    assert_eq!(preview.reply().unwrap()[6], 3);
    assert_eq!(&preview.reply().unwrap()[20..], &[0; 20]);
    assert!(package.stop());
    assert_passive(&firmware);
}

#[test]
fn every_word_in_each_calibration_slot_is_accepted_or_rejected_atomically() {
    let initial = Calibration::new(150, 10, 300, -15).unwrap();
    let mut bytes = SET.to_vec();
    for (slot, allowed) in [(0, 30..=500), (1, 1..=128), (2, 1..=5000), (3, -300..=300)] {
        let offset = 6 + slot * 2;
        for word in u16::MIN..=u16::MAX {
            bytes.copy_from_slice(SET);
            bytes[offset..offset + 2].copy_from_slice(&word.to_le_bytes());
            let value = if slot == 3 {
                i32::from(word.cast_signed())
            } else {
                i32::from(word)
            };
            let mut session = Session {
                calibration: Some(initial),
                ..Session::default()
            };
            let (code, settings) = session.handle(Request::parse(&bytes).unwrap());
            if allowed.contains(&value) {
                assert_eq!(code, APPLIED);
                let reply = Sample::default().encode(code, settings, 0).unwrap();
                assert_eq!(&reply[8..16], &bytes[6..]);
            } else {
                assert_eq!(code, REJECTED);
                assert_eq!(settings, Some(initial));
            }
            assert_eq!(settings, session.calibration);
        }
    }
}

const PREVIEW: &[u8] = b"KEEL\x01\x02";
fn pitch_rate_imu_sample() -> vescpkg_rs::ImuReadSample {
    use vescpkg_rs::*;
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(1.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

#[test]
fn preview_runs_on_imu_ticks_without_polling_or_motor_commands() {
    let firmware = FirmwareTest::new();
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(
        Angle::from_degrees(0.),
        Angle::from_degrees(-1.),
        Angle::from_degrees(0.),
    );
    let package = firmware.start_package::<Keel>().unwrap();
    let status = || {
        package
            .app_data::<Diagnostics>(PREVIEW)
            .unwrap()
            .reply()
            .unwrap()
            .to_vec()
    };
    let sample = pitch_rate_imu_sample();
    assert_eq!(status()[6], 0);
    for _ in 0..1000 {
        package.imu_read::<Predict>(sample).unwrap();
    }
    let bytes = status();
    assert_eq!(&bytes[..8], b"KEEL\x01\x83\x01\x00");
    assert_eq!(u32::from_le_bytes(bytes[8..12].try_into().unwrap()), 1000);
    let field = |i: usize| f32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
    assert!((field(20) - 0.002).abs() < 1e-6);
    assert!((field(24) - 1_f32.to_radians()).abs() < 1e-6);
    assert!((field(28) + 1_f32.to_radians()).abs() < 1e-6);
    assert!((field(32) - 2.5).abs() < 1e-6);
    assert!((field(36) - 2.94).abs() < 0.01);
    package.app_data::<Diagnostics>(SET).unwrap();
    assert_eq!(status()[6], 0);
    package.imu_read::<Predict>(sample).unwrap();
    assert_eq!(status()[6], 1);
    firmware.set_imu_attitude(
        Angle::from_degrees(0.),
        Angle::from_degrees(19.6),
        Angle::from_degrees(0.),
    );
    package.imu_read::<Predict>(sample).unwrap();
    assert_eq!(status()[6], 4);
    assert_eq!(&status()[20..], &[0; 20]);
    firmware.set_imu_ready(false);
    package.imu_read::<Predict>(sample).unwrap();
    assert_eq!(status()[6], 2);
    assert_eq!(&status()[20..], &[0; 20]);
    assert!(package.stop());
    let fresh = firmware.start_package::<Keel>().unwrap();
    let result = fresh.app_data::<Diagnostics>(PREVIEW).unwrap();
    assert_eq!(&result.reply().unwrap()[6..16], &[0; 10]);
    assert!(fresh.stop());
    assert_passive(&firmware);
}
