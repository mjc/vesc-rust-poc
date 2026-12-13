#![cfg(feature = "test-support")]
//! End-to-end package testing support for registered firmware callbacks and workers.

use core::time::Duration;

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    AngularVelocity, AppDataHandler, AppDataPacket, AppDataReply, ConfigBytes, ConfigXml,
    DigitalOutputLevel, DigitalPin, ExtensionDescriptor, ImuAcceleration, ImuAccelerationX,
    ImuAccelerationY, ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll,
    ImuAngularRateYaw, ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ,
    ImuReadHandler, ImuReadSample, LispArgs, LispValue, PackageStart, PackageStartError,
    StatefulCallbackContext, StatefulCustomConfigCallback, StatefulLbmExtension,
    StatefulPackageStart, ThreadContext, VescPackage, VescSeconds, Worker,
};

#[test]
fn advance_us_accumulates_fractional_ticks_and_wraps_both_clocks() {
    let fw = FirmwareTest::new();
    fw.advance_us(50);
    fw.advance_us(50);
    let clock = fw.clock();
    assert_eq!(clock.now().as_ticks(), 1);
    assert_eq!(clock.timer_now().raw_ticks(), 100);

    fw.set_clock_ticks(u32::MAX);
    fw.set_timer_ticks(u32::MAX);
    fw.advance_us(200);
    assert_eq!(clock.now().as_ticks(), 1);
    assert_eq!(clock.timer_now().raw_ticks(), 199);

    fw.set_clock_ticks(10);
    fw.advance_us(50);
    fw.set_clock_ticks(10);
    fw.advance_us(50);
    assert_eq!(
        clock.now().as_ticks(),
        10,
        "set_clock_ticks resets fractional carry"
    );
}

#[test]
fn firmware_test_observes_and_clears_digital_gpio_writes() {
    let fw = FirmwareTest::new();
    assert_eq!(fw.digital_write_count(), 0);
    assert_eq!(fw.last_digital_write(), None);

    fw.gpio()
        .write_digital(DigitalPin::PPM, DigitalOutputLevel::High)
        .expect("write PPM high");
    assert_eq!(fw.digital_write_count(), 1);
    assert_eq!(
        fw.last_digital_write(),
        Some((DigitalPin::PPM, DigitalOutputLevel::High))
    );

    fw.gpio()
        .write_digital(DigitalPin::PPM, DigitalOutputLevel::Low)
        .expect("write PPM low");
    assert_eq!(fw.digital_write_count(), 2);
    assert_eq!(
        fw.last_digital_write(),
        Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    );

    fw.clear_digital_writes();
    assert_eq!(fw.digital_write_count(), 0);
    assert_eq!(fw.last_digital_write(), None);
}

struct QuietState;
struct QuietPackage;
impl VescPackage for QuietPackage {
    type State = QuietState;
    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        start.install_runtime_state(QuietState)
    }
}
vescpkg_rs::vesc_package!(QuietPackage, state = QuietState, library);

struct UnspawnedWorker;
impl Worker for UnspawnedWorker {
    type State = QuietState;
    fn start(_ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        Some(Self)
    }
    fn step(&mut self, _ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        Some(Duration::ZERO)
    }
}

struct ZeroDelayWorkerPackage;
impl VescPackage for ZeroDelayWorkerPackage {
    type State = QuietState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut start = start.install_runtime_state(QuietState)?;
        start.spawn_threads(vescpkg_rs::ThreadSpec::worker::<UnspawnedWorker, 1_024>(
            vescpkg_rs::thread_name!("zero-delay"),
        ))?;
        Ok(start)
    }
}

#[test]
fn test_worker_clamps_zero_delay_to_minimum_firmware_tick() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<ZeroDelayWorkerPackage>()
        .expect("package start");
    let mut worker = pkg.worker::<UnspawnedWorker>().expect("spawned worker");
    assert_eq!(worker.step(), Some(Duration::from_micros(100)));
    assert!(pkg.stop());
}

#[test]
fn custom_config_codec_fields_round_trip_big_endian_values() {
    use vescpkg_rs::{
        CustomConfigCodecField, CustomConfigEditableField, CustomConfigEditor, CustomConfigImage,
    };

    let mut bytes = [0_u8; 16];
    {
        let mut editor = CustomConfigEditor::from_bytes(&mut bytes);
        assert!(CustomConfigCodecField::<i8>::new(4).write_field(&mut editor, -2));
        assert!(CustomConfigCodecField::<u16>::new(5).write_field(&mut editor, 0x1234));
        assert!(CustomConfigCodecField::<i32>::new(7).write_field(&mut editor, -0x0123_4567));
        assert!(CustomConfigCodecField::<f32>::new(11).write_field(&mut editor, 1.5));
    }

    let image = CustomConfigImage::from_raw_bytes(bytes);
    assert_eq!(CustomConfigCodecField::<i8>::new(4).read(&image), Some(-2));
    assert_eq!(
        CustomConfigCodecField::<u16>::new(5).read(&image),
        Some(0x1234)
    );
    assert_eq!(
        CustomConfigCodecField::<i32>::new(7).read(&image),
        Some(-0x0123_4567)
    );
    assert_eq!(
        CustomConfigCodecField::<f32>::new(11).read(&image),
        Some(1.5)
    );
}

#[test]
fn unregistered_callbacks_and_worker_are_absent() {
    let fw = FirmwareTest::new();
    let pkg = fw.start_package::<QuietPackage>().expect("package start");
    assert!(pkg.dispatch_app_data(&[1]).is_none());
    assert!(!pkg.dispatch_imu_read(sample()));
    assert!(pkg.dispatch_custom_config_get(false, &mut [0; 2]).is_none());
    assert!(pkg.worker::<UnspawnedWorker>().is_none());
    assert!(pkg.stop());
}

#[derive(Default)]
struct CallbackState {
    calls: u32,
    config: [u8; 2],
    config_set_calls: u32,
    gyro: [f32; 3],
}
struct CallbackPackage;
struct App;
struct Imu;
struct Config;

impl VescPackage for CallbackPackage {
    type State = CallbackState;
    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut started = start.install_runtime_state(CallbackState::default())?;
        started.register_callbacks::<Config, App, 2>()?;
        started.register_imu_read_callback::<Imu>()?;
        Ok(started)
    }
}
vescpkg_rs::vesc_package!(
    CallbackPackage,
    state = CallbackState,
    app_data = App,
    imu_read = Imu,
    custom_config = (Config, 2),
    library
);

impl AppDataHandler for App {
    type State = CallbackState;
    fn handle(
        ctx: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        ctx.with_state_mut(|state| state.calls = state.calls.wrapping_add(1));
        let _ = reply.write(packet.as_bytes());
    }
}
impl ImuReadHandler for Imu {
    type State = CallbackState;
    fn read(ctx: &mut StatefulCallbackContext<'_, Self::State>, sample: ImuReadSample) {
        let rate = sample.angular_rate();
        ctx.with_state_mut(|state| {
            state.calls = state.calls.wrapping_add(1);
            state.gyro = [
                rate.roll().as_radians_per_second(),
                rate.pitch().as_radians_per_second(),
                rate.yaw().as_radians_per_second(),
            ];
        });
    }
}
impl StatefulCustomConfigCallback<2> for Config {
    type State = CallbackState;
    type Error = ();
    fn default_config() -> ConfigBytes<'static, 2> {
        ConfigBytes::new(&[1, 2])
    }
    fn current_config(state: &Self::State) -> ConfigBytes<'_, 2> {
        ConfigBytes::new(&state.config)
    }
    fn set_config(
        ctx: &mut StatefulCallbackContext<'_, Self::State>,
        config: ConfigBytes<'_, 2>,
    ) -> Result<(), Self::Error> {
        let bytes = *config.as_bytes();
        ctx.with_state_mut(|state| {
            state.config = bytes;
            state.config_set_calls = state.config_set_calls.wrapping_add(1);
        });
        Ok(())
    }
    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(b"<Config/>")
    }
}

#[test]
fn registered_callbacks_run_through_c_abi_and_stop_clears_registration() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<CallbackPackage>()
        .expect("package start");
    let reply = pkg
        .dispatch_app_data(&[9, 8])
        .expect("app-data registration");
    assert_eq!(reply.as_bytes(), Some(&[9, 8][..]));
    assert!(pkg.dispatch_imu_read(sample()));
    let rate = sample().angular_rate();
    let received = pkg
        .with_state(|state| state.gyro)
        .expect("IMU handler state");
    let expected = [
        rate.roll().as_radians_per_second(),
        rate.pitch().as_radians_per_second(),
        rate.yaw().as_radians_per_second(),
    ];
    for (actual, expected) in received.into_iter().zip(expected) {
        assert!((actual - expected).abs() < f32::EPSILON);
    }
    assert_eq!(pkg.dispatch_custom_config_get(false, &mut [0; 2]), Some(2));
    assert_eq!(pkg.dispatch_custom_config_set(&[3, 4]), Some(true));
    let before = pkg.with_state(|state| (state.config, state.config_set_calls));
    assert_eq!(pkg.dispatch_custom_config_set(&[3]), None);
    assert_eq!(pkg.dispatch_custom_config_set(&[3, 4, 5]), None);
    assert_eq!(
        pkg.with_state(|state| (state.config, state.config_set_calls)),
        before
    );
    assert_eq!(pkg.with_state(|state| state.calls), Some(2));
    assert!(pkg.stop());

    let quiet = fw
        .start_package::<QuietPackage>()
        .expect("quiet package start");
    assert!(quiet.dispatch_app_data(&[1]).is_none());
    assert!(!quiet.dispatch_imu_read(sample()));
    assert!(
        quiet
            .dispatch_custom_config_get(false, &mut [0; 2])
            .is_none()
    );
    assert!(quiet.dispatch_custom_config_set(&[1, 2]).is_none());
    assert!(quiet.stop());
}

#[derive(Default)]
struct ExtensionState {
    total: i32,
}
struct AddExtension;
impl StatefulLbmExtension for AddExtension {
    type State = ExtensionState;

    fn call(state: &mut Self::State, args: LispArgs<'_>) -> LispValue {
        let Some((left, right)) = args.extract::<(i32, i32)>() else {
            return LispValue::nil();
        };
        state.total = left + right;
        LispValue::from_i32(state.total)
    }
}

struct ExtensionPackage;
impl VescPackage for ExtensionPackage {
    type State = ExtensionState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut started = start.install_runtime_state(ExtensionState::default())?;
        started.register_extensions([ExtensionDescriptor::stateful::<AddExtension>(
            vescpkg_rs::extension_name!("ext-test-add"),
        )])?;
        Ok(started)
    }
}
vescpkg_rs::vesc_package!(ExtensionPackage, state = ExtensionState, library);

#[test]
fn registered_stateful_extension_dispatches_through_test_package() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<ExtensionPackage>()
        .expect("package start");
    assert_eq!(fw.registered_extension_count(), 1);

    let result = pkg
        .dispatch_extension(
            "ext-test-add",
            &[LispValue::from_i32(2), LispValue::from_i32(3)],
        )
        .expect("registered extension");
    assert_eq!(result.decode_i32_exact(), Some(5));
    assert_eq!(pkg.with_state(|state| state.total), Some(5));
    assert_eq!(pkg.dispatch_extension("ext-missing", &[]), None);
    assert!(pkg.stop());

    let quiet = fw
        .start_package::<QuietPackage>()
        .expect("quiet package start");
    let after_stop = quiet
        .dispatch_extension(
            "ext-test-add",
            &[LispValue::from_i32(8), LispValue::from_i32(9)],
        )
        .expect("firmware keeps the handler until Lisp restart");
    assert_eq!(after_stop.decode_i32_exact(), None);
    assert!(quiet.stop());
}

fn sample() -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::from_g(1.0),
            ImuAccelerationY::from_g(2.0),
            ImuAccelerationZ::from_g(3.0),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(0.4)),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(-0.5)),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(0.6)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::from_microteslas(7.0),
            ImuMagneticFieldY::from_microteslas(8.0),
            ImuMagneticFieldZ::from_microteslas(9.0),
        ),
        VescSeconds::from_seconds(0.01),
    )
}
