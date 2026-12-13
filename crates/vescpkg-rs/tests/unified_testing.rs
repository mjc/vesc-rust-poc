#![cfg(feature = "test-support")]
//! End-to-end package testing support for registered firmware callbacks and workers.

use core::time::Duration;

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    AppDataHandler, AppDataPacket, AppDataReply, ConfigBytes, ConfigXml, DigitalOutputLevel,
    DigitalPin, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
    ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuMagneticField,
    ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadHandler, ImuReadSample,
    PackageStart, PackageStartError, StatefulCallbackContext, StatefulCustomConfigCallback,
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
    fn read(ctx: &mut StatefulCallbackContext<'_, Self::State>, _sample: ImuReadSample) {
        ctx.with_state_mut(|state| state.calls = state.calls.wrapping_add(1));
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
        ctx.with_state_mut(|state| state.config = bytes);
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
    assert_eq!(pkg.dispatch_custom_config_get(false, &mut [0; 2]), Some(2));
    assert_eq!(pkg.dispatch_custom_config_set(&[3, 4]), Some(true));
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

fn sample() -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::from_g(1.0),
            ImuAccelerationY::from_g(2.0),
            ImuAccelerationZ::from_g(3.0),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::from_degrees_per_second(4.0),
            ImuAngularRatePitch::from_degrees_per_second(5.0),
            ImuAngularRateYaw::from_degrees_per_second(6.0),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::from_microteslas(7.0),
            ImuMagneticFieldY::from_microteslas(8.0),
            ImuMagneticFieldZ::from_microteslas(9.0),
        ),
        VescSeconds::from_seconds(0.01),
    )
}
