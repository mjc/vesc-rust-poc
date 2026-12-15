#![cfg(feature = "test-support")]
//! End-to-end package testing support for registered firmware callbacks and workers.

use core::time::Duration;

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    AngularVelocity, AppDataHandler, AppDataPacket, AppDataReply, ConfigBytes, ConfigXml,
    DigitalOutputLevel, DigitalPin, ExtensionDescriptor, FirmwareDataRecorderBuffer,
    FirmwareSemaphore, FocAudio, ImuAcceleration, ImuAccelerationX, ImuAccelerationY,
    ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw,
    ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadHandler,
    ImuReadSample, InitializedPlot, LispArgs, LispValue, PackageStart, PackageStartError,
    PlotError, ServiceStatus, ShutdownInhibit, StatefulCallbackContext,
    StatefulCustomConfigCallback, StatefulLbmExtension, StatefulPackageStart, ThreadContext,
    VescIfPresence, VescPackage, VescSeconds, Worker,
};

#[test]
fn advance_us_accumulates_fractional_ticks_and_wraps_both_clocks() {
    let fw = FirmwareTest::new();
    fw.advance_us(50);
    fw.advance_us(50);
    let clock = fw.clock();
    assert_eq!(clock.now().as_ticks(), 1);
    assert_eq!(clock.high_res_now().as_ticks(), 100);

    fw.set_clock_ticks(u32::MAX);
    fw.set_timer_ticks(u32::MAX);
    fw.advance_us(200);
    assert_eq!(clock.now().as_ticks(), 1);
    assert_eq!(clock.high_res_now().as_ticks(), 199);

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

struct RollbackState {
    _inhibit: Option<ShutdownInhibit>,
    calls: u32,
    config: [u8; 2],
}

struct RollbackApp;
struct RollbackImu;
struct RollbackConfig;
struct RollbackOversizedConfig;

struct RollbackPackage;
impl VescPackage for RollbackPackage {
    type State = RollbackState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        start.install_runtime_state(RollbackState {
            _inhibit: None,
            calls: 0,
            config: [1, 2],
        })
    }
}
vescpkg_rs::vesc_package!(
    RollbackPackage,
    state = RollbackState,
    app_data = RollbackApp,
    imu_read = RollbackImu,
    custom_config = (RollbackConfig, 2),
    library
);
vescpkg_rs::firmware_stateful_custom_config_callbacks!(RollbackOversizedConfig, 511);

impl AppDataHandler for RollbackApp {
    type State = RollbackState;

    fn handle(
        ctx: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        ctx.with_state_mut(|state| state.calls = state.calls.wrapping_add(1));
        let _ = reply.write(packet.as_bytes());
    }
}

impl ImuReadHandler for RollbackImu {
    type State = RollbackState;

    fn read(ctx: &mut StatefulCallbackContext<'_, Self::State>, _sample: ImuReadSample) {
        ctx.with_state_mut(|state| state.calls = state.calls.wrapping_add(1));
    }
}

impl StatefulCustomConfigCallback<2> for RollbackConfig {
    type State = RollbackState;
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
        ConfigXml::new(b"<Rollback/>")
    }
}

impl StatefulCustomConfigCallback<511> for RollbackOversizedConfig {
    type State = RollbackState;
    type Error = ();

    fn default_config() -> ConfigBytes<'static, 511> {
        ConfigBytes::new(&[0; 511])
    }

    fn current_config(_state: &Self::State) -> ConfigBytes<'_, 511> {
        ConfigBytes::new(&[0; 511])
    }

    fn set_config(
        _ctx: &mut StatefulCallbackContext<'_, Self::State>,
        _config: ConfigBytes<'_, 511>,
    ) -> Result<(), Self::Error> {
        Ok(())
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(b"<Oversized/>")
    }
}

struct RollbackWorkerA;
impl Worker for RollbackWorkerA {
    type State = RollbackState;

    fn start(_ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        Some(Self)
    }

    fn step(&mut self, _ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        Some(Duration::from_millis(10))
    }
}

struct RollbackWorkerB;
impl Worker for RollbackWorkerB {
    type State = RollbackState;

    fn start(_ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        Some(Self)
    }

    fn step(&mut self, _ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        Some(Duration::from_millis(10))
    }
}

fn new_rollback_state(fw: &FirmwareTest) -> RollbackState {
    let inhibit = fw.inputs().inhibit_shutdown().expect("shutdown inhibit");
    RollbackState {
        _inhibit: Some(inhibit),
        calls: 0,
        config: [7, 8],
    }
}

fn assert_clean_teardown(fw: &FirmwareTest) {
    assert!(!fw.shutdown_disabled());
    assert!(!vescpkg_rs::test_support::is_package_state_installed::<
        RollbackState,
    >());
    let quiet = fw
        .start_package::<QuietPackage>()
        .expect("quiet probe starts cleanly");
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

#[test]
#[allow(clippy::too_many_lines)]
fn required_registration_failures_roll_back_cleanly_at_every_boundary() {
    let fw = FirmwareTest::new();

    // 1. install_runtime_state: duplicate installation fails cleanly without dropping live owner.
    let live = fw
        .start_package_with::<RollbackPackage>(|start| {
            start.install_runtime_state(new_rollback_state(&fw))
        })
        .expect("first install");
    assert!(fw.shutdown_disabled());
    let mut dup_info = vescpkg_rs::test_support::LoaderInfo::new();
    let dup = vescpkg_rs::test_support::package_start(&mut dup_info).install_runtime_state(
        RollbackState {
            _inhibit: None,
            calls: 1,
            config: [0, 0],
        },
    );
    assert_eq!(dup.err(), Some(PackageStartError::StateAlreadyInstalled));
    assert!(fw.shutdown_disabled());
    assert!(live.stop());
    assert_clean_teardown(&fw);

    // 2. spawn_threads: failing second thread terminates first thread and rolls back callbacks & inhibit.
    fw.fail_second_thread_spawn();
    let failed_spawn = fw.start_package_with::<RollbackPackage>(|start| {
        let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
        started.register_callbacks::<RollbackConfig, RollbackApp, 2>()?;
        started.register_imu_read_callback::<RollbackImu>()?;
        started.spawn_threads((
            vescpkg_rs::ThreadSpec::worker::<RollbackWorkerA, 1_024>(vescpkg_rs::thread_name!(
                "rb-a"
            )),
            vescpkg_rs::ThreadSpec::worker::<RollbackWorkerB, 1_024>(vescpkg_rs::thread_name!(
                "rb-b"
            )),
        ))?;
        Ok(started)
    });
    assert_eq!(
        failed_spawn.err(),
        Some(PackageStartError::ThreadSpawnFailed)
    );
    assert!(fw.thread_termination_count() >= 1);
    assert_clean_teardown(&fw);
    drop(fw);

    let fw = FirmwareTest::new();
    // 3. register_app_data: duplicate app-data registration rolls back IMU, threads, and inhibit.
    let failed_app_data = fw.start_package_with::<RollbackPackage>(|start| {
        let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
        started.register_imu_read_callback::<RollbackImu>()?;
        started.spawn_threads(vescpkg_rs::ThreadSpec::worker::<RollbackWorkerA, 1_024>(
            vescpkg_rs::thread_name!("rb-app"),
        ))?;
        started.register_app_data::<RollbackApp>()?;
        started.register_app_data::<RollbackApp>()?;
        Ok(started)
    });
    assert_eq!(
        failed_app_data.err(),
        Some(PackageStartError::AppDataHandlerAlreadyRegistered)
    );
    assert_clean_teardown(&fw);

    // 4. register_imu_read_callback: succeeds independently and rolls back on later failure.
    let failed_after_imu = fw.start_package_with::<RollbackPackage>(|start| {
        let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
        started.register_imu_read_callback::<RollbackImu>()?;
        Err(PackageStartError::LoaderUnavailable)
    });
    assert_eq!(
        failed_after_imu.err(),
        Some(PackageStartError::LoaderUnavailable)
    );
    assert_clean_teardown(&fw);

    // 5a. register_callbacks: oversized custom config rolls back prior IMU + inhibit.
    let failed_oversized = fw.start_package_with::<RollbackPackage>(|start| {
        let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
        started.register_imu_read_callback::<RollbackImu>()?;
        started.register_callbacks::<RollbackOversizedConfig, RollbackApp, 511>()?;
        Ok(started)
    });
    assert_eq!(
        failed_oversized.err(),
        Some(PackageStartError::CustomConfigTooLarge)
    );
    assert_clean_teardown(&fw);

    // 5b. register_callbacks: app-data collision after custom-config registration clears custom config slot too.
    let failed_callbacks = fw.start_package_with::<RollbackPackage>(|start| {
        let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
        started.register_app_data::<RollbackApp>()?;
        started.register_callbacks::<RollbackConfig, RollbackApp, 2>()?;
        Ok(started)
    });
    assert_eq!(
        failed_callbacks.err(),
        Some(PackageStartError::AppDataHandlerAlreadyRegistered)
    );
    assert_clean_teardown(&fw);

    // Confirm all callback slots remain reclaimable after every rollback.
    let recovered = fw
        .start_package_with::<RollbackPackage>(|start| {
            let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
            started.register_callbacks::<RollbackConfig, RollbackApp, 2>()?;
            started.register_imu_read_callback::<RollbackImu>()?;
            Ok(started)
        })
        .expect("clean recovery after boundary rollbacks");
    assert!(recovered.dispatch_app_data(&[4, 5]).is_some());
    assert!(recovered.dispatch_imu_read(sample()));
    assert_eq!(
        recovered.dispatch_custom_config_get(false, &mut [0; 2]),
        Some(2)
    );
    assert!(recovered.stop());
    assert_clean_teardown(&fw);
}

#[test]
fn required_extension_failure_rolls_back_when_no_extensions_accepted() {
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package_with::<RollbackPackage>(|start| {
            let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
            started.register_callbacks::<RollbackConfig, RollbackApp, 2>()?;
            started.register_imu_read_callback::<RollbackImu>()?;
            // Fill the 16-slot fake extension table from a separate start probe?
            // Instead test the unretained PackageStart boundary first, then fill slots below.
            Ok(started)
        })
        .expect("start");
    assert!(pkg.stop());
    assert_clean_teardown(&fw);

    // Unretained PackageStart rejects required extensions cleanly.
    let mut info = vescpkg_rs::test_support::LoaderInfo::new();
    let mut raw_start = vescpkg_rs::test_support::package_start(&mut info);
    let desc =
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-unretained"), |_| {
            LispValue::nil()
        });
    assert_eq!(
        raw_start.register_extensions([desc]),
        Err(PackageStartError::PackageNotRetained)
    );
    assert!(!raw_start.finish_start(false));

    // Fill all 16 host extension slots using a stateless probe, then verify required
    // register_extensions fails with 0 accepted and rolls back callbacks + inhibit.
    let mut filler_info = vescpkg_rs::test_support::LoaderInfo::new();
    let mut filler = vescpkg_rs::test_support::package_start(&mut filler_info);
    filler.install_stop_hook().expect("stop hook");
    let descriptors = [
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-00"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-01"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-02"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-03"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-04"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-05"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-06"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-07"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-08"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-09"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-10"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-11"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-12"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-13"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-14"), |_| {
            LispValue::nil()
        }),
        ExtensionDescriptor::stateless(vescpkg_rs::extension_name!("ext-fill-15"), |_| {
            LispValue::nil()
        }),
    ];
    filler
        .register_extensions(descriptors)
        .expect("fill 16 extension slots");
    assert!(filler.finish_start(true));

    let failed_ext = fw.start_package_with::<RollbackPackage>(|start| {
        let mut started = start.install_runtime_state(new_rollback_state(&fw))?;
        started.register_callbacks::<RollbackConfig, RollbackApp, 2>()?;
        started.register_imu_read_callback::<RollbackImu>()?;
        started.register_extensions([ExtensionDescriptor::stateless(
            vescpkg_rs::extension_name!("ext-overflow"),
            |_| LispValue::nil(),
        )])?;
        Ok(started)
    });
    assert_eq!(
        failed_ext.err(),
        Some(PackageStartError::ExtensionRegistrationIncomplete)
    );
    assert_clean_teardown(&fw);
    assert!(vescpkg_rs::test_support::stop_package(&mut filler_info));
}

#[derive(Default)]
struct OptionalStartupState {
    semaphore: Option<FirmwareSemaphore>,
    semaphore_status: Option<ServiceStatus<(), PackageStartError>>,
    recorder: Option<FirmwareDataRecorderBuffer>,
    recorder_status: Option<ServiceStatus<(), PackageStartError>>,
    audio: Option<FocAudio>,
    audio_status: Option<ServiceStatus<(), core::convert::Infallible>>,
    audio_beep_status: Option<ServiceStatus<(), vescpkg_rs::FocAudioError>>,
    plot: Option<InitializedPlot>,
    plot_status: Option<ServiceStatus<(), PlotError>>,
    ext_status: Option<ServiceStatus<vescpkg_rs::ExtensionRegistration, PackageStartError>>,
    worker_ticks: u32,
}

struct OptionalStartupWorker;
impl Worker for OptionalStartupWorker {
    type State = OptionalStartupState;

    fn start(_ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        Some(Self)
    }

    fn step(&mut self, ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        ctx.with_state_mut(|state| {
            state.worker_ticks = state.worker_ticks.saturating_add(1);
        })?;
        Some(Duration::from_millis(5))
    }
}

struct OptionalStartupPackage;
impl VescPackage for OptionalStartupPackage {
    type State = OptionalStartupState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut started = start.install_runtime_state(OptionalStartupState::default())?;
        let sem = started.try_optional_semaphore();
        let rec = started.try_optional_data_recorder_buffer();
        let aud = started.try_optional_audio();
        let beep =
            started.try_optional_service(vescpkg_rs::FirmwareCapabilities::audio, |_, audio| {
                audio.beep(
                    vescpkg_rs::Frequency::from_hertz(440.0),
                    VescSeconds::from_seconds(0.05),
                    vescpkg_rs::Voltage::from_volts(0.2),
                )
            });
        let plt = started.try_optional_plot(c"Minimal", c"ch");
        let ext = started.register_optional_extensions([ExtensionDescriptor::stateful_fn(
            vescpkg_rs::extension_name!("ext-optional-probe"),
            |_state: &mut OptionalStartupState, _args| LispValue::from_i32(42),
        )]);
        started.with_runtime_state_mut(|state| {
            state.semaphore_status = Some(sem.as_ref().map(|_| ()).map_err(|e| *e));
            state.semaphore = sem.active();
            state.recorder_status = Some(rec.as_ref().map(|_| ()).map_err(|e| *e));
            state.recorder = rec.active();
            state.audio_status = Some(aud.as_ref().map(|_| ()).map_err(|e| *e));
            state.audio = aud.active();
            state.audio_beep_status = Some(beep);
            state.plot_status = Some(plt.as_ref().map(|_| ()).map_err(|e| *e));
            state.plot = plt.active();
            state.ext_status = Some(ext);
        });
        started.spawn_threads(
            vescpkg_rs::ThreadSpec::worker::<OptionalStartupWorker, 1_024>(
                vescpkg_rs::thread_name!("opt-worker"),
            ),
        )?;
        Ok(started)
    }
}
vescpkg_rs::vesc_package!(
    OptionalStartupPackage,
    state = OptionalStartupState,
    library
);

#[test]
fn optional_startup_services_report_typed_active_unavailable_and_failed_outcomes() {
    // Active optional services when available.
    let fw = FirmwareTest::new();
    let pkg = fw
        .start_package::<OptionalStartupPackage>()
        .expect("active optional startup");
    pkg.with_state(|state| {
        assert_eq!(state.semaphore_status, Some(ServiceStatus::Active(())));
        assert!(state.semaphore.is_some());
        assert_eq!(state.recorder_status, Some(ServiceStatus::Active(())));
        assert!(state.recorder.is_some());
        assert_eq!(state.audio_status, Some(ServiceStatus::Active(())));
        assert!(state.audio.is_some());
        assert_eq!(state.audio_beep_status, Some(ServiceStatus::Active(())));
        assert_eq!(state.plot_status, Some(ServiceStatus::Active(())));
        assert!(state.plot.is_some());
        assert!(matches!(state.ext_status, Some(ServiceStatus::Active(reg)) if reg.is_complete()));
    })
    .expect("state");
    assert_eq!(
        pkg.dispatch_extension("ext-optional-probe", &[])
            .and_then(vescpkg_rs::LispValue::decode_i32_exact),
        Some(42)
    );
    assert!(pkg.stop());
    drop(fw);

    // Failed optional services remain visible in typed ServiceStatus without aborting startup.
    let fw = FirmwareTest::new();
    fw.fail_semaphore_creation();
    let pkg = fw
        .start_package_with::<OptionalStartupPackage>(|start| {
            let mut started = start.install_runtime_state(OptionalStartupState::default())?;
            let sem = started.try_optional_semaphore();
            let rec_first = started.try_optional_data_recorder_buffer();
            let rec_dup = started.try_optional_data_recorder_buffer();
            let invalid_beep = started.try_optional_service(
                vescpkg_rs::FirmwareCapabilities::audio,
                |_, audio| {
                    audio.beep(
                        vescpkg_rs::Frequency::from_hertz(0.0),
                        VescSeconds::from_seconds(0.05),
                        vescpkg_rs::Voltage::from_volts(0.2),
                    )
                },
            );
            let invalid_resource: ServiceStatus<(), &'static str> =
                started.try_optional_resource(|_| ServiceStatus::Failed("probe-failed"));
            assert!(invalid_resource.is_failed());
            started.with_runtime_state_mut(|state| {
                assert!(rec_first.is_active());
                state.recorder = rec_first.active();
                state.semaphore_status = Some(sem.as_ref().map(|_| ()).map_err(|e| *e));
                state.recorder_status = Some(rec_dup.as_ref().map(|_| ()).map_err(|e| *e));
                state.audio_beep_status = Some(invalid_beep);
            });
            Ok(started)
        })
        .expect("startup succeeds even when optional services fail");
    pkg.with_state(|state| {
        assert_eq!(
            state.semaphore_status,
            Some(ServiceStatus::Failed(PackageStartError::AllocationFailed))
        );
        assert_eq!(
            state.recorder_status,
            Some(ServiceStatus::Failed(
                PackageStartError::StateAlreadyInstalled
            ))
        );
        assert_eq!(
            state.audio_beep_status,
            Some(ServiceStatus::Failed(
                vescpkg_rs::FocAudioError::InvalidParameter
            ))
        );
    })
    .expect("state");
    assert!(pkg.stop());
}

#[test]
fn minimal_package_starts_executes_and_unloads_with_all_optional_services_disabled() {
    let fw = FirmwareTest::new();
    fw.set_audio_available(false);
    fw.set_audio_stop_available(false);
    fw.set_plot_available(false);
    fw.set_data_recorder_buffer_len(None);
    fw.set_gnss_available(false);
    fw.set_can_available(false);
    fw.set_uart_available(false);
    fw.set_encoder_available(false);
    fw.set_terminal_available(false);
    fw.set_commands_available(false);
    fw.set_packet_available(false);
    fw.set_backup_available(false);
    fw.set_ppm_available(false);
    fw.set_pwm_available(false);
    fw.set_presence(VescIfPresence::empty());

    let pkg = fw
        .start_package::<OptionalStartupPackage>()
        .expect("minimal package starts with all optional services disabled");

    pkg.with_state(|state| {
        assert_eq!(state.semaphore_status, Some(ServiceStatus::Unavailable));
        assert!(state.semaphore.is_none());
        assert_eq!(state.recorder_status, Some(ServiceStatus::Unavailable));
        assert!(state.recorder.is_none());
        assert_eq!(state.audio_status, Some(ServiceStatus::Unavailable));
        assert!(state.audio.is_none());
        assert_eq!(state.audio_beep_status, Some(ServiceStatus::Unavailable));
        assert_eq!(state.plot_status, Some(ServiceStatus::Unavailable));
        assert!(state.plot.is_none());
        assert_eq!(state.ext_status, Some(ServiceStatus::Unavailable));
    })
    .expect("minimal package state");

    assert_eq!(fw.registered_extension_count(), 0);
    assert!(pkg.dispatch_app_data(&[1]).is_none());
    assert!(!pkg.dispatch_imu_read(sample()));
    assert!(pkg.dispatch_custom_config_get(false, &mut [0; 2]).is_none());

    {
        let mut worker = pkg
            .worker::<OptionalStartupWorker>()
            .expect("minimal core worker");
        assert_eq!(worker.step(), Some(Duration::from_millis(5)));
    }
    assert_eq!(pkg.with_state(|state| state.worker_ticks), Some(1));

    assert!(pkg.stop());
    assert!(!fw.shutdown_disabled());
    assert!(!vescpkg_rs::test_support::is_package_state_installed::<
        OptionalStartupState,
    >());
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
