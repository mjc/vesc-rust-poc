use super::{
    PackageStartError, align_state_pointer, init_for_tests, install_stop_hook,
    reset_init_call_count_for_tests, state_allocation_size,
};
use crate::ffi;
use crate::test_support::FakeAppDataBindings;
use core::sync::atomic::{AtomicUsize, Ordering};

struct TestPackageImuRead;

static TEST_IMU_STATE: crate::PackageStateStore<TestImuState> = crate::PackageStateStore::new();
static OWNED_STATE: crate::PackageStateStore<OwnedState> = crate::PackageStateStore::new();
static OWNED_STATE_STOPS: AtomicUsize = AtomicUsize::new(0);
static OWNED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
static RETAINED_STATE: crate::PackageStateStore<RetainedState> = crate::PackageStateStore::new();
static RETAINED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
static FAILED_STATE: crate::PackageStateStore<FailedState> = crate::PackageStateStore::new();
static FAILED_STATE_DROPS: AtomicUsize = AtomicUsize::new(0);
static RELOAD_STATE: crate::PackageStateStore<ReloadState> = crate::PackageStateStore::new();
static SPAWN_STATE: crate::PackageStateStore<SpawnState> = crate::PackageStateStore::new();

#[cfg_attr(feature = "in-place-init", pin_init::pin_init)]
struct OwnedState(u32);
struct RetainedState;
struct FailedState;
struct ReloadState;
struct SpawnState;
struct TestImuState;

mod failing_entrypoint {
    fn start(_: &mut crate::PackageStart<'_>) -> Result<(), crate::PackageStartError> {
        Err(crate::PackageStartError::LoaderUnavailable)
    }

    crate::package_start!(start);

    pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
        package_lib_init(info)
    }
}

impl crate::PackageRuntimeState for TestImuState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &TEST_IMU_STATE
    }
}

impl crate::PackageRuntimeState for ReloadState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &RELOAD_STATE
    }
}

impl crate::PackageRuntimeState for SpawnState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &SPAWN_STATE
    }
}

#[repr(align(64))]
struct AlignedState([u8; 64]);

#[test]
fn state_allocation_preserves_alignment_and_supports_zero_sized_state() {
    assert_eq!(AlignedState([0; 64]).0.len(), 64);
    assert_eq!(state_allocation_size::<AlignedState>(), Some(127));
    assert_eq!(state_allocation_size::<()>(), Some(1));

    let allocation = core::ptr::NonNull::new(65_usize as *mut core::ffi::c_void).unwrap();
    assert_eq!(
        align_state_pointer::<AlignedState>(allocation).as_ptr() as usize,
        128
    );
}

impl crate::PackageRuntimeState for OwnedState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &OWNED_STATE
    }

    fn stop(&mut self) -> crate::PackageStopDisposition {
        OWNED_STATE_STOPS.fetch_add(1, Ordering::Relaxed);
        crate::PackageStopDisposition::Drop
    }
}

impl crate::PackageRuntimeState for RetainedState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &RETAINED_STATE
    }

    fn stop(&mut self) -> crate::PackageStopDisposition {
        crate::PackageStopDisposition::Retain
    }
}

impl Drop for RetainedState {
    fn drop(&mut self) {
        RETAINED_STATE_DROPS.fetch_add(1, Ordering::Relaxed);
    }
}

impl crate::PackageRuntimeState for FailedState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &FAILED_STATE
    }
}

impl Drop for FailedState {
    fn drop(&mut self) {
        FAILED_STATE_DROPS.fetch_add(1, Ordering::Relaxed);
    }
}

impl Drop for OwnedState {
    fn drop(&mut self) {
        OWNED_STATE_DROPS.fetch_add(1, Ordering::Relaxed);
    }
}

impl crate::ImuReadHandler for TestPackageImuRead {
    type State = TestImuState;

    fn read(
        _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
        _sample: crate::ImuReadSample,
    ) {
    }
}

// SAFETY: `stubs::imu_read_callback` has the exact VESC IMU callback C ABI.
unsafe impl crate::__macro_support::PackageImuReadCallback for TestPackageImuRead {
    fn image_address() -> usize {
        crate::test_support::stubs::imu_read_callback as *const () as usize
    }
}

static CALLBACK_REGISTRATION_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
static OWNED_STATE_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
static INIT_CALL_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

struct TestLibInfo(ffi::LibInfo);

impl TestLibInfo {
    const fn new(base_addr: u32) -> Self {
        Self(ffi::LibInfo {
            stop_fun: None,
            arg: core::ptr::null_mut(),
            base_addr,
        })
    }
}

impl core::ops::Deref for TestLibInfo {
    type Target = ffi::LibInfo;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl core::ops::DerefMut for TestLibInfo {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl Drop for TestLibInfo {
    fn drop(&mut self) {
        crate::runtime::unregister_host_loader_slot(&self.0);
    }
}

#[test]
fn package_init_records_device_initialization() {
    let _lock = INIT_CALL_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    reset_init_call_count_for_tests();

    assert_eq!(
        init_for_tests(core::ptr::null_mut()),
        Err(PackageStartError::LoaderUnavailable)
    );
    assert_eq!(super::init_call_count_for_tests(), 1);
}

#[test]
fn package_init_installs_a_stop_hook() {
    let _lock = INIT_CALL_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    reset_init_call_count_for_tests();
    let mut info = TestLibInfo::new(0);

    assert_eq!(init_for_tests(&raw mut *info), Ok(()));

    let stop_fun = info.stop_fun.expect("stop hook");
    // SAFETY: `stop_fun` and `info.arg` were installed by `init_for_tests`.
    unsafe {
        stop_fun(info.arg);
    }
    assert_eq!(super::stop_call_count_for_tests(), 1);
}

#[test]
fn package_entrypoint_propagates_start_failure() {
    let mut info = crate::LoaderInfo::new();

    assert!(!failing_entrypoint::run(&mut info));
}

#[test]
fn install_stop_hook_rejects_null_loader_metadata() {
    assert_eq!(
        install_stop_hook(core::ptr::null_mut()),
        Err(PackageStartError::LoaderUnavailable)
    );
}

#[test]
fn package_start_owns_runtime_state_until_stop() {
    let _lock = OWNED_STATE_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    OWNED_STATE_STOPS.store(0, Ordering::Relaxed);
    OWNED_STATE_DROPS.store(0, Ordering::Relaxed);
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(OwnedState(37))
        .expect("install state");

    assert_eq!(started.with_runtime_state(|state| state.0), 37);
    assert_eq!(
        OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        Some(37)
    );

    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("owned state stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));

    let mut dup_info = TestLibInfo::new(0);
    assert_eq!(
        super::PackageStart::from_lib_info(&mut dup_info)
            .install_runtime_state(OwnedState(99))
            .err(),
        Some(super::PackageStartError::StateAlreadyInstalled)
    );

    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };

    assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
    assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 2);
    assert_eq!(
        OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        None
    );
}

#[cfg(feature = "in-place-init")]
#[test]
fn runtime_state_initializer_writes_final_storage() {
    let _lock = OWNED_STATE_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state_in_place(pin_init::init_pin!(OwnedState(41)))
        .expect("in-place install");

    assert_eq!(started.with_runtime_state(|state| state.0), 41);

    assert!(!started.finish_start(false));
}

#[test]
fn package_stop_can_retain_state_when_hardware_cannot_quiesce() {
    RETAINED_STATE_DROPS.store(0, Ordering::Relaxed);
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(RetainedState)
        .expect("install retained state");
    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("retained state stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));

    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };

    assert_eq!(RETAINED_STATE_DROPS.load(Ordering::Relaxed), 0);
    assert_eq!(
        RETAINED_STATE.with_expected(crate::runtime::ExpectedState::Any, |_| ()),
        None
    );

    let mut replacement_info = TestLibInfo::new(0);
    let mut replacement = super::PackageStart::from_lib_info(&mut replacement_info)
        .install_runtime_state(RetainedState)
        .expect("install replacement retained state");
    let replacement_stop = replacement
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("replacement retained state stop hook");
    let replacement_arg = replacement.raw_info_mut().unwrap().arg;
    assert!(replacement.finish_start(true));
    assert_eq!(
        RETAINED_STATE.with_expected(crate::runtime::ExpectedState::Any, |_| ()),
        Some(())
    );
    // SAFETY: `replacement_stop` and `replacement_arg` were installed immediately above.
    unsafe { replacement_stop(replacement_arg) };
    assert_eq!(
        RETAINED_STATE.with_expected(crate::runtime::ExpectedState::Any, |_| ()),
        None
    );
    assert_eq!(RETAINED_STATE_DROPS.load(Ordering::Relaxed), 0);
}

#[test]
fn package_start_initializes_runtime_state_after_installing_it() {
    let _lock = OWNED_STATE_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state_with(OwnedState(37), |state| state.0 = 42)
        .expect("install and init state");

    assert!(!started.raw_info_mut().unwrap().arg.is_null());
    assert_eq!(started.with_runtime_state(|state| state.0), 42);

    let stop = started.raw_info_mut().unwrap().stop_fun.unwrap();
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn failed_package_start_rolls_back_owned_runtime_state() {
    let _lock = OWNED_STATE_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    OWNED_STATE_STOPS.store(0, Ordering::Relaxed);
    OWNED_STATE_DROPS.store(0, Ordering::Relaxed);
    let mut info = TestLibInfo::new(0);
    let started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(OwnedState(37))
        .unwrap();
    assert!(!started.finish_start(false));

    assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
    assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 1);
    assert_eq!(
        OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        None
    );
    assert!(info.stop_fun.is_none());
}

#[test]
fn dropping_stateful_package_start_without_finish_rolls_back_and_allows_reinstall() {
    let _lock = OWNED_STATE_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    OWNED_STATE_STOPS.store(0, Ordering::Relaxed);
    OWNED_STATE_DROPS.store(0, Ordering::Relaxed);
    let mut info = TestLibInfo::new(0);

    {
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(OwnedState(55))
            .expect("install state");
        assert_eq!(started.with_runtime_state(|state| state.0), 55);
        // Drop `started` without calling `finish_start`.
    }

    assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 1);
    assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 1);
    assert!(info.stop_fun.is_none());
    assert_eq!(
        OWNED_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        None
    );

    // Immediately reinstalling proves the `active = 1` startup hold was released.
    let mut reloaded = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(OwnedState(88))
        .expect("reinstall after drop rollback");
    assert_eq!(reloaded.with_runtime_state(|state| state.0), 88);
    let stop = reloaded.raw_info_mut().unwrap().stop_fun.unwrap();
    let arg = reloaded.raw_info_mut().unwrap().arg;
    assert!(reloaded.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
    assert_eq!(OWNED_STATE_STOPS.load(Ordering::Relaxed), 2);
    assert_eq!(OWNED_STATE_DROPS.load(Ordering::Relaxed), 2);
}

#[test]
fn runtime_install_failure_drops_state_before_publishing_loader_metadata() {
    FAILED_STATE_DROPS.store(0, Ordering::Relaxed);
    let mut existing = core::mem::ManuallyDrop::new(FailedState);
    // SAFETY: `existing` stays live until `FAILED_STATE.clear()` below.
    assert!(unsafe { FAILED_STATE.install(&mut existing) });

    let mut info = TestLibInfo::new(0);
    let start = super::PackageStart::from_lib_info(&mut info);

    let result = start.install_runtime_state(FailedState);

    assert_eq!(result.err(), Some(PackageStartError::StateAlreadyInstalled));
    assert_eq!(FAILED_STATE_DROPS.load(Ordering::Relaxed), 1);
    assert!(info.arg.is_null());
    assert!(info.stop_fun.is_none());

    FAILED_STATE.clear();
    assert!(!FAILED_STATE.is_installed());
}

#[test]
fn package_start_reuses_a_loader_slot_with_a_stopped_tombstone() {
    let mut info = TestLibInfo::new(0);

    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(ReloadState)
        .unwrap();
    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("first stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };

    info.stop_fun = None;
    assert_eq!(info.arg, arg);
    let mut reloaded = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(ReloadState)
        .expect("reload into tombstone slot");
    assert!(!reloaded.raw_info_mut().unwrap().arg.is_null());
    assert_ne!(reloaded.raw_info_mut().unwrap().arg, arg);
    let stop = reloaded.raw_info_mut().unwrap().stop_fun.unwrap();
    let arg = reloaded.raw_info_mut().unwrap().arg;
    assert!(reloaded.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn package_start_spawns_threads_with_the_loader_state_identity() {
    unsafe extern "C" fn thread_entry(_arg: *mut core::ffi::c_void) {}

    let bindings = crate::thread::test_support::FakeThreadBindings::new();
    let mut info = TestLibInfo::new(0);
    let (stop, arg) = {
        let mut started = super::PackageStart::from_lib_info(&mut info)
            .install_runtime_state(SpawnState)
            .unwrap();
        let state_arg = started.state.as_ptr() as usize;
        let specs = [
            crate::ThreadSpec::<SpawnState>::from_stateful_entry(
                thread_entry,
                crate::ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
                crate::thread_name!("main"),
            ),
            crate::ThreadSpec::<SpawnState>::from_stateless_entry(
                thread_entry,
                crate::ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
                crate::thread_name!("aux"),
            ),
        ];

        assert_eq!(
            started.spawn_threads_with_bindings(specs, &bindings),
            Ok(())
        );
        assert_eq!(bindings.spawn_args.get(), [state_arg, 0, 0]);
        let stop = (
            started.raw_info_mut().unwrap().stop_fun.unwrap(),
            started.raw_info_mut().unwrap().arg,
        );
        assert!(started.finish_start(true));
        stop
    };
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn package_start_exposes_native_image_identity_internally() {
    let mut info = TestLibInfo::new(0x2000);
    let mut start = super::PackageStart::from_lib_info(&mut info);

    let image = start.native_image().expect("native image");
    assert_eq!(image.rebase_addr(0x31), Some(0x2031));
}

#[test]
fn package_start_clears_custom_config_when_app_data_is_rejected() {
    unsafe extern "C" fn handler(_data: *mut u8, _len: u32) {}

    struct Callback;
    struct Config;
    struct ConfigState;

    static CONFIG_STATE: crate::PackageStateStore<ConfigState> = crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for ConfigState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &CONFIG_STATE
        }
    }

    impl crate::AppDataHandler for Callback {
        type State = ConfigState;

        fn handle(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::AppDataPacket<'_>,
            _: &mut crate::AppDataReply<'_>,
        ) {
        }
    }

    // SAFETY: `handler` has the exact VESC app-data C ABI.
    unsafe impl crate::__macro_support::PackageAppDataCallback for Callback {
        fn image_address() -> usize {
            handler as *const () as usize
        }
    }

    impl crate::StatefulCustomConfigCallback<1> for Config {
        type State = ConfigState;
        type Error = ();

        fn default_config() -> crate::ConfigBytes<'static, 1> {
            crate::ConfigBytes::new(&[0])
        }

        fn current_config(_state: &Self::State) -> crate::ConfigBytes<'_, 1> {
            crate::ConfigBytes::new(&[0])
        }

        fn set_config(
            _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _config: crate::ConfigBytes<'_, 1>,
        ) -> Result<(), Self::Error> {
            Ok(())
        }

        fn config_xml() -> crate::ConfigXml<'static> {
            crate::ConfigXml::new(b"<Config/>")
        }
    }
    crate::firmware_stateful_custom_config_callbacks!(
        test_config_get,
        test_config_set,
        test_config_xml,
        Config,
        1
    );

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::with_set_handler_result(false);
    let mut info = TestLibInfo::new(0x3000);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(ConfigState)
        .unwrap();

    assert_eq!(
        started.register_callbacks_with_bindings::<Config, Callback, 1, _>(&bindings),
        Err(PackageStartError::AppDataHandlerRejected)
    );
    assert_eq!(bindings.custom_config_register_calls.get(), 1);
    assert_eq!(bindings.handler_calls.get(), 1);
    assert_eq!(bindings.custom_config_clear_calls.get(), 1);

    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("second config state stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn app_data_registration_rejects_replacement_until_package_stop() {
    unsafe extern "C" fn handler(_data: *mut u8, _len: u32) {}

    struct State;
    struct Callback;
    static STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &STATE
        }
    }

    impl crate::AppDataHandler for Callback {
        type State = State;

        fn handle(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::AppDataPacket<'_>,
            _: &mut crate::AppDataReply<'_>,
        ) {
        }
    }

    // SAFETY: `handler` has the exact VESC app-data C ABI.
    unsafe impl crate::__macro_support::PackageAppDataCallback for Callback {
        fn image_address() -> usize {
            handler as *const () as usize
        }
    }

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::new();
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(State)
        .unwrap();

    started
        .register_app_data_with_bindings::<Callback, _>(&bindings)
        .expect("first callback registration");
    assert_eq!(
        started.register_app_data_with_bindings::<Callback, _>(&bindings),
        Err(PackageStartError::AppDataHandlerAlreadyRegistered)
    );
    assert_eq!(bindings.handler_calls.get(), 1);

    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("app-data state stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };

    let mut reloaded_info = TestLibInfo::new(0);
    let mut reloaded = super::PackageStart::from_lib_info(&mut reloaded_info)
        .install_runtime_state(State)
        .unwrap();
    reloaded
        .register_app_data_with_bindings::<Callback, _>(&bindings)
        .expect("stop releases app-data registration");
    let stop = reloaded
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("reloaded app-data stop hook");
    let arg = reloaded.raw_info_mut().unwrap().arg;
    assert!(reloaded.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn app_data_registration_checks_runtime_recording_before_calling_firmware() {
    struct State;
    struct Callback;
    static STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &STATE
        }
    }

    impl crate::AppDataHandler for Callback {
        type State = State;

        fn handle(
            _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _packet: crate::AppDataPacket<'_>,
            _reply: &mut crate::AppDataReply<'_>,
        ) {
        }
    }

    // SAFETY: synthetic address used only with `FakeAppDataBindings`, never invoked.
    unsafe impl crate::__macro_support::PackageAppDataCallback for Callback {
        fn image_address() -> usize {
            0x200
        }
    }

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::new();
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(State)
        .unwrap();
    let state_ptr = started.state;
    assert!(STATE.begin_stop(state_ptr));

    assert_eq!(
        started.register_app_data_with_bindings::<Callback, _>(&bindings),
        Err(PackageStartError::AppDataHandlerRejected)
    );
    assert_eq!(bindings.handler_calls.get(), 0);

    let stop = started.raw_info_mut().unwrap().stop_fun.expect("stop hook");
    assert!(!started.finish_start(true));
    STATE.finish_stop(state_ptr);
    // SAFETY: `state_ptr` was boxed by `install_runtime_state` and detached by `finish_stop`.
    drop(unsafe { crate::rust_alloc::boxed::Box::from_raw(state_ptr.as_ptr()) });
    let _ = stop;
}

#[test]
fn custom_config_registration_rejects_replacement_until_package_stop() {
    struct State;
    struct Config;
    static STATE: crate::PackageStateStore<State> = crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &STATE
        }
    }

    impl crate::StatefulCustomConfigCallback<1> for Config {
        type State = State;
        type Error = ();

        fn default_config() -> crate::ConfigBytes<'static, 1> {
            crate::ConfigBytes::new(&[0])
        }

        fn current_config(_: &Self::State) -> crate::ConfigBytes<'_, 1> {
            crate::ConfigBytes::new(&[0])
        }

        fn set_config(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::ConfigBytes<'_, 1>,
        ) -> Result<(), Self::Error> {
            Ok(())
        }

        fn config_xml() -> crate::ConfigXml<'static> {
            crate::ConfigXml::new(b"<Config/>")
        }
    }

    crate::firmware_stateful_custom_config_callbacks!(
        collision_config_get,
        collision_config_set,
        collision_config_xml,
        Config,
        1
    );

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::new();
    let mut info = TestLibInfo::new(0);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(State)
        .unwrap();

    started
        .register_stateful_custom_config_with_bindings::<_, Config, 1>(&bindings)
        .expect("first custom-config registration");
    assert_eq!(
        started.register_stateful_custom_config_with_bindings::<_, Config, 1>(&bindings),
        Err(PackageStartError::CustomConfigHandlerAlreadyRegistered)
    );
    assert_eq!(bindings.custom_config_register_calls.get(), 1);

    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("custom-config state stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn package_start_rejects_custom_config_larger_than_the_firmware_buffer() {
    struct Config;
    struct ConfigState;

    static CONFIG_STATE: crate::PackageStateStore<ConfigState> = crate::PackageStateStore::new();
    static CONFIG: [u8; 511] = [0; 511];

    impl crate::PackageRuntimeState for ConfigState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &CONFIG_STATE
        }
    }

    impl crate::StatefulCustomConfigCallback<511> for Config {
        type State = ConfigState;
        type Error = ();

        fn default_config() -> crate::ConfigBytes<'static, 511> {
            crate::ConfigBytes::new(&CONFIG)
        }

        fn current_config(_state: &Self::State) -> crate::ConfigBytes<'_, 511> {
            crate::ConfigBytes::new(&CONFIG)
        }

        fn set_config(
            _context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _config: crate::ConfigBytes<'_, 511>,
        ) -> Result<(), Self::Error> {
            Ok(())
        }

        fn config_xml() -> crate::ConfigXml<'static> {
            crate::ConfigXml::new(b"<Config/>")
        }
    }
    crate::firmware_stateful_custom_config_callbacks!(
        oversized_config_get,
        oversized_config_set,
        oversized_config_xml,
        Config,
        511
    );

    let bindings = FakeAppDataBindings::new();
    let mut info = TestLibInfo::new(0x3000);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(ConfigState)
        .unwrap();

    assert_eq!(
        started.register_stateful_custom_config_with_bindings::<_, Config, 511>(&bindings),
        Err(PackageStartError::CustomConfigTooLarge)
    );
    assert_eq!(bindings.custom_config_register_calls.get(), 0);
    assert!(!started.finish_start(false));
}

#[test]
fn package_start_registers_typed_imu_callback_from_loader_image() {
    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::new();
    let mut info = TestLibInfo::new(0x3000);
    let image = ffi::NativeImage::from_info(&info);
    let mut started = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(TestImuState)
        .unwrap();

    assert_eq!(
        started.register_imu_read_callback_with_bindings::<TestPackageImuRead, _>(&bindings),
        Ok(())
    );
    assert_eq!(
        started.register_imu_read_callback_with_bindings::<TestPackageImuRead, _>(&bindings),
        Err(PackageStartError::ImuHandlerAlreadyRegistered)
    );
    // C map: Float Out Boy registers `imu_ref_callback` at
    // `third_party/float-out-boy/src/main.c:2454`; VESC stores the resolved pointer
    // at `third_party/vesc/imu/imu.c:581-582`.
    assert_eq!(bindings.imu_read_callback_calls.get(), 1);
    assert_eq!(
        bindings.last_imu_read_callback.get(),
        image.resolve_addr(
            <TestPackageImuRead as crate::__macro_support::PackageImuReadCallback>::image_address()
        )
    );

    let stop = started
        .raw_info_mut()
        .unwrap()
        .stop_fun
        .expect("IMU state stop hook");
    let arg = started.raw_info_mut().unwrap().arg;
    assert!(started.finish_start(true));
    // SAFETY: `stop` and `arg` were installed by `install_runtime_state` above.
    unsafe { stop(arg) };
}

#[test]
fn package_start_rejects_state_install_without_loader_metadata() {
    // SAFETY: `PackageStart::from_raw` explicitly accepts null loader metadata.
    let start = unsafe { super::PackageStart::from_raw(core::ptr::null_mut()) };

    assert_eq!(
        start.install_runtime_state(TestImuState).err(),
        Some(PackageStartError::LoaderUnavailable)
    );
}

#[test]
fn package_start_registers_extensions_from_loader_metadata() {
    use crate::test_support::{FakeBindings, stubs};

    let _lock = INIT_CALL_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut info = TestLibInfo::new(0x2000);
    let bindings = FakeBindings::new();
    let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
    let mut start = super::PackageStart::from_lib_info(&mut info);
    start.install_stop_hook().unwrap();
    let descriptor = crate::ExtensionDescriptor::from_handler(
        crate::extension_name!("ext-start-probe"),
        stubs::extension_handler,
    );

    assert_eq!(
        start.register_extensions_partial_with(&lifecycle, [descriptor]),
        Ok(crate::ExtensionRegistration::new(1, 1))
    );
    assert_eq!(
        start.register_extensions_with(&lifecycle, [descriptor]),
        Ok(())
    );
    assert_eq!(bindings.add_calls.get(), 2);
    assert_eq!(
        bindings.last_name.get(),
        descriptor.name().as_cstr().as_ptr() as usize
    );
    assert_eq!(bindings.last_handler.get(), descriptor.handler() as usize);

    let mut rejected_info = TestLibInfo::new(0x2000);
    let rejecting_bindings = FakeBindings::rejecting();
    let rejecting_lifecycle = crate::lifecycle_core::PackageLifecycle::new(&rejecting_bindings);
    let mut rejecting_start = super::PackageStart::from_lib_info(&mut rejected_info);
    rejecting_start.install_stop_hook().unwrap();

    assert_eq!(
        rejecting_start.register_extensions_partial_with(&rejecting_lifecycle, [descriptor]),
        Ok(crate::ExtensionRegistration::new(1, 0))
    );
    assert_eq!(
        rejecting_start.register_extensions_with(&rejecting_lifecycle, [descriptor]),
        Err(PackageStartError::ExtensionRegistrationIncomplete)
    );
}

#[test]
fn package_start_keeps_an_extension_image_loaded_after_later_failure() {
    use crate::test_support::{FakeBindings, stubs};

    let _lock = INIT_CALL_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut info = TestLibInfo::new(0x2000);
    let bindings = FakeBindings::with_add_results([true, false]);
    let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
    let mut start = super::PackageStart::from_lib_info(&mut info);
    start.install_stop_hook().unwrap();
    let first = crate::ExtensionDescriptor::from_handler(
        crate::extension_name!("ext-start-a"),
        stubs::extension_handler,
    );
    let second = crate::ExtensionDescriptor::from_handler(
        crate::extension_name!("ext-start-b"),
        stubs::extension_handler,
    );

    assert_eq!(
        start.register_extensions_with(&lifecycle, [first, second]),
        Err(PackageStartError::ExtensionRegistrationIncomplete)
    );
    assert!(start.finish_start(false));
}

#[test]
fn package_start_rejects_extensions_before_the_image_is_retained() {
    use crate::test_support::{FakeBindings, stubs};

    let mut info = TestLibInfo::new(0x2000);
    let bindings = FakeBindings::new();
    let lifecycle = crate::lifecycle_core::PackageLifecycle::new(&bindings);
    let mut start = super::PackageStart::from_lib_info(&mut info);
    let descriptor = crate::ExtensionDescriptor::from_handler(
        crate::extension_name!("ext-unretained"),
        stubs::extension_handler,
    );

    assert_eq!(
        start.register_extensions_with(&lifecycle, [descriptor]),
        Err(PackageStartError::PackageNotRetained)
    );
    assert_eq!(bindings.add_calls.get(), 0);
}

mod symbol_free_test_fixtures {
    pub(super) struct StateA;
    pub(super) struct StateB;
    pub(super) struct AppDataA;
    pub(super) struct AppDataB;
    pub(super) struct ImuA;
    pub(super) struct ImuB;
    pub(super) struct ConfigA;
    pub(super) struct ConfigB;

    static STATE_A: crate::PackageStateStore<StateA> = crate::PackageStateStore::new();
    static STATE_B: crate::PackageStateStore<StateB> = crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for StateA {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &STATE_A
        }
    }
    impl crate::PackageRuntimeState for StateB {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &STATE_B
        }
    }
    impl crate::AppDataHandler for AppDataA {
        type State = StateA;
        fn handle(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::AppDataPacket<'_>,
            _: &mut crate::AppDataReply<'_>,
        ) {
        }
    }
    impl crate::AppDataHandler for AppDataB {
        type State = StateB;
        fn handle(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::AppDataPacket<'_>,
            _: &mut crate::AppDataReply<'_>,
        ) {
        }
    }
    impl crate::ImuReadHandler for ImuA {
        type State = StateA;
        fn read(_: &mut crate::StatefulCallbackContext<'_, Self::State>, _: crate::ImuReadSample) {}
    }
    impl crate::ImuReadHandler for ImuB {
        type State = StateB;
        fn read(_: &mut crate::StatefulCallbackContext<'_, Self::State>, _: crate::ImuReadSample) {}
    }
    impl crate::StatefulCustomConfigCallback<1> for ConfigA {
        type State = StateA;
        type Error = ();
        fn default_config() -> crate::ConfigBytes<'static, 1> {
            crate::ConfigBytes::new(&[0])
        }
        fn current_config(_: &Self::State) -> crate::ConfigBytes<'_, 1> {
            crate::ConfigBytes::new(&[0])
        }
        fn set_config(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::ConfigBytes<'_, 1>,
        ) -> Result<(), Self::Error> {
            Ok(())
        }
        fn config_xml() -> crate::ConfigXml<'static> {
            crate::ConfigXml::new(b"<A/>")
        }
    }
    impl crate::StatefulCustomConfigCallback<1> for ConfigB {
        type State = StateB;
        type Error = ();
        fn default_config() -> crate::ConfigBytes<'static, 1> {
            crate::ConfigBytes::new(&[1])
        }
        fn current_config(_: &Self::State) -> crate::ConfigBytes<'_, 1> {
            crate::ConfigBytes::new(&[1])
        }
        fn set_config(
            _: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _: crate::ConfigBytes<'_, 1>,
        ) -> Result<(), Self::Error> {
            Ok(())
        }
        fn config_xml() -> crate::ConfigXml<'static> {
            crate::ConfigXml::new(b"<B/>")
        }
    }

    crate::firmware_stateful_app_data_callback!(AppDataA);
    crate::firmware_stateful_app_data_callback!(AppDataB);
    crate::firmware_imu_read_callback!(ImuA);
    crate::firmware_imu_read_callback!(ImuB);
    crate::firmware_stateful_custom_config_callbacks!(ConfigA, 1);
    crate::firmware_stateful_custom_config_callbacks!(ConfigB, 1);
}

#[test]
fn symbol_free_callback_macros_support_multiple_handlers() {
    use symbol_free_test_fixtures::{
        AppDataA, AppDataB, ConfigA, ConfigB, ImuA, ImuB, StateA, StateB,
    };

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::new();

    let mut info_a = TestLibInfo::new(0x2000);
    let mut started_a = super::PackageStart::from_lib_info(&mut info_a)
        .install_runtime_state(StateA)
        .unwrap();
    assert_eq!(
        started_a.register_app_data_with_bindings::<AppDataA, _>(&bindings),
        Ok(())
    );
    assert_eq!(
        started_a.register_imu_read_callback_with_bindings::<ImuA, _>(&bindings),
        Ok(())
    );
    assert_eq!(
        started_a.register_stateful_custom_config_with_bindings::<_, ConfigA, 1>(&bindings),
        Ok(())
    );
    let stop_a = started_a.raw_info_mut().unwrap().stop_fun.unwrap();
    let arg_a = started_a.raw_info_mut().unwrap().arg;
    assert!(started_a.finish_start(true));
    // SAFETY: `stop_a` and `arg_a` were installed by `install_runtime_state` above.
    unsafe { stop_a(arg_a) };

    let mut info_b = TestLibInfo::new(0x2000);
    let mut started_b = super::PackageStart::from_lib_info(&mut info_b)
        .install_runtime_state(StateB)
        .unwrap();
    assert_eq!(
        started_b.register_app_data_with_bindings::<AppDataB, _>(&bindings),
        Ok(())
    );
    assert_eq!(
        started_b.register_imu_read_callback_with_bindings::<ImuB, _>(&bindings),
        Ok(())
    );
    assert_eq!(
        started_b.register_stateful_custom_config_with_bindings::<_, ConfigB, 1>(&bindings),
        Ok(())
    );
    let stop_b = started_b.raw_info_mut().unwrap().stop_fun.unwrap();
    let arg_b = started_b.raw_info_mut().unwrap().arg;
    assert!(started_b.finish_start(true));
    // SAFETY: `stop_b` and `arg_b` were installed by `install_runtime_state` above.
    unsafe { stop_b(arg_b) };
}

#[test]
fn package_start_macro_supports_auto_install_and_typestate_return() {
    use crate::PackageRuntimeState;

    mod auto_install {
        #[derive(Debug, PartialEq, Eq)]
        pub(super) struct AutoState(pub(super) u32);

        #[allow(clippy::unnecessary_wraps)]
        fn start(
            start: &mut crate::StatefulPackageStart<'_, AutoState>,
        ) -> Result<(), crate::PackageStartError> {
            let value = start.with_runtime_state(|state| state.0);
            assert_eq!(value, 77);
            Ok(())
        }

        crate::package_start!(start, AutoState = AutoState(77));

        pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    }

    mod return_started {
        #[derive(Debug, PartialEq, Eq)]
        pub(super) struct ReturnedState(pub(super) u32);

        fn start(
            start: crate::PackageStart<'_>,
        ) -> Result<crate::StatefulPackageStart<'_, ReturnedState>, crate::PackageStartError>
        {
            start.install_runtime_state(ReturnedState(88))
        }

        crate::package_start!(start, ReturnedState);

        pub(super) fn run(info: &mut crate::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    }

    let mut auto_info = crate::LoaderInfo::new();
    assert!(auto_install::run(&mut auto_info));
    assert_eq!(
        auto_install::AutoState::runtime_store()
            .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        Some(77)
    );
    assert!(auto_info.stop_for_test());

    let mut return_info = crate::LoaderInfo::new();
    assert!(return_started::run(&mut return_info));
    assert_eq!(
        return_started::ReturnedState::runtime_store()
            .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        Some(88)
    );
    assert!(return_info.stop_for_test());
}

#[test]
fn vesc_package_macro_supports_stateless_and_stateful_packages() {
    use crate::PackageRuntimeState;

    mod stateless_pkg {
        pub(super) struct StatelessPkg;

        impl crate::VescPackage for StatelessPkg {
            type State = ();

            fn start(
                start: crate::PackageStart<'_>,
            ) -> Result<crate::StatefulPackageStart<'_, ()>, crate::PackageStartError> {
                start.install_stateless()
            }
        }

        crate::vesc_package!(StatelessPkg, library);
    }

    mod stateful_pkg {
        pub(super) struct PkgState(pub(super) u32);
        pub(super) struct StatefulPkg;

        impl crate::VescPackage for StatefulPkg {
            type State = PkgState;

            fn start(
                start: crate::PackageStart<'_>,
            ) -> Result<crate::StatefulPackageStart<'_, PkgState>, crate::PackageStartError>
            {
                let mut started = start.install_runtime_state(PkgState(12))?;
                started.with_runtime_state_mut(|state| state.0 += 30);
                Ok(started)
            }
        }

        crate::vesc_package!(StatefulPkg, state = PkgState, library);
    }

    let mut stateless_info = crate::LoaderInfo::new();
    let started = <stateless_pkg::StatelessPkg as crate::VescPackage>::start(
        crate::PackageStart::from_info(&mut stateless_info),
    )
    .expect("stateless start");
    assert!(started.finish_start(true));
    assert!(stateless_info.stop_for_test());

    let package = crate::test_support::TestPackage::<stateless_pkg::StatelessPkg>::start()
        .expect("start stateless package through the host lifecycle harness");
    assert!(package.is_state_installed());
    drop(package);
    assert!(!<() as crate::PackageRuntimeState>::runtime_store().is_installed());

    let mut stateful_info = crate::LoaderInfo::new();
    let started = <stateful_pkg::StatefulPkg as crate::VescPackage>::start(
        crate::PackageStart::from_info(&mut stateful_info),
    )
    .expect("stateful start");
    assert!(started.finish_start(true));
    assert_eq!(
        stateful_pkg::PkgState::runtime_store()
            .with_expected(crate::runtime::ExpectedState::Any, |state| state.0),
        Some(42)
    );
    assert!(stateful_info.stop_for_test());
}

#[test]
fn working_area_size_error_converts_to_package_start_error() {
    let error: PackageStartError = crate::ThreadWorkingAreaSize::try_from_bytes(64)
        .unwrap_err()
        .into();
    assert_eq!(error, PackageStartError::ThreadSpawnFailed);
}

#[cfg(feature = "in-place-init")]
#[test]
fn init_in_place_initializes_fields_and_drops_previous_fields_on_error() {
    use core::cell::RefCell;
    use pin_init::PtrPinWith;
    extern crate alloc;
    use alloc::boxed::Box;
    use alloc::vec::Vec;

    struct Inner(u32);

    struct DropRecorder<'a> {
        id: u8,
        log: &'a RefCell<Vec<u8>>,
    }

    impl Drop for DropRecorder<'_> {
        fn drop(&mut self) {
            self.log.borrow_mut().push(self.id);
        }
    }

    struct Composite<'a> {
        first: DropRecorder<'a>,
        inner: Inner,
        second: DropRecorder<'a>,
        third: u32,
    }

    let log = RefCell::new(Vec::new());
    let log_ref = &log;
    {
        let value =
            Box::pin_with::<core::convert::Infallible, _>(crate::init_in_place!(Composite {
                first: DropRecorder {
                    id: 1,
                    log: log_ref
                },
                inner: crate::init_in_place!(Inner(42)),
                second: DropRecorder {
                    id: 2,
                    log: log_ref
                },
                third: 7,
            }))
            .expect("infallible in-place init");
        assert_eq!(value.inner.0, 42);
        assert_eq!(value.third, 7);
        assert!(log.borrow().is_empty());
    }
    assert_eq!(*log.borrow(), [1, 2]);

    log.borrow_mut().clear();
    let failed: Result<core::pin::Pin<Box<Composite<'_>>>, &'static str> =
        Box::pin_with(crate::init_in_place!(Composite {
            first: DropRecorder {
                id: 10,
                log: log_ref
            },
            inner: crate::init_in_place!(Inner(99)),
            second: DropRecorder {
                id: 20,
                log: log_ref
            },
            third: pin_init::init_from_closure(|slot: pin_init::PinUninit<'_, u32>| {
                Err(slot.init_err("boom"))
            }),
        }));
    assert_eq!(failed.err(), Some("boom"));
    // Already-initialized fields must be dropped in reverse order on error.
    assert_eq!(*log.borrow(), [20, 10]);
}

#[test]
fn repeated_in_session_unload_load_cycles_free_state_and_enforce_tombstone_bound() {
    struct CycleState {
        generation: usize,
    }

    static CYCLE_STATE: crate::PackageStateStore<CycleState> = crate::PackageStateStore::new();
    static CYCLE_STOPS: AtomicUsize = AtomicUsize::new(0);
    static CYCLE_DROPS: AtomicUsize = AtomicUsize::new(0);

    impl crate::PackageRuntimeState for CycleState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &CYCLE_STATE
        }

        fn stop(&mut self) -> crate::PackageStopDisposition {
            CYCLE_STOPS.fetch_add(1, Ordering::AcqRel);
            crate::PackageStopDisposition::Drop
        }
    }

    impl Drop for CycleState {
        fn drop(&mut self) {
            CYCLE_DROPS.fetch_add(1, Ordering::AcqRel);
        }
    }

    fn run_cycle_generation(
        info: &mut TestLibInfo,
        generation: usize,
        previous_arg: &mut *mut core::ffi::c_void,
    ) {
        let mut started = super::PackageStart::from_lib_info(info)
            .install_runtime_state(CycleState { generation })
            .expect("start within tombstone generation bound");
        assert_eq!(
            started.with_runtime_state(|state| state.generation),
            generation
        );
        let stop = started
            .raw_info_mut()
            .unwrap()
            .stop_fun
            .expect("stop hook installed");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(!arg.is_null());
        assert_ne!(arg, *previous_arg);
        *previous_arg = arg;

        assert!(started.finish_start(true));
        assert_eq!(
            CYCLE_STATE.with_expected(crate::runtime::ExpectedState::Any, |s| s.generation),
            Some(generation)
        );

        // VESC unloads by invoking `stop_fun(arg)` and setting `stop_fun = NULL`,
        // leaving stale `arg` pointing to the stopped tombstone.
        // SAFETY: `stop` and `arg` were installed by `install_runtime_state`.
        unsafe { stop(arg) };
        info.stop_fun = None;
        assert_eq!(info.arg, arg);
        assert!(!CYCLE_STATE.is_installed());
        assert_eq!(CYCLE_STOPS.load(Ordering::Acquire), generation);
        assert_eq!(CYCLE_DROPS.load(Ordering::Acquire), generation);
        assert_eq!(
            CYCLE_STATE.with_expected(crate::runtime::ExpectedState::Any, |s| s.generation),
            None
        );

        // Simulate a replacement C package clearing `arg = NULL` on unload:
        // trusted host slot metadata must still enforce the per-slot bound.
        if generation == 1 {
            info.arg = core::ptr::null_mut();
        }
    }

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);

    CYCLE_STOPS.store(0, Ordering::Release);
    CYCLE_DROPS.store(0, Ordering::Release);

    let mut info = TestLibInfo::new(0x2000);
    let mut fresh_info = TestLibInfo::new(0x2000);
    let mut previous_arg = core::ptr::null_mut();

    for generation in 1..=crate::MAX_RETAINED_TOMBSTONE_GENERATIONS {
        run_cycle_generation(&mut info, generation, &mut previous_arg);
    }

    // Generation MAX + 1 in the same loader slot fails closed before installing or leaking state.
    let overflow = super::PackageStart::from_lib_info(&mut info)
        .install_runtime_state(CycleState {
            generation: crate::MAX_RETAINED_TOMBSTONE_GENERATIONS + 1,
        })
        .err();
    assert_eq!(
        overflow,
        Some(PackageStartError::ReloadTombstoneLimitReached)
    );
    // The rejected `CycleState` value passed by value is dropped cleanly, while `stop()` did not run.
    assert_eq!(
        CYCLE_STOPS.load(Ordering::Acquire),
        crate::MAX_RETAINED_TOMBSTONE_GENERATIONS
    );
    assert_eq!(
        CYCLE_DROPS.load(Ordering::Acquire),
        crate::MAX_RETAINED_TOMBSTONE_GENERATIONS + 1
    );
    assert!(info.stop_fun.is_none());
    assert_eq!(info.arg, previous_arg);
    assert!(!CYCLE_STATE.is_installed());

    // A fresh loader slot (simulating a LispBM session restart) resets at generation 1.
    let mut fresh_started = super::PackageStart::from_lib_info(&mut fresh_info)
        .install_runtime_state(CycleState { generation: 1 })
        .expect("fresh session starts at generation 1");
    let fresh_stop = fresh_started.raw_info_mut().unwrap().stop_fun.unwrap();
    let fresh_arg = fresh_started.raw_info_mut().unwrap().arg;
    assert!(fresh_started.finish_start(true));
    // SAFETY: `fresh_stop` and `fresh_arg` were installed by `install_runtime_state`.
    unsafe { fresh_stop(fresh_arg) };
}

#[test]
fn late_callbacks_remain_inert_across_multiple_reload_generations() {
    struct MultiGenState {
        gen_tag: u8,
    }
    struct MultiGenCallback;

    static MULTI_GEN_STATE: crate::PackageStateStore<MultiGenState> =
        crate::PackageStateStore::new();

    impl crate::PackageRuntimeState for MultiGenState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &MULTI_GEN_STATE
        }
    }

    impl crate::AppDataHandler for MultiGenCallback {
        type State = MultiGenState;

        fn handle(
            context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            packet: crate::AppDataPacket<'_>,
            reply: &mut crate::AppDataReply<'_>,
        ) {
            let tag = context.with_state(|state| state.gen_tag);
            let mut out = [0_u8; 2];
            out[0] = tag;
            out[1] = packet.as_bytes().first().copied().unwrap_or(0);
            let _ = reply.write(&out);
        }
    }

    // SAFETY: synthetic image address used only with `FakeAppDataBindings`.
    unsafe impl crate::__macro_support::PackageAppDataCallback for MultiGenCallback {
        fn image_address() -> usize {
            0x400
        }
    }

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let bindings = FakeAppDataBindings::new();
    let mut info = crate::LoaderInfo::new();
    info.set_program_address(crate::PackageProgramAddress::new(0x3000));
    let mut gen1_header: Option<*mut core::ffi::c_void> = None;

    for gen_tag in [1_u8, 2_u8, 3_u8] {
        let mut started = super::PackageStart::from_info(&mut info)
            .install_runtime_state(MultiGenState { gen_tag })
            .expect("install generation state");
        started
            .register_app_data_with_bindings::<MultiGenCallback, _>(&bindings)
            .expect("register app-data handler");
        let arg = started.raw_info_mut().unwrap().arg;
        assert!(started.finish_start(true));

        if gen_tag == 1 {
            gen1_header = Some(arg);
        }
        if gen_tag == 2 {
            // While generation 2 is live, stale generation 1 header probes fail closed (`None`)
            // while generation 2's header and callback succeed.
            assert_eq!(
                crate::runtime::probe_live_host_header_for_tests::<MultiGenState>(
                    gen1_header.expect("generation 1 header retained")
                ),
                None
            );
            assert_eq!(
                crate::runtime::probe_live_host_header_for_tests::<MultiGenState>(arg),
                Some(())
            );
        }

        let mut reply_buf = [0_u8; 8];
        let (phases, reply_len) = crate::firmware::invoke_stateful_app_data_handler_with_reply::<
            MultiGenCallback,
        >(&[0xaa], &mut reply_buf)
        .expect("live callback succeeds");
        assert_eq!(phases, 1);
        assert_eq!(reply_len, Some(2));
        assert_eq!(&reply_buf[..2], &[gen_tag, 0xaa]);

        // Unload generation and leave stale `info.arg` tombstone.
        assert!(info.stop_for_test());
        assert_eq!(
            crate::runtime::probe_live_host_header_for_tests::<MultiGenState>(arg),
            None
        );

        // Late callback after stop must be completely inert.
        assert_eq!(
            crate::firmware::invoke_stateful_app_data_handler_with_reply::<MultiGenCallback>(
                &[0xbb],
                &mut reply_buf
            ),
            None
        );
    }
}

#[test]
fn clear_state_before_stop_package_keeps_host_fixtures_stoppable_and_reusable() {
    struct ClearStopState {
        value: u8,
    }
    struct ClearStopCallback;

    static CLEAR_STOP_STATE: crate::PackageStateStore<ClearStopState> =
        crate::PackageStateStore::new();
    static CLEAR_STOP_STOPS: AtomicUsize = AtomicUsize::new(0);
    static CLEAR_STOP_DROPS: AtomicUsize = AtomicUsize::new(0);

    impl crate::PackageRuntimeState for ClearStopState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &CLEAR_STOP_STATE
        }

        fn stop(&mut self) -> crate::PackageStopDisposition {
            CLEAR_STOP_STOPS.fetch_add(1, Ordering::AcqRel);
            crate::PackageStopDisposition::Drop
        }
    }

    impl Drop for ClearStopState {
        fn drop(&mut self) {
            CLEAR_STOP_DROPS.fetch_add(1, Ordering::AcqRel);
        }
    }

    impl crate::AppDataHandler for ClearStopCallback {
        type State = ClearStopState;

        fn handle(
            context: &mut crate::StatefulCallbackContext<'_, Self::State>,
            _packet: crate::AppDataPacket<'_>,
            reply: &mut crate::AppDataReply<'_>,
        ) {
            let value = context.with_state(|state| state.value);
            let _ = reply.write(&[value]);
        }
    }

    // SAFETY: synthetic image address used only with `FakeAppDataBindings`.
    unsafe impl crate::__macro_support::PackageAppDataCallback for ClearStopCallback {
        fn image_address() -> usize {
            0x440
        }
    }

    let _registration_lock = CALLBACK_REGISTRATION_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    CLEAR_STOP_STOPS.store(0, Ordering::Release);
    CLEAR_STOP_DROPS.store(0, Ordering::Release);

    let bindings = FakeAppDataBindings::new();
    let mut info = crate::test_support::LoaderInfo::new();
    info.set_program_address(crate::PackageProgramAddress::new(0x3200));

    let mut started = crate::test_support::package_start(&mut info)
        .install_runtime_state(ClearStopState { value: 11 })
        .expect("install first state");
    started
        .register_app_data_with_bindings::<ClearStopCallback, _>(&bindings)
        .expect("register first callback");
    assert!(started.finish_start(true));

    // Clearing runtime state first must not wedge `stop_package` or slot reuse.
    crate::test_support::clear_state(&CLEAR_STOP_STATE);
    assert!(!CLEAR_STOP_STATE.is_installed());
    assert!(crate::test_support::stop_package(&mut info));
    assert_eq!(CLEAR_STOP_STOPS.load(Ordering::Acquire), 1);
    assert_eq!(CLEAR_STOP_DROPS.load(Ordering::Acquire), 1);
    assert!(!crate::test_support::stop_package(&mut info));

    // Both the loader slot and runtime store are reusable at the next generation.
    let mut restarted = crate::test_support::package_start(&mut info)
        .install_runtime_state(ClearStopState { value: 22 })
        .expect("reuse loader slot after clear_state + stop_package");
    restarted
        .register_app_data_with_bindings::<ClearStopCallback, _>(&bindings)
        .expect("re-register callback after stop_package");
    assert!(restarted.finish_start(true));

    let mut reply_buf = [0_u8; 4];
    let (_, reply_len) = crate::firmware::invoke_stateful_app_data_handler_with_reply::<
        ClearStopCallback,
    >(&[0x01], &mut reply_buf)
    .expect("restarted callback succeeds");
    assert_eq!(reply_len, Some(1));
    assert_eq!(reply_buf[0], 22);

    assert!(crate::test_support::stop_package(&mut info));
    assert_eq!(CLEAR_STOP_STOPS.load(Ordering::Acquire), 2);
    assert_eq!(CLEAR_STOP_DROPS.load(Ordering::Acquire), 2);

    // Direct callback-only fixtures stay clearable and reusable via `install_state` + `clear_state`.
    let mut direct_a = ClearStopState { value: 33 };
    let guard_a = crate::test_support::install_state(&CLEAR_STOP_STATE, &mut direct_a);
    assert!(guard_a.is_some());
    assert!(CLEAR_STOP_STATE.is_installed());
    crate::test_support::clear_state(&CLEAR_STOP_STATE);
    assert!(!CLEAR_STOP_STATE.is_installed());
    drop(guard_a);

    let mut direct_b = ClearStopState { value: 44 };
    let guard_b = crate::test_support::install_state(&CLEAR_STOP_STATE, &mut direct_b);
    assert!(guard_b.is_some());
    assert_eq!(
        crate::test_support::with_installed_state(&CLEAR_STOP_STATE, |s| s.value),
        Some(44)
    );
    drop(guard_b);
    assert!(!CLEAR_STOP_STATE.is_installed());
}
