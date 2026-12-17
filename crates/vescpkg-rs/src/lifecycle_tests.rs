use crate::bindings::LbmBindings;
use crate::extension::{ExtensionDescriptor, ExtensionRegistrationError};
use crate::lifecycle_core::{LbmApi, PackageLifecycle};
use crate::test_support::{FakeBindings, stubs};
use crate::thread::ThreadApi;
use crate::thread::test_support::FakeThreadBindings;
use crate::types::{FirmwareFault, FirmwareFaultId};
use rstest::rstest;
use vescpkg_rs_sys::{ExtensionHandler, LbmValue, LibInfo, NativeImage};

unsafe extern "C" fn stub_handler(_args: *mut u32, _count: u32) -> u32 {
    0
}

struct NumericBindings {
    encoded: LbmValue,
    decoded: i32,
    decoded_float: f32,
}

impl LbmBindings for NumericBindings {
    unsafe fn add_extension(
        &self,
        _name: *const core::ffi::c_char,
        _handler: ExtensionHandler,
    ) -> bool {
        unreachable!("numeric conversion does not register extensions")
    }

    unsafe fn is_number(&self, value: LbmValue) -> bool {
        value == self.encoded
    }

    unsafe fn decode_i32(&self, value: LbmValue) -> i32 {
        assert_eq!(value, self.encoded);
        self.decoded
    }

    unsafe fn decode_f32(&self, value: LbmValue) -> f32 {
        assert_eq!(value, self.encoded);
        self.decoded_float
    }
}

const EXT_HOST_TEST_PROBE_NAME: crate::ExtensionName = crate::extension_name!("ext-c-probe-v12");

fn handler_at_offset(offset: usize) -> ExtensionHandler {
    // SAFETY: host test synthesizes a non-zero synthetic offset for `NativeImage`
    // resolution tests and never invokes the resulting function pointer.
    unsafe { core::mem::transmute(offset) }
}

#[derive(Clone, Copy)]
enum RegistrationMode {
    Accept,
    Reject,
}

#[rstest]
#[case::firmware_reject(
    crate::extension_name!("ext-rust-reject"),
    RegistrationMode::Reject,
    1_usize
)]
#[case::success(
    crate::extension_name!("ext-rust-ok"),
    RegistrationMode::Accept,
    1_usize
)]
fn register_extension_reports_outcome(
    #[case] name: crate::ExtensionName,
    #[case] mode: RegistrationMode,
    #[case] expected_add_calls: usize,
) {
    let bindings = match mode {
        RegistrationMode::Reject => FakeBindings::rejecting(),
        RegistrationMode::Accept => FakeBindings::new(),
    };
    let lifecycle = PackageLifecycle::new(&bindings);
    let descriptor = ExtensionDescriptor::from_handler(name, stub_handler);

    let result = lifecycle.register_extension(descriptor);

    match mode {
        RegistrationMode::Reject => {
            assert_eq!(result, Err(ExtensionRegistrationError::FirmwareRejected));
        }
        RegistrationMode::Accept => assert_eq!(result, Ok(())),
    }
    assert_eq!(bindings.add_calls.get(), expected_add_calls);
}

#[rstest]
#[case::resolve_handler_offset(
    crate::extension_name!("ext-test"),
    0x31_usize,
    0x2000_u32,
    RegistrationMode::Accept,
    true,
    0x2031_usize
)]
#[case::preserve_loaded_handler(
    crate::extension_name!("ext-loaded"),
    0x2031_usize,
    0x2000_u32,
    RegistrationMode::Accept,
    true,
    0x2031_usize
)]
#[case::firmware_reject(
    crate::extension_name!("ext-c-probe-v12"),
    0_usize,
    0x2000_u32,
    RegistrationMode::Reject,
    false,
    0_usize
)]
fn register_extension_from_image_reports_outcome(
    #[case] name: crate::ExtensionName,
    #[case] handler_address: usize,
    #[case] base_addr: u32,
    #[case] mode: RegistrationMode,
    #[case] check_registered_pointers: bool,
    #[case] expected_last_handler: usize,
) {
    let bindings = match mode {
        RegistrationMode::Reject => FakeBindings::rejecting(),
        RegistrationMode::Accept => FakeBindings::new(),
    };
    let lifecycle = PackageLifecycle::new(&bindings);
    let handler = if handler_address == 0 {
        stubs::extension_handler
    } else {
        handler_at_offset(handler_address)
    };
    let descriptor = ExtensionDescriptor::from_handler(name, handler);
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr,
    };

    let image = NativeImage::from_info(&info);
    // SAFETY: test metadata models a loaded image that owns the extension handler.
    let result = unsafe { lifecycle.register_extension_from_image(image, descriptor) };

    match mode {
        RegistrationMode::Accept => assert_eq!(result, Ok(())),
        RegistrationMode::Reject => {
            assert_eq!(result, Err(ExtensionRegistrationError::FirmwareRejected));
            assert_eq!(bindings.add_calls.get(), 1);
        }
    }
    if check_registered_pointers {
        assert_eq!(bindings.last_name.get(), name.as_cstr().as_ptr() as usize);
        assert_eq!(bindings.last_handler.get(), expected_last_handler);
    }
}

#[test]
fn lbm_api_registers_extensions_through_bindings() {
    let api = LbmApi::new(FakeBindings::new());

    assert_eq!(
        api.register_extension(crate::extension_name!("ext-rust-add"), stub_handler),
        Ok(())
    );
}

#[test]
fn lbm_api_converts_only_firmware_numeric_values_to_i32() {
    let encoded = LbmValue(0x2800_0001);
    let api = LbmApi::new(NumericBindings {
        encoded,
        decoded: i32::MAX,
        decoded_float: 4.25,
    });

    assert_eq!(api.decode_number_as_i32(encoded), Some(i32::MAX));
    assert_eq!(api.decode_number_as_i32(LbmValue(0)), None);
    assert_eq!(api.decode_number_as_i32(LbmValue(1)), None);
}

#[test]
fn lbm_api_converts_only_firmware_numeric_values_to_f32() {
    let encoded = LbmValue(0x2800_0001);
    let api = LbmApi::new(NumericBindings {
        encoded,
        decoded: i32::MAX,
        decoded_float: 4.25,
    });

    assert_eq!(api.decode_number_as_f32(encoded), Some(4.25));
    assert_eq!(api.decode_number_as_f32(LbmValue(0)), None);
    assert_eq!(api.decode_number_as_f32(LbmValue(1)), None);
}

#[test]
fn firmware_fault_maps_known_none_and_unknown_raw_values() {
    assert_eq!(FirmwareFault::from_raw_code(0), FirmwareFault::None);
    assert_eq!(
        FirmwareFault::from_raw_code(5),
        FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet)
    );
    assert_eq!(
        FirmwareFaultId::OverTemperatureFet.wire_code().wire_code(),
        5
    );
    assert_eq!(FirmwareFault::from_raw_code(-1), FirmwareFault::Unknown);
    for (code, fault) in [
        (28, FirmwareFaultId::EncoderFault),
        (29, FirmwareFaultId::LowVoltageOutputFault),
        (30, FirmwareFaultId::EncoderSlip),
        (31, FirmwareFaultId::Overspeed),
        (32, FirmwareFaultId::Underspeed),
        (33, FirmwareFaultId::AbsoluteOverspeed),
    ] {
        assert_eq!(
            FirmwareFault::from_raw_code(code),
            FirmwareFault::Active(fault)
        );
        assert_eq!(fault.wire_code().wire_code(), code as u8);
    }
    assert_eq!(FirmwareFault::from_raw_code(256), FirmwareFault::Unknown);
}

#[derive(Default)]
struct GroupTestThread;
#[derive(Default)]
struct GroupTestStatelessThread;
struct GroupTestState(u32);
static GROUP_TEST_STATE: crate::PackageStateStore<GroupTestState> = crate::PackageStateStore::new();

impl crate::PackageRuntimeState for GroupTestState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &GROUP_TEST_STATE
    }
}

impl crate::FirmwareThread for GroupTestThread {
    type State = GroupTestState;

    fn run(self, _ctx: &mut crate::ThreadContext<Self::State>) {}
}

impl crate::StatelessFirmwareThread for GroupTestStatelessThread {
    fn run(self, _ctx: &mut crate::StatelessThreadContext) {}
}

#[test]
fn thread_api_spawns_and_terminates_typed_thread_group() {
    let bindings = FakeThreadBindings::with_spawn_results([0x10, 0x20, 0]);
    let api = ThreadApi::new(&bindings);
    let mut state = GroupTestState(42);

    let threads = api
        .spawn_threads(
            (
                crate::ThreadSpec::<GroupTestState>::stateful::<GroupTestThread, 1_536>(
                    crate::thread_name!("first"),
                ),
                crate::ThreadSpec::<GroupTestState>::stateless::<GroupTestStatelessThread, 1_024>(
                    crate::thread_name!("second"),
                ),
            ),
            core::ptr::NonNull::from(&mut state),
        )
        .expect("thread group");

    assert_eq!(bindings.spawn_calls.get(), 2);
    assert_eq!(bindings.spawn_stacks.get(), [1_536, 1_024, 0]);
    let state_arg = core::ptr::from_mut(&mut state).cast::<core::ffi::c_void>() as usize;
    assert_eq!(bindings.spawn_args.get(), [state_arg, 0, 0]);
    assert_eq!(state.0, 42);

    threads.terminate_reverse(&api);

    assert_eq!(bindings.terminate_calls.get(), 2);
    assert_eq!(bindings.terminated_threads.get(), [0x20, 0x10, 0]);
}

#[test]
fn thread_api_terminates_first_thread_when_second_spawn_fails() {
    let bindings = FakeThreadBindings::with_spawn_results([0x10, 0, 0]);
    let api = ThreadApi::new(&bindings);
    let mut state = GroupTestState(42);

    let threads = api.spawn_threads(
        (
            crate::ThreadSpec::<GroupTestState>::stateful::<GroupTestThread, 1_536>(
                crate::thread_name!("first"),
            ),
            crate::ThreadSpec::<GroupTestState>::stateless::<GroupTestStatelessThread, 1_024>(
                crate::thread_name!("second"),
            ),
        ),
        core::ptr::NonNull::from(&mut state),
    );

    assert_eq!(threads, None);
    assert_eq!(bindings.spawn_calls.get(), 2);
    assert_eq!(bindings.terminate_calls.get(), 1);
    assert_eq!(bindings.terminated_threads.get()[0], 0x10);
}

#[test]
fn register_extensions_from_image_registers_each_descriptor() {
    let bindings = FakeBindings::new();
    let lifecycle = PackageLifecycle::new(&bindings);
    let image = NativeImage::new(0x2000);
    let first =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-a"), stub_handler);
    let second =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-b"), stub_handler);

    assert_eq!(
        // SAFETY: `FakeBindings` records resolved addresses without invoking them.
        unsafe { lifecycle.register_extensions_from_image(image, [first, second]) },
        crate::ExtensionRegistration::new(2, 2)
    );
    assert_eq!(bindings.add_calls.get(), 2);
}

#[test]
fn extension_batch_reports_partial_registration_without_short_circuiting() {
    let bindings = FakeBindings::with_add_results([true, false]);
    let lifecycle = PackageLifecycle::new(&bindings);
    let image = NativeImage::new(0x2000);
    let first =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-a"), stub_handler);
    let second =
        ExtensionDescriptor::from_handler(crate::extension_name!("ext-rust-b"), stub_handler);

    // SAFETY: `FakeBindings` records resolved addresses without invoking them.
    let registration = unsafe { lifecycle.register_extensions_from_image(image, [first, second]) };

    assert_eq!(registration, crate::ExtensionRegistration::new(2, 1));
    assert_eq!(bindings.add_calls.get(), 2);
}

#[test]
fn registers_an_extension_through_the_lifecycle_helper() {
    let bindings = FakeBindings::new();
    let lifecycle = PackageLifecycle::new(&bindings);
    let descriptor =
        ExtensionDescriptor::from_handler(EXT_HOST_TEST_PROBE_NAME, stubs::extension_handler);
    let info = LibInfo {
        stop_fun: None,
        arg: core::ptr::null_mut(),
        base_addr: 0x2000,
    };

    let image = NativeImage::from_info(&info);
    assert_eq!(
        // SAFETY: `FakeBindings` records the resolved handler without invoking it.
        unsafe { lifecycle.register_extension_from_image(image, descriptor) },
        Ok(())
    );
    assert_eq!(bindings.add_calls.get(), 1);
    assert_eq!(
        EXT_HOST_TEST_PROBE_NAME.as_cstr().to_bytes_with_nul(),
        b"ext-c-probe-v12\0"
    );
}
