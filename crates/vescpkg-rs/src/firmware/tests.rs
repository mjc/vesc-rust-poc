use core::ffi::c_void;
use core::ptr;
use core::ptr::NonNull;
use std::boxed::Box;

use vescpkg_rs_sys::{LibInfo, NativeImage};

use super::app_data::*;
use super::custom_config::*;
use super::*;

struct AppDataDispatchState {
    handled: bool,
    effect_reentered: bool,
    committed_after_effect: bool,
}

static APP_DATA_DISPATCH_STATE: crate::PackageStateStore<AppDataDispatchState> =
    crate::PackageStateStore::new();
static APP_DATA_DISPATCH_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

impl crate::PackageRuntimeState for AppDataDispatchState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &APP_DATA_DISPATCH_STATE
    }
}

struct AppDataDispatchHandler;

impl AppDataHandler for AppDataDispatchHandler {
    type State = AppDataDispatchState;

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        context.with_state_mut(|state| state.handled = true);
        let effect_reentered = context.with_effects(|_| {
            APP_DATA_DISPATCH_STATE
                .with_expected_mut(crate::runtime::ExpectedState::Any, |state| {
                    state.effect_reentered = true;
                })
                .is_some()
        });
        context.with_state_mut(|state| state.committed_after_effect = effect_reentered);
        if !packet.as_bytes().is_empty() {
            let _ = reply.write(packet.as_bytes());
        }
    }
}

#[test]
fn native_handler_resolution_accepts_offsets_and_loaded_addresses() {
    let info = LibInfo {
        stop_fun: None,
        arg: ptr::null_mut(),
        base_addr: 0x2000,
    };

    assert_eq!(resolve_native_handler_addr(&info, 0xb1), 0x20b1);
    assert_eq!(resolve_native_handler_addr(&info, 0x20b1), 0x20b1);
}

#[test]
fn package_state_returns_none_without_firmware_arg() {
    struct State;

    let bindings = crate::test_support::FakeAppDataBindings::new();
    let prog_addr = crate::PackageProgramAddress::new(0x2000);

    assert!(
        // SAFETY: `FakeAppDataBindings` returns `None` for unset ARG slots.
        unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, prog_addr) }
            .is_none()
    );
}

#[test]
fn package_state_mutates_firmware_arg_state() {
    #[derive(Debug, PartialEq, Eq)]
    struct State {
        value: u32,
    }

    let bindings = crate::test_support::FakeAppDataBindings::new();
    let prog_addr = crate::PackageProgramAddress::new(0x2000);
    let mut state = State { value: 7 };
    bindings
        .app_data_arg
        .set(ptr::from_mut(&mut state).cast::<c_void>() as usize);

    // SAFETY: `app_data_arg` points to the live local `state` for this test.
    let mut state_ptr =
        unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, prog_addr) }
            .expect("state");
    // SAFETY: `state` is exclusively owned by this test and not aliased here.
    unsafe { state_ptr.as_mut() }.value = 9;

    assert_eq!(state, State { value: 9 });
}

#[test]
fn package_arg_contract_matches_vesc_prog_addr_lookup() {
    #[derive(Debug, PartialEq, Eq)]
    struct State {
        value: u32,
    }

    struct FirmwareArgLookup {
        loaded_prog_addr: crate::PackageProgramAddress,
        arg: core::cell::Cell<usize>,
    }

    impl crate::bindings::AppDataBindings for FirmwareArgLookup {
        unsafe fn set_app_data_handler(&self, _handler: vescpkg_rs_sys::AppDataHandler) -> bool {
            true
        }

        unsafe fn clear_app_data_handler(&self) -> bool {
            true
        }

        fn system_time_ticks(&self) -> u32 {
            0
        }

        fn system_time_seconds(&self) -> f32 {
            0.0
        }

        fn timestamp_age_seconds(&self, _timestamp: u32) -> f32 {
            0.0
        }

        fn timer_time_now(&self) -> u32 {
            0
        }

        fn timer_seconds_elapsed_since(&self, _timestamp: u32) -> f32 {
            0.0
        }

        fn arg(&self, prog_addr: crate::PackageProgramAddress) -> Option<crate::PackageArgument> {
            // C map: firmware's `lib_get_arg` searches loaded libraries by
            // `base_addr == prog_addr` and returns the matching `arg` slot at
            // `third_party/vesc/lispBM/lispif_c_lib.c:152-158`.
            (prog_addr == self.loaded_prog_addr)
                .then_some(self.arg.get() as *mut c_void)
                .and_then(core::ptr::NonNull::new)
                .map(crate::PackageArgument::new)
        }

        unsafe fn send_app_data(&self, _data: *const u8, _len: u32) {}
    }

    // C map: native package startup is called with `loaded_libs[i]`, whose
    // `base_addr` was set from the package image address at
    // `third_party/vesc/lispBM/lispif_c_lib.c:1093-1100`.
    let program = crate::PackageProgramAddress::new(0x2000);
    let mut info = LibInfo {
        stop_fun: None,
        arg: ptr::null_mut(),
        base_addr: program.get(),
    };
    let mut state = State { value: 7 };

    info.arg = core::ptr::from_mut(&mut state).cast();

    let bindings = FirmwareArgLookup {
        loaded_prog_addr: crate::PackageProgramAddress::new(info.base_addr),
        arg: core::cell::Cell::new(info.arg as usize),
    };

    // C map: `PROG_ADDR` is `((uint32_t)&prog_ptr)` and `ARG` is
    // `*VESC_IF->get_arg(PROG_ADDR)` at
    // `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`. The Rust SDK keeps
    // that address/pointer plumbing typed as `PackageProgramAddress`,
    // `PackageArgument`, and finally package-owned `State`.
    assert!(
        // SAFETY: mismatched `prog_addr` returns `None` from `FirmwareArgLookup`.
        unsafe {
            crate::bindings::AppDataBindings::arg_state_ptr::<State>(
                &bindings,
                crate::PackageProgramAddress::new(0x2004),
            )
        }
        .is_none()
    );
    // SAFETY: `FirmwareArgLookup` returns the live local `state` pointer for `program`.
    let mut state_ptr =
        unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, program) }
            .expect("package ARG state");
    // SAFETY: `state` is exclusively owned by this test and not aliased here.
    unsafe { state_ptr.as_mut() }.value = 9;

    assert_eq!(state, State { value: 9 });
}

#[test]
fn custom_config_get_buffer_writes_payload_bytes() {
    let mut buffer = [0_u8; 3];
    // SAFETY: `buffer` is an exclusively owned 3-byte array live for `output`.
    let mut output = unsafe { CustomConfigGetBuffer::new(buffer.as_mut_ptr(), buffer.len()) }
        .expect("config output");

    assert_eq!(output.write(ConfigBytes::new(b"abc")), 3);
    assert_eq!(&buffer, b"abc");
    // SAFETY: null pointer is explicitly rejected without dereferencing.
    assert!(unsafe { CustomConfigGetBuffer::new(ptr::null_mut(), 3) }.is_none());
}

#[test]
fn firmware_packet_and_array_helpers_reject_null() {
    // SAFETY: zero-length `lbm_args` returns an empty slice without dereferencing null.
    assert_eq!(unsafe { lbm_args(ptr::null_mut(), 0) }, Some(&[][..]));
    // SAFETY: null non-empty `lbm_args` returns `None` without dereferencing.
    assert!(unsafe { lbm_args(ptr::null_mut(), 1) }.is_none());
    // SAFETY: null `firmware_array` returns `None` without dereferencing.
    assert!(unsafe { firmware_array::<f32, 3>(ptr::null()) }.is_none());

    let values = [1.0_f32, 2.0, 3.0];
    assert_eq!(
        // SAFETY: `values` points to 3 initialized `f32` elements.
        unsafe { firmware_array::<f32, 3>(values.as_ptr()) },
        Some(values)
    );
}

#[test]
fn app_data_packet_accepts_empty_packet() {
    // SAFETY: zero-length packet returns an empty slice without dereferencing null.
    let packet = unsafe { app_data_packet(ptr::null_mut(), 0) }.expect("empty packet is valid");

    assert_eq!(packet.as_bytes(), []);
}

#[test]
fn app_data_packet_accepts_nonempty_packet() {
    let mut bytes = [3_u8, 1, 4];
    // SAFETY: `bytes` points to 3 readable bytes live for `packet`.
    let packet = unsafe {
        app_data_packet(
            bytes.as_mut_ptr(),
            u32::try_from(bytes.len()).unwrap_or(u32::MAX),
        )
    }
    .expect("valid packet");

    assert_eq!(packet.as_bytes(), &[3, 1, 4]);
}

#[test]
fn app_data_packet_rejects_null_nonempty_packet() {
    // SAFETY: null non-empty packet returns `None` without dereferencing.
    assert!(unsafe { app_data_packet(ptr::null_mut(), 3) }.is_none());
}

#[test]
fn app_data_reply_owns_callback_local_bytes() {
    let mut buffer = AppDataReplyBuffer::new();
    let mut callback_local = [101, 31, 4, 2];

    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(reply.write(&callback_local), Ok(()));
    }
    callback_local.fill(0);

    assert_eq!(buffer.as_bytes(), Some(&[101, 31, 4, 2][..]));
}

#[test]
fn app_data_reply_enforces_the_vesc_payload_limit() {
    let mut buffer = AppDataReplyBuffer::new();
    let mut reply = AppDataReply::new(&mut buffer);

    assert_eq!(reply.write(&[0; 511]), Ok(()));
    assert_eq!(
        reply.write(&[0; 512]),
        Err(AppDataReplyError::PayloadTooLarge)
    );
    assert_eq!(reply.write_prefix(&[1, 2, 3], 2), Ok(()));
    assert_eq!(
        reply.write_prefix(&[1, 2, 3], 4),
        Err(AppDataReplyError::SliceOutOfBounds)
    );
    assert_eq!(buffer.as_bytes(), Some(&[1, 2][..]));
}

#[test]
fn app_data_packet_exposes_borrowed_endian_readers() {
    let bytes = [0x12, 0x34, 0x56, 0x78];
    let packet = AppDataPacket::from_bytes(&bytes);

    let mut big_endian = packet.be_reader();
    assert_eq!(big_endian.read_u16(), Ok(0x1234));
    assert_eq!(big_endian.read_u16(), Ok(0x5678));
    assert_eq!(big_endian.read_u8().unwrap_err().remaining(), 0);

    let mut little_endian = packet.le_reader();
    assert_eq!(little_endian.read_u32(), Ok(0x7856_3412));
    assert!(little_endian.is_empty());
}

#[test]
fn app_data_reply_typed_writes_are_endian_correct_and_clear_on_failure() {
    let mut buffer = AppDataReplyBuffer::new();
    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_be(|writer| {
                writer.write_u16(0x1234)?;
                writer.write_f32(1.0)
            }),
            Ok(())
        );
    }
    assert_eq!(buffer.as_bytes(), Some(&[0x12, 0x34, 0x3f, 0x80, 0, 0][..]));

    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_le(|writer| {
                writer.write_u32(0x1234_5678)?;
                Ok(())
            }),
            Ok(())
        );
    }
    assert_eq!(buffer.as_bytes(), Some(&[0x78, 0x56, 0x34, 0x12][..]));

    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_le(|writer| {
                writer.write_bytes(&[0; MAX_APP_DATA_PAYLOAD_LEN])?;
                writer.write_u8(0)
            }),
            Err(AppDataReplyError::Cursor(
                vesc_protocol::buffer::CursorError::new(0, 1)
            ))
        );
    }
    assert!(buffer.as_bytes().is_none());
}

#[test]
fn scratch_mutation_cannot_corrupt_a_staged_reply() {
    let mut buffer = AppDataReplyBuffer::new();
    let mut reply = AppDataReply::new(&mut buffer);
    reply.write(&[9, 8, 7]).unwrap();
    reply
        .with_scratch::<2, _>(|scratch| scratch.fill(0))
        .unwrap();
    assert_eq!(buffer.as_bytes(), None);
}

#[test]
fn rejected_direct_writes_preserve_a_staged_reply() {
    let mut buffer = AppDataReplyBuffer::new();
    let mut reply = AppDataReply::new(&mut buffer);
    reply.write(&[9, 8, 7]).unwrap();
    assert_eq!(
        reply.write(&[0; MAX_APP_DATA_PAYLOAD_LEN + 1]),
        Err(AppDataReplyError::PayloadTooLarge)
    );
    assert_eq!(buffer.as_bytes(), Some(&[9, 8, 7][..]));
}

#[test]
fn prepared_app_data_reply_sends_after_package_state_is_released() {
    let _lock = APP_DATA_DISPATCH_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut state = AppDataDispatchState {
        handled: false,
        effect_reentered: false,
        committed_after_effect: false,
    };
    let _state_guard = crate::test_support::install_state(&APP_DATA_DISPATCH_STATE, &mut state)
        .expect("install dispatch state");
    let source = crate::PackageStateAccess::from_store(&APP_DATA_DISPATCH_STATE);
    let packet = AppDataPacket::from_bytes(&[101, 31]);
    let mut buffer = AppDataReplyBuffer::new();
    let bindings = crate::test_support::FakeAppDataBindings::new();

    let reply = prepare_app_data_reply::<AppDataDispatchHandler>(&source, packet, &mut buffer)
        .expect("prepared reply");
    reply.send_with(|bytes| {
        assert_eq!(bytes, &[101, 31]);
        assert_eq!(
            APP_DATA_DISPATCH_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| {
                (
                    state.handled,
                    state.effect_reentered,
                    state.committed_after_effect,
                )
            }),
            Some((true, true, true))
        );
        assert!(crate::bindings::AppDataBindings::send_app_data_bytes(
            &bindings, bytes,
        ));
    });

    assert_eq!(bindings.send_calls.get(), 1);
    assert_eq!(bindings.last_len.get(), 2);
}

#[test]
fn callback_without_a_reply_clears_the_reused_runtime_buffer() {
    let _lock = APP_DATA_DISPATCH_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut state = AppDataDispatchState {
        handled: false,
        effect_reentered: false,
        committed_after_effect: false,
    };
    let _state_guard = crate::test_support::install_state(&APP_DATA_DISPATCH_STATE, &mut state)
        .expect("install dispatch state");
    let source = crate::PackageStateAccess::from_store(&APP_DATA_DISPATCH_STATE);
    let mut buffer = AppDataReplyBuffer::new();
    AppDataReply::new(&mut buffer)
        .write(&[101, 31])
        .expect("seed stale reply");

    assert!(
        prepare_app_data_reply::<AppDataDispatchHandler>(
            &source,
            AppDataPacket::from_bytes(&[]),
            &mut buffer,
        )
        .is_none()
    );
    assert_eq!(
        APP_DATA_DISPATCH_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| {
            (
                state.handled,
                state.effect_reentered,
                state.committed_after_effect,
            )
        }),
        Some((true, true, true))
    );
    assert!(buffer.as_bytes().is_none());
}

#[test]
fn borrowed_slice_rejects_lengths_larger_than_isize() {
    let data = NonNull::<u8>::dangling().as_ptr();

    // SAFETY: `len = usize::MAX` is rejected before creating any slice from `data`.
    assert!(unsafe { borrowed_slice(data, usize::MAX) }.is_none());
    // SAFETY: `len = usize::MAX` is rejected before creating any mutable slice.
    assert!(unsafe { mutable_bytes(NonNull::<u8>::dangling().as_ptr(), usize::MAX) }.is_none());
}

#[test]
fn custom_config_xml_out_writes_pointer_and_len() {
    let xml = b"<xml/>";
    let mut out = ptr::null_mut();
    let output = CustomConfigXmlOut::new(&raw mut out).expect("xml output");

    assert_eq!(output.return_xml(ConfigXml::new(xml)), 6);
    assert_eq!(out, xml.as_ptr().cast_mut());
    assert!(CustomConfigXmlOut::new(ptr::null_mut()).is_none());
}

#[test]
fn register_custom_config_callbacks_from_image_resolves_explicit_symbols() {
    use crate::PackageStateStore;
    use crate::test_support::FakeAppDataBindings;

    struct State;
    struct TestCustomConfig;

    static RUNTIME: PackageStateStore<State> = PackageStateStore::new();

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static PackageStateStore<Self> {
            &RUNTIME
        }
    }

    impl StatefulCustomConfigCallback<3> for TestCustomConfig {
        type State = State;
        type Error = ();

        fn default_config() -> ConfigBytes<'static, 3> {
            ConfigBytes::new(b"abc")
        }

        fn current_config(_state: &Self::State) -> ConfigBytes<'_, 3> {
            ConfigBytes::new(b"abc")
        }

        fn set_config(
            _context: &mut StatefulCallbackContext<'_, Self::State>,
            _config: ConfigBytes<'_, 3>,
        ) -> Result<(), Self::Error> {
            Ok(())
        }

        fn config_xml() -> ConfigXml<'static> {
            ConfigXml::new(b"<x/>")
        }
    }

    // SAFETY: unit-test implementation provides dummy addresses never invoked by firmware.
    unsafe impl PackageCustomConfigCallback<3> for TestCustomConfig {
        fn image_addresses() -> (usize, usize, usize) {
            (0, 0, 0)
        }
    }

    let bindings = FakeAppDataBindings::new();
    let image = NativeImage::new(0x2000);
    let get_cfg = stateful_custom_config_get::<TestCustomConfig, 3>;
    let set_cfg = stateful_custom_config_set::<TestCustomConfig, 3>;
    let get_cfg_xml = stateful_custom_config_xml::<TestCustomConfig, 3>;

    // SAFETY: `FakeAppDataBindings` records the resolved pointers without invoking them.
    unsafe {
        register_custom_config_callbacks_from_image(
            &bindings,
            image,
            get_cfg,
            set_cfg,
            get_cfg_xml,
        );
    };
    assert_eq!(bindings.custom_config_register_calls.get(), 1);
    assert_eq!(
        bindings.last_custom_config_get.get(),
        image.resolve_addr(get_cfg as *const () as usize)
    );
    assert_eq!(
        bindings.last_custom_config_set.get(),
        image.resolve_addr(set_cfg as *const () as usize)
    );
    assert_eq!(
        bindings.last_custom_config_xml.get(),
        image.resolve_addr(get_cfg_xml as *const () as usize)
    );
}

#[test]
fn stateful_custom_config_trampolines_validate_and_update_state() {
    use crate::PackageStateStore;
    use crate::types::CustomConfigImage;

    #[derive(Debug, PartialEq, Eq)]
    struct State {
        config: CustomConfigImage<5>,
        effect_reentered: bool,
        committed_after_effect: bool,
    }

    struct TestCustomConfig;

    static SLOT: PackageStateStore<State> = PackageStateStore::new();

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static PackageStateStore<Self> {
            &SLOT
        }
    }

    impl StatefulCustomConfigCallback<5> for TestCustomConfig {
        type State = State;
        type Error = ();

        fn default_config() -> ConfigBytes<'static, 5> {
            ConfigBytes::new(&[1, 2, 3, 4, 0])
        }

        fn current_config(state: &Self::State) -> ConfigBytes<'_, 5> {
            ConfigBytes::new(state.config.as_bytes())
        }

        fn set_config(
            context: &mut StatefulCallbackContext<'_, Self::State>,
            config: ConfigBytes<'_, 5>,
        ) -> Result<(), Self::Error> {
            let config =
                CustomConfigImage::from_serialized(config.as_bytes(), [1, 2, 3, 4]).ok_or(())?;
            context.with_state_mut(|state| state.config = config);
            let effect_reentered = context.with_effects(|_| {
                SLOT.with_expected_mut(crate::runtime::ExpectedState::Any, |state| {
                    state.effect_reentered = true;
                })
                .is_some()
            });
            context.with_state_mut(|state| state.committed_after_effect = effect_reentered);
            Ok(())
        }

        fn config_xml() -> ConfigXml<'static> {
            ConfigXml::new(b"<typed/>")
        }
    }

    // SAFETY: unit-test implementation provides dummy addresses never invoked by firmware.
    unsafe impl PackageCustomConfigCallback<5> for TestCustomConfig {
        fn image_addresses() -> (usize, usize, usize) {
            (0, 0, 0)
        }
    }

    let state = Box::leak(Box::new(State {
        config: CustomConfigImage::from_raw_bytes([1, 2, 3, 4, 9]),
        effect_reentered: false,
        committed_after_effect: false,
    }));
    // SAFETY: `state` is leaked and stays live until `SLOT.clear()` below.
    assert!(unsafe { SLOT.install(state) });

    let mut out = [0_u8; 5];
    assert_eq!(
        // SAFETY: `out` points to 5 writable bytes for this trampoline call.
        unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), true) },
        5
    );
    assert_eq!(out, [1, 2, 3, 4, 0]);

    assert_eq!(
        // SAFETY: `out` points to 5 writable bytes for this trampoline call.
        unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), false) },
        5
    );
    assert_eq!(out, [1, 2, 3, 4, 9]);
    assert_eq!(
        // SAFETY: null buffer is rejected by `stateful_custom_config_get` without dereferencing.
        unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(ptr::null_mut(), false) },
        0
    );

    let mut incoming = [1_u8, 2, 3, 4, 7];
    // SAFETY: `incoming` points to 5 readable bytes for this trampoline call.
    assert!(unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(incoming.as_mut_ptr()) });
    assert_eq!(state.config.as_bytes(), &[1, 2, 3, 4, 7]);
    assert!(state.effect_reentered);
    assert!(state.committed_after_effect);
    // SAFETY: null buffer is rejected by `stateful_custom_config_set` without dereferencing.
    assert!(!unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(ptr::null_mut()) });
    assert_eq!(state.config.as_bytes(), &[1, 2, 3, 4, 7]);

    incoming[0] = 9;
    // SAFETY: `incoming` points to 5 readable bytes for this trampoline call.
    assert!(!unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(incoming.as_mut_ptr()) });
    assert_eq!(state.config.as_bytes(), &[1, 2, 3, 4, 7]);

    SLOT.clear();
}

#[test]
fn stateful_custom_config_callback_validates_loader_state_identity() {
    use crate::types::CustomConfigImage;
    use crate::{PackageStateAccess, PackageStateStore};
    use core::ptr::NonNull;
    use core::sync::atomic::{AtomicPtr, Ordering};

    #[derive(Debug, PartialEq, Eq)]
    struct State {
        config: CustomConfigImage<5>,
    }

    struct TestCustomConfig;

    static RUNTIME: PackageStateStore<State> = PackageStateStore::new();
    static FALLBACK: AtomicPtr<State> = AtomicPtr::new(ptr::null_mut());

    unsafe fn fallback_state() -> Option<NonNull<State>> {
        NonNull::new(FALLBACK.load(Ordering::Acquire))
    }

    impl crate::PackageRuntimeState for State {
        fn runtime_store() -> &'static PackageStateStore<Self> {
            &RUNTIME
        }
    }

    impl StatefulCustomConfigCallback<5> for TestCustomConfig {
        type State = State;
        type Error = ();

        fn default_config() -> ConfigBytes<'static, 5> {
            ConfigBytes::new(&[1, 2, 3, 4, 0])
        }

        fn current_config(state: &Self::State) -> ConfigBytes<'_, 5> {
            ConfigBytes::new(state.config.as_bytes())
        }

        fn set_config(
            context: &mut StatefulCallbackContext<'_, Self::State>,
            config: ConfigBytes<'_, 5>,
        ) -> Result<(), Self::Error> {
            let config =
                CustomConfigImage::from_serialized(config.as_bytes(), [1, 2, 3, 4]).ok_or(())?;
            context.with_state_mut(|state| state.config = config);
            Ok(())
        }

        fn config_xml() -> ConfigXml<'static> {
            ConfigXml::new(b"<source/>")
        }
    }

    // SAFETY: unit-test implementation returns the test `FALLBACK` state pointer.
    unsafe impl PackageCustomConfigCallback<5> for TestCustomConfig {
        fn state_source() -> PackageStateAccess<'static, Self::State> {
            // SAFETY: `fallback_state` returns null or the leaked `runtime_state` below.
            unsafe { crate::__macro_support::__package_state_access(&RUNTIME, fallback_state) }
        }

        fn image_addresses() -> (usize, usize, usize) {
            (0, 0, 0)
        }
    }

    // C map: package callbacks recover loader-owned state through
    // `ARG(PROG_ADDR)` at `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`;
    // VESC resolves that package argument at
    // `third_party/vesc/lispBM/lispif_c_lib.c:151-158`. The Rust runtime
    // slot and loader ARG must identify the same firmware-owned state.
    let runtime_state = Box::leak(Box::new(State {
        config: CustomConfigImage::from_raw_bytes([1, 2, 3, 4, 9]),
    }));
    // SAFETY: `runtime_state` is leaked and remains live until `RUNTIME.clear()` below.
    assert!(unsafe { RUNTIME.install(runtime_state) });
    FALLBACK.store(core::ptr::from_mut(runtime_state), Ordering::Release);

    let mut out = [0_u8; 5];
    assert_eq!(
        // SAFETY: `out` points to 5 writable bytes for this trampoline call.
        unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), false) },
        5
    );
    assert_eq!(out, [1, 2, 3, 4, 9]);

    let mut incoming = [1_u8, 2, 3, 4, 7];
    // SAFETY: `incoming` points to 5 readable bytes for this trampoline call.
    assert!(unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(incoming.as_mut_ptr()) });
    assert_eq!(runtime_state.config.as_bytes(), &[1, 2, 3, 4, 7]);

    RUNTIME.clear();
    assert_eq!(
        // SAFETY: `out` points to 5 writable bytes; runtime is cleared so this returns 0.
        unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), false) },
        0
    );
    // SAFETY: null buffer is rejected without dereferencing.
    assert!(!unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(ptr::null_mut()) });

    FALLBACK.store(ptr::null_mut(), Ordering::Release);
}

#[test]
fn app_data_reply_write_with_scratch_stages_bounded_lengths() {
    let mut buffer = AppDataReplyBuffer::new();
    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_with_scratch::<4>(|_| None),
            Ok(AppDataReplyOutcome::NoReply)
        );
        assert_eq!(
            reply.write_with_scratch::<4>(|_| Some(5)),
            Err(AppDataReplyError::SliceOutOfBounds)
        );
        assert_eq!(
            reply.write_with_scratch::<{ MAX_APP_DATA_PAYLOAD_LEN + 1 }>(|_| Some(1)),
            Err(AppDataReplyError::SliceOutOfBounds)
        );
        assert_eq!(
            reply.write_with_scratch::<4>(|scratch| {
                scratch[..3].copy_from_slice(&[7, 8, 9]);
                Some(3)
            }),
            Ok(AppDataReplyOutcome::Staged)
        );
        assert_eq!(
            reply.write_with_scratch::<4>(|scratch| {
                scratch[0] = 0;
                None
            }),
            Ok(AppDataReplyOutcome::NoReply)
        );
    }
    assert_eq!(buffer.as_bytes(), None);

    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_with_scratch::<4>(|scratch| {
                scratch[..3].copy_from_slice(&[7, 8, 9]);
                Some(3)
            }),
            Ok(AppDataReplyOutcome::Staged)
        );
    }
    assert_eq!(buffer.as_bytes(), Some(&[7, 8, 9][..]));
}

#[test]
fn app_data_reply_write_with_packet_writer_stages_and_detects_overflow() {
    let mut buffer = AppDataReplyBuffer::new();
    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_with(|writer| {
                assert!(writer.push_u8(101));
                let count_idx = writer.len();
                assert!(writer.push_u8(0));
                assert!(writer.push_u32_be(0x0102_0304));
                assert!(writer.set_u8(count_idx, 9));
            }),
            Ok(())
        );
    }
    assert_eq!(buffer.as_bytes(), Some(&[101, 9, 1, 2, 3, 4][..]));

    {
        let mut reply = AppDataReply::new(&mut buffer);
        assert_eq!(
            reply.write_with(|writer| {
                assert!(writer.extend_from_slice(&[1; MAX_APP_DATA_PAYLOAD_LEN]));
                assert!(!writer.push_u8(2));
            }),
            Err(AppDataReplyError::PayloadTooLarge)
        );
    }
    assert_eq!(buffer.as_bytes(), None);
}
