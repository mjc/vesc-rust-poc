use super::{LispArgs, LispValue, StatefulLbmExtension, stateful_lbm_extension_handler};
use crate::{PackageRuntimeState, PackageStateStore};

#[derive(Debug, PartialEq, Eq)]
struct State {
    calls: u32,
}

struct TestExtension;

struct IntegerExtension;

struct EchoIntegerExtension;

static SLOT: PackageStateStore<State> = PackageStateStore::new();
static SLOT_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &SLOT
    }
}

impl StatefulLbmExtension for TestExtension {
    type State = State;

    fn call(state: &mut Self::State, args: LispArgs<'_>) -> LispValue {
        state.calls += 1;
        let _ = args;
        LispValue::true_value()
    }
}

impl super::LbmExtension for IntegerExtension {
    fn call(_args: LispArgs<'_>) -> LispValue {
        LispValue::try_from(42).unwrap()
    }
}

impl super::LbmExtension for EchoIntegerExtension {
    fn call(args: LispArgs<'_>) -> LispValue {
        args.get(0)
            .and_then(LispValue::decode_i32_exact)
            .and_then(|value| LispValue::try_from(value).ok())
            .unwrap_or_else(LispValue::nil)
    }
}

#[test]
fn stateful_lbm_extension_handler_passes_package_state() {
    let _lock = SLOT_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 0) },
        0
    );

    let mut state = State { calls: 0 };
    let state_guard =
        crate::test_support::install_state(&SLOT, &mut state).expect("install extension state");

    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 0) },
        super::LBM_TRUE
    );
    drop(state_guard);
    assert_eq!(state, State { calls: 1 });
}

#[test]
fn typed_lisp_integer_keeps_device_encoding_inside_the_sdk() {
    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { super::lbm_extension_handler::<IntegerExtension>(core::ptr::null_mut(), 0) },
        super::encode_integer(42),
    );
}

#[test]
fn typed_lisp_integer_rejects_values_outside_the_immediate_payload() {
    assert!(LispValue::try_from(super::LBM_INT_MIN).is_ok());
    assert!(LispValue::try_from(super::LBM_INT_MAX).is_ok());
    assert!(LispValue::try_from(super::LBM_INT_MIN - 1).is_err());
    assert!(LispValue::try_from(super::LBM_INT_MAX + 1).is_err());
}

#[test]
fn typed_lisp_args_decode_device_integer_encoding() {
    let mut args = [super::encode_integer(37)];
    assert_eq!(
        // SAFETY: `args` points to `args.len()` live `u32` values for this call.
        unsafe {
            super::lbm_extension_handler::<EchoIntegerExtension>(
                args.as_mut_ptr().cast(),
                u32::try_from(args.len()).unwrap_or(u32::MAX),
            )
        },
        super::encode_integer(37),
    );
}

#[test]
fn typed_lisp_args_reject_non_integer_values() {
    let mut values = [0_u32];
    let args = super::LispArgs::from_raw(
        values.as_mut_ptr(),
        u32::try_from(values.len()).unwrap_or(u32::MAX),
    )
    .expect("valid arguments");

    assert_eq!(args.get(0).and_then(LispValue::decode_i32_exact), None);
}

#[test]
fn typed_lisp_args_iterate_without_exposing_firmware_storage() {
    let mut values = [super::encode_integer(7), super::encode_integer(-3)];
    let args = super::LispArgs::from_raw(values.as_mut_ptr(), values.len() as u32)
        .expect("valid arguments");

    let mut iter = args.iter().map(LispValue::decode_i32_exact);
    assert_eq!(iter.next(), Some(Some(7)));
    assert_eq!(iter.next(), Some(Some(-3)));
    assert_eq!(iter.next(), None);
}

#[test]
fn extension_handlers_return_canonical_nil_for_invalid_arguments() {
    let _lock = SLOT_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let nil = LispValue::nil().raw().0;

    assert_eq!(
        // SAFETY: `lbm_extension_handler` rejects null non-empty `args` without dereferencing.
        unsafe { super::lbm_extension_handler::<EchoIntegerExtension>(core::ptr::null_mut(), 1) },
        nil
    );
    assert_eq!(
        // SAFETY: `stateful_lbm_extension_handler` rejects null non-empty `args` without dereferencing.
        unsafe { super::stateful_lbm_extension_handler::<TestExtension>(core::ptr::null_mut(), 1) },
        nil
    );
}

#[test]
fn stateless_extension_descriptor_invokes_plain_function_and_closure() {
    fn add_one(args: LispArgs<'_>) -> LispValue {
        args.get(0)
            .and_then(LispValue::decode_i32_exact)
            .and_then(|value| value.checked_add(1))
            .and_then(|value| LispValue::try_from(value).ok())
            .unwrap_or_else(LispValue::error_value)
    }

    let fn_desc: super::ExtensionDescriptor =
        super::ExtensionDescriptor::stateless(crate::extension_name!("ext-fn"), add_one);
    let closure_desc: super::ExtensionDescriptor =
        super::ExtensionDescriptor::stateless(crate::extension_name!("ext-closure"), |args| {
            if args.is_empty() {
                LispValue::true_value()
            } else {
                LispValue::nil()
            }
        });

    let mut arg = [super::encode_integer(41)];
    assert_eq!(
        // SAFETY: `arg` points to 1 live `u32` value for this call.
        unsafe { (fn_desc.handler())(arg.as_mut_ptr(), 1) },
        super::encode_integer(42)
    );
    assert_eq!(
        // SAFETY: the handler rejects null non-empty `args` without dereferencing.
        unsafe { (fn_desc.handler())(core::ptr::null_mut(), 1) },
        LispValue::nil().raw().0
    );
    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { (closure_desc.handler())(core::ptr::null_mut(), 0) },
        super::LBM_TRUE
    );
}

#[test]
fn extension_name_exposes_rust_text_without_abi_terminator() {
    let name = crate::extension_name!("ext-example");

    assert_eq!(name.as_str(), "ext-example");
    assert_eq!(
        super::ExtensionName::__from_terminated("ext-example\0").map(super::ExtensionName::as_str),
        Some("ext-example")
    );
    assert!(super::ExtensionName::__from_terminated("ext-example").is_none());
    assert!(super::ExtensionName::__from_terminated("ext\0-example\0").is_none());
}

#[test]
fn infallible_conversions_and_tuple_codecs_round_trip() {
    assert_eq!(LispValue::from(true), LispValue::true_value());
    assert_eq!(LispValue::from(false), LispValue::nil());
    assert_eq!(LispValue::from(-320_i16).decode_i32_exact(), Some(-320));
    assert_eq!(LispValue::from(65_000_u16).decode_u32_exact(), Some(65_000));
    assert_eq!(
        LispValue::try_from_immediate_i28(42),
        Ok(LispValue::from(42_i16))
    );
    assert!(LispValue::try_from_immediate_i28(super::LBM_INT_MAX + 1).is_err());

    let mut raw = [
        super::LBM_TRUE,
        0_u32,
        super::LBM_TRUE,
        0_u32,
        super::LBM_TRUE,
        0_u32,
        super::LBM_TRUE,
    ];
    let args = super::LispArgs::from_raw(raw.as_mut_ptr(), raw.len() as u32).unwrap();
    assert_eq!(args.extract::<(bool, bool)>(), None);
    assert_eq!(
        args.extract_prefix::<(bool, bool, bool, bool, bool, bool)>(),
        Some((true, false, true, false, true, false))
    );
    assert_eq!(
        args.extract::<(bool, bool, bool, bool, bool, bool, LispValue)>(),
        Some((
            true,
            false,
            true,
            false,
            true,
            false,
            LispValue::true_value()
        ))
    );
    assert_eq!(LispArgs::empty().extract::<()>(), Some(()));
    assert_eq!(args.extract_prefix::<()>(), Some(()));
}

#[test]
fn stateful_fn_extension_descriptor_invokes_function_and_closure() {
    fn bump(state: &mut State, args: LispArgs<'_>) -> LispValue {
        let delta = args
            .extract::<(LispValue,)>()
            .and_then(|(value,)| value.decode_u32_exact())
            .unwrap_or(1);
        state.calls += delta;
        LispValue::from(u16::try_from(state.calls).unwrap_or(u16::MAX))
    }

    let _lock = SLOT_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut state = State { calls: 0 };
    let state_guard =
        crate::test_support::install_state(&SLOT, &mut state).expect("install extension state");

    let fn_desc =
        super::ExtensionDescriptor::<State>::stateful_fn(crate::extension_name!("ext-bump"), bump);
    let closure_desc = super::ExtensionDescriptor::<State>::stateful_fn(
        crate::extension_name!("ext-reset"),
        |state, _args| {
            state.calls = 0;
            LispValue::from(true)
        },
    );
    assert!(fn_desc.is_stateful());
    assert!(closure_desc.is_stateful());

    let mut arg = [super::encode_integer(4)];
    assert_eq!(
        // SAFETY: `arg` points to 1 live `u32` value for this call.
        unsafe { (fn_desc.handler())(arg.as_mut_ptr(), 1) },
        super::encode_integer(4)
    );
    assert_eq!(
        crate::test_support::with_installed_state(&SLOT, |state| state.calls),
        Some(4)
    );
    assert_eq!(
        // SAFETY: `arg_count == 0` so the handler does not dereference null `args`.
        unsafe { (closure_desc.handler())(core::ptr::null_mut(), 0) },
        super::LBM_TRUE
    );
    drop(state_guard);
    assert_eq!(state, State { calls: 0 });
}
