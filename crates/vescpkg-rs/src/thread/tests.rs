use super::firmware::VESC_MAX_SAFE_SLEEP_MICROS;
#[cfg(feature = "embedded-hal")]
use super::firmware::{VESC_MAX_GUARANTEED_SLEEP_CHUNK_MICROS, VESC_SLEEP_TICK_MICROS};
use super::{
    FirmwareThread, StatelessFirmwareThread, StatelessThreadContext, ThreadApi, ThreadContext,
    ThreadSpec, ThreadWorkingAreaSize, ThreadWorkingAreaSizeError, firmware_thread_entry,
    stateless_firmware_thread_entry,
};
use crate::clock::ClockApi;
use core::ffi::CStr;
use core::ffi::c_void;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use core::time::Duration;
use std::boxed::Box;
use std::sync::Mutex;

use crate::thread::test_support::FakeThreadBindings;
use crate::types::ThreadPriority;
use crate::units::TimestampTicks;

#[test]
fn semantic_clock_capability_hides_binding_shape() {
    let bindings = crate::test_support::FakeAppDataBindings::new();
    let clock = ClockApi::new(&bindings);

    assert_eq!(clock.system_timestamp(), TimestampTicks::from_ticks(0));
}

#[test]
fn semantic_thread_capability_hides_binding_shape() {
    fn accepts_semantic_threads(threads: &impl super::FirmwareThreads) -> bool {
        threads.should_terminate()
    }

    let bindings = FakeThreadBindings::new();
    let threads = ThreadApi::new(&bindings);
    assert!(!accepts_semantic_threads(&threads));
}

#[test]
fn sleep_for_stays_within_vesc_chibios_conversion_range() {
    let zero = FakeThreadBindings::new();
    ThreadApi::new(&zero).sleep_for(Duration::ZERO);
    assert_eq!(zero.sleep_calls.get(), 0);

    let sub_microsecond = FakeThreadBindings::new();
    ThreadApi::new(&sub_microsecond).sleep_for(Duration::from_nanos(1));
    assert_eq!(sub_microsecond.sleep_micros.get()[..2], [1, 0]);

    let overflow = FakeThreadBindings::new();
    ThreadApi::new(&overflow).sleep_for(Duration::from_micros(
        u64::from(VESC_MAX_SAFE_SLEEP_MICROS) + 1,
    ));
    assert_eq!(
        overflow.sleep_micros.get()[..2],
        [VESC_MAX_SAFE_SLEEP_MICROS, 1]
    );

    let direct = FakeThreadBindings::new();
    ThreadApi::new(&direct).sleep_for_micros(u64::from(VESC_MAX_SAFE_SLEEP_MICROS) + 1);
    assert_eq!(
        direct.sleep_micros.get()[..2],
        [VESC_MAX_SAFE_SLEEP_MICROS, 1]
    );

    let one_second = FakeThreadBindings::new();
    ThreadApi::new(&one_second).sleep_for(Duration::from_secs(1));
    assert_eq!(
        one_second.sleep_micros.get()[..3],
        [
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            141_208
        ]
    );

    let two_and_a_half = FakeThreadBindings::new();
    ThreadApi::new(&two_and_a_half).sleep_for(Duration::new(2, 500));
    assert_eq!(
        two_and_a_half.sleep_micros.get()[..5],
        [
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            282_417
        ]
    );
}

#[test]
fn thread_priority_forwards_checked_values_and_reports_absence() {
    let supported = FakeThreadBindings::new();
    let priority = ThreadPriority::try_new(5).expect("priority is in the ABI range");
    assert_eq!(ThreadApi::new(&supported).set_priority(priority), Ok(()));
    assert_eq!(supported.priority_calls.get(), 1);
    assert_eq!(supported.priorities.get()[0], 5);

    let unsupported = FakeThreadBindings::new().with_priority_result(false);
    assert_eq!(
        ThreadApi::new(&unsupported).set_priority(priority),
        Err(super::ThreadError::PriorityUnsupported)
    );
    assert_eq!(unsupported.priority_calls.get(), 1);
}

static RUN_CALLS: AtomicUsize = AtomicUsize::new(0);
static OBSERVED_STATE: AtomicU32 = AtomicU32::new(0);
static RETURNED_STATEFUL_RUNS: AtomicUsize = AtomicUsize::new(0);
static RETURNED_STATELESS_RUNS: AtomicUsize = AtomicUsize::new(0);
static THREAD_ENTRY_TEST_LOCK: Mutex<()> = Mutex::new(());
static THREAD_STATE: crate::PackageStateStore<ThreadState> = crate::PackageStateStore::new();

struct ThreadState(u32);

impl crate::PackageRuntimeState for ThreadState {
    fn runtime_store() -> &'static crate::PackageStateStore<Self> {
        &THREAD_STATE
    }
}

#[derive(Default)]
struct RecordingThread;
#[derive(Default)]
struct RecordingStatelessThread;
#[derive(Default)]
struct ReturningThread;
#[derive(Default)]
struct ReturningStatelessThread;
struct LocalStateThread {
    increment: u32,
}

impl Default for LocalStateThread {
    fn default() -> Self {
        Self { increment: 5 }
    }
}

impl FirmwareThread for LocalStateThread {
    type State = ThreadState;

    fn run(mut self, ctx: &mut ThreadContext<Self::State>) {
        self.increment += 2;
        let _ = ctx.with_state_mut(|state| {
            state.0 += self.increment;
            OBSERVED_STATE.store(state.0, Ordering::SeqCst);
        });
    }
}

impl FirmwareThread for RecordingThread {
    type State = ThreadState;

    fn run(self, ctx: &mut ThreadContext<Self::State>) {
        RUN_CALLS.fetch_add(1, Ordering::SeqCst);
        let _ = ctx.with_state_mut(|state| {
            state.0 += 1;
            OBSERVED_STATE.store(state.0, Ordering::SeqCst);
        });
    }
}

impl StatelessFirmwareThread for RecordingStatelessThread {
    fn run(self, _ctx: &mut StatelessThreadContext) {
        RUN_CALLS.fetch_add(1, Ordering::SeqCst);
    }
}

impl FirmwareThread for ReturningThread {
    type State = ThreadState;

    fn run(self, _ctx: &mut ThreadContext<Self::State>) {
        RETURNED_STATEFUL_RUNS.fetch_add(1, Ordering::SeqCst);
    }
}

impl StatelessFirmwareThread for ReturningStatelessThread {
    fn run(self, _ctx: &mut StatelessThreadContext) {
        RETURNED_STATELESS_RUNS.fetch_add(1, Ordering::SeqCst);
    }
}

#[test]
fn returned_stateful_thread_waits_for_firmware_termination() {
    RETURNED_STATEFUL_RUNS.store(0, Ordering::SeqCst);
    let bindings = FakeThreadBindings::new().with_termination_after_checks(3);
    let threads = ThreadApi::new(&bindings);
    let state = Box::leak(Box::new(ThreadState(0)));

    super::firmware::run_firmware_thread_until_terminated::<ReturningThread>(
        ThreadContext::test(core::ptr::NonNull::from(state)),
        &threads,
    );

    assert_eq!(RETURNED_STATEFUL_RUNS.load(Ordering::SeqCst), 1);
    assert_eq!(bindings.should_terminate_calls.get(), 3);
    assert_eq!(bindings.sleep_calls.get(), 2);
    assert_eq!(bindings.sleep_micros.get()[..2], [1_000, 1_000]);
}

#[test]
fn returned_stateless_thread_waits_for_firmware_termination() {
    RETURNED_STATELESS_RUNS.store(0, Ordering::SeqCst);
    let bindings = FakeThreadBindings::new().with_termination_after_checks(3);
    let threads = ThreadApi::new(&bindings);

    super::firmware::run_stateless_firmware_thread_until_terminated::<ReturningStatelessThread>(
        StatelessThreadContext::with_gpio_leases(None),
        &threads,
    );

    assert_eq!(RETURNED_STATELESS_RUNS.load(Ordering::SeqCst), 1);
    assert_eq!(bindings.should_terminate_calls.get(), 3);
    assert_eq!(bindings.sleep_calls.get(), 2);
    assert_eq!(bindings.sleep_micros.get()[..2], [1_000, 1_000]);
}

#[test]
fn thread_working_area_size_accepts_chibios_minimum_and_float_out_boy_sizes() {
    const MIN_SIZE: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(416);
    const FOB_SIZE: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(3_072);

    assert_eq!(MIN_SIZE.bytes(), 416);
    assert_eq!(FOB_SIZE.usable_stack_bytes(), 2_656);
    assert_eq!(
        ThreadWorkingAreaSize::try_from(1_024).unwrap().bytes(),
        1_024
    );
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(416).unwrap().bytes(),
        416
    );
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(1_024)
            .unwrap()
            .bytes(),
        1_024
    );
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(1_536)
            .unwrap()
            .bytes(),
        1_536
    );
}

#[test]
fn thread_working_area_reports_f407_usable_stack_bytes() {
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(1_536)
            .unwrap()
            .usable_stack_bytes(),
        1_120,
    );
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(3_072)
            .unwrap()
            .usable_stack_bytes(),
        2_656,
    );
}

#[test]
fn thread_working_area_size_rejects_undersized_values() {
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(408),
        Err(ThreadWorkingAreaSizeError::TooSmall)
    );
}

#[test]
fn thread_working_area_size_rejects_misaligned_values() {
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(420),
        Err(ThreadWorkingAreaSizeError::Misaligned)
    );
}

#[test]
fn firmware_thread_entry_returns_without_state() {
    let _guard = THREAD_ENTRY_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    RUN_CALLS.store(0, Ordering::SeqCst);
    OBSERVED_STATE.store(0, Ordering::SeqCst);

    // SAFETY: null `arg` causes `firmware_thread_entry` to return without dereferencing.
    unsafe { firmware_thread_entry::<RecordingThread>(core::ptr::null_mut()) };

    assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 0);
    assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 0);
}

#[test]
fn firmware_thread_entry_passes_typed_state_through_context() {
    let _guard = THREAD_ENTRY_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    RUN_CALLS.store(0, Ordering::SeqCst);
    OBSERVED_STATE.store(0, Ordering::SeqCst);
    let mut state = ThreadState(41);
    let state_ptr = core::ptr::from_mut(&mut state).cast::<c_void>();
    let state_guard = crate::test_support::install_state(&THREAD_STATE, &mut state)
        .expect("install thread state");

    // SAFETY: `state` is the installed live `ThreadState` matching `RecordingThread`.
    unsafe {
        firmware_thread_entry::<RecordingThread>(state_ptr);
    }

    assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
    drop(state_guard);
    assert_eq!(state.0, 42);
    assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 42);
}

#[test]
fn firmware_thread_supports_owned_thread_local_state() {
    let _guard = THREAD_ENTRY_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    OBSERVED_STATE.store(0, Ordering::SeqCst);
    let mut state = ThreadState(10);
    let state_ptr = core::ptr::from_mut(&mut state).cast::<c_void>();
    let state_guard = crate::test_support::install_state(&THREAD_STATE, &mut state)
        .expect("install thread state");

    // SAFETY: `state` is the installed live `ThreadState` matching `LocalStateThread`.
    unsafe {
        firmware_thread_entry::<LocalStateThread>(state_ptr);
    }

    drop(state_guard);
    assert_eq!(state.0, 17);
    assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 17);
}

#[test]
fn stateless_firmware_thread_entry_ignores_raw_arg() {
    let _guard = THREAD_ENTRY_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    RUN_CALLS.store(0, Ordering::SeqCst);
    OBSERVED_STATE.store(0, Ordering::SeqCst);

    // SAFETY: `stateless_firmware_thread_entry` ignores its raw argument pointer.
    unsafe {
        stateless_firmware_thread_entry::<RecordingStatelessThread>(core::ptr::null_mut());
    };

    assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 0);
}

#[test]
fn stateless_firmware_thread_entry_ignores_nonnull_raw_arg() {
    let _guard = THREAD_ENTRY_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    RUN_CALLS.store(0, Ordering::SeqCst);
    OBSERVED_STATE.store(0, Ordering::SeqCst);

    // SAFETY: `stateless_firmware_thread_entry` never dereferences its raw argument.
    unsafe {
        stateless_firmware_thread_entry::<RecordingStatelessThread>(
            core::ptr::without_provenance_mut::<c_void>(0x1234),
        );
    }

    assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(OBSERVED_STATE.load(Ordering::SeqCst), 0);
}

#[test]
fn stateless_thread_context_can_run_without_firmware_context() {
    let _guard = THREAD_ENTRY_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    RUN_CALLS.store(0, Ordering::SeqCst);

    let mut ctx = StatelessThreadContext::with_gpio_leases(None);
    RecordingStatelessThread::init().run(&mut ctx);

    assert_eq!(RUN_CALLS.load(Ordering::SeqCst), 1);
}

#[test]
fn thread_specs_pass_state_only_to_stateful_threads() {
    let bindings = FakeThreadBindings::with_spawn_results([0x1000, 0x2000, 0x3000]);
    let threads = ThreadApi::new(&bindings);
    let first_name = crate::thread_name!("first");
    let second_name = crate::thread_name!("second");
    let third_name = crate::thread_name!("third");
    let specs = [
        ThreadSpec::from_stateful_entry(
            stateless_firmware_thread_entry::<RecordingStatelessThread>,
            ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
            first_name,
        ),
        ThreadSpec::from_stateless_entry(
            stateless_firmware_thread_entry::<RecordingStatelessThread>,
            ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
            second_name,
        ),
        ThreadSpec::from_stateless_entry(
            stateless_firmware_thread_entry::<RecordingStatelessThread>,
            ThreadWorkingAreaSize::try_from_bytes(768).unwrap(),
            third_name,
        ),
    ];
    let entries = specs.map(|spec| spec.entry as usize);
    let mut state = 7_u32;
    let state_arg = core::ptr::from_mut(&mut state).cast::<c_void>() as usize;

    let handles = threads.spawn_threads(specs, core::ptr::NonNull::from(&mut state));

    assert_eq!(
        handles
            .as_ref()
            .and_then(|group| group.handles[0].as_ref())
            .map(super::ThreadHandle::as_ptr),
        Some(0x1000 as *mut c_void)
    );
    assert_eq!(
        handles
            .as_ref()
            .and_then(|group| group.handles[2].as_ref())
            .map(super::ThreadHandle::as_ptr),
        Some(0x3000 as *mut c_void)
    );
    assert_eq!(
        handles
            .as_ref()
            .and_then(|group| group.handles[1].as_ref())
            .map(super::ThreadHandle::as_ptr),
        Some(0x2000 as *mut c_void)
    );
    assert_eq!(bindings.spawn_calls.get(), 3);
    assert_eq!(bindings.spawn_entries.get(), entries);
    assert_eq!(bindings.spawn_stacks.get(), [1_536, 1_024, 768]);
    assert_eq!(
        bindings.spawn_names.get().map(|name| {
            // SAFETY: `spawn_names` records the static NUL-terminated `ThreadName` pointers.
            unsafe { CStr::from_ptr(name) }
        }),
        [
            first_name.as_cstr(),
            second_name.as_cstr(),
            third_name.as_cstr()
        ]
    );
    assert_eq!(bindings.spawn_args.get(), [state_arg, 0, 0]);
    assert_eq!(bindings.terminate_calls.get(), 0);
}

#[test]
fn thread_specs_terminate_started_threads_when_a_later_spawn_fails() {
    let bindings = FakeThreadBindings::with_spawn_results([0x1000, 0x2000, 0]);
    let threads = ThreadApi::new(&bindings);
    let specs = [
        ThreadSpec::from_stateful_entry(
            stateless_firmware_thread_entry::<RecordingStatelessThread>,
            ThreadWorkingAreaSize::try_from_bytes(1_536).unwrap(),
            crate::thread_name!("first"),
        ),
        ThreadSpec::from_stateless_entry(
            stateless_firmware_thread_entry::<RecordingStatelessThread>,
            ThreadWorkingAreaSize::try_from_bytes(1_024).unwrap(),
            crate::thread_name!("second"),
        ),
        ThreadSpec::from_stateless_entry(
            stateless_firmware_thread_entry::<RecordingStatelessThread>,
            ThreadWorkingAreaSize::try_from_bytes(768).unwrap(),
            crate::thread_name!("third"),
        ),
    ];
    let mut state = 7_u32;

    let handles = threads.spawn_threads(specs, core::ptr::NonNull::from(&mut state));

    assert_eq!(handles, None);
    assert_eq!(bindings.spawn_calls.get(), 3);
    assert_eq!(bindings.terminate_calls.get(), 2);
    assert_eq!(bindings.terminated_threads.get(), [0x2000, 0x1000, 0]);
}

#[test]
fn thread_name_exposes_rust_text_without_abi_terminator() {
    let name = crate::thread_name!("Float Out Boy Main");

    assert_eq!(name.as_str(), "Float Out Boy Main");
    assert_eq!(
        super::ThreadName::__from_terminated("Float Out Boy Main\0").map(super::ThreadName::as_str),
        Some("Float Out Boy Main")
    );
    assert!(super::ThreadName::__from_terminated("Float Out Boy Main").is_none());
    assert!(super::ThreadName::__from_terminated("Float Out Boy\0 Main\0").is_none());
}

#[cfg(feature = "embedded-hal")]
#[test]
fn thread_control_implements_embedded_hal_delay_ns() {
    use embedded_hal::delay::DelayNs;

    fn run_delays<D: DelayNs>(delay: &mut D) {
        delay.delay_ns(0);
        delay.delay_ns(1);
        delay.delay_ns(1_001);
        delay.delay_us(100);
        delay.delay_us(2_500);
        delay.delay_ms(1);
        delay.delay_ms(3);
    }

    fn delay_large_nanos<D: DelayNs>(delay: &mut D) {
        delay.delay_ns(u32::MAX);
    }

    fn delay_large_millis<D: DelayNs>(delay: &mut D) {
        delay.delay_ms(4_500_000);
    }

    // Verify `FirmwareThreadControl` satisfies the generic `DelayNs` bound and
    // handles zero-length delays without touching firmware FFI.
    let mut control = super::FirmwareThreadControl::new();
    let control_ref: &mut dyn DelayNs = &mut control;
    control_ref.delay_ns(0);
    control_ref.delay_us(0);
    control_ref.delay_ms(0);

    let bindings = FakeThreadBindings::new();
    let mut threads = ThreadApi::new(&bindings);
    run_delays(&mut threads);
    assert_eq!(bindings.sleep_calls.get(), 6);
    assert_eq!(
        bindings.sleep_micros.get(),
        [
            1 + VESC_SLEEP_TICK_MICROS,
            2 + VESC_SLEEP_TICK_MICROS,
            100 + VESC_SLEEP_TICK_MICROS,
            2_500 + VESC_SLEEP_TICK_MICROS,
            1_000 + VESC_SLEEP_TICK_MICROS,
            3_000 + VESC_SLEEP_TICK_MICROS,
            0,
            0,
        ]
    );

    let max_ns_bindings = FakeThreadBindings::new();
    let mut max_ns_threads = ThreadApi::new(&max_ns_bindings);
    delay_large_nanos(&mut max_ns_threads);
    let total_max_ns_us = u64::from(u32::MAX.div_ceil(1_000));
    let chunk_us = u64::from(VESC_MAX_GUARANTEED_SLEEP_CHUNK_MICROS);
    let expected_max_ns_calls =
        usize::try_from(total_max_ns_us.div_ceil(chunk_us)).expect("chunk count fits usize");
    let expected_max_ns_last = u32::try_from(total_max_ns_us % chunk_us)
        .expect("remainder fits u32")
        + VESC_SLEEP_TICK_MICROS;
    assert_eq!(max_ns_bindings.sleep_calls.get(), expected_max_ns_calls);
    assert_eq!(
        max_ns_bindings.sleep_micros.get(),
        [
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            VESC_MAX_SAFE_SLEEP_MICROS,
            expected_max_ns_last,
        ]
    );

    // 4_500_000 ms exceeds u32::MAX microseconds (4_500_000_000 us) and splits
    // cleanly into overflow-safe chunks while preserving the partial-tick margin.
    let large_ms_bindings = FakeThreadBindings::new();
    let mut large_ms_threads = ThreadApi::new(&large_ms_bindings);
    delay_large_millis(&mut large_ms_threads);
    let expected_large_ms_calls = usize::try_from((4_500_000_u64 * 1_000).div_ceil(chunk_us))
        .expect("chunk count fits usize");
    assert_eq!(large_ms_bindings.sleep_calls.get(), expected_large_ms_calls);
}

#[cfg(feature = "embedded-hal")]
#[test]
fn embedded_hal_delay_satisfies_chibios_worst_case_tick_boundary() {
    use core::cell::Cell;
    use embedded_hal::delay::DelayNs;

    struct ChibiosWorstCaseBindings {
        calls: Cell<usize>,
        min_elapsed_us: Cell<u64>,
    }

    impl super::ThreadBindings for ChibiosWorstCaseBindings {
        unsafe fn spawn(
            &self,
            _entry: super::ThreadEntry,
            _stack_bytes: usize,
            _name: *const core::ffi::c_char,
            _arg: *mut c_void,
        ) -> *mut c_void {
            core::ptr::null_mut()
        }

        fn request_terminate(&self, _thread: super::ThreadHandle) {}

        fn should_terminate(&self) -> bool {
            false
        }

        fn sleep_us(&self, micros: u32) {
            assert!(micros <= VESC_MAX_SAFE_SLEEP_MICROS);
            let scaled = u64::from(micros) * 10_000 + 999_999;
            assert!(u32::try_from(scaled).is_ok());
            let ticks = scaled / 1_000_000;
            // Calling immediately before a periodic 100 us tick edge wakes after
            // `(ticks - 1)` full ticks plus a negligible fraction of the first.
            let min_call_elapsed_us = ticks.saturating_sub(1) * u64::from(VESC_SLEEP_TICK_MICROS);
            self.calls.set(self.calls.get() + 1);
            self.min_elapsed_us
                .set(self.min_elapsed_us.get() + min_call_elapsed_us);
        }

        fn set_priority(&self, _priority: ThreadPriority) -> bool {
            true
        }
    }

    let check = |expected_min_us: u64, run: fn(&mut ThreadApi<&ChibiosWorstCaseBindings>)| {
        let bindings = ChibiosWorstCaseBindings {
            calls: Cell::new(0),
            min_elapsed_us: Cell::new(0),
        };
        let mut threads = ThreadApi::new(&bindings);
        run(&mut threads);
        if expected_min_us == 0 {
            assert_eq!(bindings.calls.get(), 0);
        } else {
            assert!(bindings.calls.get() > 0);
        }
        assert!(
            bindings.min_elapsed_us.get() >= expected_min_us,
            "worst-case sleep {} us fell short of {} us",
            bindings.min_elapsed_us.get(),
            expected_min_us
        );
    };

    check(0, |d| {
        d.delay_ns(0);
        d.delay_us(0);
        d.delay_ms(0);
    });
    check(1, |d| d.delay_ns(1));
    check(100, |d| d.delay_ns(100_000));
    check(101, |d| d.delay_ns(100_001));
    check(100, |d| d.delay_us(100));
    check(101, |d| d.delay_us(101));
    check(1_000, |d| d.delay_ms(1));
    check(500_000, |d| d.delay_ms(500));
    check(1_000_000, |d| d.delay_ms(1_000));
    check(u64::from(u32::MAX.div_ceil(1_000)), |d| {
        d.delay_ns(u32::MAX);
    });
}
