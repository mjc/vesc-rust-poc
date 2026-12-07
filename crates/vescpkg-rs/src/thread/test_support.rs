use super::{ThreadBindings, ThreadEntry, ThreadHandle};
use crate::types::ThreadPriority;
use core::cell::Cell;
use core::ffi::{c_char, c_void};

/// Private fake binding implementation used by SDK tests.
pub(crate) struct FakeThreadBindings {
    /// Number of spawn calls observed.
    pub(crate) spawn_calls: Cell<usize>,
    /// Number of terminate calls observed.
    pub(crate) terminate_calls: Cell<usize>,
    /// Number of should-terminate calls observed.
    pub(crate) should_terminate_calls: Cell<usize>,
    /// Number of sleep calls observed.
    pub(crate) sleep_calls: Cell<usize>,
    /// Number of priority calls observed.
    pub(crate) priority_calls: Cell<usize>,
    /// Spawn stack sizes by call order.
    pub(crate) spawn_stacks: Cell<[usize; 3]>,
    /// Spawn names by call order.
    pub(crate) spawn_names: Cell<[*const c_char; 3]>,
    /// Spawn args by call order.
    pub(crate) spawn_args: Cell<[usize; 3]>,
    /// Spawn entries by call order.
    pub(crate) spawn_entries: Cell<[usize; 3]>,
    /// Terminated thread handles by call order.
    pub(crate) terminated_threads: Cell<[usize; 3]>,
    /// Sleep durations by call order.
    pub(crate) sleep_micros: Cell<[u32; 8]>,
    /// Thread priorities by call order.
    pub(crate) priorities: Cell<[i8; 2]>,
    spawn_results: Cell<[usize; 3]>,
    should_terminate_result: Cell<bool>,
    should_terminate_after_calls: Cell<usize>,
    priority_result: Cell<bool>,
}

impl Default for FakeThreadBindings {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeThreadBindings {
    /// Creates fake thread bindings returning three non-null handles.
    pub fn new() -> Self {
        Self::with_spawn_results([1, 2, 3])
    }

    /// Creates fake thread bindings returning explicit raw spawn handles.
    pub fn with_spawn_results(spawn_results: [usize; 3]) -> Self {
        Self {
            spawn_calls: Cell::new(0),
            terminate_calls: Cell::new(0),
            should_terminate_calls: Cell::new(0),
            sleep_calls: Cell::new(0),
            priority_calls: Cell::new(0),
            spawn_stacks: Cell::new([0, 0, 0]),
            spawn_names: Cell::new([core::ptr::null(), core::ptr::null(), core::ptr::null()]),
            spawn_args: Cell::new([0, 0, 0]),
            spawn_entries: Cell::new([0, 0, 0]),
            terminated_threads: Cell::new([0, 0, 0]),
            sleep_micros: Cell::new([0; 8]),
            priorities: Cell::new([0, 0]),
            spawn_results: Cell::new(spawn_results),
            should_terminate_result: Cell::new(false),
            should_terminate_after_calls: Cell::new(usize::MAX),
            priority_result: Cell::new(true),
        }
    }

    pub(crate) fn with_termination_after_checks(self, checks: usize) -> Self {
        self.should_terminate_after_calls.set(checks);
        self
    }

    pub(crate) fn with_priority_result(self, result: bool) -> Self {
        self.priority_result.set(result);
        self
    }
}

impl ThreadBindings for FakeThreadBindings {
    unsafe fn spawn(
        &self,
        entry: ThreadEntry,
        stack_bytes: usize,
        name: *const c_char,
        arg: *mut c_void,
    ) -> *mut c_void {
        let call = self.spawn_calls.get();
        self.spawn_calls.set(call + 1);
        let index = call.min(2);

        let mut stacks = self.spawn_stacks.get();
        stacks[index] = stack_bytes;
        self.spawn_stacks.set(stacks);

        let mut names = self.spawn_names.get();
        names[index] = name;
        self.spawn_names.set(names);

        let mut args = self.spawn_args.get();
        args[index] = arg as usize;
        self.spawn_args.set(args);

        let mut entries = self.spawn_entries.get();
        entries[index] = entry as usize;
        self.spawn_entries.set(entries);

        self.spawn_results.get()[index] as *mut c_void
    }

    fn request_terminate(&self, thread: ThreadHandle) {
        let call = self.terminate_calls.get();
        self.terminate_calls.set(call + 1);
        let index = call.min(2);
        let mut threads = self.terminated_threads.get();
        threads[index] = thread.as_ptr() as usize;
        self.terminated_threads.set(threads);
    }

    fn should_terminate(&self) -> bool {
        let calls = self.should_terminate_calls.get() + 1;
        self.should_terminate_calls.set(calls);
        self.should_terminate_result.get() || calls >= self.should_terminate_after_calls.get()
    }

    fn sleep_us(&self, micros: u32) {
        let call = self.sleep_calls.get();
        self.sleep_calls.set(call + 1);
        let index = call.min(7);
        let mut sleeps = self.sleep_micros.get();
        sleeps[index] = micros;
        self.sleep_micros.set(sleeps);
    }

    fn set_priority(&self, priority: ThreadPriority) -> bool {
        let call = self.priority_calls.get();
        self.priority_calls.set(call + 1);
        let index = call.min(1);
        let mut priorities = self.priorities.get();
        priorities[index] = priority.as_i8();
        self.priorities.set(priorities);
        self.priority_result.get()
    }
}
