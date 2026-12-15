#![forbid(unsafe_code)]

use core::marker::PhantomData;
use core::time::Duration;

use super::{FirmwareThread, FirmwareThreads, ThreadContext};

pub(crate) const MIN_WORKER_SLEEP: Duration = crate::TickDuration::RESOLUTION;

/// A stateful firmware worker whose one-time initialization and bounded
/// iteration are separated from the firmware sleep/termination loop so both
/// STM32 firmware and host `FirmwareTest` execute the exact same code.
pub trait Worker: Sized {
    /// Package runtime state owned by this package.
    type State: crate::PackageRuntimeState;

    /// Initialize worker-local state once when the thread starts.
    /// Return `None` to exit before running any iterations.
    fn start(ctx: &mut ThreadContext<Self::State>) -> Option<Self>;

    /// Optional delay before the first iteration (defaults to `Duration::ZERO`).
    fn initial_sleep(&self) -> Duration {
        Duration::ZERO
    }

    /// Execute one bounded worker iteration and return the delay before the
    /// next iteration, or `None` to terminate the worker loop. A non-`None`
    /// delay sleeps for at least one firmware tick (100 µs).
    fn step(&mut self, ctx: &mut ThreadContext<Self::State>) -> Option<Duration>;
}

/// Firmware thread adapter for a bounded [`Worker`].
pub struct WorkerThread<W>(PhantomData<W>);

impl<W> Default for WorkerThread<W> {
    fn default() -> Self {
        Self(PhantomData)
    }
}

impl<W: Worker> FirmwareThread for WorkerThread<W> {
    type State = W::State;

    #[inline]
    fn run(self, ctx: &mut ThreadContext<Self::State>) {
        let Some(mut worker) = W::start(ctx) else {
            return;
        };
        let mut next_sleep = worker.initial_sleep();
        while !ctx.firmware().threads().should_terminate() {
            if !next_sleep.is_zero() {
                ctx.firmware().threads().sleep_for(next_sleep);
                if ctx.firmware().threads().should_terminate() {
                    break;
                }
            }
            match worker.step(ctx) {
                Some(sleep) => next_sleep = sleep.max(MIN_WORKER_SLEEP),
                None => break,
            }
        }
    }
}
