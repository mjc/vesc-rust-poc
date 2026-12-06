//! Usage-shaped port of the official VESC thread example.
//!
//! The C example allocates a state record and retains a raw thread handle in
//! `lib_info`. Package runtime state and `PackageStart::spawn_threads` provide
//! the same lifetime and shutdown behavior without exposing those pointers.
//! Source: VESC's official
//! [`c_libs/examples/thread`](https://github.com/vedderb/vesc_pkg/blob/ddf1e162d5b7d01d848263af317cc7f8f14c0d14/c_libs/examples/thread/code.c)
//! example.

use core::time::Duration;
use vescpkg_rs::prelude::*;

#[derive(Default)]
struct LoopbackWorker;

impl StatelessFirmwareThread for LoopbackWorker {
    fn run(self, ctx: &mut StatelessThreadContext) {
        let threads = ctx.threads();
        while !threads.should_terminate() {
            threads.sleep_for(Duration::from_secs(1));
        }
    }
}

/// Start the official-example-shaped worker and retain it in package state.
///
/// # Errors
///
/// Returns an error when the working area is invalid or the firmware cannot
/// spawn and retain the worker.
pub fn register(start: &mut StatefulPackageStart<'_, ()>) -> Result<(), PackageStartError> {
    const STACK: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(1_024);
    start.spawn_threads([ThreadSpec::stateless::<LoopbackWorker>(
        STACK,
        vescpkg_rs::thread_name!("Loopback Worker"),
    )])
}
