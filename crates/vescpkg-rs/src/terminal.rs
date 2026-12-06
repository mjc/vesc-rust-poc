//! Exclusive terminal command registration with scoped argument views.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::{CStr, c_char};
use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

#[cfg(not(target_arch = "arm"))]
static TERMINAL_OWNED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static TERMINAL_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    TERMINAL_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_terminal_active() -> bool {
    TERMINAL_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_terminal_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.terminal_active.load(Ordering::Acquire))
}

fn resolved_callback<H: TerminalHandler>() -> unsafe extern "C" fn(i32, *mut *const c_char) {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::__vescpkg_sym_image_offset!(callback::<H>);
        let raw_address = callback::<H> as *const () as usize;
        let resolved = crate::runtime::current_native_image().resolve_addr(raw_address);
        // SAFETY: `resolved` is the relocated address of `callback::<H>` in this
        // loaded package image and retains its exact C ABI.
        unsafe {
            core::mem::transmute::<usize, unsafe extern "C" fn(i32, *mut *const c_char)>(resolved)
        }
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        callback::<H>
    }
}

/// Failure returned by terminal registration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum TerminalError {
    /// The terminal callback slots are unavailable.
    Unavailable,
    /// Another package currently owns the terminal callback.
    Busy,
}

impl_error!(TerminalError {
    Unavailable => "terminal callback slot is unavailable",
    Busy => "terminal callback slot is already owned",
});

/// Safe callback behavior for one terminal command.
pub trait TerminalHandler {
    /// Handle the command's scoped argument iterator.
    fn run(args: TerminalArgs<'_>);
}

/// Scoped terminal argument iterator.
pub struct TerminalArgs<'a> {
    argv: *const *const c_char,
    index: usize,
    length: usize,
    _lifetime: PhantomData<&'a CStr>,
}

impl<'a> Iterator for TerminalArgs<'a> {
    type Item = &'a CStr;

    fn next(&mut self) -> Option<Self::Item> {
        if self.index >= self.length || self.argv.is_null() {
            return None;
        }
        // SAFETY: `callback` constructs `TerminalArgs` from firmware's `argv`
        // array of length `self.length`, and `self.index < self.length`.
        let pointer = unsafe { *self.argv.add(self.index) };
        self.index += 1;
        if pointer.is_null() {
            return None;
        }
        // SAFETY: non-null `argv` entries supplied by firmware are NUL-terminated
        // C strings valid for the duration of the terminal callback.
        Some(unsafe { CStr::from_ptr(pointer) })
    }
}

/// Optional terminal capability handle.
#[derive(Debug, Clone, Copy)]
pub struct Terminal {
    _private: (),
}

/// Exclusive terminal callback registration.
#[must_use = "dropping TerminalRegistration immediately unregisters the terminal command"]
pub struct TerminalRegistration<H: TerminalHandler> {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _handler: PhantomData<H>,
}

impl Terminal {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Register one command with static metadata and an owned callback handle.
    ///
    /// Requiring `'static` metadata prevents dangling firmware pointers if the
    /// registration is forgotten or if unregistration fails on drop.
    pub fn register<H: TerminalHandler + 'static>(
        &self,
        command: &'static CStr,
        help: &'static CStr,
        arg_names: &'static CStr,
    ) -> Result<TerminalRegistration<H>, TerminalError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(TerminalError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let (owned, active) = (&flags.terminal_owned, &flags.terminal_active);
        #[cfg(not(target_arch = "arm"))]
        let (owned, active) = (&TERMINAL_OWNED, &TERMINAL_ACTIVE);

        if owned
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(TerminalError::Busy);
        }
        active.store(true, Ordering::Release);
        // SAFETY: `command`, `help`, and `arg_names` are `'static` NUL-terminated
        // C strings, and `resolved_callback::<H>()` is a relocated static C ABI trampoline.
        let registered = unsafe {
            crate::ffi::terminal_register_command_callback(
                command.as_ptr(),
                help.as_ptr(),
                arg_names.as_ptr(),
                resolved_callback::<H>(),
            )
        };
        if registered.is_none() {
            active.store(false, Ordering::Release);
            owned.store(false, Ordering::Release);
            return Err(TerminalError::Unavailable);
        }
        Ok(TerminalRegistration {
            #[cfg(target_arch = "arm")]
            flags,
            _handler: PhantomData,
        })
    }
}

impl<H: TerminalHandler> Drop for TerminalRegistration<H> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        let (owned, active) = (&self.flags.terminal_owned, &self.flags.terminal_active);
        #[cfg(not(target_arch = "arm"))]
        let (owned, active) = (&TERMINAL_OWNED, &TERMINAL_ACTIVE);

        active.store(false, Ordering::Release);
        // A failed unregister leaves the provider callback live, so fail closed
        // instead of allowing a later registration to replace it.
        // SAFETY: `resolved_callback::<H>()` matches the function pointer
        // previously registered with firmware.
        if unsafe { crate::ffi::terminal_unregister_callback(resolved_callback::<H>()) }.is_some() {
            owned.store(false, Ordering::Release);
        }
    }
}

#[cfg(all(not(target_arch = "arm"), feature = "test-support", not(test)))]
pub(crate) fn reset_registration() {
    TERMINAL_ACTIVE.store(false, Ordering::Release);
    TERMINAL_OWNED.store(false, Ordering::Release);
}

#[inline(never)]
unsafe extern "C" fn callback<H: TerminalHandler>(arg_count: i32, argv: *mut *const c_char) {
    if !is_terminal_active() {
        return;
    }
    if arg_count < 0 {
        return;
    }
    H::run(TerminalArgs {
        argv: argv.cast_const(),
        index: 0,
        length: usize::try_from(arg_count).unwrap_or(0),
        _lifetime: PhantomData,
    });
}

impl crate::Firmware {
    /// Return the optional terminal capability handle.
    #[must_use]
    pub fn terminal(&self) -> Terminal {
        Terminal::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional terminal capability handle.
    #[must_use]
    pub fn terminal(&self) -> Terminal {
        Terminal::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{TERMINAL_ACTIVE, TerminalArgs, TerminalHandler, callback};
    use core::sync::atomic::{AtomicUsize, Ordering};

    static CALLS: AtomicUsize = AtomicUsize::new(0);

    struct Handler;

    impl TerminalHandler for Handler {
        fn run(_args: TerminalArgs<'_>) {
            CALLS.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn late_terminal_callback_after_drop_fails_closed() {
        CALLS.store(0, Ordering::Relaxed);
        TERMINAL_ACTIVE.store(true, Ordering::Release);
        // SAFETY: `arg_count == 0` so `callback` never dereferences the null `argv`.
        unsafe { callback::<Handler>(0, core::ptr::null_mut()) };
        TERMINAL_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `callback` fails closed when inactive and `arg_count == 0`.
        unsafe { callback::<Handler>(0, core::ptr::null_mut()) };
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
    }
}
