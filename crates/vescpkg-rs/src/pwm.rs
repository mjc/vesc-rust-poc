//! Exclusive low-level PWM callback registration.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

/// Firmware-compatible PWM callback function.
pub type PwmCallback = unsafe extern "C" fn();

/// Failure returned while registering a PWM callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PwmCallbackError {
    /// The firmware table does not expose PWM callback registration.
    Unavailable,
    /// Another callback lease is still active.
    AlreadyRegistered,
}

impl_error!(PwmCallbackError {
    Unavailable => "PWM callback registration is unavailable",
    AlreadyRegistered => "PWM callback is already registered",
});

#[cfg(not(target_arch = "arm"))]
static PWM_CALLBACK_REGISTERED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static PWM_CALLBACK_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    PWM_CALLBACK_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_pwm_callback_active() -> bool {
    PWM_CALLBACK_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_pwm_callback_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.pwm_callback_active.load(Ordering::Acquire))
}

/// Safe behavior for a typed PWM callback.
pub trait PwmCallbackHandler {
    /// Run from the firmware PWM callback context.
    fn on_pwm();
}

/// Exclusive ownership of the installed PWM callback.
#[must_use = "dropping PwmCallbackLease immediately unregisters the PWM callback"]
pub struct PwmCallbackLease {
    lease: RegisteredLease,
}

impl PwmCallbackLease {
    /// Register one callback and return its exclusive lease.
    ///
    /// # Safety
    ///
    /// The callback must remain valid for the lease lifetime and obey the
    /// firmware's interrupt-context restrictions.
    pub unsafe fn register(callback: PwmCallback) -> Result<Self, PwmCallbackError> {
        let lease = register_impl(callback)?;
        Ok(Self { lease })
    }

    /// Register a callback whose late provider calls fail closed after drop.
    pub fn register_typed<H: PwmCallbackHandler>()
    -> Result<TypedPwmCallbackLease<H>, PwmCallbackError> {
        let lease = register_impl(typed_callback::<H>)?;
        Ok(TypedPwmCallbackLease {
            lease,
            _handler: PhantomData,
        })
    }
}

impl Drop for PwmCallbackLease {
    fn drop(&mut self) {
        release_pwm_callback(&self.lease);
    }
}

/// Exclusive ownership of a typed PWM callback.
#[must_use = "dropping TypedPwmCallbackLease immediately unregisters the PWM callback"]
pub struct TypedPwmCallbackLease<H: PwmCallbackHandler> {
    lease: RegisteredLease,
    _handler: PhantomData<fn() -> H>,
}

impl<H: PwmCallbackHandler> Drop for TypedPwmCallbackLease<H> {
    fn drop(&mut self) {
        release_pwm_callback(&self.lease);
    }
}

struct RegisteredLease {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
}

fn release_pwm_callback(lease: &RegisteredLease) {
    #[cfg(not(target_arch = "arm"))]
    let _ = lease;
    #[cfg(target_arch = "arm")]
    let (registered, active) = (
        &lease.flags.pwm_callback_registered,
        &lease.flags.pwm_callback_active,
    );
    #[cfg(not(target_arch = "arm"))]
    let (registered, active) = (&PWM_CALLBACK_REGISTERED, &PWM_CALLBACK_ACTIVE);

    active.store(false, Ordering::Release);
    // Retain ownership if the callback cannot be cleared from firmware.
    // SAFETY: passing `None` clears the firmware's PWM callback slot.
    if unsafe { crate::ffi::mc_set_pwm_callback(None) }.is_some() {
        registered.store(false, Ordering::Release);
    }
}

fn register_impl(callback: PwmCallback) -> Result<RegisteredLease, PwmCallbackError> {
    #[cfg(target_arch = "arm")]
    let flags = crate::runtime::current_callback_flags().ok_or(PwmCallbackError::Unavailable)?;
    #[cfg(target_arch = "arm")]
    let (registered, active) = (&flags.pwm_callback_registered, &flags.pwm_callback_active);
    #[cfg(not(target_arch = "arm"))]
    let (registered, active) = (&PWM_CALLBACK_REGISTERED, &PWM_CALLBACK_ACTIVE);

    if registered
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return Err(PwmCallbackError::AlreadyRegistered);
    }
    active.store(true, Ordering::Release);
    // SAFETY: `callback` obeys VESC's PWM callback C ABI and remains valid until
    // the returned lease clears it on drop.
    if unsafe { crate::ffi::mc_set_pwm_callback(Some(callback)) }.is_some() {
        return Ok(RegisteredLease {
            #[cfg(target_arch = "arm")]
            flags,
        });
    }
    active.store(false, Ordering::Release);
    registered.store(false, Ordering::Release);
    Err(PwmCallbackError::Unavailable)
}

unsafe extern "C" fn typed_callback<H: PwmCallbackHandler>() {
    if is_pwm_callback_active() {
        H::on_pwm();
    }
}

#[cfg(test)]
mod tests {
    use super::{PWM_CALLBACK_ACTIVE, PwmCallbackHandler, typed_callback};
    use core::sync::atomic::{AtomicUsize, Ordering};

    static CALLS: AtomicUsize = AtomicUsize::new(0);

    struct Handler;

    impl PwmCallbackHandler for Handler {
        fn on_pwm() {
            CALLS.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn typed_pwm_callback_fails_closed_after_drop() {
        CALLS.store(0, Ordering::Relaxed);
        PWM_CALLBACK_ACTIVE.store(true, Ordering::Release);
        // SAFETY: `typed_callback::<Handler>` is a static C ABI trampoline with no pointer args.
        unsafe { typed_callback::<Handler>() };
        PWM_CALLBACK_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `typed_callback::<Handler>` fails closed when inactive.
        unsafe { typed_callback::<Handler>() };
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
    }
}
