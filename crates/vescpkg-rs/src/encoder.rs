//! Exclusive package-owned custom encoder callbacks.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::{CStr, c_char};
use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

use crate::AngleDegrees;

#[cfg(not(target_arch = "arm"))]
static ENCODER_OWNED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static ENCODER_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    ENCODER_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_encoder_active() -> bool {
    ENCODER_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_encoder_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.encoder_active.load(Ordering::Acquire))
}

/// Failure returned by encoder callback registration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum EncoderError {
    /// The encoder callback slot is unavailable.
    Unavailable,
    /// Another package currently owns custom encoder callbacks.
    Busy,
}

impl_error!(EncoderError {
    Unavailable => "encoder callback slot is unavailable",
    Busy => "encoder callback slot is already owned",
});

/// Safe callback behavior for one custom encoder provider.
pub trait EncoderHandler {
    /// Return the current encoder position in degrees.
    fn read_degrees() -> AngleDegrees;
    /// Return whether the encoder currently reports a fault.
    fn has_fault() -> bool;
    /// Return a static NUL-terminated encoder description.
    fn info() -> &'static CStr;
}

/// Optional custom encoder capability handle.
#[derive(Debug, Clone, Copy)]
pub struct Encoder {
    _private: (),
}

/// Exclusive custom encoder callback registration.
#[must_use = "dropping EncoderRegistration immediately disables the custom encoder callbacks"]
pub struct EncoderRegistration<H: EncoderHandler> {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _handler: PhantomData<H>,
}

impl Encoder {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Install one package-owned custom encoder callback set.
    pub fn register<H: EncoderHandler>(&self) -> Result<EncoderRegistration<H>, EncoderError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(EncoderError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let (owned, active) = (&flags.encoder_owned, &flags.encoder_active);
        #[cfg(not(target_arch = "arm"))]
        let (owned, active) = (&ENCODER_OWNED, &ENCODER_ACTIVE);

        if owned
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(EncoderError::Busy);
        }
        active.store(true, Ordering::Release);
        // SAFETY: `read::<H>`, `fault::<H>`, and `info::<H>` are static C ABI
        // trampolines whose dispatch is gated by `active` before registration ends.
        let installed =
            unsafe { crate::ffi::encoder_set_custom_callbacks(read::<H>, fault::<H>, info::<H>) };
        if installed.is_none() {
            active.store(false, Ordering::Release);
            owned.store(false, Ordering::Release);
            return Err(EncoderError::Unavailable);
        }
        Ok(EncoderRegistration {
            #[cfg(target_arch = "arm")]
            flags,
            _handler: PhantomData,
        })
    }
}

impl<H: EncoderHandler> Drop for EncoderRegistration<H> {
    fn drop(&mut self) {
        #[cfg(target_arch = "arm")]
        let (owned, active) = (&self.flags.encoder_owned, &self.flags.encoder_active);
        #[cfg(not(target_arch = "arm"))]
        let (owned, active) = (&ENCODER_OWNED, &ENCODER_ACTIVE);

        active.store(false, Ordering::Release);
        // Do not admit a second provider when firmware rejected the disable set.
        // SAFETY: `disabled_read`, `disabled_fault`, and `disabled_info` are
        // static fail-closed C ABI trampolines.
        let cleared = unsafe {
            crate::ffi::encoder_set_custom_callbacks(disabled_read, disabled_fault, disabled_info)
        };
        if cleared.is_some() {
            owned.store(false, Ordering::Release);
        }
    }
}

unsafe extern "C" fn read<H: EncoderHandler>() -> f32 {
    if !is_encoder_active() {
        return 0.0;
    }
    H::read_degrees().as_degrees()
}

unsafe extern "C" fn fault<H: EncoderHandler>() -> bool {
    if !is_encoder_active() {
        return true;
    }
    H::has_fault()
}

unsafe extern "C" fn info<H: EncoderHandler>() -> *mut c_char {
    if !is_encoder_active() {
        // SAFETY: `disabled_info` returns a pointer to a static empty C string.
        return unsafe { disabled_info() };
    }
    H::info().as_ptr().cast_mut()
}

unsafe extern "C" fn disabled_read() -> f32 {
    0.0
}
unsafe extern "C" fn disabled_fault() -> bool {
    true
}
unsafe extern "C" fn disabled_info() -> *mut c_char {
    c"".as_ptr().cast_mut()
}

impl crate::Firmware {
    /// Return the optional custom encoder capability handle.
    #[must_use]
    pub fn encoder(&self) -> Encoder {
        Encoder::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional custom encoder capability handle.
    #[must_use]
    pub fn encoder(&self) -> Encoder {
        Encoder::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{ENCODER_ACTIVE, EncoderHandler, fault, info, read};
    use crate::AngleDegrees;
    use core::ffi::CStr;
    use core::sync::atomic::Ordering;

    struct Handler;

    impl EncoderHandler for Handler {
        fn read_degrees() -> AngleDegrees {
            AngleDegrees::from_degrees(12.0)
        }

        fn has_fault() -> bool {
            false
        }

        fn info() -> &'static CStr {
            c"test-encoder"
        }
    }

    #[test]
    fn late_encoder_callbacks_after_drop_fail_closed() {
        ENCODER_ACTIVE.store(true, Ordering::Release);
        // SAFETY: these unit tests invoke the static C ABI encoder trampolines directly.
        assert_eq!(unsafe { read::<Handler>() }, 12.0);
        // SAFETY: `fault::<Handler>` has no pointer preconditions.
        assert!(!unsafe { fault::<Handler>() });
        ENCODER_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `read::<Handler>` fails closed when inactive.
        assert_eq!(unsafe { read::<Handler>() }, 0.0);
        // SAFETY: `fault::<Handler>` fails closed when inactive.
        assert!(unsafe { fault::<Handler>() });
        // SAFETY: `info::<Handler>` returns a static NUL-terminated C string.
        assert_eq!(unsafe { CStr::from_ptr(info::<Handler>()) }, c"");
    }
}
