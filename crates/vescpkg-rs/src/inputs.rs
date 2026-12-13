//! Typed controller input and output-safety capabilities.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::types::{JoystickX, JoystickY, PpmAge, PpmInput, RemoteAge};
use crate::{SignedRatio, VescSeconds};
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

#[cfg(not(target_arch = "arm"))]
static SHUTDOWN_INHIBIT_LIVE: AtomicBool = AtomicBool::new(false);

/// Failure returned when an input/safety capability is unavailable or rejects a request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputError {
    /// The firmware table does not expose this optional capability.
    Unsupported,
    /// Firmware exposed the capability but rejected the operation.
    FirmwareRejected,
    /// Firmware returned a value outside the semantic input range.
    InvalidValue,
    /// Another package-owned shutdown inhibition guard is active.
    Busy,
}

impl core::fmt::Display for InputError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Unsupported => "firmware does not expose this input capability",
            Self::FirmwareRejected => "firmware rejected the input capability operation",
            Self::InvalidValue => "firmware returned an invalid input value",
            Self::Busy => "another shutdown inhibition guard is active",
        })
    }
}

impl core::error::Error for InputError {}

/// Owned snapshot of the firmware remote-control state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RemoteInputSnapshot {
    joystick_x: JoystickX,
    joystick_y: JoystickY,
    bluetooth_connected: bool,
    bluetooth_z: bool,
    reverse: bool,
    age: RemoteAge,
}

impl RemoteInputSnapshot {
    /// Return the joystick X ratio.
    #[must_use]
    pub const fn joystick_x(self) -> JoystickX {
        self.joystick_x
    }

    /// Return the joystick Y ratio.
    #[must_use]
    pub const fn joystick_y(self) -> JoystickY {
        self.joystick_y
    }

    /// Return whether Bluetooth input is connected.
    #[must_use]
    pub const fn bluetooth_connected(self) -> bool {
        self.bluetooth_connected
    }

    /// Return the Bluetooth Z-button state.
    #[must_use]
    pub const fn bluetooth_z(self) -> bool {
        self.bluetooth_z
    }

    /// Return whether reverse is selected.
    #[must_use]
    pub const fn reverse(self) -> bool {
        self.reverse
    }

    /// Return the age of this remote sample.
    #[must_use]
    pub const fn age(self) -> RemoteAge {
        self.age
    }
}

/// Owned snapshot of decoded PPM input and its sample age.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PpmSnapshot {
    value: PpmInput,
    age: PpmAge,
}

/// Snapshot of the firmware motor-command timeout state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeoutSnapshot {
    timed_out: bool,
    since_update: VescSeconds,
}

impl TimeoutSnapshot {
    /// Return whether the firmware timeout is active.
    #[must_use]
    pub const fn has_timed_out(self) -> bool {
        self.timed_out
    }

    /// Return the elapsed time since the last timeout refresh.
    #[must_use]
    pub const fn since_update(self) -> VescSeconds {
        self.since_update
    }
}

impl PpmSnapshot {
    /// Return the decoded PPM ratio.
    #[must_use]
    pub const fn value(self) -> PpmInput {
        self.value
    }

    /// Return the age of the latest PPM sample.
    #[must_use]
    pub const fn age(self) -> PpmAge {
        self.age
    }
}

/// Firmware controller-input and output-safety capability.
///
/// Obtain this handle from [`crate::FirmwareCapabilities::inputs`] or
/// [`crate::FirmwareCapabilities::require_inputs`]; its constructor is kept
/// crate-private so required-slot checks cannot be bypassed by package code.
#[derive(Debug, Clone, Copy)]
pub struct FirmwareInputs {
    _private: (),
}

/// Lifetime-bound controller-input handle scoped to an active [`crate::FirmwareEffects`] phase.
#[derive(Clone, Copy)]
pub struct InputsEffects<'effects> {
    effects: &'effects crate::FirmwareEffects,
}

impl<'effects> InputsEffects<'effects> {
    pub(crate) const fn new(effects: &'effects crate::FirmwareEffects) -> Self {
        Self { effects }
    }

    /// Persist firmware backup data explicitly during this effect phase.
    pub fn store_backup(&self) -> Result<(), InputError> {
        FirmwareInputs::new().store_backup(self.effects)
    }
}

impl core::ops::Deref for InputsEffects<'_> {
    type Target = FirmwareInputs;

    fn deref(&self) -> &Self::Target {
        const INPUTS: FirmwareInputs = FirmwareInputs::new();
        &INPUTS
    }
}

/// RAII guard that keeps firmware automatic shutdown inhibited.
#[must_use = "dropping ShutdownInhibit immediately re-enables firmware automatic shutdown"]
pub struct ShutdownInhibit {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _private: (),
}

impl Drop for ShutdownInhibit {
    fn drop(&mut self) {
        // Keep the guard's ownership bit if firmware cannot restore shutdown.
        // SAFETY: `shutdown_disable` takes a boolean scalar with no pointer preconditions.
        if unsafe { crate::ffi::shutdown_disable(false) }.is_some() {
            #[cfg(not(target_arch = "arm"))]
            SHUTDOWN_INHIBIT_LIVE.store(false, Ordering::Release);
            #[cfg(target_arch = "arm")]
            self.flags
                .shutdown_inhibit_live
                .store(false, Ordering::Release);
        }
    }
}

impl FirmwareInputs {
    /// Construct the firmware-backed input capability.
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Copy the remote-control state before returning it to package code.
    pub fn remote(&self) -> Result<RemoteInputSnapshot, InputError> {
        #[cfg(any(test, not(feature = "test-support")))]
        // SAFETY: `get_remote_state` takes no pointers and copies firmware remote state by value.
        let raw = unsafe { crate::ffi::get_remote_state() };
        #[cfg(all(not(test), feature = "test-support"))]
        // SAFETY: `get_remote_state` takes no pointers and copies the test remote state by value.
        let raw = unsafe { crate::ffi::get_remote_state() }.ok_or(InputError::Unsupported)?;
        let age = decode_age(raw.age_s)?;
        Ok(RemoteInputSnapshot {
            joystick_x: JoystickX::new(decode_ratio(raw.js_x)?),
            joystick_y: JoystickY::new(decode_ratio(raw.js_y)?),
            bluetooth_connected: raw.bt_c,
            bluetooth_z: raw.bt_z,
            reverse: raw.is_rev,
            age: RemoteAge::new(age),
        })
    }

    /// Read and copy decoded PPM input and its firmware-reported age.
    pub fn ppm(&self) -> Result<PpmSnapshot, InputError> {
        // SAFETY: `get_ppm` takes no pointers and returns a scalar PPM reading.
        let value = unsafe { crate::ffi::get_ppm() }.ok_or(InputError::Unsupported)?;
        // SAFETY: `get_ppm_age` takes no pointers and returns a scalar sample age.
        let age = unsafe { crate::ffi::get_ppm_age() }.ok_or(InputError::Unsupported)?;
        Ok(PpmSnapshot {
            value: PpmInput::new(decode_ratio(value)?),
            age: PpmAge::new(decode_age(age)?),
        })
    }

    /// Return whether firmware currently asks applications to disable output.
    pub fn output_disabled(&self) -> Result<bool, InputError> {
        // SAFETY: `app_is_output_disabled` takes no pointers and reads a firmware flag.
        unsafe { crate::ffi::app_is_output_disabled() }.ok_or(InputError::Unsupported)
    }

    /// Bind this inputs handle to an active firmware-effect phase.
    #[must_use]
    pub const fn with_effects(self, effects: &crate::FirmwareEffects) -> InputsEffects<'_> {
        InputsEffects::new(effects)
    }

    /// Persist firmware backup data explicitly.
    pub fn store_backup(&self, _effects: &crate::FirmwareEffects) -> Result<(), InputError> {
        // SAFETY: `store_backup_data` takes no pointers and triggers firmware persistence.
        unsafe { crate::ffi::store_backup_data() }
            .ok_or(InputError::Unsupported)?
            .then_some(())
            .ok_or(InputError::FirmwareRejected)
    }

    /// Read the firmware motor-command timeout state.
    pub fn timeout(&self) -> Result<TimeoutSnapshot, InputError> {
        // SAFETY: `timeout_has_timeout` takes no pointers and reads a firmware flag.
        let timed_out = unsafe { crate::ffi::timeout_has_timeout() };
        // SAFETY: `timeout_secs_since_update` takes no pointers and returns a scalar age.
        let since_update = unsafe { crate::ffi::timeout_secs_since_update() };
        Ok(TimeoutSnapshot {
            timed_out,
            since_update: decode_age(since_update)?,
        })
    }

    /// Refresh the firmware motor-command timeout.
    pub fn reset_timeout(&self) {
        // SAFETY: `timeout_reset` takes no pointers and resets firmware's timeout counter.
        unsafe { crate::ffi::timeout_reset() }
    }

    /// Inhibit firmware automatic shutdown until the guard is dropped.
    pub fn inhibit_shutdown(&self) -> Result<ShutdownInhibit, InputError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(InputError::Unsupported)?;
        #[cfg(target_arch = "arm")]
        let live = &flags.shutdown_inhibit_live;
        #[cfg(not(target_arch = "arm"))]
        let live = &SHUTDOWN_INHIBIT_LIVE;
        live.compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .map_err(|_| InputError::Busy)?;
        // SAFETY: `shutdown_disable` takes a boolean scalar with no pointer preconditions.
        if unsafe { crate::ffi::shutdown_disable(true) }.is_none() {
            live.store(false, Ordering::Release);
            return Err(InputError::Unsupported);
        }
        Ok(ShutdownInhibit {
            #[cfg(target_arch = "arm")]
            flags,
            _private: (),
        })
    }
}

#[cfg(all(feature = "test-support", not(test)))]
pub(crate) fn reset_shutdown_inhibit() {
    #[cfg(not(target_arch = "arm"))]
    SHUTDOWN_INHIBIT_LIVE.store(false, Ordering::Release);
}

fn decode_ratio(value: f32) -> Result<SignedRatio, InputError> {
    SignedRatio::from_ratio(value).map_err(|_| InputError::InvalidValue)
}

fn decode_age(value: f32) -> Result<VescSeconds, InputError> {
    (value.is_finite() && value >= 0.0)
        .then(|| VescSeconds::from_seconds(value))
        .ok_or(InputError::InvalidValue)
}

#[cfg(test)]
mod tests {
    use super::{InputError, decode_ratio};

    #[test]
    fn ratio_decode_rejects_values_outside_the_input_domain() {
        assert_eq!(decode_ratio(2.0), Err(InputError::InvalidValue));
    }

    #[test]
    fn age_decode_rejects_negative_and_non_finite_values() {
        assert_eq!(super::decode_age(-0.1), Err(InputError::InvalidValue));
        assert_eq!(super::decode_age(f32::NAN), Err(InputError::InvalidValue));
        assert_eq!(
            super::decode_age(f32::INFINITY),
            Err(InputError::InvalidValue)
        );
        assert_eq!(super::decode_age(0.25).unwrap().as_seconds(), 0.25);
    }
}
