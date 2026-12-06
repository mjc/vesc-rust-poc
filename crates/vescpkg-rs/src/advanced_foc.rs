//! Explicitly unsafe open-loop FOC controls.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use crate::{Current, DutyCycle, ElectricalSpeed, OpenLoopCurrent, OpenLoopPhase};

/// Failure returned when an advanced FOC command cannot be sent to firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum AdvancedFocError {
    /// The requested FOC capability is absent from the loaded function table.
    Unavailable,
    /// A floating-point command value is NaN or infinite.
    NonFinite,
}

impl_error!(AdvancedFocError {
    Unavailable => "advanced FOC capability is unavailable",
    NonFinite => "advanced FOC command must be finite",
});

fn ensure_finite(value: f32) -> Result<(), AdvancedFocError> {
    value
        .is_finite()
        .then_some(())
        .ok_or(AdvancedFocError::NonFinite)
}

/// Low-level FOC controls whose physical effects cannot be made safe by Rust.
#[derive(Debug, Clone, Copy)]
pub struct AdvancedFoc {
    _private: (),
}

impl AdvancedFoc {
    /// Construct the advanced FOC capability handle.
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Apply an open-loop current command at an electrical speed.
    ///
    /// # Safety
    ///
    /// The caller must ensure the motor, current, and speed are physically
    /// safe for the connected hardware. This bypasses the ordinary closed-loop
    /// motor safety controls.
    pub unsafe fn set_open_loop_current(
        &self,
        current: OpenLoopCurrent,
        speed: ElectricalSpeed,
    ) -> Result<(), AdvancedFocError> {
        let amps = current.current().as_amps();
        let erpm = speed.rpm().as_revolutions_per_minute();
        ensure_finite(amps)?;
        ensure_finite(erpm)?;
        // SAFETY: `amps` and `erpm` are finite scalars and the caller accepts
        // the physical-safety contract of open-loop current control.
        unsafe { crate::ffi::foc_set_openloop_current(amps, erpm) }
            .then_some(())
            .ok_or(AdvancedFocError::Unavailable)
    }

    /// Apply an open-loop current command at an electrical phase.
    ///
    /// # Safety
    ///
    /// The caller must ensure the motor, current, and phase are physically
    /// safe for the connected hardware. This bypasses ordinary closed-loop
    /// motor safety controls.
    pub unsafe fn set_open_loop_phase(
        &self,
        current: OpenLoopCurrent,
        phase: OpenLoopPhase,
    ) -> Result<(), AdvancedFocError> {
        let amps = current.current().as_amps();
        let degrees = phase.angle().as_degrees();
        ensure_finite(amps)?;
        ensure_finite(degrees)?;
        // SAFETY: `amps` and `degrees` are finite scalars and the caller accepts
        // the physical-safety contract of open-loop phase control.
        unsafe { crate::ffi::foc_set_openloop_phase(amps, degrees) }
            .then_some(())
            .ok_or(AdvancedFocError::Unavailable)
    }

    /// Apply an open-loop duty command at an electrical speed.
    ///
    /// # Safety
    ///
    /// The caller must ensure the motor, duty, and speed are physically safe
    /// for the connected hardware. This bypasses ordinary closed-loop motor
    /// safety controls.
    pub unsafe fn set_open_loop_duty(
        &self,
        duty: DutyCycle,
        speed: ElectricalSpeed,
    ) -> Result<(), AdvancedFocError> {
        let ratio = duty.ratio().as_ratio();
        let erpm = speed.rpm().as_revolutions_per_minute();
        ensure_finite(ratio)?;
        ensure_finite(erpm)?;
        // SAFETY: `ratio` and `erpm` are finite scalars and the caller accepts
        // the physical-safety contract of open-loop duty control.
        unsafe { crate::ffi::foc_set_openloop_duty(ratio, erpm) }
            .then_some(())
            .ok_or(AdvancedFocError::Unavailable)
    }

    /// Apply an open-loop duty command at an electrical phase.
    ///
    /// # Safety
    ///
    /// The caller must ensure the motor, duty, and phase are physically safe
    /// for the connected hardware. This bypasses ordinary closed-loop motor
    /// safety controls.
    pub unsafe fn set_open_loop_duty_phase(
        &self,
        duty: DutyCycle,
        phase: OpenLoopPhase,
    ) -> Result<(), AdvancedFocError> {
        let ratio = duty.ratio().as_ratio();
        let degrees = phase.angle().as_degrees();
        ensure_finite(ratio)?;
        ensure_finite(degrees)?;
        // SAFETY: `ratio` and `degrees` are finite scalars and the caller accepts
        // the physical-safety contract of open-loop duty-phase control.
        unsafe { crate::ffi::foc_set_openloop_duty_phase(ratio, degrees) }
            .then_some(())
            .ok_or(AdvancedFocError::Unavailable)
    }

    /// Override field-weakening current through the firmware 7.00 ABI slot.
    ///
    /// # Safety
    ///
    /// The caller must ensure the current is physically safe for the motor,
    /// controller, battery, and operating speed.
    pub unsafe fn set_field_weakening_override(
        &self,
        current: Current,
    ) -> Result<(), AdvancedFocError> {
        let amps = current.as_amps();
        ensure_finite(amps)?;
        // SAFETY: `amps` is a finite scalar and the caller accepts the
        // physical-safety contract of field-weakening override.
        unsafe { crate::ffi::foc_set_fw_override(amps) }
            .then_some(())
            .ok_or(AdvancedFocError::Unavailable)
    }
}

impl crate::Firmware {
    /// Return the explicitly unsafe advanced FOC control surface.
    #[must_use]
    pub fn advanced_foc(&self) -> AdvancedFoc {
        AdvancedFoc::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the explicitly unsafe advanced FOC control surface.
    #[must_use]
    pub fn advanced_foc(&self) -> AdvancedFoc {
        AdvancedFoc::new()
    }
}
