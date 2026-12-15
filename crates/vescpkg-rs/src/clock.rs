//! Firmware monotonic clock and high-resolution timer types.

use crate::bindings::AppDataBindings;
use crate::units::{SystemInstant, VescSeconds};

/// A reading of the separate high-resolution counter. The firmware supplies
/// its conversion to seconds through [`FirmwareClock::high_res_elapsed_since`].
///
/// ```compile_fail
/// use vescpkg_rs::FirmwareClock;
/// fn mixed(clock: FirmwareClock) {
///     clock.now().wrapping_duration_since(clock.high_res_now());
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct HighResInstant(u32);

impl HighResInstant {
    /// Construct an instant from the firmware timer's raw counter.
    #[must_use]
    pub const fn from_ticks(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the firmware timer counter tick value wrapped in this instant.
    #[must_use]
    pub const fn as_ticks(self) -> u32 {
        self.0
    }

    /// Return the wrapping difference in hardware counter ticks. Their rate
    /// depends on the target. Use firmware elapsed seconds for portable timing.
    #[must_use]
    pub const fn wrapping_ticks_since(self, earlier: Self) -> u32 {
        self.0.wrapping_sub(earlier.0)
    }
}

/// Firmware monotonic clock capability available to package code.
#[derive(Clone, Copy)]
pub struct FirmwareClock {
    api: ClockApi<crate::bindings::RealBindings>,
}

impl FirmwareClock {
    pub(crate) fn new() -> Self {
        Self {
            api: ClockApi::new(crate::bindings::RealBindings),
        }
    }

    /// Return the current firmware system timestamp.
    #[must_use]
    pub fn now(&self) -> SystemInstant {
        self.api.system_timestamp()
    }

    /// Record the current clock tick as synchronous getter read-completion provenance.
    #[must_use]
    pub fn read_completed_now(&self) -> crate::SampleTime {
        crate::SampleTime::ReadCompleted(self.now())
    }

    /// Return firmware uptime in the native floating-point seconds domain.
    #[must_use]
    pub fn uptime(&self) -> VescSeconds {
        self.api.system_uptime()
    }

    /// Ask firmware for the age of a timestamp, including its rollover rules.
    #[must_use]
    pub fn age(&self, timestamp: SystemInstant) -> VescSeconds {
        self.api.timestamp_age(timestamp)
    }

    /// Return the current high-resolution timer instant.
    #[must_use]
    pub fn high_res_now(&self) -> HighResInstant {
        self.api.high_res_now()
    }

    /// Return high-resolution elapsed time since `earlier`.
    #[must_use]
    pub fn high_res_elapsed_since(&self, earlier: HighResInstant) -> VescSeconds {
        self.api.high_res_elapsed_since(earlier)
    }
}

/// Internal firmware clock API built on a binding implementation.
#[derive(Clone, Copy)]
pub(crate) struct ClockApi<B> {
    bindings: B,
}

impl<B: AppDataBindings> ClockApi<B> {
    /// Construct a new firmware clock API wrapper.
    pub(crate) fn new(bindings: B) -> Self {
        Self { bindings }
    }

    /// Return the current firmware system time in ticks.
    pub(crate) fn system_timestamp(&self) -> SystemInstant {
        SystemInstant::from_ticks(self.bindings.system_time_ticks())
    }

    /// Return firmware uptime in floating-point seconds.
    fn system_uptime(&self) -> VescSeconds {
        VescSeconds::from_seconds(self.bindings.system_time_seconds())
    }

    /// Return firmware-computed age for a system timestamp.
    fn timestamp_age(&self, timestamp: SystemInstant) -> VescSeconds {
        VescSeconds::from_seconds(self.bindings.timestamp_age_seconds(timestamp.as_ticks()))
    }

    /// Return the current high-resolution timer instant.
    fn high_res_now(&self) -> HighResInstant {
        HighResInstant::from_ticks(self.bindings.timer_time_now())
    }

    /// Return high-resolution elapsed time since a timer instant.
    fn high_res_elapsed_since(&self, earlier: HighResInstant) -> VescSeconds {
        VescSeconds::from_seconds(
            self.bindings
                .timer_seconds_elapsed_since(earlier.as_ticks()),
        )
    }
}
