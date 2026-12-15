//! Choose a clock before computing an interval.
//!
//! [`FirmwareClock::now`] returns a [`SystemInstant`] on the 10 kHz system
//! clock. Store the start instant directly. Subtract first, then compare
//! the resulting [`TickDuration`] with a timeout. Each tick lasts 100 µs.
//!
//! ```
//! use vescpkg_rs::time::{Duration, SystemInstant, TickDuration};
//!
//! let started = SystemInstant::from_ticks(u32::MAX - 4);
//! let now = SystemInstant::from_ticks(5);
//! let elapsed = now.wrapping_duration_since(started);
//! assert_eq!(elapsed, TickDuration::saturating_from_millis(1));
//! assert_eq!(Duration::from(elapsed), Duration::from_millis(1));
//! assert_eq!(TickDuration::checked_from_duration(Duration::from_micros(99)), None);
//! ```
//!
//! Use [`SystemInstant::wrapping_duration_since`] for ordered readings less than
//! one cycle apart. For inputs that can arrive out of order, use
//! [`SystemInstant::checked_duration_since`] within half a cycle. [`SampleTime`]
//! distinguishes acquisition from the time a getter returned.
//!
//! [`FirmwareClock::high_res_now`] reads a separate counter. Pass its
//! [`HighResInstant`] to [`FirmwareClock::high_res_elapsed_since`] for firmware
//! seconds. [`VescSeconds`] preserves the firmware's `f32` precision for sample
//! periods and control math. Use [`Duration`] for thread sleeps.

pub use crate::clock::{FirmwareClock, HighResInstant};
pub use crate::sample_time::{SampleTime, TimedSnapshot};
pub use crate::timer::FixedRateLoopTiming;
pub use crate::units::{
    Frequency, SYSTEM_TICK_RATE_HZ, SampleRate, SystemInstant, TickDuration, VescSeconds,
};
pub use core::time::Duration;
