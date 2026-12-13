//! Float Out Boy VESC package payload.
//!
//! This crate owns Float Out Boy-specific ride state, balancing, command, and app-data
//! semantics for the Rust port. Generic loader, lifecycle, firmware, units, and
//! semantic wrapper code lives in `vescpkg-rs`.
//!
//! Device builds stay `no_std`; startup state is allocated directly by firmware.
//!
//! Source map: package initialization mirrors Float Out Boy's `start`/`stop` wiring at
//! `third_party/float-out-boy/src/main.c:2401-2460`.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings, clippy::pedantic)]
#![deny(unsafe_code)]
#![forbid(unused_extern_crates)]
// An embedded package cannot unwind or print a useful panic report. Keep
// explicit crash shortcuts out of the production entrypoint and its modules.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(any(test, not(target_arch = "arm")))]
extern crate std;

#[cfg(test)]
macro_rules! assert_f32_eq {
    ($actual:expr, $expected:expr $(,)?) => {{
        let actual: f32 = $actual;
        let expected: f32 = $expected;
        let tolerance = f32::EPSILON * actual.abs().max(expected.abs()).max(1.0) * 4.0;
        let exactly_equal = !actual.is_nan() && actual.to_bits() == expected.to_bits();
        assert!(
            exactly_equal
                || (actual.is_finite()
                    && expected.is_finite()
                    && (actual - expected).abs() <= tolerance),
            "expected {expected:?}, got {actual:?} (tolerance {tolerance:?})"
        );
    }};
}

#[cfg(test)]
macro_rules! assert_f32_ne {
    ($actual:expr, $expected:expr $(,)?) => {{
        let actual: f32 = $actual;
        let expected: f32 = $expected;
        let tolerance = f32::EPSILON * actual.abs().max(expected.abs()).max(1.0) * 4.0;
        let exactly_equal = !actual.is_nan() && actual.to_bits() == expected.to_bits();
        assert!(
            !exactly_equal
                && (!actual.is_finite()
                    || !expected.is_finite()
                    || (actual - expected).abs() > tolerance),
            "expected values to differ by more than {tolerance:?}, both were near {actual:?}"
        );
    }};
}

#[cfg(all(not(test), not(target_arch = "arm")))]
#[global_allocator]
static HOST_ALLOCATOR: std::alloc::System = std::alloc::System;
#[cfg(all(not(test), target_arch = "arm"))]
#[global_allocator]
static FIRMWARE_ALLOCATOR: vescpkg_rs::VescAllocator = vescpkg_rs::VescAllocator;

mod balance;
mod beeper;
mod config;
pub mod extensions;
pub use protocol::{FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRunState};
pub mod leds;
mod motor_torque;
pub mod package;
pub mod protocol;
#[cfg(test)]
mod refloat;
#[cfg(not(target_arch = "arm"))]
pub mod simulation;

/// VESC package entrypoint for Float Out Boy.
pub struct FloatOutBoyPackage;

impl vescpkg_rs::VescPackage for FloatOutBoyPackage {
    type State = crate::package::FloatOutBoyPackageState;

    fn start(
        start: vescpkg_rs::PackageStart<'_>,
    ) -> Result<vescpkg_rs::StatefulPackageStart<'_, Self::State>, vescpkg_rs::PackageStartError>
    {
        crate::package::start(start)
    }

    fn stop(state: &mut Self::State) -> vescpkg_rs::PackageStopDisposition {
        crate::package::stop(state)
    }
}

vescpkg_rs::vesc_package!(
    FloatOutBoyPackage,
    state = crate::package::FloatOutBoyPackageState,
    library
);

#[cfg(not(target_arch = "arm"))]
fn main() {
    if let Err(error) = vescpkg_rs::run_simulation_cli::<simulation::FloatOutBoySimulatorApp>() {
        eprintln!("{error}");
        std::process::exit(2);
    }
}

#[cfg(test)]
mod tests;
