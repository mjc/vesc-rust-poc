//! Keel Ride boots armed with output inactive until the rider mounts.
#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented,
    )
)]

extern crate alloc;

use keel_core::balance::Observation;
#[cfg(test)]
use keel_core::lifecycle::{Decision, Stop};
use keel_core::lifecycle::{Frame, Handtest, Pads, Protection};
#[cfg(test)]
use keel_core::ride::BoardParams;
use keel_core::{Micros, TimestampUs};
use vescpkg_rs::Firmware;
use vescpkg_rs::prelude::*;
#[cfg(test)]
use vescpkg_rs::{Acceleration, AngularVelocity, VescSeconds};
use vescpkg_rs::{Angle, Current, Ratio, Rpm, SignedRatio, Speed, Temperature, Voltage};
mod bms_guard;
mod config_store;
mod control;
mod feedback;
mod inputs;
mod leds;
mod panel;
use control::{ArmChallenge, ArmedMode, ControlState, Motion, PanelAccess};
#[cfg(test)]
use control::{AuthorizedCurrent, IdleStage, JobAccess, OutputFailed};
mod rt_plot;
mod services;
mod session;
mod settings;
mod startup;
mod terminal_cmd;
#[cfg(test)]
mod tests;
mod timing;
mod trace;
mod wire;
mod worker;

#[cfg(test)]
use session::Diagnostics;
pub use session::Session;
pub(crate) use session::{ConfigPersistenceStatus, Job, Output, Reading};
pub(crate) use worker::Worker;

#[inline]
pub(crate) fn clamp_f32(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

#[inline]
pub(crate) fn copy_bytes(dst: &mut [u8], offset: usize, src: &[u8]) {
    for (out, &byte) in dst.iter_mut().skip(offset).zip(src) {
        *out = byte;
    }
}

// Refloat e96ddab, src/main.c pid_control, MODE_HANDTEST.
pub(crate) const HANDTEST_CURRENT: Current = Handtest::CURRENT_LIMIT;

pub(crate) fn now(fw: Firmware) -> TimestampUs {
    TimestampUs::from_system_ticks(fw.clock().now())
}

/// Keel balance package.
pub struct Keel;
pub(crate) struct Panel;
pub(crate) struct Sample;

impl VescPackage for Keel {
    type State = Session;
    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Session>, PackageStartError> {
        startup::start_package(start)
    }
}

vescpkg_rs::vesc_package!(
    Keel,
    state = Session,
    app_data = Panel,
    imu_read = Sample,
    custom_config = (config_store::KeelCustomConfig, 55),
    library
);
