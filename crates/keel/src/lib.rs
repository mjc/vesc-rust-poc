//! Keel Ride boots armed with output inactive until the rider mounts.
#![no_std]
#![deny(warnings, clippy::pedantic)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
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
        clippy::unwrap_used,
    )
)]

extern crate alloc;

use keel_core::balance::Observation;
#[cfg(test)]
use keel_core::lifecycle::{Decision, Stop};
use keel_core::lifecycle::{Frame, Handtest, Pads, Protection};
#[cfg(test)]
use keel_core::ride::BoardParams;
use vescpkg_rs::Firmware;
use vescpkg_rs::prelude::*;
#[cfg(test)]
use vescpkg_rs::{Acceleration, AngularVelocity};
use vescpkg_rs::{
    Angle, Current, Ratio, Rpm, SignedRatio, Speed, SystemInstant, Temperature, TickDuration,
    VescSeconds, Voltage,
};
mod bms_guard;
mod braking;
mod config_store;
mod control;
mod feedback;
mod inputs;
mod leds;
mod panel;
use control::{ArmedMode, ControlState, Motion, PanelAccess};
#[cfg(test)]
use control::{AuthorizedCurrent, IdleStage, JobAccess, OutputFailed};
mod rt_plot;
mod sample_handoff;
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

// Refloat e96ddab, src/main.c pid_control, MODE_HANDTEST.
pub(crate) const HANDTEST_CURRENT: Current = Handtest::CURRENT_LIMIT;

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
