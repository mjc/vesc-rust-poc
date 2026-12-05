//! Float Out Boy balance math.
//!
//! Source map: upstream reads balance pitch through the Mahony filter in
//! `third_party/float-out-boy/src/balance_filter.c`, then executes the RUNNING
//! balance-current path from `float_out_boy_thd` at
//! `third_party/float-out-boy/src/main.c:918-956`.

mod loop_io;

mod booster;
mod current;
mod pid;
mod step;

pub(crate) use loop_io::{LoopConfig, LoopInput, LoopState};
pub(crate) use pid::pitch_rate;
/// Reusable axis-weighted Mahony state; Float Out Boy owns its gains and confidence policy.
pub(crate) use vescpkg_rs::AxisMahony as BalanceFilter;

/// Refloat compatibility loop rate used to translate per-second increments and rates.
pub(crate) const REFLOAT_COMPAT_LOOP_RATE: vescpkg_rs::prelude::SampleRate =
    vescpkg_rs::prelude::SampleRate::from_hertz(720.0);

pub(crate) fn compat_loop_steps(
    elapsed: vescpkg_rs::prelude::VescSeconds,
) -> vescpkg_rs::prelude::PidScale {
    vescpkg_rs::prelude::PidScale::new(REFLOAT_COMPAT_LOOP_RATE.as_hertz() * elapsed.as_seconds())
}

fn ema_alpha(cutoff_hertz: f32, elapsed: vescpkg_rs::prelude::VescSeconds) -> f32 {
    vescpkg_rs::ema_alpha_elapsed(
        vescpkg_rs::prelude::Frequency::from_hertz(cutoff_hertz),
        elapsed,
    )
}
