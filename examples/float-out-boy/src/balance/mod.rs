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
/// Reusable axis-weighted Mahony state; Float Out Boy owns its gains and confidence policy.
pub(crate) use vescpkg_rs::AxisMahony as BalanceFilter;

fn ema_alpha(cutoff_hertz: f32, elapsed: vescpkg_rs::prelude::VescSeconds) -> f32 {
    vescpkg_rs::ema_alpha(
        vescpkg_rs::prelude::Frequency::from_hertz(cutoff_hertz),
        vescpkg_rs::prelude::SampleRate::from_hertz(1.0 / elapsed.as_seconds()),
    )
}
