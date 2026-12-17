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

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct EmaAlpha(vescpkg_rs::Ratio);

impl EmaAlpha {
    #[inline]
    pub(super) const fn as_ratio(self) -> f32 {
        self.0.as_ratio()
    }
}

fn ema_alpha(cutoff_hertz: f32, elapsed: vescpkg_rs::VescSeconds) -> EmaAlpha {
    EmaAlpha(vescpkg_rs::Ratio::clamped(vescpkg_rs::ema_alpha_elapsed(
        vescpkg_rs::Frequency::from_hertz(cutoff_hertz),
        elapsed,
    )))
}
