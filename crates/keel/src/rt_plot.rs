//! Low-rate realtime plot streaming for VESC Tool.
#![forbid(unsafe_code)]

use vescpkg_rs::{Plot, PlotError, TimestampTicks};

const EMIT_INTERVAL_TICKS: u32 = 500;

/// Values streamed to the realtime plot graphs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct PlotSample {
    pub pitch_deg: f32,
    pub eq_amps: f32,
    pub att_amps: f32,
    pub margin: f32,
    pub pushback_deg: f32,
}

/// Optional low-rate VESC Tool plot output.
pub(crate) struct RtPlot {
    state: RtPlotState,
    sample_x: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum RtPlotState {
    Disabled,
    NeedsInit,
    Ready { last_emit: Option<TimestampTicks> },
}

impl RtPlot {
    /// Create a disabled plot stream.
    pub(crate) const fn new() -> Self {
        Self {
            state: RtPlotState::Disabled,
            sample_x: 0.0,
        }
    }

    /// Enable or disable plot output.
    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        match (self.state, enabled) {
            (RtPlotState::Disabled, true) => self.state = RtPlotState::NeedsInit,
            (RtPlotState::NeedsInit | RtPlotState::Ready { .. }, false) => {
                self.state = RtPlotState::Disabled;
            }
            _ => {}
        }
    }

    /// Return whether plot output is enabled.
    #[cfg(test)]
    pub(crate) const fn is_enabled(&self) -> bool {
        match self.state {
            RtPlotState::Disabled => false,
            RtPlotState::NeedsInit | RtPlotState::Ready { .. } => true,
        }
    }

    /// Initialize the plot and its graphs.
    pub(crate) fn init_graphs(&mut self, plot: Plot) -> Result<(), PlotError> {
        plot.init(c"s", c"Keel")?;
        for name in [
            c"Pitch (deg)",
            c"Eq (A)",
            c"Att (A)",
            c"Margin",
            c"Pushback (deg)",
        ] {
            plot.add_graph(name)?;
        }
        match self.state {
            RtPlotState::Disabled => {}
            RtPlotState::NeedsInit | RtPlotState::Ready { .. } => {
                self.state = RtPlotState::Ready { last_emit: None };
            }
        }
        Ok(())
    }

    /// Emit one frame when enabled and at least 500 system ticks have elapsed.
    pub(crate) fn emit(&mut self, plot: Plot, now: TimestampTicks, sample: PlotSample) -> bool {
        match self.state {
            RtPlotState::Disabled => return false,
            RtPlotState::NeedsInit => {
                if self.init_graphs(plot).is_err() {
                    return false;
                }
            }
            RtPlotState::Ready {
                last_emit: Some(last),
            } if now.as_ticks().wrapping_sub(last.as_ticks()) < EMIT_INTERVAL_TICKS => {
                return false;
            }
            RtPlotState::Ready { .. } => {}
        }

        let values = [
            sample.pitch_deg,
            sample.eq_amps,
            sample.att_amps,
            sample.margin,
            sample.pushback_deg,
        ];
        for (index, value) in (0_i32..).zip(values) {
            if plot.set_graph(index).is_err()
                || plot
                    .send_points(self.sample_x, finite_or_zero(value))
                    .is_err()
            {
                return false;
            }
        }
        self.state = RtPlotState::Ready {
            last_emit: Some(now),
        };
        self.sample_x += 1.0;
        true
    }
}

const fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[cfg(test)]
mod tests;
