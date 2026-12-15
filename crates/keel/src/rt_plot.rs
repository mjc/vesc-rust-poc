//! Low-rate realtime plot streaming for VESC Tool.
#![forbid(unsafe_code)]

use vescpkg_rs::{
    FinitePlotPoint, GraphHandle, InitializedPlot, Plot, PlotError, SelectedGraph, SystemInstant,
    TickDuration,
};

const EMIT_INTERVAL: TickDuration = TickDuration::saturating_from_millis(50);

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

struct ReadyRtPlot {
    plot: InitializedPlot,
    handles: [GraphHandle; 5],
    last_emit: Option<SystemInstant>,
}

enum RtPlotState {
    Disabled,
    NeedsInit,
    Ready(ReadyRtPlot),
}

impl ReadyRtPlot {
    fn init(plot: Plot) -> Result<Self, PlotError> {
        let mut initialized = plot.init(c"s", c"Keel")?;
        let mut handles = [initialized.add_graph(c"Pitch (deg)")?; 5];
        for (handle, name) in
            handles
                .iter_mut()
                .skip(1)
                .zip([c"Eq (A)", c"Att (A)", c"Margin", c"Pushback (deg)"])
        {
            *handle = initialized.add_graph(name)?;
        }
        Ok(Self {
            plot: initialized,
            handles,
            last_emit: None,
        })
    }

    fn emit(&mut self, now: SystemInstant, sample: PlotSample, sample_x: &mut f32) -> bool {
        if self
            .last_emit
            .is_some_and(|last| now.wrapping_duration_since(last) < EMIT_INTERVAL)
        {
            return false;
        }

        let values = [
            sample.pitch_deg,
            sample.eq_amps,
            sample.att_amps,
            sample.margin,
            sample.pushback_deg,
        ];
        for (handle, value) in self.handles.into_iter().zip(values) {
            let Ok(point) = FinitePlotPoint::try_new(*sample_x, finite_or_zero(value)) else {
                return false;
            };
            let Ok(mut graph): Result<SelectedGraph<'_>, _> = self.plot.select_graph(handle) else {
                return false;
            };
            if graph.send_point(point).is_err() {
                return false;
            }
        }
        self.last_emit = Some(now);
        *sample_x += 1.0;
        true
    }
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
        match (&self.state, enabled) {
            (RtPlotState::Disabled, true) => self.state = RtPlotState::NeedsInit,
            (RtPlotState::NeedsInit | RtPlotState::Ready(_), false) => {
                self.state = RtPlotState::Disabled;
            }
            _ => {}
        }
    }

    /// Return whether plot output is enabled.
    #[cfg(test)]
    pub(crate) const fn is_enabled(&self) -> bool {
        match &self.state {
            RtPlotState::Disabled => false,
            RtPlotState::NeedsInit | RtPlotState::Ready(_) => true,
        }
    }

    /// Emit one frame when enabled and at least 500 system ticks have elapsed.
    pub(crate) fn emit(&mut self, plot: Plot, now: SystemInstant, sample: PlotSample) -> bool {
        match &mut self.state {
            RtPlotState::Disabled => false,
            RtPlotState::NeedsInit => match ReadyRtPlot::init(plot) {
                Ok(mut ready) => {
                    let emitted = ready.emit(now, sample, &mut self.sample_x);
                    self.state = RtPlotState::Ready(ready);
                    emitted
                }
                Err(_) => false,
            },
            RtPlotState::Ready(ready) => ready.emit(now, sample, &mut self.sample_x),
        }
    }
}

const fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[cfg(test)]
mod tests;
