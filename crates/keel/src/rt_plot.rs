//! Low-rate realtime plot streaming for VESC Tool.
#![forbid(unsafe_code)]

use vescpkg_rs::{
    Angle, Current, FinitePlotPoint, GraphHandle, InitializedPlot, Plot, PlotError, Ratio,
    SelectedGraph, SystemInstant, TickDuration,
};

const EMIT_INTERVAL: TickDuration = TickDuration::saturating_from_millis(50);

/// Values streamed to the realtime plot graphs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct PlotSample {
    pub pitch: Angle,
    pub equilibrium: Current,
    pub attitude: Current,
    pub margin: Ratio,
    pub pushback: Angle,
}

/// Optional low-rate VESC Tool plot output.
pub(crate) struct RtPlot {
    state: RtPlotState,
}

struct RtPlotState {
    phase: RtPlotPhase,
    last_attempt: Option<SystemInstant>,
    sample_x: f32,
}

enum RtPlotPhase {
    Disabled,
    NeedsInit,
    Ready(ReadyRtPlot),
}

struct ReadyRtPlot {
    plot: InitializedPlot,
    handles: [GraphHandle; 5],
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
        })
    }

    fn emit(&mut self, sample: PlotSample, sample_x: f32) -> bool {
        let values = [
            sample.pitch.as_degrees(),
            sample.equilibrium.as_amps(),
            sample.attitude.as_amps(),
            sample.margin.as_ratio(),
            sample.pushback.as_degrees(),
        ];
        for (handle, value) in self.handles.into_iter().zip(values) {
            let Ok(point) = FinitePlotPoint::try_new(sample_x, finite_or_zero(value)) else {
                return false;
            };
            let Ok(mut graph): Result<SelectedGraph<'_>, _> = self.plot.select_graph(handle) else {
                return false;
            };
            if graph.send_point(point).is_err() {
                return false;
            }
        }
        true
    }
}

impl RtPlot {
    /// Create a disabled plot stream.
    pub(crate) const fn new() -> Self {
        Self {
            state: RtPlotState {
                phase: RtPlotPhase::Disabled,
                last_attempt: None,
                sample_x: 0.0,
            },
        }
    }

    /// Enable or disable plot output.
    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        match (&self.state.phase, enabled) {
            (RtPlotPhase::Disabled, true) => self.state.phase = RtPlotPhase::NeedsInit,
            (RtPlotPhase::NeedsInit | RtPlotPhase::Ready(_), false) => {
                self.state.phase = RtPlotPhase::Disabled;
                self.state.last_attempt = None;
            }
            (RtPlotPhase::Disabled, false)
            | (RtPlotPhase::NeedsInit | RtPlotPhase::Ready(_), true) => {}
        }
    }

    /// Return whether plot output is enabled.
    pub(crate) const fn is_enabled(&self) -> bool {
        match &self.state.phase {
            RtPlotPhase::Disabled => false,
            RtPlotPhase::NeedsInit | RtPlotPhase::Ready(_) => true,
        }
    }

    /// Emit one frame when enabled and at least 500 system ticks have elapsed.
    pub(crate) fn emit(&mut self, plot: Plot, now: SystemInstant, sample: PlotSample) -> bool {
        // Bound failed initialization and partial frame retries too.
        if !self.is_enabled()
            || self
                .state
                .last_attempt
                .is_some_and(|last| now.wrapping_duration_since(last) < EMIT_INTERVAL)
        {
            return false;
        }
        self.state.last_attempt = Some(now);
        if let RtPlotPhase::NeedsInit = self.state.phase {
            let Ok(ready) = ReadyRtPlot::init(plot) else {
                return false;
            };
            self.state.phase = RtPlotPhase::Ready(ready);
        }
        let RtPlotPhase::Ready(ready) = &mut self.state.phase else {
            return false;
        };
        let emitted = ready.emit(sample, self.state.sample_x);
        if emitted {
            self.state.sample_x += 1.0;
        }
        emitted
    }
}

const fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[cfg(test)]
mod tests;
