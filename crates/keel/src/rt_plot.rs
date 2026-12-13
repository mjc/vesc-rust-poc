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
    enabled: bool,
    initialized: bool,
    last_emit: Option<TimestampTicks>,
    sample_x: f32,
}

impl RtPlot {
    /// Create a disabled plot stream.
    pub(crate) const fn new() -> Self {
        Self {
            enabled: false,
            initialized: false,
            last_emit: None,
            sample_x: 0.0,
        }
    }

    /// Enable or disable plot output.
    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        if self.enabled != enabled {
            self.enabled = enabled;
            if !enabled {
                self.initialized = false;
            }
        }
    }

    /// Return whether plot output is enabled.
    pub(crate) const fn is_enabled(&self) -> bool {
        self.enabled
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
        self.initialized = true;
        Ok(())
    }

    /// Emit one frame when enabled and at least 500 system ticks have elapsed.
    pub(crate) fn emit(&mut self, plot: Plot, now: TimestampTicks, sample: PlotSample) -> bool {
        if !self.is_enabled() {
            return false;
        }
        if self
            .last_emit
            .is_some_and(|last| now.as_ticks().wrapping_sub(last.as_ticks()) < EMIT_INTERVAL_TICKS)
        {
            return false;
        }
        if !self.initialized && self.init_graphs(plot).is_err() {
            return false;
        }

        let values = [
            sample.pitch_deg,
            sample.eq_amps,
            sample.att_amps,
            sample.margin,
            sample.pushback_deg,
        ];
        for (index, value) in [
            (0_i32, values[0]),
            (1, values[1]),
            (2, values[2]),
            (3, values[3]),
            (4, values[4]),
        ] {
            if plot.set_graph(index).is_err()
                || plot
                    .send_points(self.sample_x, finite_or_zero(value))
                    .is_err()
            {
                return false;
            }
        }
        self.last_emit = Some(now);
        self.sample_x += 1.0;
        true
    }
}

const fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_disabled_with_no_emission_state() {
        let stream = RtPlot::new();
        assert!(!stream.is_enabled());
        assert_eq!(stream.last_emit, None);
        assert!(!stream.initialized);
    }

    #[test]
    fn interval_uses_wrapping_ticks() {
        let start = TimestampTicks::from_ticks(u32::MAX - 199);
        assert!(
            TimestampTicks::from_ticks(299)
                .as_ticks()
                .wrapping_sub(start.as_ticks())
                < EMIT_INTERVAL_TICKS
        );
        assert_eq!(
            TimestampTicks::from_ticks(300)
                .as_ticks()
                .wrapping_sub(start.as_ticks()),
            EMIT_INTERVAL_TICKS
        );
    }

    #[test]
    fn disabling_resets_graph_initialization() {
        let mut stream = RtPlot::new();
        stream.set_enabled(true);
        stream.initialized = true;
        stream.set_enabled(false);
        assert!(!stream.initialized);
        stream.set_enabled(true);
        assert!(!stream.initialized);
    }

    #[test]
    fn non_finite_values_are_sanitized() {
        assert_eq!(finite_or_zero(f32::NAN).to_bits(), 0.0_f32.to_bits());
        assert_eq!(finite_or_zero(f32::INFINITY).to_bits(), 0.0_f32.to_bits());
        assert_eq!(
            finite_or_zero(f32::NEG_INFINITY).to_bits(),
            0.0_f32.to_bits()
        );
        assert_eq!(finite_or_zero(1.25).to_bits(), 1.25_f32.to_bits());
    }
}
