#![forbid(unsafe_code)]

use vescpkg_rs::{
    BmsFaults, BmsMonitor, BmsPolicy, BmsSample, BmsTemperature, BmsTemperaturePolicy,
    BmsThresholds, ExtensionDescriptor, LispArgs, LispValue, StatefulLbmExtension, TimestampTicks,
    VescSeconds, Voltage,
};

pub(crate) struct ExtKeelBms;

fn bms_sample_from_lisp_args(args: &LispArgs<'_>) -> Option<BmsSample> {
    let (min_cell_v, max_cell_v, min_temp_c, max_temp_c, bms_temp_c, age_s) =
        args.extract::<(f32, f32, i32, i32, i32, f32)>()?;
    BmsSample::try_from_telemetry(
        min_cell_v, max_cell_v, min_temp_c, max_temp_c, bms_temp_c, age_s,
    )
}

impl StatefulLbmExtension for ExtKeelBms {
    type State = super::Session;

    fn call(state: &mut Self::State, args: LispArgs<'_>) -> LispValue {
        let Some(sample) = bms_sample_from_lisp_args(&args) else {
            return LispValue::boolean(false);
        };
        state.record_bms_sample(sample);
        LispValue::boolean(true)
    }
}

pub(crate) fn bms_extension_descriptor() -> ExtensionDescriptor<super::Session> {
    ExtensionDescriptor::stateful::<ExtKeelBms>(vescpkg_rs::extension_name!("ext-keel-bms"))
}

const POLICY: BmsPolicy = BmsPolicy::new(
    VescSeconds::ZERO,
    VescSeconds::from_seconds(5.0),
    VescSeconds::from_seconds(3.0),
    BmsTemperaturePolicy::NonPositiveMaxDisables,
);

const THRESHOLDS: BmsThresholds = BmsThresholds::new(
    Voltage::from_volts(2.80),
    Voltage::from_volts(4.30),
    Voltage::from_volts(0.5),
    BmsTemperature::from_degrees_celsius(0),
    BmsTemperature::from_degrees_celsius(60),
    BmsTemperature::from_degrees_celsius(60),
);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BmsAvailability {
    #[default]
    Disabled,
    Grace,
    Fresh(BmsAlerts),
    TimedOut,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) struct BmsAlerts {
    faults: BmsFaults,
}

impl BmsAlerts {
    const fn cell_over_voltage(self) -> bool {
        self.faults.contains(BmsFaults::CELL_OVER_VOLTAGE)
    }
    const fn cell_under_voltage(self) -> bool {
        self.faults.contains(BmsFaults::CELL_UNDER_VOLTAGE)
    }
    const fn over_temp(self) -> bool {
        self.faults.contains(BmsFaults::CELL_OVER_TEMPERATURE)
            || self.faults.contains(BmsFaults::BMS_OVER_TEMPERATURE)
    }
    const fn is_empty(self) -> bool {
        self.faults.is_empty()
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) struct BmsStatus {
    availability: BmsAvailability,
}

impl BmsStatus {
    pub(crate) const fn warning_flags(self) -> super::feedback::BmsWarningFlags {
        match self.availability {
            BmsAvailability::Fresh(alerts) => super::feedback::BmsWarningFlags {
                high_voltage: alerts.cell_over_voltage(),
                low_voltage: alerts.cell_under_voltage(),
                over_temp: alerts.over_temp(),
            },
            BmsAvailability::Disabled | BmsAvailability::Grace | BmsAvailability::TimedOut => {
                super::feedback::BmsWarningFlags {
                    high_voltage: false,
                    low_voltage: false,
                    over_temp: false,
                }
            }
        }
    }
    pub(crate) const fn led_fault(self) -> bool {
        match self.availability {
            BmsAvailability::TimedOut => true,
            BmsAvailability::Fresh(alerts) => !alerts.is_empty(),
            BmsAvailability::Disabled | BmsAvailability::Grace => false,
        }
    }
    #[cfg(test)]
    pub(crate) const fn availability(self) -> BmsAvailability {
        self.availability
    }
    #[cfg(test)]
    pub(crate) const fn is_available(self) -> bool {
        #[allow(
            clippy::match_like_matches_macro,
            reason = "matches! is forbidden in production code"
        )]
        match self.availability {
            BmsAvailability::Fresh(_) => true,
            _ => false,
        }
    }
    #[cfg(test)]
    pub(crate) const fn warning_active(self) -> bool {
        match self.availability {
            BmsAvailability::Fresh(alerts) => !alerts.is_empty(),
            _ => false,
        }
    }
    #[cfg(test)]
    pub(crate) const fn hv_alert(self) -> bool {
        match self.availability {
            BmsAvailability::Fresh(alerts) => alerts.cell_over_voltage(),
            _ => false,
        }
    }
    #[cfg(test)]
    pub(crate) const fn lv_alert(self) -> bool {
        match self.availability {
            BmsAvailability::Fresh(alerts) => alerts.cell_under_voltage(),
            _ => false,
        }
    }
    #[cfg(test)]
    pub(crate) const fn over_temp(self) -> bool {
        match self.availability {
            BmsAvailability::Fresh(alerts) => alerts.over_temp(),
            _ => false,
        }
    }
    #[cfg(test)]
    pub(crate) const fn connection_lost(self) -> bool {
        #[allow(
            clippy::match_like_matches_macro,
            reason = "matches! is forbidden in production code"
        )]
        match self.availability {
            BmsAvailability::TimedOut => true,
            _ => false,
        }
    }
}

enum SampleState {
    AwaitingFirst,
    Received,
}

struct EnabledMonitor {
    monitor: BmsMonitor,
    samples: SampleState,
}

pub(crate) struct BmsGuard {
    enabled: Option<EnabledMonitor>,
}

impl BmsGuard {
    pub(crate) const fn new() -> Self {
        Self { enabled: None }
    }

    fn monitor(&mut self, now: TimestampTicks) -> &mut EnabledMonitor {
        self.enabled.get_or_insert_with(|| {
            let mut monitor = BmsMonitor::new(POLICY);
            monitor.initialize_start_epoch(now);
            EnabledMonitor {
                monitor,
                samples: SampleState::AwaitingFirst,
            }
        })
    }

    /// Enable monitoring before a sample arrives, for systems requiring BMS presence.
    #[allow(dead_code)]
    pub(crate) fn enable(&mut self, now: TimestampTicks) {
        self.monitor(now);
    }

    pub(crate) fn record_sample(&mut self, sample: BmsSample, now: TimestampTicks) {
        let enabled = self.monitor(now);
        enabled.monitor.record_sample(sample);
        enabled.samples = SampleState::Received;
    }

    /// Ingest a decoded sample received over CAN or Lisp telemetry.
    #[allow(dead_code)]
    pub(crate) fn ingest_sample(&mut self, sample: BmsSample, now: TimestampTicks) {
        self.record_sample(sample, now);
    }

    pub(crate) fn refresh(&mut self, now: TimestampTicks) -> BmsStatus {
        let Some(enabled) = self.enabled.as_mut() else {
            return BmsStatus::default();
        };
        enabled.monitor.refresh(true, THRESHOLDS, now);
        enabled.status()
    }

    #[cfg(test)]
    pub(crate) fn status(&self) -> BmsStatus {
        self.enabled
            .as_ref()
            .map_or_else(BmsStatus::default, EnabledMonitor::status)
    }
}

impl EnabledMonitor {
    fn status(&self) -> BmsStatus {
        let availability = match self.samples {
            SampleState::AwaitingFirst => BmsAvailability::Grace,
            SampleState::Received => self.fresh_availability(),
        };
        BmsStatus { availability }
    }

    fn fresh_availability(&self) -> BmsAvailability {
        let monitor = &self.monitor;
        let sample = monitor.sample();
        let mut faults = monitor.faults();

        // The shared monitor's generic threshold evaluator uses strict comparisons;
        // this guard's configured alert limits are inclusive.
        faults.set(
            BmsFaults::CELL_OVER_VOLTAGE,
            faults.contains(BmsFaults::CELL_OVER_VOLTAGE)
                || sample.cell_high_voltage() >= THRESHOLDS.cell_high_voltage(),
        );
        faults.set(
            BmsFaults::CELL_UNDER_VOLTAGE,
            faults.contains(BmsFaults::CELL_UNDER_VOLTAGE)
                || sample.cell_low_voltage() <= THRESHOLDS.cell_low_voltage(),
        );
        let over_temp = sample.cell_high_temperature() >= THRESHOLDS.cell_high_temperature()
            || sample.bms_high_temperature() >= THRESHOLDS.bms_high_temperature();
        faults.set(BmsFaults::CELL_OVER_TEMPERATURE, over_temp);
        faults.set(BmsFaults::BMS_OVER_TEMPERATURE, over_temp);

        if faults.contains(BmsFaults::CONNECTION) {
            BmsAvailability::TimedOut
        } else {
            BmsAvailability::Fresh(BmsAlerts { faults })
        }
    }
}

impl Default for BmsGuard {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
