#![forbid(unsafe_code)]

use vescpkg_rs::{
    BmsFaults, BmsMonitor, BmsPolicy, BmsSample, BmsTemperature, BmsTemperaturePolicy,
    BmsThresholds, ExtensionDescriptor, LispArgs, LispValue, StatefulLbmExtension, SystemInstant,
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

fn policy() -> BmsPolicy {
    BmsPolicy::try_new(
        VescSeconds::ZERO,
        VescSeconds::from_seconds(5.0),
        VescSeconds::from_seconds(3.0),
        BmsTemperaturePolicy::NonPositiveMaxDisables,
    )
    .unwrap_or(BmsPolicy::DEFAULT)
}

fn thresholds() -> BmsThresholds {
    BmsThresholds::try_new(
        Voltage::from_volts(2.80),
        Voltage::from_volts(4.30),
        Voltage::from_volts(0.5),
        BmsTemperature::from_degrees_celsius(0),
        BmsTemperature::from_degrees_celsius(60),
        BmsTemperature::from_degrees_celsius(60),
    )
    .unwrap_or(BmsThresholds::DEFAULT)
}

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
    pub(crate) const fn inhibits_braking(self) -> bool {
        match self.availability {
            BmsAvailability::Disabled => false,
            BmsAvailability::Fresh(alerts) => !alerts.is_empty(),
            BmsAvailability::Grace | BmsAvailability::TimedOut => true,
        }
    }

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
        matches!(self.availability, BmsAvailability::Fresh(_))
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
        matches!(self.availability, BmsAvailability::TimedOut)
    }
}

pub(crate) struct BmsGuard {
    state: BmsGuardState,
}

#[derive(Clone, Copy)]
enum BmsGuardState {
    Disabled,
    Grace(BmsMonitor),
    Active(BmsMonitor),
}

impl BmsGuard {
    pub(crate) const fn new() -> Self {
        Self {
            state: BmsGuardState::Disabled,
        }
    }

    /// Enable monitoring before a sample arrives, for systems requiring BMS presence.
    #[cfg(test)]
    pub(crate) fn enable(&mut self, now: SystemInstant) {
        let mut monitor = BmsMonitor::new(policy());
        monitor.initialize_start_epoch(now);
        self.state = BmsGuardState::Grace(monitor);
    }

    pub(crate) fn record_sample(&mut self, sample: BmsSample, now: SystemInstant) {
        let mut monitor = match self.state {
            BmsGuardState::Disabled => {
                let mut monitor = BmsMonitor::new(policy());
                monitor.initialize_start_epoch(now);
                monitor
            }
            BmsGuardState::Grace(monitor) | BmsGuardState::Active(monitor) => monitor,
        };
        monitor.record_sample(sample);
        self.state = BmsGuardState::Active(monitor);
    }

    pub(crate) fn refresh(&mut self, now: SystemInstant) -> BmsStatus {
        let (monitor, has_sample) = match self.state {
            BmsGuardState::Disabled => return BmsStatus::default(),
            BmsGuardState::Grace(monitor) => (monitor, false),
            BmsGuardState::Active(monitor) => (monitor, true),
        };
        let mut monitor = monitor;
        monitor.refresh(thresholds(), now);
        let faults = monitor.faults();
        self.state = if has_sample {
            BmsGuardState::Active(monitor)
        } else {
            BmsGuardState::Grace(monitor)
        };
        Self::status_with_faults(monitor, has_sample, faults)
    }

    #[cfg(test)]
    pub(crate) fn status(&self) -> BmsStatus {
        match self.state {
            BmsGuardState::Disabled => BmsStatus::default(),
            BmsGuardState::Grace(monitor) => {
                Self::status_with_faults(monitor, false, monitor.faults())
            }
            BmsGuardState::Active(monitor) => {
                Self::status_with_faults(monitor, true, monitor.faults())
            }
        }
    }

    fn status_with_faults(
        monitor: BmsMonitor,
        has_sample: bool,
        mut faults: BmsFaults,
    ) -> BmsStatus {
        let sample = monitor.sample();
        let limits = thresholds();

        // The shared monitor's generic threshold evaluator uses strict comparisons;
        // this guard's configured alert limits are inclusive.
        faults.set(
            BmsFaults::CELL_OVER_VOLTAGE,
            faults.contains(BmsFaults::CELL_OVER_VOLTAGE)
                || sample.cell_high_voltage() >= limits.cell_high_voltage(),
        );
        faults.set(
            BmsFaults::CELL_UNDER_VOLTAGE,
            faults.contains(BmsFaults::CELL_UNDER_VOLTAGE)
                || sample.cell_low_voltage() <= limits.cell_low_voltage(),
        );
        let over_temp = sample.cell_high_temperature() >= limits.cell_high_temperature()
            || sample.bms_high_temperature() >= limits.bms_high_temperature();
        faults.set(BmsFaults::CELL_OVER_TEMPERATURE, over_temp);
        faults.set(BmsFaults::BMS_OVER_TEMPERATURE, over_temp);

        let availability = match (has_sample, faults.contains(BmsFaults::CONNECTION)) {
            (false, false) => BmsAvailability::Grace,
            (_, true) => BmsAvailability::TimedOut,
            (true, false) => BmsAvailability::Fresh(BmsAlerts { faults }),
        };
        BmsStatus { availability }
    }
}

impl Default for BmsGuard {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
