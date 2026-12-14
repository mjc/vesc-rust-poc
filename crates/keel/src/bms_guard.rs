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
mod tests {
    use super::{BmsAvailability, BmsGuard, BmsStatus, bms_sample_from_lisp_args};
    use vescpkg_rs::test_support::FirmwareTest;
    use vescpkg_rs::{BmsSample, LispArgs, LispValue, TimestampTicks, VescSeconds};

    fn sample(low: f32, high: f32, cell_temp: i32, bms_temp: i32) -> BmsSample {
        BmsSample::try_from_telemetry(low, high, 20, cell_temp, bms_temp, 0.0)
            .expect("valid test sample")
    }

    #[test]
    fn decodes_six_lisp_bms_arguments() {
        let _firmware = FirmwareTest::new();
        let values = [
            LispValue::from_f32(3.1),
            LispValue::from_f32(4.2),
            LispValue::from_i32(-2),
            LispValue::from_i32(43),
            LispValue::from_i32(55),
            LispValue::from_f32(0.5),
        ];
        let args = LispArgs::from_values(&values);
        assert_eq!(
            bms_sample_from_lisp_args(&args),
            BmsSample::try_from_telemetry(3.1, 4.2, -2, 43, 55, 0.5)
        );
    }

    #[test]
    fn rejects_missing_extra_and_invalid_lisp_bms_arguments() {
        let _firmware = FirmwareTest::new();
        let valid = [
            LispValue::from_f32(3.1),
            LispValue::from_f32(4.2),
            LispValue::from_i32(-2),
            LispValue::from_i32(43),
            LispValue::from_i32(55),
            LispValue::from_f32(0.5),
        ];
        assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&valid[..5])).is_none());
        assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&valid)).is_some());

        let mut extra = [LispValue::nil(); 7];
        extra[..6].copy_from_slice(&valid);
        assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&extra)).is_none());

        let invalid = [
            LispValue::from_f32(f32::NAN),
            LispValue::from_f32(4.2),
            LispValue::from_i32(-2),
            LispValue::from_i32(43),
            LispValue::from_i32(55),
            LispValue::from_f32(0.5),
        ];
        assert!(bms_sample_from_lisp_args(&LispArgs::from_values(&invalid)).is_none());
    }

    #[test]
    fn remains_inactive_without_a_smart_bms_sample() {
        let mut guard = BmsGuard::new();
        assert_eq!(guard.status().availability(), BmsAvailability::Disabled);
        for tick in [0, 3_000, 60_000] {
            assert_eq!(
                guard.refresh(TimestampTicks::from_ticks(tick)),
                BmsStatus::default()
            );
        }
    }

    #[test]
    fn reports_inclusive_cell_voltage_limits_and_temperature_fault() {
        let now = TimestampTicks::from_ticks(1_000);

        let mut high = BmsGuard::new();
        high.record_sample(sample(3.5, 4.30, 20, 20), now);
        assert!(high.refresh(now).hv_alert());

        let mut low = BmsGuard::new();
        low.record_sample(sample(2.80, 4.0, 20, 20), now);
        assert!(low.refresh(now).lv_alert());

        let mut hot = BmsGuard::new();
        hot.record_sample(sample(3.5, 4.0, 20, 60), now);
        assert!(hot.refresh(now).over_temp());
    }

    #[test]
    fn reports_connection_timeout_after_startup_grace() {
        let mut guard = BmsGuard::new();
        guard.enable(TimestampTicks::from_ticks(0));
        assert_eq!(guard.status().availability(), BmsAvailability::Grace);
        guard.record_sample(
            sample(3.5, 4.0, 20, 20).with_message_age(VescSeconds::from_seconds(6.0)),
            TimestampTicks::from_ticks(0),
        );
        let fresh = guard.refresh(TimestampTicks::from_ticks(29_999));
        assert!(fresh.is_available());
        assert!(!fresh.warning_active());
        let timed_out = guard.refresh(TimestampTicks::from_ticks(30_001));
        assert_eq!(timed_out.availability(), BmsAvailability::TimedOut);
        assert!(timed_out.connection_lost());
        assert!(!timed_out.warning_active());
        assert!(!timed_out.hv_alert() && !timed_out.lv_alert() && !timed_out.over_temp());
    }

    #[test]
    fn grace_availability_does_not_create_battery_warnings() {
        let mut guard = BmsGuard::new();
        guard.enable(TimestampTicks::from_ticks(0));
        let grace = guard.refresh(TimestampTicks::from_ticks(1));
        assert_eq!(grace.availability(), BmsAvailability::Grace);
        assert_eq!(grace.availability(), BmsAvailability::Grace);
        assert!(!grace.is_available());
        assert!(!grace.warning_active());
        assert!(!grace.hv_alert() && !grace.lv_alert() && !grace.over_temp());
    }
}
