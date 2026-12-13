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
#[allow(clippy::struct_excessive_bools, reason = "independent BMS alert flags")]
pub(crate) struct BmsStatus {
    pub(crate) active: bool,
    pub(crate) cell_over_voltage: bool,
    pub(crate) cell_under_voltage: bool,
    pub(crate) over_temp: bool,
    pub(crate) connection_lost: bool,
    pub(crate) faults: BmsFaults,
}

impl BmsStatus {
    pub(crate) const fn warning_active(self) -> bool {
        !self.faults.is_empty()
    }

    pub(crate) const fn hv_alert(self) -> bool {
        self.cell_over_voltage
    }

    pub(crate) const fn lv_alert(self) -> bool {
        self.cell_under_voltage
    }
}

pub(crate) struct BmsGuard {
    monitor: BmsMonitor,
    enabled: bool,
}

impl BmsGuard {
    pub(crate) const fn new() -> Self {
        Self {
            monitor: BmsMonitor::new(POLICY),
            enabled: false,
        }
    }

    /// Enable monitoring before a sample arrives, for systems requiring BMS presence.
    #[allow(dead_code)]
    pub(crate) fn enable(&mut self, now: TimestampTicks) {
        if !self.enabled {
            self.monitor.initialize_start_epoch(now);
            self.enabled = true;
        }
    }

    #[allow(dead_code)]
    pub(crate) fn record_sample(&mut self, sample: BmsSample, now: TimestampTicks) {
        self.enable(now);
        self.monitor.record_sample(sample);
    }

    /// Ingest a decoded sample received over CAN or Lisp telemetry.
    #[allow(dead_code)]
    pub(crate) fn ingest_sample(&mut self, sample: BmsSample, now: TimestampTicks) {
        self.record_sample(sample, now);
    }

    pub(crate) fn refresh(&mut self, now: TimestampTicks) -> BmsStatus {
        if !self.enabled {
            return BmsStatus::default();
        }

        self.monitor.refresh(true, THRESHOLDS, now);
        let sample = self.monitor.sample();
        let mut faults = self.monitor.faults();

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

        BmsStatus {
            active: true,
            cell_over_voltage: faults.contains(BmsFaults::CELL_OVER_VOLTAGE),
            cell_under_voltage: faults.contains(BmsFaults::CELL_UNDER_VOLTAGE),
            over_temp,
            connection_lost: faults.contains(BmsFaults::CONNECTION),
            faults,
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
    use super::{BmsGuard, BmsStatus, bms_sample_from_lisp_args};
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
        assert!(high.refresh(now).cell_over_voltage);

        let mut low = BmsGuard::new();
        low.record_sample(sample(2.80, 4.0, 20, 20), now);
        assert!(low.refresh(now).cell_under_voltage);

        let mut hot = BmsGuard::new();
        hot.record_sample(sample(3.5, 4.0, 20, 60), now);
        assert!(hot.refresh(now).over_temp);
    }

    #[test]
    fn reports_connection_timeout_after_startup_grace() {
        let mut guard = BmsGuard::new();
        guard.record_sample(
            sample(3.5, 4.0, 20, 20).with_message_age(VescSeconds::from_seconds(6.0)),
            TimestampTicks::from_ticks(0),
        );
        assert!(
            !guard
                .refresh(TimestampTicks::from_ticks(29_999))
                .connection_lost
        );
        assert!(
            guard
                .refresh(TimestampTicks::from_ticks(30_001))
                .connection_lost
        );
    }
}
