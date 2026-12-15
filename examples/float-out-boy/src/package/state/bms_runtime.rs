use crate::config::BmsConfig;
use crate::protocol::FloatOutBoyBeepReason;
use vescpkg_rs::TickDuration;
use vescpkg_rs::{
    BmsFaults, BmsMonitoring, BmsPolicy, BmsSample, BmsTemperaturePolicy, SystemInstant,
    VescSeconds,
};

#[expect(
    non_snake_case,
    reason = "keep the existing package policy name while returning its fallibly constructed typed value"
)]
pub(crate) fn REFLOAT_BMS_POLICY() -> BmsPolicy {
    BmsPolicy::try_new(
        VescSeconds::from_seconds(42.0),
        VescSeconds::from_seconds(5.0),
        VescSeconds::from_seconds(5.0),
        BmsTemperaturePolicy::NonPositiveMaxDisables,
    )
    .unwrap_or(BmsPolicy::DEFAULT)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct BmsRuntimeState {
    monitor: BmsMonitoring,
    alert_ticks: SystemInstant,
}

impl Default for BmsRuntimeState {
    fn default() -> Self {
        Self {
            monitor: BmsMonitoring::enabled(REFLOAT_BMS_POLICY()),
            alert_ticks: SystemInstant::default(),
        }
    }
}

impl BmsRuntimeState {
    pub(super) fn record_sample(&mut self, sample: BmsSample) {
        self.monitor.ingest_sample(sample);
    }

    pub(super) fn initialize_start_epoch(&mut self, now: SystemInstant) {
        self.monitor.initialize_start_epoch(now);
    }

    pub(super) fn refresh(&mut self, config: BmsConfig, now: SystemInstant) {
        match config {
            BmsConfig::Enabled(thresholds) => {
                if let BmsMonitoring::Disabled = self.monitor {
                    self.monitor.enable(REFLOAT_BMS_POLICY());
                    self.monitor.initialize_start_epoch(now);
                }
                let _ = self.monitor.refresh(now, thresholds);
            }
            BmsConfig::Disabled => self.monitor.disable(),
        }
    }

    pub(super) const fn faults(&self) -> BmsFaults {
        self.monitor.faults()
    }

    #[cfg(test)]
    pub(super) fn sample(&self) -> BmsSample {
        match self.monitor.monitor() {
            Some(monitor) => monitor.sample(),
            None => BmsSample::default(),
        }
    }

    pub(super) fn take_ready_alert_reason(
        &mut self,
        system_time_ticks: SystemInstant,
        disengage_ticks: SystemInstant,
    ) -> Option<FloatOutBoyBeepReason> {
        let connection = self.faults().contains(BmsFaults::CONNECTION);
        let balance = self.faults().contains(BmsFaults::CELL_BALANCE)
            && system_time_ticks.wrapping_duration_since(disengage_ticks)
                > TickDuration::saturating_from_secs(5);
        ((connection || balance)
            && system_time_ticks.wrapping_duration_since(self.alert_ticks)
                > TickDuration::saturating_from_secs(15))
        .then(|| {
            self.alert_ticks = system_time_ticks;
            if connection {
                FloatOutBoyBeepReason::BmsConnection
            } else {
                FloatOutBoyBeepReason::CellBalance
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::BmsRuntimeState;
    use crate::config::BmsConfig;
    use vescpkg_rs::{
        BmsFaults, BmsSample, BmsTemperature, BmsThresholds, SystemInstant, VescSeconds, Voltage,
    };

    fn thresholds() -> BmsThresholds {
        BmsThresholds::try_new(
            Voltage::from_volts(2.7),
            Voltage::from_volts(4.3),
            Voltage::from_volts(0.2),
            BmsTemperature::from_degrees_celsius(0),
            BmsTemperature::from_degrees_celsius(45),
            BmsTemperature::from_degrees_celsius(60),
        )
        .expect("test BMS thresholds are valid")
    }

    fn sample() -> BmsSample {
        BmsSample::new(
            Voltage::from_volts(3.9),
            Voltage::from_volts(4.0),
            BmsTemperature::from_degrees_celsius(10),
            BmsTemperature::from_degrees_celsius(30),
            BmsTemperature::from_degrees_celsius(40),
            VescSeconds::from_seconds(1.0),
        )
    }

    #[test]
    fn disabled_monitor_clears_faults_and_enabled_config_restarts_monitoring() {
        let mut runtime = BmsRuntimeState::default();
        let now = SystemInstant::from_ticks(0);
        runtime.initialize_start_epoch(now);
        runtime.record_sample(BmsSample::new(
            Voltage::from_volts(2.0),
            Voltage::from_volts(4.5),
            BmsTemperature::from_degrees_celsius(-5),
            BmsTemperature::from_degrees_celsius(50),
            BmsTemperature::from_degrees_celsius(70),
            VescSeconds::from_seconds(1.0),
        ));
        runtime.refresh(BmsConfig::Enabled(thresholds()), now);
        assert_ne!(runtime.faults(), BmsFaults::empty());

        runtime.refresh(BmsConfig::Disabled, now);
        assert_eq!(runtime.faults(), BmsFaults::empty());

        let restarted_at = SystemInstant::from_ticks(1);
        runtime.refresh(BmsConfig::Enabled(thresholds()), restarted_at);
        runtime.record_sample(sample());
        runtime.refresh(BmsConfig::Enabled(thresholds()), restarted_at);
        assert_eq!(runtime.sample(), sample());
        assert_eq!(runtime.faults(), BmsFaults::empty());
    }
}
