use core::ops::{Deref, DerefMut};

use crate::protocol::FloatOutBoyBeepReason;
use vescpkg_rs::{
    BmsFaults, BmsMonitor, BmsPolicy, BmsTemperaturePolicy, TimestampTicks, VescSeconds,
    WrappingTimer,
};

pub(crate) const REFLOAT_BMS_POLICY: BmsPolicy = BmsPolicy::new(
    VescSeconds::from_seconds(42.0),
    VescSeconds::from_seconds(5.0),
    VescSeconds::from_seconds(5.0),
    BmsTemperaturePolicy::NonPositiveMaxDisables,
);

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct BmsRuntimeState {
    monitor: BmsMonitor,
    alert_ticks: WrappingTimer,
}

impl Default for BmsRuntimeState {
    fn default() -> Self {
        Self {
            monitor: BmsMonitor::new(REFLOAT_BMS_POLICY),
            alert_ticks: WrappingTimer::default(),
        }
    }
}

impl Deref for BmsRuntimeState {
    type Target = BmsMonitor;

    fn deref(&self) -> &Self::Target {
        &self.monitor
    }
}

impl DerefMut for BmsRuntimeState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.monitor
    }
}

impl BmsRuntimeState {
    pub(super) fn take_ready_alert_reason(
        &mut self,
        system_time_ticks: TimestampTicks,
        disengage_ticks: WrappingTimer,
    ) -> Option<FloatOutBoyBeepReason> {
        let connection = self.faults().contains(BmsFaults::CONNECTION);
        let balance = self.faults().contains(BmsFaults::CELL_BALANCE)
            && disengage_ticks.older_than_secs(system_time_ticks, 5);
        ((connection || balance) && self.alert_ticks.older_than_secs(system_time_ticks, 15)).then(
            || {
                self.alert_ticks.restart(system_time_ticks);
                if connection {
                    FloatOutBoyBeepReason::BmsConnection
                } else {
                    FloatOutBoyBeepReason::CellBalance
                }
            },
        )
    }
}
