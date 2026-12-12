use core::ops::{Deref, DerefMut};

use crate::protocol::FloatOutBoyBeepReason;
use vescpkg_rs::BmsFaults;
use vescpkg_rs::{BmsMonitor, TimestampTicks, WrappingTimer};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct BmsRuntimeState {
    monitor: BmsMonitor,
    alert_ticks: WrappingTimer,
}

impl Default for BmsRuntimeState {
    fn default() -> Self {
        Self {
            monitor: BmsMonitor::new(vescpkg_rs::BmsPolicy::new(
                vescpkg_rs::VescSeconds::ZERO,
                vescpkg_rs::VescSeconds::ZERO,
                vescpkg_rs::VescSeconds::ZERO,
                vescpkg_rs::BmsTemperaturePolicy::AlwaysCheck,
            )),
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
