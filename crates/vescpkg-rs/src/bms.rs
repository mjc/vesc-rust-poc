//! Shared VESC package BMS monitoring state and threshold evaluation.

use crate::{TimestampTicks, VescSeconds, Voltage, timer_older};

/// Integer BMS temperature used by VESC package configuration and telemetry.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(transparent)]
pub struct BmsTemperature(i32);

impl BmsTemperature {
    /// Build a BMS temperature from whole degrees Celsius.
    #[must_use]
    pub const fn from_degrees_celsius(degrees_celsius: i32) -> Self {
        Self(degrees_celsius)
    }

    /// Decode VESC's signed one-byte BMS temperature configuration.
    #[must_use]
    pub fn from_config_byte(encoded: u8) -> Self {
        Self(i32::from(i8::from_be_bytes([encoded])))
    }

    /// Encode VESC's signed one-byte BMS temperature configuration.
    #[must_use]
    pub const fn to_config_byte(self) -> u8 {
        self.0.to_le_bytes()[0]
    }
}

/// Controls which configured temperature limits the BMS monitor checks.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum BmsTemperaturePolicy {
    /// Apply all configured cell and BMS temperature limits.
    #[default]
    AlwaysCheck,
    /// A nonpositive cell maximum disables both cell temperature checks.
    /// A nonpositive BMS maximum disables the BMS temperature check.
    NonPositiveMaxDisables,
}

impl BmsTemperaturePolicy {
    fn checks_maximum(self, maximum: BmsTemperature) -> bool {
        match self {
            Self::AlwaysCheck => true,
            Self::NonPositiveMaxDisables => maximum > BmsTemperature::default(),
        }
    }
}

crate::typed_fields! {
    /// Package-supplied startup, timeout, and temperature policy for BMS monitoring.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct BmsPolicy {
        startup_sample_age: VescSeconds => startup_sample_age,
        stale_timeout: VescSeconds => stale_timeout,
        startup_grace_window: VescSeconds => startup_grace_window,
        temperature_policy: BmsTemperaturePolicy => temperature_policy,
    }
}

crate::typed_fields! {
    /// Latest typed BMS telemetry used by the shared monitor.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct BmsSample {
        cell_low_voltage: Voltage => cell_low_voltage,
        cell_high_voltage: Voltage => cell_high_voltage,
        cell_low_temperature: BmsTemperature => cell_low_temperature,
        cell_high_temperature: BmsTemperature => cell_high_temperature,
        bms_high_temperature: BmsTemperature => bms_high_temperature,
        message_age: VescSeconds => message_age => with_message_age,
    }
}

crate::typed_fields! {
    /// Typed BMS fault thresholds supplied by one package's configuration.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct BmsThresholds {
        cell_low_voltage: Voltage => cell_low_voltage,
        cell_high_voltage: Voltage => cell_high_voltage,
        cell_balance_voltage: Voltage => cell_balance_voltage,
        cell_low_temperature: BmsTemperature => cell_low_temperature,
        cell_high_temperature: BmsTemperature => cell_high_temperature,
        bms_high_temperature: BmsTemperature => bms_high_temperature,
    }
}

impl Default for BmsSample {
    fn default() -> Self {
        Self::with_startup_age(VescSeconds::ZERO)
    }
}

impl BmsSample {
    /// Build a startup placeholder with zero readings and the supplied message age.
    #[must_use]
    pub const fn with_startup_age(message_age: VescSeconds) -> Self {
        Self::new(
            Voltage::ZERO,
            Voltage::ZERO,
            BmsTemperature::from_degrees_celsius(0),
            BmsTemperature::from_degrees_celsius(0),
            BmsTemperature::from_degrees_celsius(0),
            message_age,
        )
    }

    /// Decode one finite numeric BMS telemetry sample.
    #[must_use]
    pub fn try_from_telemetry(
        cell_low_voltage: f32,
        cell_high_voltage: f32,
        cell_low_temperature: i32,
        cell_high_temperature: i32,
        bms_high_temperature: i32,
        message_age: f32,
    ) -> Option<Self> {
        [cell_low_voltage, cell_high_voltage, message_age]
            .into_iter()
            .all(f32::is_finite)
            .then(|| {
                Self::new(
                    Voltage::from_volts(cell_low_voltage),
                    Voltage::from_volts(cell_high_voltage),
                    BmsTemperature::from_degrees_celsius(cell_low_temperature),
                    BmsTemperature::from_degrees_celsius(cell_high_temperature),
                    BmsTemperature::from_degrees_celsius(bms_high_temperature),
                    VescSeconds::from_seconds(message_age),
                )
            })
    }
}

bitflags::bitflags! {
    /// Standard shared VESC package BMS fault mask.
    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
    pub struct BmsFaults: u8 {
        /// BMS telemetry timed out after startup grace.
        const CONNECTION = 1 << 0;
        /// The BMS temperature exceeded its configured maximum.
        const BMS_OVER_TEMPERATURE = 1 << 1;
        /// The highest cell voltage exceeded its configured maximum.
        const CELL_OVER_VOLTAGE = 1 << 2;
        /// The lowest cell voltage fell below its configured minimum.
        const CELL_UNDER_VOLTAGE = 1 << 3;
        /// The highest cell temperature exceeded its configured maximum.
        const CELL_OVER_TEMPERATURE = 1 << 4;
        /// The lowest cell temperature fell below its configured minimum.
        const CELL_UNDER_TEMPERATURE = 1 << 5;
        /// The cell-voltage spread exceeded its configured maximum.
        const CELL_BALANCE = 1 << 6;
    }
}

/// Whether the shared BMS connection-fault startup grace has elapsed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BmsStartupGrace {
    /// Suppress a stale-message connection fault during startup.
    Active,
    /// Report a stale-message connection fault.
    Elapsed,
}

impl BmsStartupGrace {
    /// Select startup-grace state from the package timer result.
    #[must_use]
    pub const fn from_elapsed(elapsed: bool) -> Self {
        if elapsed { Self::Elapsed } else { Self::Active }
    }
}

fn is_age_stale(message_age: VescSeconds, stale_timeout: VescSeconds) -> bool {
    match message_age.partial_cmp(&stale_timeout) {
        None | Some(core::cmp::Ordering::Greater) => true,
        Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal) => false,
    }
}

impl BmsFaults {
    /// Evaluate BMS faults using the supplied thresholds, startup grace, and policy.
    #[must_use]
    pub fn evaluate(
        enabled: bool,
        sample: BmsSample,
        thresholds: BmsThresholds,
        startup_grace: BmsStartupGrace,
        policy: BmsPolicy,
    ) -> Self {
        if !enabled {
            return Self::empty();
        }
        if is_age_stale(sample.message_age(), policy.stale_timeout()) {
            return match startup_grace {
                BmsStartupGrace::Active => Self::empty(),
                BmsStartupGrace::Elapsed => Self::CONNECTION,
            };
        }

        let mut faults = Self::empty();
        faults.set(
            Self::CELL_UNDER_VOLTAGE,
            sample.cell_low_voltage() < thresholds.cell_low_voltage(),
        );
        faults.set(
            Self::CELL_OVER_VOLTAGE,
            sample.cell_high_voltage() > thresholds.cell_high_voltage(),
        );
        let temperature_policy = policy.temperature_policy();
        let cell_temperatures_enabled =
            temperature_policy.checks_maximum(thresholds.cell_high_temperature());
        faults.set(
            Self::CELL_OVER_TEMPERATURE,
            cell_temperatures_enabled
                && sample.cell_high_temperature() > thresholds.cell_high_temperature(),
        );
        faults.set(
            Self::CELL_UNDER_TEMPERATURE,
            cell_temperatures_enabled
                && sample.cell_low_temperature() < thresholds.cell_low_temperature(),
        );
        faults.set(
            Self::BMS_OVER_TEMPERATURE,
            temperature_policy.checks_maximum(thresholds.bms_high_temperature())
                && sample.bms_high_temperature() > thresholds.bms_high_temperature(),
        );
        faults.set(
            Self::CELL_BALANCE,
            (sample.cell_low_voltage() - sample.cell_high_voltage()).abs()
                > thresholds.cell_balance_voltage(),
        );
        faults
    }
}

/// Shared latest-sample, fault-mask, and startup-grace BMS monitor state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BmsMonitor {
    policy: BmsPolicy,
    sample: BmsSample,
    faults: BmsFaults,
    start_ticks: Option<TimestampTicks>,
    last_push_ticks: Option<TimestampTicks>,
    sample_stale: bool,
}

impl BmsMonitor {
    /// Initialize a monitor with the supplied package policy and startup sample age.
    #[must_use]
    pub const fn new(policy: BmsPolicy) -> Self {
        Self {
            policy,
            sample: BmsSample::with_startup_age(policy.startup_sample_age()),
            faults: BmsFaults::empty(),
            start_ticks: None,
            last_push_ticks: None,
            sample_stale: false,
        }
    }

    /// Return the policy used to initialize and refresh the monitor.
    #[must_use]
    pub const fn policy(self) -> BmsPolicy {
        self.policy
    }

    /// Atomically replace the latest BMS sample.
    pub fn record_sample(&mut self, sample: BmsSample) {
        self.sample = sample;
        self.last_push_ticks = None;
    }

    /// Set the package startup epoch used for connection-fault grace.
    pub fn initialize_start_epoch(&mut self, now: TimestampTicks) {
        self.start_ticks = Some(now);
    }

    /// Refresh the fault mask from the latest sample and thresholds.
    pub fn refresh(&mut self, enabled: bool, thresholds: BmsThresholds, now: TimestampTicks) {
        let last_push_ticks = *self.last_push_ticks.get_or_insert(now);
        let message_age = self.sample.message_age()
            + TimestampTicks::from_ticks(now.wrapping_duration_since(last_push_ticks).as_ticks())
                .as_vesc_seconds();
        let sample = self.sample.with_message_age(message_age);
        self.sample_stale =
            enabled && is_age_stale(sample.message_age(), self.policy.stale_timeout());
        let start_ticks = *self.start_ticks.get_or_insert(now);
        let startup_timeout_elapsed =
            timer_older(now, start_ticks, self.policy.startup_grace_window());
        self.faults = BmsFaults::evaluate(
            enabled,
            sample,
            thresholds,
            BmsStartupGrace::from_elapsed(startup_timeout_elapsed),
            self.policy,
        );
    }

    /// Return whether monitoring was enabled and the evaluated sample exceeded the stale timeout.
    #[must_use]
    pub const fn is_sample_stale(self) -> bool {
        self.sample_stale
    }

    /// Return the latest complete BMS sample.
    #[must_use]
    pub const fn sample(self) -> BmsSample {
        self.sample
    }

    /// Return the current evaluated BMS fault mask.
    #[must_use]
    pub const fn faults(self) -> BmsFaults {
        self.faults
    }
}

#[cfg(test)]
mod tests {
    use super::{
        BmsFaults, BmsMonitor, BmsPolicy, BmsSample, BmsStartupGrace, BmsTemperature,
        BmsTemperaturePolicy, BmsThresholds,
    };
    use crate::{TimestampTicks, VescSeconds, Voltage};

    #[test]
    fn evaluate_applies_thresholds_and_suppresses_faults_as_configured() {
        let policy = BmsPolicy::new(
            VescSeconds::ZERO,
            VescSeconds::from_seconds(2.0),
            VescSeconds::from_seconds(7.0),
            BmsTemperaturePolicy::NonPositiveMaxDisables,
        );
        let thresholds = BmsThresholds::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(4.2),
            Voltage::from_volts(0.2),
            BmsTemperature::from_degrees_celsius(5),
            BmsTemperature::from_degrees_celsius(50),
            BmsTemperature::from_degrees_celsius(60),
        );
        let sample =
            BmsSample::try_from_telemetry(2.9, 4.3, 4, 51, 61, 0.0).expect("finite BMS sample");
        assert_eq!(
            BmsFaults::evaluate(true, sample, thresholds, BmsStartupGrace::Elapsed, policy),
            BmsFaults::CELL_UNDER_VOLTAGE
                | BmsFaults::CELL_OVER_VOLTAGE
                | BmsFaults::CELL_UNDER_TEMPERATURE
                | BmsFaults::CELL_OVER_TEMPERATURE
                | BmsFaults::BMS_OVER_TEMPERATURE
                | BmsFaults::CELL_BALANCE
        );

        let stale = sample.with_message_age(VescSeconds::from_seconds(2.1));
        assert_eq!(
            BmsFaults::evaluate(true, stale, thresholds, BmsStartupGrace::Active, policy),
            BmsFaults::empty()
        );
        assert_eq!(
            BmsFaults::evaluate(true, stale, thresholds, BmsStartupGrace::Elapsed, policy),
            BmsFaults::CONNECTION
        );
        assert_eq!(
            BmsFaults::evaluate(false, sample, thresholds, BmsStartupGrace::Elapsed, policy),
            BmsFaults::empty()
        );
    }

    #[test]
    fn monitor_applies_the_configured_temperature_policy() {
        let thresholds = BmsThresholds::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(4.2),
            Voltage::from_volts(0.2),
            BmsTemperature::from_degrees_celsius(-10),
            BmsTemperature::from_degrees_celsius(0),
            BmsTemperature::from_degrees_celsius(-5),
        );
        let sample =
            BmsSample::try_from_telemetry(3.9, 4.0, -11, 1, -4, 0.0).expect("finite BMS sample");
        for (temperature_policy, expected) in [
            (
                BmsTemperaturePolicy::AlwaysCheck,
                BmsFaults::CELL_UNDER_TEMPERATURE
                    | BmsFaults::CELL_OVER_TEMPERATURE
                    | BmsFaults::BMS_OVER_TEMPERATURE,
            ),
            (
                BmsTemperaturePolicy::NonPositiveMaxDisables,
                BmsFaults::empty(),
            ),
        ] {
            let mut monitor = BmsMonitor::new(BmsPolicy::new(
                VescSeconds::ZERO,
                VescSeconds::from_seconds(1.0),
                VescSeconds::ZERO,
                temperature_policy,
            ));
            monitor.record_sample(sample);
            monitor.refresh(true, thresholds, TimestampTicks::from_ticks(0));
            assert_eq!(monitor.faults(), expected);
        }
    }

    #[test]
    fn default_sample_has_zero_message_age() {
        assert_eq!(BmsSample::default().message_age(), VescSeconds::ZERO);
    }

    #[test]
    fn monitor_applies_custom_startup_age_and_strict_stale_and_grace_boundaries() {
        let thresholds = BmsThresholds::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(4.2),
            Voltage::from_volts(0.2),
            BmsTemperature::default(),
            BmsTemperature::default(),
            BmsTemperature::default(),
        );
        let startup_age = VescSeconds::from_seconds(2.0);
        let policy = BmsPolicy::new(
            startup_age,
            VescSeconds::from_seconds(3.0),
            VescSeconds::from_seconds(7.0),
            BmsTemperaturePolicy::NonPositiveMaxDisables,
        );
        let mut monitor = BmsMonitor::new(policy);
        assert_eq!(monitor.sample().message_age(), startup_age);
        assert_eq!(monitor.policy(), policy);
        monitor.initialize_start_epoch(TimestampTicks::from_ticks(100));
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(100));
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(10_100));
        assert!(!monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::CELL_UNDER_VOLTAGE);
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(10_101));
        assert!(monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::empty());

        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(70_100));
        assert_eq!(monitor.faults(), BmsFaults::empty());
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(70_101));
        assert_eq!(monitor.faults(), BmsFaults::CONNECTION);

        let sample =
            BmsSample::try_from_telemetry(3.9, 4.0, 20, 30, 35, 0.0).expect("finite BMS sample");
        monitor.record_sample(sample);
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(70_102));
        assert_eq!(monitor.sample(), sample);
        assert!(!monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::empty());
    }

    #[test]
    fn evaluate_and_refresh_fail_closed_on_nan_timeout_or_startup_age() {
        let thresholds = BmsThresholds::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(4.2),
            Voltage::from_volts(0.2),
            BmsTemperature::default(),
            BmsTemperature::default(),
            BmsTemperature::default(),
        );
        let sample =
            BmsSample::try_from_telemetry(2.9, 4.0, 20, 25, 30, 0.0).expect("finite sample");

        let nan_timeout = BmsPolicy::new(
            VescSeconds::from_seconds(0.0),
            VescSeconds::from_seconds(f32::NAN),
            VescSeconds::from_seconds(5.0),
            BmsTemperaturePolicy::AlwaysCheck,
        );
        assert_eq!(
            BmsFaults::evaluate(
                true,
                sample,
                thresholds,
                BmsStartupGrace::Active,
                nan_timeout
            ),
            BmsFaults::empty()
        );
        assert_eq!(
            BmsFaults::evaluate(
                true,
                sample,
                thresholds,
                BmsStartupGrace::Elapsed,
                nan_timeout
            ),
            BmsFaults::CONNECTION
        );

        let nan_startup = BmsPolicy::new(
            VescSeconds::from_seconds(f32::NAN),
            VescSeconds::from_seconds(5.0),
            VescSeconds::from_seconds(5.0),
            BmsTemperaturePolicy::AlwaysCheck,
        );
        let mut monitor = BmsMonitor::new(nan_startup);
        monitor.initialize_start_epoch(TimestampTicks::from_ticks(100));
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(100));
        assert!(monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::empty());
        monitor.refresh(true, thresholds, TimestampTicks::from_ticks(50_101));
        assert!(monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::CONNECTION);
    }
}
