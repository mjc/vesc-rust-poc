//! Shared VESC package BMS monitoring state and threshold evaluation.

use crate::{SystemInstant, VescSeconds, Voltage};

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

    /// Encode VESC's signed one-byte BMS temperature configuration, clamping to `[-128, 127]`.
    #[must_use]
    pub const fn to_config_byte(self) -> u8 {
        if self.0 < i8::MIN as i32 {
            i8::MIN.to_le_bytes()[0]
        } else if self.0 > i8::MAX as i32 {
            i8::MAX.to_le_bytes()[0]
        } else {
            self.0.to_le_bytes()[0]
        }
    }

    /// Encode VESC's signed one-byte BMS temperature configuration when in `[-128, 127]`.
    #[must_use]
    pub const fn try_to_config_byte(self) -> Option<u8> {
        if self.0 < i8::MIN as i32 || self.0 > i8::MAX as i32 {
            None
        } else {
            Some(self.0.to_le_bytes()[0])
        }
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

/// Errors returned when a BMS monitoring policy contains an invalid duration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BmsPolicyError {
    /// The startup sample age is negative or not finite.
    InvalidStartupSampleAge,
    /// The stale timeout is negative or not finite.
    InvalidStaleTimeout,
    /// The startup grace window is negative or not finite.
    InvalidStartupGraceWindow,
}

impl core::fmt::Display for BmsPolicyError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let message = match self {
            Self::InvalidStartupSampleAge => "startup sample age must be finite and non-negative",
            Self::InvalidStaleTimeout => "stale timeout must be finite and non-negative",
            Self::InvalidStartupGraceWindow => {
                "startup grace window must be finite and non-negative"
            }
        };
        formatter.write_str(message)
    }
}

impl core::error::Error for BmsPolicyError {}

/// Package-supplied startup, timeout, and temperature policy for BMS monitoring.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BmsPolicy {
    startup_sample_age: VescSeconds,
    stale_timeout: VescSeconds,
    startup_grace_window: VescSeconds,
    temperature_policy: BmsTemperaturePolicy,
}

impl BmsPolicy {
    /// Default policy with zero durations and all temperature limits checked.
    pub const DEFAULT: Self = Self {
        startup_sample_age: VescSeconds::ZERO,
        stale_timeout: VescSeconds::ZERO,
        startup_grace_window: VescSeconds::ZERO,
        temperature_policy: BmsTemperaturePolicy::AlwaysCheck,
    };

    fn parse_startup_sample_age(value: VescSeconds) -> Result<VescSeconds, BmsPolicyError> {
        match (
            value.as_seconds().is_finite(),
            value.as_seconds().partial_cmp(&0.0),
        ) {
            (true, Some(core::cmp::Ordering::Equal | core::cmp::Ordering::Greater)) => Ok(value),
            _ => Err(BmsPolicyError::InvalidStartupSampleAge),
        }
    }

    fn parse_stale_timeout(value: VescSeconds) -> Result<VescSeconds, BmsPolicyError> {
        match (
            value.as_seconds().is_finite(),
            value.as_seconds().partial_cmp(&0.0),
        ) {
            (true, Some(core::cmp::Ordering::Equal | core::cmp::Ordering::Greater)) => Ok(value),
            _ => Err(BmsPolicyError::InvalidStaleTimeout),
        }
    }

    fn parse_startup_grace_window(value: VescSeconds) -> Result<VescSeconds, BmsPolicyError> {
        match (
            value.as_seconds().is_finite(),
            value.as_seconds().partial_cmp(&0.0),
        ) {
            (true, Some(core::cmp::Ordering::Equal | core::cmp::Ordering::Greater)) => Ok(value),
            _ => Err(BmsPolicyError::InvalidStartupGraceWindow),
        }
    }

    /// Build a policy after checking all durations.
    ///
    /// # Errors
    ///
    /// Returns [`BmsPolicyError`] when any duration is non-finite or negative.
    pub fn try_new(
        startup_sample_age: VescSeconds,
        stale_timeout: VescSeconds,
        startup_grace_window: VescSeconds,
        temperature_policy: BmsTemperaturePolicy,
    ) -> Result<Self, BmsPolicyError> {
        Ok(Self {
            startup_sample_age: Self::parse_startup_sample_age(startup_sample_age)?,
            stale_timeout: Self::parse_stale_timeout(stale_timeout)?,
            startup_grace_window: Self::parse_startup_grace_window(startup_grace_window)?,
            temperature_policy,
        })
    }

    crate::const_field_getters! {
        /// Return the maximum age accepted for the startup sample.
        pub fn startup_sample_age -> VescSeconds = startup_sample_age;
        /// Return the timeout after which the latest sample is stale.
        pub fn stale_timeout -> VescSeconds = stale_timeout;
        /// Return the grace window applied after the startup epoch.
        pub fn startup_grace_window -> VescSeconds = startup_grace_window;
        /// Return the policy controlling temperature checks.
        pub fn temperature_policy -> BmsTemperaturePolicy = temperature_policy;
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

/// Errors returned when BMS fault thresholds contain invalid values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BmsThresholdsError {
    /// A voltage threshold is negative or not finite.
    InvalidVoltage,
    /// The cell low voltage exceeds the cell high voltage.
    InvertedCellVoltageRange,
    /// The cell low temperature exceeds the cell high temperature.
    InvertedCellTemperatureRange,
    /// A temperature threshold is outside VESC's signed configuration byte.
    InvalidTemperature,
}

impl core::fmt::Display for BmsThresholdsError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let message = match self {
            Self::InvalidVoltage => "voltage thresholds must be finite and non-negative",
            Self::InvertedCellVoltageRange => "cell low voltage must not exceed cell high voltage",
            Self::InvertedCellTemperatureRange => {
                "cell low temperature must not exceed cell high temperature"
            }
            Self::InvalidTemperature => "temperature thresholds must fit a signed byte",
        };
        formatter.write_str(message)
    }
}

impl core::error::Error for BmsThresholdsError {}

/// Typed BMS fault thresholds supplied by one package's configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BmsThresholds {
    cell_low_voltage: Voltage,
    cell_high_voltage: Voltage,
    cell_balance_voltage: Voltage,
    cell_low_temperature: BmsTemperature,
    cell_high_temperature: BmsTemperature,
    bms_high_temperature: BmsTemperature,
}

impl BmsThresholds {
    /// Default thresholds set to zero.
    pub const DEFAULT: Self = Self {
        cell_low_voltage: Voltage::ZERO,
        cell_high_voltage: Voltage::ZERO,
        cell_balance_voltage: Voltage::ZERO,
        cell_low_temperature: BmsTemperature::from_degrees_celsius(0),
        cell_high_temperature: BmsTemperature::from_degrees_celsius(0),
        bms_high_temperature: BmsTemperature::from_degrees_celsius(0),
    };

    fn parse_voltage(value: Voltage) -> Result<Voltage, BmsThresholdsError> {
        match (
            value.as_volts().is_finite(),
            value.as_volts().partial_cmp(&0.0),
        ) {
            (true, Some(core::cmp::Ordering::Equal | core::cmp::Ordering::Greater)) => Ok(value),
            _ => Err(BmsThresholdsError::InvalidVoltage),
        }
    }

    fn parse_temperature(value: BmsTemperature) -> Result<BmsTemperature, BmsThresholdsError> {
        match value.0 {
            i32::MIN..=-129 | 128..=i32::MAX => Err(BmsThresholdsError::InvalidTemperature),
            _ => Ok(value),
        }
    }

    fn parse_cell_voltage_range(
        low: Voltage,
        high: Voltage,
    ) -> Result<(Voltage, Voltage), BmsThresholdsError> {
        match low.partial_cmp(&high) {
            Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal) => Ok((low, high)),
            _ => Err(BmsThresholdsError::InvertedCellVoltageRange),
        }
    }

    fn parse_cell_temperature_range(
        low: BmsTemperature,
        high: BmsTemperature,
    ) -> Result<(BmsTemperature, BmsTemperature), BmsThresholdsError> {
        match low.partial_cmp(&high) {
            Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal) => Ok((low, high)),
            _ => Err(BmsThresholdsError::InvertedCellTemperatureRange),
        }
    }

    /// Build thresholds after checking finite ranges, ordering, and configuration temperatures.
    ///
    /// # Errors
    ///
    /// Returns [`BmsThresholdsError`] when any voltage is non-finite or negative,
    /// a low/high range is inverted, or a temperature lies outside the signed-byte ABI range.
    pub fn try_new(
        cell_low_voltage: Voltage,
        cell_high_voltage: Voltage,
        cell_balance_voltage: Voltage,
        cell_low_temperature: BmsTemperature,
        cell_high_temperature: BmsTemperature,
        bms_high_temperature: BmsTemperature,
    ) -> Result<Self, BmsThresholdsError> {
        let cell_low_voltage = Self::parse_voltage(cell_low_voltage)?;
        let cell_high_voltage = Self::parse_voltage(cell_high_voltage)?;
        let cell_balance_voltage = Self::parse_voltage(cell_balance_voltage)?;
        let (cell_low_voltage, cell_high_voltage) =
            Self::parse_cell_voltage_range(cell_low_voltage, cell_high_voltage)?;
        let cell_low_temperature = Self::parse_temperature(cell_low_temperature)?;
        let cell_high_temperature = Self::parse_temperature(cell_high_temperature)?;
        let bms_high_temperature = Self::parse_temperature(bms_high_temperature)?;
        let (cell_low_temperature, cell_high_temperature) =
            Self::parse_cell_temperature_range(cell_low_temperature, cell_high_temperature)?;
        Ok(Self {
            cell_low_voltage,
            cell_high_voltage,
            cell_balance_voltage,
            cell_low_temperature,
            cell_high_temperature,
            bms_high_temperature,
        })
    }

    crate::const_field_getters! {
        /// Return the minimum permitted cell voltage.
        pub fn cell_low_voltage -> Voltage = cell_low_voltage;
        /// Return the maximum permitted cell voltage.
        pub fn cell_high_voltage -> Voltage = cell_high_voltage;
        /// Return the maximum permitted cell balance voltage.
        pub fn cell_balance_voltage -> Voltage = cell_balance_voltage;
        /// Return the minimum permitted cell temperature.
        pub fn cell_low_temperature -> BmsTemperature = cell_low_temperature;
        /// Return the maximum permitted cell temperature.
        pub fn cell_high_temperature -> BmsTemperature = cell_high_temperature;
        /// Return the maximum permitted BMS temperature.
        pub fn bms_high_temperature -> BmsTemperature = bms_high_temperature;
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
        let valid = [cell_low_voltage, cell_high_voltage, message_age]
            .into_iter()
            .all(f32::is_finite)
            && message_age >= 0.0
            && cell_low_voltage <= cell_high_voltage;
        valid.then(|| {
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
        sample: BmsSample,
        thresholds: BmsThresholds,
        startup_grace: BmsStartupGrace,
        policy: BmsPolicy,
    ) -> Self {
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
    start_ticks: Option<SystemInstant>,
    last_push_ticks: Option<SystemInstant>,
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
    pub fn initialize_start_epoch(&mut self, now: SystemInstant) {
        self.start_ticks = Some(now);
    }

    /// Refresh the fault mask from the latest sample and thresholds.
    pub fn refresh(&mut self, thresholds: BmsThresholds, now: SystemInstant) {
        let last_push_ticks = *self.last_push_ticks.get_or_insert(now);
        let message_age = self.sample.message_age()
            + now
                .wrapping_duration_since(last_push_ticks)
                .as_vesc_seconds();
        let sample = self.sample.with_message_age(message_age);
        self.sample_stale = is_age_stale(sample.message_age(), self.policy.stale_timeout());
        let start_ticks = *self.start_ticks.get_or_insert(now);
        let startup_timeout_elapsed = now.wrapping_duration_since(start_ticks)
            > self.policy.startup_grace_window().saturating_to_ticks();
        self.faults = BmsFaults::evaluate(
            sample,
            thresholds,
            BmsStartupGrace::from_elapsed(startup_timeout_elapsed),
            self.policy,
        );
    }

    /// Return whether the evaluated sample exceeded the stale timeout.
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

/// Explicitly enabled or disabled BMS monitoring state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BmsMonitoring {
    /// Monitoring is disabled and produces no faults.
    Disabled,
    /// Monitoring is enabled with its own accumulated sample and fault state.
    Enabled(BmsMonitor),
}

impl BmsMonitoring {
    /// Construct an enabled monitor using the supplied policy.
    #[must_use]
    pub const fn enabled(policy: BmsPolicy) -> Self {
        Self::Enabled(BmsMonitor::new(policy))
    }

    /// Construct disabled monitoring.
    #[must_use]
    pub const fn disabled() -> Self {
        Self::Disabled
    }

    /// Enable monitoring, resetting its sample and fault state.
    pub fn enable(&mut self, policy: BmsPolicy) {
        *self = Self::enabled(policy);
    }

    /// Disable monitoring and discard its accumulated state.
    pub fn disable(&mut self) {
        *self = Self::Disabled;
    }

    /// Atomically replace the latest sample while monitoring is enabled.
    pub fn ingest_sample(&mut self, sample: BmsSample) {
        if let Self::Enabled(monitor) = self {
            monitor.record_sample(sample);
        }
    }

    /// Set the package startup epoch while monitoring is enabled.
    pub fn initialize_start_epoch(&mut self, now: SystemInstant) {
        if let Self::Enabled(monitor) = self {
            monitor.initialize_start_epoch(now);
        }
    }

    /// Refresh monitoring and return the active fault mask.
    pub fn refresh(&mut self, now: SystemInstant, thresholds: BmsThresholds) -> BmsFaults {
        match self {
            Self::Disabled => BmsFaults::empty(),
            Self::Enabled(monitor) => {
                monitor.refresh(thresholds, now);
                monitor.faults()
            }
        }
    }

    /// Return the current active fault mask, or an empty mask while disabled.
    #[must_use]
    pub const fn faults(self) -> BmsFaults {
        match self {
            Self::Disabled => BmsFaults::empty(),
            Self::Enabled(monitor) => monitor.faults(),
        }
    }

    /// Return the monitor when monitoring is enabled.
    #[must_use]
    pub const fn monitor(self) -> Option<BmsMonitor> {
        match self {
            Self::Disabled => None,
            Self::Enabled(monitor) => Some(monitor),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        BmsFaults, BmsMonitor, BmsMonitoring, BmsPolicy, BmsPolicyError, BmsSample,
        BmsStartupGrace, BmsTemperature, BmsTemperaturePolicy, BmsThresholds, BmsThresholdsError,
    };
    use crate::{SystemInstant, VescSeconds, Voltage};

    fn policy(
        startup_sample_age: VescSeconds,
        stale_timeout: VescSeconds,
        startup_grace_window: VescSeconds,
        temperature_policy: BmsTemperaturePolicy,
    ) -> BmsPolicy {
        BmsPolicy::try_new(
            startup_sample_age,
            stale_timeout,
            startup_grace_window,
            temperature_policy,
        )
        .expect("valid BMS policy")
    }

    fn thresholds(
        cell_low_voltage: Voltage,
        cell_high_voltage: Voltage,
        cell_balance_voltage: Voltage,
        cell_low_temperature: BmsTemperature,
        cell_high_temperature: BmsTemperature,
        bms_high_temperature: BmsTemperature,
    ) -> BmsThresholds {
        BmsThresholds::try_new(
            cell_low_voltage,
            cell_high_voltage,
            cell_balance_voltage,
            cell_low_temperature,
            cell_high_temperature,
            bms_high_temperature,
        )
        .expect("valid BMS thresholds")
    }

    #[test]
    fn evaluate_applies_thresholds_and_suppresses_faults_as_configured() {
        let policy = policy(
            VescSeconds::ZERO,
            VescSeconds::from_seconds(2.0),
            VescSeconds::from_seconds(7.0),
            BmsTemperaturePolicy::NonPositiveMaxDisables,
        );
        let thresholds = thresholds(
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
            BmsFaults::evaluate(sample, thresholds, BmsStartupGrace::Elapsed, policy),
            BmsFaults::CELL_UNDER_VOLTAGE
                | BmsFaults::CELL_OVER_VOLTAGE
                | BmsFaults::CELL_UNDER_TEMPERATURE
                | BmsFaults::CELL_OVER_TEMPERATURE
                | BmsFaults::BMS_OVER_TEMPERATURE
                | BmsFaults::CELL_BALANCE
        );

        let stale = sample.with_message_age(VescSeconds::from_seconds(2.1));
        assert_eq!(
            BmsFaults::evaluate(stale, thresholds, BmsStartupGrace::Active, policy),
            BmsFaults::empty()
        );
        assert_eq!(
            BmsFaults::evaluate(stale, thresholds, BmsStartupGrace::Elapsed, policy),
            BmsFaults::CONNECTION
        );
        let mut monitoring = BmsMonitoring::disabled();
        monitoring.enable(policy);
        monitoring.ingest_sample(sample);
        assert_eq!(
            monitoring.refresh(SystemInstant::from_ticks(0), thresholds),
            BmsFaults::CELL_UNDER_VOLTAGE
                | BmsFaults::CELL_OVER_VOLTAGE
                | BmsFaults::CELL_UNDER_TEMPERATURE
                | BmsFaults::CELL_OVER_TEMPERATURE
                | BmsFaults::BMS_OVER_TEMPERATURE
                | BmsFaults::CELL_BALANCE
        );
        monitoring.disable();
        assert_eq!(
            monitoring.refresh(SystemInstant::from_ticks(1), thresholds),
            BmsFaults::empty()
        );
    }

    #[test]
    fn monitor_applies_the_configured_temperature_policy() {
        let thresholds = thresholds(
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
            let mut monitor = BmsMonitor::new(policy(
                VescSeconds::ZERO,
                VescSeconds::from_seconds(1.0),
                VescSeconds::ZERO,
                temperature_policy,
            ));
            monitor.record_sample(sample);
            monitor.refresh(thresholds, SystemInstant::from_ticks(0));
            assert_eq!(monitor.faults(), expected);
        }
    }

    #[test]
    fn default_sample_has_zero_message_age() {
        assert_eq!(BmsSample::default().message_age(), VescSeconds::ZERO);
    }

    #[test]
    fn monitor_applies_custom_startup_age_and_strict_stale_and_grace_boundaries() {
        let thresholds = thresholds(
            Voltage::from_volts(3.0),
            Voltage::from_volts(4.2),
            Voltage::from_volts(0.2),
            BmsTemperature::default(),
            BmsTemperature::default(),
            BmsTemperature::default(),
        );
        let startup_age = VescSeconds::from_seconds(2.0);
        let policy = policy(
            startup_age,
            VescSeconds::from_seconds(3.0),
            VescSeconds::from_seconds(7.0),
            BmsTemperaturePolicy::NonPositiveMaxDisables,
        );
        let mut monitor = BmsMonitor::new(policy);
        assert_eq!(monitor.sample().message_age(), startup_age);
        assert_eq!(monitor.policy(), policy);
        monitor.initialize_start_epoch(SystemInstant::from_ticks(100));
        monitor.refresh(thresholds, SystemInstant::from_ticks(100));
        monitor.refresh(thresholds, SystemInstant::from_ticks(10_100));
        assert!(!monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::CELL_UNDER_VOLTAGE);
        monitor.refresh(thresholds, SystemInstant::from_ticks(10_101));
        assert!(monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::empty());

        monitor.refresh(thresholds, SystemInstant::from_ticks(70_100));
        assert_eq!(monitor.faults(), BmsFaults::empty());
        monitor.refresh(thresholds, SystemInstant::from_ticks(70_101));
        assert_eq!(monitor.faults(), BmsFaults::CONNECTION);

        let sample =
            BmsSample::try_from_telemetry(3.9, 4.0, 20, 30, 35, 0.0).expect("finite BMS sample");
        monitor.record_sample(sample);
        monitor.refresh(thresholds, SystemInstant::from_ticks(70_102));
        assert_eq!(monitor.sample(), sample);
        assert!(!monitor.is_sample_stale());
        assert_eq!(monitor.faults(), BmsFaults::empty());
    }

    #[test]
    fn policy_rejects_non_finite_and_negative_durations() {
        for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -1.0] {
            let duration = VescSeconds::from_seconds(invalid);
            assert_eq!(
                BmsPolicy::try_new(
                    duration,
                    VescSeconds::ZERO,
                    VescSeconds::ZERO,
                    BmsTemperaturePolicy::AlwaysCheck,
                ),
                Err(BmsPolicyError::InvalidStartupSampleAge)
            );
            assert_eq!(
                BmsPolicy::try_new(
                    VescSeconds::ZERO,
                    duration,
                    VescSeconds::ZERO,
                    BmsTemperaturePolicy::AlwaysCheck,
                ),
                Err(BmsPolicyError::InvalidStaleTimeout)
            );
            assert_eq!(
                BmsPolicy::try_new(
                    VescSeconds::ZERO,
                    VescSeconds::ZERO,
                    duration,
                    BmsTemperaturePolicy::AlwaysCheck,
                ),
                Err(BmsPolicyError::InvalidStartupGraceWindow)
            );
        }
    }

    #[test]
    fn thresholds_reject_non_finite_negative_and_inverted_values() {
        for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -1.0] {
            assert_eq!(
                BmsThresholds::try_new(
                    Voltage::from_volts(invalid),
                    Voltage::from_volts(4.2),
                    Voltage::ZERO,
                    BmsTemperature::default(),
                    BmsTemperature::default(),
                    BmsTemperature::default(),
                ),
                Err(BmsThresholdsError::InvalidVoltage)
            );
            assert_eq!(
                BmsThresholds::try_new(
                    Voltage::ZERO,
                    Voltage::from_volts(invalid),
                    Voltage::ZERO,
                    BmsTemperature::default(),
                    BmsTemperature::default(),
                    BmsTemperature::default(),
                ),
                Err(BmsThresholdsError::InvalidVoltage)
            );
            assert_eq!(
                BmsThresholds::try_new(
                    Voltage::ZERO,
                    Voltage::ZERO,
                    Voltage::from_volts(invalid),
                    BmsTemperature::default(),
                    BmsTemperature::default(),
                    BmsTemperature::default(),
                ),
                Err(BmsThresholdsError::InvalidVoltage)
            );
        }
        assert_eq!(
            BmsThresholds::try_new(
                Voltage::from_volts(4.3),
                Voltage::from_volts(4.2),
                Voltage::ZERO,
                BmsTemperature::default(),
                BmsTemperature::default(),
                BmsTemperature::default(),
            ),
            Err(BmsThresholdsError::InvertedCellVoltageRange)
        );
        assert_eq!(
            BmsThresholds::try_new(
                Voltage::ZERO,
                Voltage::ZERO,
                Voltage::ZERO,
                BmsTemperature::from_degrees_celsius(2),
                BmsTemperature::from_degrees_celsius(1),
                BmsTemperature::default(),
            ),
            Err(BmsThresholdsError::InvertedCellTemperatureRange)
        );
        assert_eq!(
            BmsThresholds::try_new(
                Voltage::ZERO,
                Voltage::ZERO,
                Voltage::ZERO,
                BmsTemperature::default(),
                BmsTemperature::default(),
                BmsTemperature::from_degrees_celsius(128),
            ),
            Err(BmsThresholdsError::InvalidTemperature)
        );
    }

    #[test]
    fn monitoring_transitions_between_disabled_and_enabled() {
        let thresholds = thresholds(
            Voltage::from_volts(3.0),
            Voltage::from_volts(4.2),
            Voltage::from_volts(2.0),
            BmsTemperature::default(),
            BmsTemperature::default(),
            BmsTemperature::default(),
        );
        let sample =
            BmsSample::try_from_telemetry(2.9, 4.0, 20, 25, 30, 0.0).expect("finite sample");
        let policy = policy(
            VescSeconds::ZERO,
            VescSeconds::from_seconds(5.0),
            VescSeconds::ZERO,
            BmsTemperaturePolicy::NonPositiveMaxDisables,
        );
        let mut monitoring = BmsMonitoring::Disabled;
        monitoring.ingest_sample(sample);
        assert_eq!(
            monitoring.refresh(SystemInstant::from_ticks(0), thresholds),
            BmsFaults::empty()
        );
        monitoring.enable(policy);
        monitoring.ingest_sample(sample);
        assert_eq!(
            monitoring.refresh(SystemInstant::from_ticks(0), thresholds),
            BmsFaults::CELL_UNDER_VOLTAGE
        );
        assert!(monitoring.monitor().is_some());
        monitoring.disable();
        assert_eq!(monitoring.faults(), BmsFaults::empty());
        assert!(monitoring.monitor().is_none());
    }

    #[test]
    fn telemetry_rejects_negative_age_and_inverted_voltages_and_temp_clamps() {
        assert_eq!(
            BmsSample::try_from_telemetry(3.2, 4.0, 20, 25, 30, -0.1),
            None
        );
        assert_eq!(
            BmsSample::try_from_telemetry(4.1, 4.0, 20, 25, 30, 0.0),
            None
        );
        assert!(BmsSample::try_from_telemetry(4.0, 4.0, 20, 25, 30, 0.0).is_some());

        assert_eq!(
            BmsTemperature::from_degrees_celsius(200).to_config_byte(),
            127_i8 as u8
        );
        assert_eq!(
            BmsTemperature::from_degrees_celsius(-200).to_config_byte(),
            (-128_i8) as u8
        );
        assert_eq!(
            BmsTemperature::from_degrees_celsius(200).try_to_config_byte(),
            None
        );
        assert_eq!(
            BmsTemperature::from_degrees_celsius(-200).try_to_config_byte(),
            None
        );
        assert_eq!(
            BmsTemperature::from_degrees_celsius(-10).try_to_config_byte(),
            Some((-10_i8) as u8)
        );
    }
}
