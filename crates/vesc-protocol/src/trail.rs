//! Shared `no_std` wire and EEPROM serialization for Trail Feel configuration.

/// Float Out Boy app-data package ID (`101`).
pub const FLOAT_OUT_BOY_PACKAGE_ID: u8 = 101;
/// Command ID for reading the active Trail Feel companion config.
pub const GET_TRAIL_CONFIG_COMMAND: u8 = 44;
/// Command ID for updating the active Trail Feel companion config.
pub const SET_TRAIL_CONFIG_COMMAND: u8 = 45;
/// Command ID for reading Trail Feel session metadata and schema version.
pub const TRAIL_SESSION_INFO_COMMAND: u8 = 46;
/// Command ID for reading one interval-latched Trail Feel telemetry snapshot.
pub const TRAIL_TELEMETRY_COMMAND: u8 = 47;

/// First companion EEPROM word offset reserved after the 320-byte legacy config.
pub const TRAIL_EEPROM_START_WORD: usize = 80;
/// Maximum companion EEPROM budget in bytes (`words 80..128`).
pub const TRAIL_CONFIG_MAX_BYTES: usize = 192;

/// Trail Feel operating mode.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TrailMode {
    /// Fail-closed default: observer, setpoint, and shadow remain inactive.
    #[default]
    Disabled = 0,
    /// Run the longitudinal load observer and telemetry without setpoint offset.
    ObserverOnly = 1,
    /// Compute active longitudinal load compensation (bounded Phase 1 path).
    TrailFeel = 2,
}

impl TrailMode {
    pub(crate) const fn from_wire(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Disabled),
            1 => Some(Self::ObserverOnly),
            2 => Some(Self::TrailFeel),
            _ => None,
        }
    }
}

impl From<TrailMode> for u8 {
    fn from(mode: TrailMode) -> Self {
        match mode {
            TrailMode::Disabled => 0,
            TrailMode::ObserverOnly => 1,
            TrailMode::TrailFeel => 2,
        }
    }
}

impl TryFrom<u8> for TrailMode {
    type Error = TrailConfigError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Self::from_wire(value).ok_or(TrailConfigError::InvalidMode(value))
    }
}

/// Status byte returned in `SetTrailConfig` replies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TrailConfigAckStatus {
    /// Applied in RAM while riding; companion EEPROM persistence deferred until safe stop.
    AppliedInMemoryOnly = 1,
    /// Applied in RAM and written immediately to companion EEPROM while stopped.
    AppliedAndPersisted = 2,
    /// Applied in RAM, but the companion EEPROM write failed.
    AppliedPersistenceFailed = 3,
    /// Rejected because the request bytes, magic, version, CRC, or field bounds were invalid.
    RejectedInvalidPayload = 4,
}

impl From<TrailConfigAckStatus> for u8 {
    fn from(status: TrailConfigAckStatus) -> Self {
        match status {
            TrailConfigAckStatus::AppliedInMemoryOnly => 1,
            TrailConfigAckStatus::AppliedAndPersisted => 2,
            TrailConfigAckStatus::AppliedPersistenceFailed => 3,
            TrailConfigAckStatus::RejectedInvalidPayload => 4,
        }
    }
}

impl TryFrom<u8> for TrailConfigAckStatus {
    type Error = TrailConfigError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            1 => Ok(Self::AppliedInMemoryOnly),
            2 => Ok(Self::AppliedAndPersisted),
            3 => Ok(Self::AppliedPersistenceFailed),
            4 => Ok(Self::RejectedInvalidPayload),
            other => Err(TrailConfigError::InvalidAckStatus(other)),
        }
    }
}

/// Identifier for a bounded floating-point parameter in [`TrailConfigV1`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TrailConfigField {
    /// Loaded wheel radius `wheel_radius_m`.
    WheelRadiusM,
    /// Rider + board total mass `mass_kg`.
    MassKg,
    /// Motor torque constant override `torque_constant_nm_per_a`.
    TorqueConstantNmPerA,
    /// Rolling resistance baseline `rolling_resistance_accel_m_s2`.
    RollingResistanceAccelMS2,
    /// Aerodynamic drag coefficient `aero_drag_coeff_n_per_mps2`.
    AeroDragCoeffNPerMps2,
    /// Observer low-pass filter time constant `observer_tau_s`.
    ObserverTauS,
    /// Longitudinal load gain `load_gain_deg_per_m_s2`.
    LoadGainDegPerMS2,
    /// Speed-proportional load damping `load_velocity_damping_deg_per_m_s`.
    LoadVelocityDampingDegPerMS,
    /// Load acceleration deadband `load_deadband_m_s2`.
    LoadDeadbandMS2,
    /// Maximum longitudinal load tilt `theta_load_max_deg`.
    ThetaLoadMaxDeg,
    /// Longitudinal load tilt apply slew rate `theta_load_rate_deg_per_s`.
    ThetaLoadRateDegPerS,
    /// Longitudinal load tilt release slew rate `theta_load_release_rate_deg_per_s`.
    ThetaLoadReleaseRateDegPerS,
    /// Minimum wheel speed fade-in threshold `min_speed_m_s`.
    MinSpeedMS,
    /// Slow longitudinal load feedforward gain `ff_load_gain`.
    FfLoadGain,
    /// Transient bump feedforward gain `ff_hit_gain`.
    FfHitGain,
    /// Sum `ff_load_gain + ff_hit_gain` exceeding the `0.6` stability bound.
    CombinedFeedforwardGain,
    /// Feedforward current slew rate limit `ff_slew_a_per_s`.
    FfSlewAPerS,
    /// Default pack internal resistance `r_pack_default_ohm`.
    RPackDefaultOhm,
    /// High-voltage headroom margin `hv_margin_v`.
    HvMarginV,
    /// Maximum brake nose-up tilt `theta_brake_max_deg`.
    ThetaBrakeMaxDeg,
    /// Braking current deadband `brake_i_deadband_a`.
    BrakeIDeadbandA,
    /// Braking current scaling reference `brake_i_ref_a`.
    BrakeIRefA,
    /// Downhill brake attenuation coefficient `brake_k_descent`.
    BrakeKDescent,
    /// Minimum downhill brake multiplier floor `brake_descent_floor`.
    BrakeDescentFloor,
    /// Turn nose-up tilt gain `turn_k_deg_per_g`.
    TurnKDegPerG,
    /// Maximum normalized lateral severity `turn_c_max_g`.
    TurnCMaxG,
    /// Uphill turn tilt attenuation `turn_atten_up`.
    TurnAttenUp,
    /// Downhill turn tilt attenuation `turn_atten_down`.
    TurnAttenDown,
    /// Feedforward turn derate gain `turn_ff_derate_gain`.
    TurnFfDerateGain,
    /// Proportional gain scheduling delta `gain_sched_delta_p`.
    GainSchedDeltaP,
    /// Pitch-rate damping gain scheduling delta `gain_sched_delta_r`.
    GainSchedDeltaR,
    /// Integral gain scheduling delta `gain_sched_delta_i`.
    GainSchedDeltaI,
    /// Gain scheduling smoothing time constant `gain_sched_tau_s`.
    GainSchedTauS,
    /// Feedback-only integrator anti-windup gain `anti_windup_gain`.
    AntiWindupGain,
}

const _: () = assert!(core::mem::size_of::<TrailConfigField>() == 1);

#[cfg(any(test, feature = "fmt"))]
impl TrailConfigField {
    /// Return the canonical parameter name for host diagnostics.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::WheelRadiusM => "wheel_radius_m",
            Self::MassKg => "mass_kg",
            Self::TorqueConstantNmPerA => "torque_constant_nm_per_a",
            Self::RollingResistanceAccelMS2 => "rolling_resistance_accel_m_s2",
            Self::AeroDragCoeffNPerMps2 => "aero_drag_coeff_n_per_mps2",
            Self::ObserverTauS => "observer_tau_s",
            Self::LoadGainDegPerMS2 => "load_gain_deg_per_m_s2",
            Self::LoadVelocityDampingDegPerMS => "load_velocity_damping_deg_per_m_s",
            Self::LoadDeadbandMS2 => "load_deadband_m_s2",
            Self::ThetaLoadMaxDeg => "theta_load_max_deg",
            Self::ThetaLoadRateDegPerS => "theta_load_rate_deg_per_s",
            Self::ThetaLoadReleaseRateDegPerS => "theta_load_release_rate_deg_per_s",
            Self::MinSpeedMS => "min_speed_m_s",
            Self::FfLoadGain => "ff_load_gain",
            Self::FfHitGain => "ff_hit_gain",
            Self::CombinedFeedforwardGain => "ff_load_gain + ff_hit_gain",
            Self::FfSlewAPerS => "ff_slew_a_per_s",
            Self::RPackDefaultOhm => "r_pack_default_ohm",
            Self::HvMarginV => "hv_margin_v",
            Self::ThetaBrakeMaxDeg => "theta_brake_max_deg",
            Self::BrakeIDeadbandA => "brake_i_deadband_a",
            Self::BrakeIRefA => "brake_i_ref_a",
            Self::BrakeKDescent => "brake_k_descent",
            Self::BrakeDescentFloor => "brake_descent_floor",
            Self::TurnKDegPerG => "turn_k_deg_per_g",
            Self::TurnCMaxG => "turn_c_max_g",
            Self::TurnAttenUp => "turn_atten_up",
            Self::TurnAttenDown => "turn_atten_down",
            Self::TurnFfDerateGain => "turn_ff_derate_gain",
            Self::GainSchedDeltaP => "gain_sched_delta_p",
            Self::GainSchedDeltaR => "gain_sched_delta_r",
            Self::GainSchedDeltaI => "gain_sched_delta_i",
            Self::GainSchedTauS => "gain_sched_tau_s",
            Self::AntiWindupGain => "anti_windup_gain",
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for TrailConfigField {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.name())
    }
}

/// Validation or framing failure while decoding a Trail Feel config or response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrailConfigError {
    /// Byte slice length did not match the expected config image size.
    InvalidLength {
        /// Actual byte count received.
        actual: usize,
    },
    /// App-data response header or total frame length did not match the expected shape.
    Frame(crate::app_data::FixedAppDataRequestError),
    /// Magic word did not equal `"TRL1"`.
    InvalidMagic(u32),
    /// Image schema version is unsupported.
    UnsupportedVersion(u16),
    /// Unknown `TrailMode` discriminant.
    InvalidMode(u8),
    /// Reserved flag bits were non-zero.
    InvalidFlags(u8),
    /// Unknown `SetTrailConfig` acknowledgement status byte.
    InvalidAckStatus(u8),
    /// A floating-point parameter was NaN, infinite, or outside its allowed physical bounds.
    OutOfRangeParameter(TrailConfigField),
    /// CRC-32 mismatch across the serialized image body.
    CrcMismatch {
        /// Expected CRC-32 computed over the body.
        expected: u32,
        /// Stored CRC-32 read from the tail word.
        actual: u32,
    },
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for TrailConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength { actual } => {
                write!(f, "invalid trail config length: {actual} bytes")
            }
            Self::Frame(error) => write!(f, "invalid trail config frame: {error}"),
            Self::InvalidMagic(magic) => write!(f, "invalid trail config magic: 0x{magic:08x}"),
            Self::UnsupportedVersion(version) => {
                write!(f, "unsupported trail config version: {version}")
            }
            Self::InvalidMode(mode) => write!(f, "invalid trail mode: {mode}"),
            Self::InvalidFlags(flags) => write!(f, "invalid trail config flags: 0x{flags:02x}"),
            Self::InvalidAckStatus(status) => {
                write!(f, "invalid trail config ack status: {status}")
            }
            Self::OutOfRangeParameter(field) => {
                write!(f, "trail config parameter out of range: {}", field.name())
            }
            Self::CrcMismatch { expected, actual } => {
                write!(
                    f,
                    "trail config CRC mismatch: expected 0x{expected:08x}, got 0x{actual:08x}"
                )
            }
        }
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for TrailConfigError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Frame(error) => Some(error),
            _ => None,
        }
    }
}

/// Minimal companion configuration stored in EEPROM words `80..128`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailConfigV1 {
    /// Active operating mode (`Disabled` default).
    pub mode: TrailMode,
    /// Enable shadow-branch evaluation for offline active-vs-shadow comparison.
    pub shadow_eval: bool,
    /// Enable smooth gain scheduling and feedback-only anti-windup in `TrailFeel`.
    pub gains_enable: bool,
    /// Opaque rider/board calibration profile ID recorded into telemetry & CSV.
    pub calibration_id: u32,
    /// Effective loaded tire radius in meters (`0.05..=0.50`).
    pub wheel_radius_m: f32,
    /// Rider + board total mass in kilograms (`20.0..=250.0`).
    pub mass_kg: f32,
    /// Effective motor torque constant override in N*m/A (`0.0` = derive from firmware FOC params, or `0.05..=5.0`).
    pub torque_constant_nm_per_a: f32,
    /// Rolling resistance baseline acceleration in m/s^2 (`0.0..=2.0`).
    pub rolling_resistance_accel_m_s2: f32,
    /// Aerodynamic drag coefficient `(N / (m/s)^2)` (`0.0..=5.0`).
    pub aero_drag_coeff_n_per_mps2: f32,
    /// Observer low-pass filter time constant `tau_d` in seconds (`0.01..=2.0`).
    pub observer_tau_s: f32,
    /// Symmetric longitudinal load gain `k_a` in deg / (m/s^2) (`0.0..=10.0`).
    pub load_gain_deg_per_m_s2: f32,
    /// Speed-proportional load damping `k_v` in deg / (m/s) (`0.0..=5.0`).
    pub load_velocity_damping_deg_per_m_s: f32,
    /// Load acceleration deadband in m/s^2 (`0.0..=5.0`).
    pub load_deadband_m_s2: f32,
    /// Symmetric magnitude bound `theta_load_max` in degrees (`0.0..=15.0`).
    pub theta_load_max_deg: f32,
    /// Maximum slew rate for applying `theta_load` in deg/s (`0.1..=100.0`).
    pub theta_load_rate_deg_per_s: f32,
    /// Decay/release rate when exiting/clearing `theta_load` in deg/s (`0.1..=100.0`).
    pub theta_load_release_rate_deg_per_s: f32,
    /// Minimum wheel speed in m/s below which longitudinal load compensation fades out (`0.0..=5.0`).
    pub min_speed_m_s: f32,
    /// Optional slow load feedforward gain (`0.0..=0.55`, `ff_load_gain + ff_hit_gain < 0.6`).
    pub ff_load_gain: f32,
    /// Optional transient bump feedforward gain (`0.0..=0.55`, `ff_load_gain + ff_hit_gain < 0.6`).
    pub ff_hit_gain: f32,
    /// Feedforward current slew limit in `A/s` (`10.0..=2000.0`).
    pub ff_slew_a_per_s: f32,
    /// Fallback battery pack internal resistance in `Ohm` (`0.01..=2.0`).
    pub r_pack_default_ohm: f32,
    /// Voltage headroom margin below `high_voltage_start` in Volts (`0.0..=10.0`).
    pub hv_margin_v: f32,
    /// Maximum downhill/flat brake nose-up tilt in degrees (`0.0..=5.0`).
    pub theta_brake_max_deg: f32,
    /// Braking current deadband in Amps (`0.0..=20.0`).
    pub brake_i_deadband_a: f32,
    /// Reference braking current scaling `theta_brake` in Amps (`5.0..=150.0`).
    pub brake_i_ref_a: f32,
    /// Downhill attenuation coefficient `(m/s^2)^-1` (`0.0..=5.0`).
    pub brake_k_descent: f32,
    /// Minimum downhill brake multiplier floor (`0.0..=1.0`).
    pub brake_descent_floor: f32,
    /// Turn nose-up tilt gain in degrees per lateral g (`0.0..=15.0`).
    pub turn_k_deg_per_g: f32,
    /// Maximum normalized lateral severity in g (`0.1..=2.0`).
    pub turn_c_max_g: f32,
    /// Uphill carve tilt attenuation factor (`0.0..=1.0`).
    pub turn_atten_up: f32,
    /// Downhill carve tilt attenuation factor (`0.0..=1.0`).
    pub turn_atten_down: f32,
    /// Optional-feedforward carve derate gain (`0.0..=1.5`).
    pub turn_ff_derate_gain: f32,
    /// Smooth proportional gain scheduling saturation delta (`0.0..=0.5`).
    pub gain_sched_delta_p: f32,
    /// Smooth pitch-rate damping gain scheduling delta (`0.0..=0.5`).
    pub gain_sched_delta_r: f32,
    /// Smooth integral gain scheduling delta (`0.0..=0.5`).
    pub gain_sched_delta_i: f32,
    /// Smoothing time constant for gain scheduling in seconds (`0.02..=2.0`).
    pub gain_sched_tau_s: f32,
    /// Feedback-only integrator anti-windup back-calculation gain in `1/s` (`0.0..=30.0`).
    pub anti_windup_gain: f32,
}

impl TrailConfigV1 {
    /// Companion image magic tag (`"TRL1"` little-endian `u32`).
    pub const MAGIC: u32 = u32::from_le_bytes(*b"TRL1");
    /// Image schema version handled by this codec.
    pub const VERSION: u16 = 2;
    /// Fixed serialized length in bytes (`148` bytes = `37` 32-bit EEPROM words).
    pub const BYTES: usize = 148;
    /// Serialized request payload length (`2 + BYTES`).
    pub const SET_REQUEST_BYTES: usize = 2 + Self::BYTES;
    /// Serialized `GetTrailConfig` response payload length (`2 + BYTES`).
    pub const GET_RESPONSE_BYTES: usize = 2 + Self::BYTES;
    /// Serialized `SetTrailConfig` response payload length (`3 + BYTES`).
    pub const SET_RESPONSE_BYTES: usize = 3 + Self::BYTES;

    /// Conservative fail-closed defaults (`TrailMode::Disabled`, `shadow_eval = false`).
    pub const DEFAULT: Self = Self {
        mode: TrailMode::Disabled,
        shadow_eval: false,
        gains_enable: false,
        calibration_id: 0,
        wheel_radius_m: 0.133,
        mass_kg: 85.0,
        torque_constant_nm_per_a: 0.0,
        rolling_resistance_accel_m_s2: 0.18,
        aero_drag_coeff_n_per_mps2: 0.0,
        observer_tau_s: 0.12,
        load_gain_deg_per_m_s2: 0.8,
        load_velocity_damping_deg_per_m_s: 0.0,
        load_deadband_m_s2: 0.35,
        theta_load_max_deg: 3.0,
        theta_load_rate_deg_per_s: 12.0,
        theta_load_release_rate_deg_per_s: 15.0,
        min_speed_m_s: 0.8,
        ff_load_gain: 0.0,
        ff_hit_gain: 0.25,
        ff_slew_a_per_s: 250.0,
        r_pack_default_ohm: 0.18,
        hv_margin_v: 2.0,
        theta_brake_max_deg: 0.5,
        brake_i_deadband_a: 3.0,
        brake_i_ref_a: 30.0,
        brake_k_descent: 0.4,
        brake_descent_floor: 0.25,
        turn_k_deg_per_g: 4.0,
        turn_c_max_g: 0.8,
        turn_atten_up: 0.4,
        turn_atten_down: 0.2,
        turn_ff_derate_gain: 0.6,
        gain_sched_delta_p: 0.25,
        gain_sched_delta_r: 0.20,
        gain_sched_delta_i: 0.20,
        gain_sched_tau_s: 0.30,
        anti_windup_gain: 4.0,
    };

    /// Validate physical bounds on every parameter.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError::OutOfRangeParameter`] on any non-finite or out-of-range value.
    pub fn validate(&self) -> Result<(), TrailConfigError> {
        use TrailConfigField as F;

        check_range(F::WheelRadiusM, self.wheel_radius_m, 0.05, 0.50)?;
        check_range(F::MassKg, self.mass_kg, 20.0, 250.0)?;
        if !self.torque_constant_nm_per_a.is_finite()
            || (self.torque_constant_nm_per_a != 0.0
                && !(0.05..=5.0).contains(&self.torque_constant_nm_per_a))
        {
            return Err(TrailConfigError::OutOfRangeParameter(
                F::TorqueConstantNmPerA,
            ));
        }
        check_ranges(&[
            (
                F::RollingResistanceAccelMS2,
                self.rolling_resistance_accel_m_s2,
                0.0,
                2.0,
            ),
            (
                F::AeroDragCoeffNPerMps2,
                self.aero_drag_coeff_n_per_mps2,
                0.0,
                5.0,
            ),
            (F::ObserverTauS, self.observer_tau_s, 0.01, 2.0),
            (F::LoadGainDegPerMS2, self.load_gain_deg_per_m_s2, 0.0, 10.0),
            (
                F::LoadVelocityDampingDegPerMS,
                self.load_velocity_damping_deg_per_m_s,
                0.0,
                5.0,
            ),
            (F::LoadDeadbandMS2, self.load_deadband_m_s2, 0.0, 5.0),
            (F::ThetaLoadMaxDeg, self.theta_load_max_deg, 0.0, 15.0),
            (
                F::ThetaLoadRateDegPerS,
                self.theta_load_rate_deg_per_s,
                0.1,
                100.0,
            ),
            (
                F::ThetaLoadReleaseRateDegPerS,
                self.theta_load_release_rate_deg_per_s,
                0.1,
                100.0,
            ),
            (F::MinSpeedMS, self.min_speed_m_s, 0.0, 5.0),
            (F::FfLoadGain, self.ff_load_gain, 0.0, 0.55),
            (F::FfHitGain, self.ff_hit_gain, 0.0, 0.55),
        ])?;
        if self.ff_load_gain + self.ff_hit_gain >= 0.6 {
            return Err(TrailConfigError::OutOfRangeParameter(
                F::CombinedFeedforwardGain,
            ));
        }
        check_ranges(&[
            (F::FfSlewAPerS, self.ff_slew_a_per_s, 10.0, 2000.0),
            (F::RPackDefaultOhm, self.r_pack_default_ohm, 0.01, 2.0),
            (F::HvMarginV, self.hv_margin_v, 0.0, 10.0),
            (F::ThetaBrakeMaxDeg, self.theta_brake_max_deg, 0.0, 5.0),
            (F::BrakeIDeadbandA, self.brake_i_deadband_a, 0.0, 20.0),
            (F::BrakeIRefA, self.brake_i_ref_a, 5.0, 150.0),
            (F::BrakeKDescent, self.brake_k_descent, 0.0, 5.0),
            (F::BrakeDescentFloor, self.brake_descent_floor, 0.0, 1.0),
            (F::TurnKDegPerG, self.turn_k_deg_per_g, 0.0, 15.0),
            (F::TurnCMaxG, self.turn_c_max_g, 0.1, 2.0),
            (F::TurnAttenUp, self.turn_atten_up, 0.0, 1.0),
            (F::TurnAttenDown, self.turn_atten_down, 0.0, 1.0),
            (F::TurnFfDerateGain, self.turn_ff_derate_gain, 0.0, 1.5),
            (F::GainSchedDeltaP, self.gain_sched_delta_p, 0.0, 0.5),
            (F::GainSchedDeltaR, self.gain_sched_delta_r, 0.0, 0.5),
            (F::GainSchedDeltaI, self.gain_sched_delta_i, 0.0, 0.5),
            (F::GainSchedTauS, self.gain_sched_tau_s, 0.02, 2.0),
            (F::AntiWindupGain, self.anti_windup_gain, 0.0, 30.0),
        ])
    }

    /// Encode this configuration into `out` (must be at least `Self::BYTES` bytes).
    ///
    /// Returns `Some(Self::BYTES)` on success or `None` if `out` is too short.
    #[must_use]
    pub fn encode_into(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::BYTES {
            return None;
        }
        let mut cursor = 0_usize;
        write_bytes(out, &mut cursor, &Self::MAGIC.to_le_bytes());
        write_bytes(out, &mut cursor, &Self::VERSION.to_le_bytes());
        let flags_byte = u8::from(self.shadow_eval) | (u8::from(self.gains_enable) << 1);
        write_bytes(out, &mut cursor, &[u8::from(self.mode), flags_byte]);
        write_bytes(out, &mut cursor, &self.calibration_id.to_le_bytes());
        let floats = [
            self.wheel_radius_m,
            self.mass_kg,
            self.torque_constant_nm_per_a,
            self.rolling_resistance_accel_m_s2,
            self.aero_drag_coeff_n_per_mps2,
            self.observer_tau_s,
            self.load_gain_deg_per_m_s2,
            self.load_velocity_damping_deg_per_m_s,
            self.load_deadband_m_s2,
            self.theta_load_max_deg,
            self.theta_load_rate_deg_per_s,
            self.theta_load_release_rate_deg_per_s,
            self.min_speed_m_s,
            self.ff_load_gain,
            self.ff_hit_gain,
            self.ff_slew_a_per_s,
            self.r_pack_default_ohm,
            self.hv_margin_v,
            self.theta_brake_max_deg,
            self.brake_i_deadband_a,
            self.brake_i_ref_a,
            self.brake_k_descent,
            self.brake_descent_floor,
            self.turn_k_deg_per_g,
            self.turn_c_max_g,
            self.turn_atten_up,
            self.turn_atten_down,
            self.turn_ff_derate_gain,
            self.gain_sched_delta_p,
            self.gain_sched_delta_r,
            self.gain_sched_delta_i,
            self.gain_sched_tau_s,
            self.anti_windup_gain,
        ];
        for value in floats {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        let crc = out.get(..cursor).map_or(0, crc32_ieee);
        write_bytes(out, &mut cursor, &crc.to_le_bytes());
        Some(cursor)
    }

    /// Encode this configuration into its fixed 148-byte little-endian EEPROM/wire image.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::BYTES] {
        let mut out = [0_u8; Self::BYTES];
        let _ = self.encode_into(&mut out);
        out
    }

    /// Decode and validate a 148-byte Trail Feel companion image.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] when length, magic, version, CRC, mode, flags, or field bounds fail.
    pub fn decode(bytes: &[u8]) -> Result<Self, TrailConfigError> {
        let image: &[u8; Self::BYTES] =
            bytes
                .try_into()
                .map_err(|_| TrailConfigError::InvalidLength {
                    actual: bytes.len(),
                })?;
        let magic = u32::from_le_bytes(read_config_array::<4>(image, 0)?);
        if magic != Self::MAGIC {
            return Err(TrailConfigError::InvalidMagic(magic));
        }
        let body =
            image
                .get(..Self::BYTES.saturating_sub(4))
                .ok_or(TrailConfigError::InvalidLength {
                    actual: bytes.len(),
                })?;
        let crc_bytes = read_config_array::<4>(image, Self::BYTES.saturating_sub(4))?;
        let expected_crc = crc32_ieee(body);
        let actual_crc = u32::from_le_bytes(crc_bytes);
        if expected_crc != actual_crc {
            return Err(TrailConfigError::CrcMismatch {
                expected: expected_crc,
                actual: actual_crc,
            });
        }
        let version = u16::from_le_bytes(read_config_array::<2>(image, 4)?);
        if version != Self::VERSION {
            return Err(TrailConfigError::UnsupportedVersion(version));
        }
        let mode_byte = *image.get(6).ok_or(TrailConfigError::InvalidLength {
            actual: bytes.len(),
        })?;
        let flags_byte = *image.get(7).ok_or(TrailConfigError::InvalidLength {
            actual: bytes.len(),
        })?;
        if flags_byte & !0x03 != 0 {
            return Err(TrailConfigError::InvalidFlags(flags_byte));
        }
        let config = Self {
            mode: TrailMode::try_from(mode_byte)?,
            shadow_eval: (flags_byte & 0x01) != 0,
            gains_enable: (flags_byte & 0x02) != 0,
            calibration_id: u32::from_le_bytes(read_config_array::<4>(image, 8)?),
            wheel_radius_m: read_config_f32_le(image, 12)?,
            mass_kg: read_config_f32_le(image, 16)?,
            torque_constant_nm_per_a: read_config_f32_le(image, 20)?,
            rolling_resistance_accel_m_s2: read_config_f32_le(image, 24)?,
            aero_drag_coeff_n_per_mps2: read_config_f32_le(image, 28)?,
            observer_tau_s: read_config_f32_le(image, 32)?,
            load_gain_deg_per_m_s2: read_config_f32_le(image, 36)?,
            load_velocity_damping_deg_per_m_s: read_config_f32_le(image, 40)?,
            load_deadband_m_s2: read_config_f32_le(image, 44)?,
            theta_load_max_deg: read_config_f32_le(image, 48)?,
            theta_load_rate_deg_per_s: read_config_f32_le(image, 52)?,
            theta_load_release_rate_deg_per_s: read_config_f32_le(image, 56)?,
            min_speed_m_s: read_config_f32_le(image, 60)?,
            ff_load_gain: read_config_f32_le(image, 64)?,
            ff_hit_gain: read_config_f32_le(image, 68)?,
            ff_slew_a_per_s: read_config_f32_le(image, 72)?,
            r_pack_default_ohm: read_config_f32_le(image, 76)?,
            hv_margin_v: read_config_f32_le(image, 80)?,
            theta_brake_max_deg: read_config_f32_le(image, 84)?,
            brake_i_deadband_a: read_config_f32_le(image, 88)?,
            brake_i_ref_a: read_config_f32_le(image, 92)?,
            brake_k_descent: read_config_f32_le(image, 96)?,
            brake_descent_floor: read_config_f32_le(image, 100)?,
            turn_k_deg_per_g: read_config_f32_le(image, 104)?,
            turn_c_max_g: read_config_f32_le(image, 108)?,
            turn_atten_up: read_config_f32_le(image, 112)?,
            turn_atten_down: read_config_f32_le(image, 116)?,
            turn_ff_derate_gain: read_config_f32_le(image, 120)?,
            gain_sched_delta_p: read_config_f32_le(image, 124)?,
            gain_sched_delta_r: read_config_f32_le(image, 128)?,
            gain_sched_delta_i: read_config_f32_le(image, 132)?,
            gain_sched_tau_s: read_config_f32_le(image, 136)?,
            anti_windup_gain: read_config_f32_le(image, 140)?,
        };
        config.validate()?;
        Ok(config)
    }

    /// Conservatively map legacy ATR/TorqueTilt/BrakeTilt/TurnTilt settings onto a fail-closed
    /// `TrailConfigV1` (`TrailMode::Disabled`, `shadow_eval = false`).
    ///
    /// All derived parameters are clamped strictly inside [`TrailConfigV1::validate`] bounds.
    #[must_use]
    pub fn migrate_from_legacy(legacy: LegacyTrailMigrationInput) -> Self {
        let safe = |value: f32| if value.is_finite() { value } else { 0.0 };
        let atr_up = safe(legacy.atr_strength_up).max(0.0);
        let atr_down = safe(legacy.atr_strength_down).max(0.0);
        let avg_atr = atr_up.midpoint(atr_down);
        let load_gain_deg_per_m_s2 = if avg_atr > 0.0 {
            (avg_atr * 0.85).clamp(0.2, 6.0)
        } else {
            Self::DEFAULT.load_gain_deg_per_m_s2
        };

        let atr_limit = safe(legacy.atr_angle_limit_deg).max(0.0);
        let tq_limit = safe(legacy.torque_tilt_angle_limit_deg).max(0.0);
        let max_legacy_limit = atr_limit.max(tq_limit);
        let theta_load_max_deg = if max_legacy_limit > 0.0 {
            max_legacy_limit.clamp(1.0, 12.0)
        } else {
            Self::DEFAULT.theta_load_max_deg
        };

        let brake_strength = safe(legacy.brake_tilt_strength).max(0.0);
        let theta_brake_max_deg = if brake_strength > 0.0 {
            (brake_strength * 0.6).clamp(0.0, 5.0)
        } else {
            Self::DEFAULT.theta_brake_max_deg
        };

        let turn_strength = safe(legacy.turn_tilt_strength).max(0.0);
        let turn_k_deg_per_g = if turn_strength > 0.0 {
            (turn_strength * 0.8).clamp(0.5, 10.0)
        } else {
            Self::DEFAULT.turn_k_deg_per_g
        };

        Self {
            mode: TrailMode::Disabled,
            shadow_eval: false,
            gains_enable: false,
            load_gain_deg_per_m_s2,
            theta_load_max_deg,
            theta_brake_max_deg,
            turn_k_deg_per_g,
            ..Self::DEFAULT
        }
    }
}

/// Scalar subset of legacy Float Out Boy balance config mapped by [`TrailConfigV1::migrate_from_legacy`].
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct LegacyTrailMigrationInput {
    /// Legacy ATR uphill strength (`PidScale`).
    pub atr_strength_up: f32,
    /// Legacy ATR downhill strength (`PidScale`).
    pub atr_strength_down: f32,
    /// Legacy ATR maximum tilt angle in degrees.
    pub atr_angle_limit_deg: f32,
    /// Legacy Torque Tilt maximum tilt angle in degrees.
    pub torque_tilt_angle_limit_deg: f32,
    /// Legacy Brake Tilt strength (`PidScale`).
    pub brake_tilt_strength: f32,
    /// Legacy Turn Tilt strength (`PidScale`).
    pub turn_tilt_strength: f32,
}

impl Default for TrailConfigV1 {
    fn default() -> Self {
        Self::DEFAULT
    }
}

const _: () = assert!(TrailConfigV1::BYTES <= TRAIL_CONFIG_MAX_BYTES);

fn check_range(
    field: TrailConfigField,
    value: f32,
    min: f32,
    max: f32,
) -> Result<(), TrailConfigError> {
    if value.is_finite() && (min..=max).contains(&value) {
        Ok(())
    } else {
        Err(TrailConfigError::OutOfRangeParameter(field))
    }
}

fn check_ranges(checks: &[(TrailConfigField, f32, f32, f32)]) -> Result<(), TrailConfigError> {
    for &(field, value, min, max) in checks {
        check_range(field, value, min, max)?;
    }
    Ok(())
}

pub(crate) fn write_bytes(dest: &mut [u8], cursor: &mut usize, src: &[u8]) {
    let end = cursor.saturating_add(src.len());
    if let Some(slot) = dest.get_mut(*cursor..end) {
        slot.copy_from_slice(src);
    }
    *cursor = end;
}

pub(crate) fn read_array<const N: usize>(bytes: &[u8], offset: usize) -> Option<[u8; N]> {
    let end = offset.saturating_add(N);
    bytes.get(offset..end)?.try_into().ok()
}

pub(crate) fn read_f32_le(bytes: &[u8], offset: usize) -> Option<f32> {
    read_array::<4>(bytes, offset).map(f32::from_le_bytes)
}

fn read_config_array<const N: usize>(
    bytes: &[u8],
    offset: usize,
) -> Result<[u8; N], TrailConfigError> {
    read_array::<N>(bytes, offset).ok_or(TrailConfigError::InvalidLength {
        actual: bytes.len(),
    })
}

fn read_config_f32_le(bytes: &[u8], offset: usize) -> Result<f32, TrailConfigError> {
    read_f32_le(bytes, offset).ok_or(TrailConfigError::InvalidLength {
        actual: bytes.len(),
    })
}

/// Error returned when a propulsion gain is non-finite or non-positive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropulsionGainError {
    /// The supplied gain was NaN or infinite.
    NonFinite,
    /// The supplied gain was zero or negative.
    NonPositive,
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for PropulsionGainError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "propulsion gain must be finite",
            Self::NonPositive => "propulsion gain must be positive",
        })
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::error::Error for PropulsionGainError {}

/// Longitudinal propulsion gain `k_a = K_t / (r_w * m)` in `(m/s^2) / A`.
///
/// Distinct from [`TrailConfigV1::load_gain_deg_per_m_s2`] (`deg / (m/s^2)`).
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct PropulsionGain(f32);

impl PropulsionGain {
    /// Construct a validated positive finite propulsion gain in `(m/s^2) / A`.
    #[must_use]
    pub const fn try_new(m_s2_per_a: f32) -> Option<Self> {
        if m_s2_per_a.is_finite() && m_s2_per_a > 0.0 {
            Some(Self(m_s2_per_a))
        } else {
            None
        }
    }

    /// Return the propulsion gain in `(m/s^2) / A`.
    #[must_use]
    pub const fn as_m_s2_per_a(self) -> f32 {
        self.0
    }
}

impl TryFrom<f32> for PropulsionGain {
    type Error = PropulsionGainError;

    fn try_from(value: f32) -> Result<Self, Self::Error> {
        if !value.is_finite() {
            return Err(PropulsionGainError::NonFinite);
        }
        Self::try_new(value).ok_or(PropulsionGainError::NonPositive)
    }
}

impl From<PropulsionGain> for f32 {
    fn from(gain: PropulsionGain) -> Self {
        gain.0
    }
}

/// Derive the longitudinal propulsion gain prior `k_a` in `(m/s^2) / A` from motor and chassis geometry.
///
/// Uses torque constant `K_t = 1.5 * 0.5 * motor_poles * flux_linkage_wb` scaled by `gear_ratio`
/// divided by `(0.5 * wheel_diameter_m * total_mass_kg)`. Returns `None` if any value is invalid.
#[must_use]
pub fn derive_ka_prior(
    wheel_diameter_m: f32,
    motor_poles: u16,
    gear_ratio: f32,
    flux_linkage_wb: f32,
    total_mass_kg: f32,
) -> Option<PropulsionGain> {
    if motor_poles < 2
        || !wheel_diameter_m.is_finite()
        || wheel_diameter_m <= 0.01
        || !gear_ratio.is_finite()
        || gear_ratio <= 0.0
        || !flux_linkage_wb.is_finite()
        || flux_linkage_wb <= 0.001
        || !total_mass_kg.is_finite()
        || total_mass_kg < 20.0
    {
        return None;
    }
    let wheel_radius_m = 0.5 * wheel_diameter_m;
    let k_t = 1.5 * 0.5 * f32::from(motor_poles) * flux_linkage_wb * gear_ratio;
    let k_a = k_t / (wheel_radius_m * total_mass_kg);
    PropulsionGain::try_new(k_a)
}

/// Standard IEEE 802.3 CRC-32 (`0xEDB8_8320`), allocation-free for `no_std`.
#[must_use]
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8_u8 {
            let mask = 0_u32.wrapping_sub(crc & 1);
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Build the raw `GetTrailConfig` custom-app-data packet `[101, 44]`.
#[must_use]
pub const fn encode_get_trail_config_request() -> [u8; 2] {
    [FLOAT_OUT_BOY_PACKAGE_ID, GET_TRAIL_CONFIG_COMMAND]
}

/// Build a `SetTrailConfig` custom-app-data packet `[101, 45, ...image]`.
#[must_use]
pub fn encode_set_trail_config_request(
    config: &TrailConfigV1,
) -> [u8; TrailConfigV1::SET_REQUEST_BYTES] {
    let mut out = [0_u8; TrailConfigV1::SET_REQUEST_BYTES];
    if let Some(header) = out.get_mut(..2) {
        header.copy_from_slice(&[FLOAT_OUT_BOY_PACKAGE_ID, SET_TRAIL_CONFIG_COMMAND]);
    }
    if let Some(body) = out.get_mut(2..) {
        let _ = config.encode_into(body);
    }
    out
}

/// Encode a `GetTrailConfig` response into `out` (`GET_RESPONSE_BYTES`), returning written bytes.
#[must_use]
pub fn encode_get_trail_config_response_into(
    config: &TrailConfigV1,
    out: &mut [u8],
) -> Option<usize> {
    let header = out.get_mut(..2)?;
    header.copy_from_slice(&[FLOAT_OUT_BOY_PACKAGE_ID, GET_TRAIL_CONFIG_COMMAND]);
    let body = out.get_mut(2..)?;
    config
        .encode_into(body)
        .map(|written| written.saturating_add(2))
}

/// Encode a `GetTrailConfig` response `[101, 44, ...image]`.
#[must_use]
pub fn encode_get_trail_config_response(
    config: &TrailConfigV1,
) -> [u8; TrailConfigV1::GET_RESPONSE_BYTES] {
    let mut out = [0_u8; TrailConfigV1::GET_RESPONSE_BYTES];
    let _ = encode_get_trail_config_response_into(config, &mut out);
    out
}

/// Decode a `GetTrailConfig` response `[101, 44, ...image]`.
///
/// # Errors
///
/// Returns [`TrailConfigError`] if length, header, CRC, or fields are invalid.
pub fn decode_get_trail_config_response(
    response: &[u8],
) -> Result<TrailConfigV1, TrailConfigError> {
    let payload = crate::app_data::parse_fixed_app_data_request::<{ TrailConfigV1::BYTES }>(
        response,
        FLOAT_OUT_BOY_PACKAGE_ID,
        GET_TRAIL_CONFIG_COMMAND,
    )
    .map_err(TrailConfigError::Frame)?;
    TrailConfigV1::decode(payload)
}

/// Encode a `SetTrailConfig` acknowledgement response into `out`, returning written bytes.
#[must_use]
pub fn encode_set_trail_config_response_into(
    status: TrailConfigAckStatus,
    config: &TrailConfigV1,
    out: &mut [u8],
) -> Option<usize> {
    let header = out.get_mut(..3)?;
    header.copy_from_slice(&[
        FLOAT_OUT_BOY_PACKAGE_ID,
        SET_TRAIL_CONFIG_COMMAND,
        u8::from(status),
    ]);
    let body = out.get_mut(3..)?;
    config
        .encode_into(body)
        .map(|written| written.saturating_add(3))
}

/// Encode a `SetTrailConfig` acknowledgement response `[101, 45, status, ...image]`.
#[must_use]
pub fn encode_set_trail_config_response(
    status: TrailConfigAckStatus,
    config: &TrailConfigV1,
) -> [u8; TrailConfigV1::SET_RESPONSE_BYTES] {
    let mut out = [0_u8; TrailConfigV1::SET_RESPONSE_BYTES];
    let _ = encode_set_trail_config_response_into(status, config, &mut out);
    out
}

/// Decode a `SetTrailConfig` acknowledgement response `[101, 45, status, ...image]`.
///
/// # Errors
///
/// Returns [`TrailConfigError`] if length, header, status byte, CRC, or fields are invalid.
pub fn decode_set_trail_config_response(
    response: &[u8],
) -> Result<(TrailConfigAckStatus, TrailConfigV1), TrailConfigError> {
    let payload = crate::app_data::parse_fixed_app_data_request::<{ 1 + TrailConfigV1::BYTES }>(
        response,
        FLOAT_OUT_BOY_PACKAGE_ID,
        SET_TRAIL_CONFIG_COMMAND,
    )
    .map_err(TrailConfigError::Frame)?;
    let [status_byte, config_bytes @ ..] = payload;
    let status = TrailConfigAckStatus::try_from(*status_byte)?;
    let config = TrailConfigV1::decode(config_bytes)?;
    Ok((status, config))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trail_config_v1_round_trips_and_fits_eeprom_budget() {
        const { assert!(TrailConfigV1::BYTES <= TRAIL_CONFIG_MAX_BYTES) };
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: true,
            calibration_id: 42,
            wheel_radius_m: 0.135,
            mass_kg: 92.5,
            torque_constant_nm_per_a: 0.42,
            rolling_resistance_accel_m_s2: 0.22,
            aero_drag_coeff_n_per_mps2: 0.15,
            observer_tau_s: 0.14,
            load_gain_deg_per_m_s2: 1.1,
            load_velocity_damping_deg_per_m_s: 0.25,
            load_deadband_m_s2: 0.3,
            theta_load_max_deg: 4.5,
            theta_load_rate_deg_per_s: 15.0,
            theta_load_release_rate_deg_per_s: 20.0,
            min_speed_m_s: 0.6,
            ..TrailConfigV1::DEFAULT
        };
        let encoded = cfg.encode();
        assert_eq!(TrailConfigV1::decode(&encoded), Ok(cfg));
    }

    #[test]
    fn corrupt_crc_bad_magic_and_out_of_range_floats_are_rejected() {
        let mut encoded = TrailConfigV1::DEFAULT.encode();
        encoded[TrailConfigV1::BYTES - 1] ^= 0xff;
        assert!(matches!(
            TrailConfigV1::decode(&encoded),
            Err(TrailConfigError::CrcMismatch { .. })
        ));

        let mut bad_magic = TrailConfigV1::DEFAULT.encode();
        bad_magic[0] ^= 0x01;
        assert!(matches!(
            TrailConfigV1::decode(&bad_magic),
            Err(TrailConfigError::InvalidMagic(_))
        ));

        let invalid_nan = TrailConfigV1 {
            load_gain_deg_per_m_s2: f32::NAN,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            invalid_nan.validate(),
            Err(TrailConfigError::OutOfRangeParameter(
                TrailConfigField::LoadGainDegPerMS2
            ))
        );

        let invalid_kt = TrailConfigV1 {
            torque_constant_nm_per_a: 0.01,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            invalid_kt.validate(),
            Err(TrailConfigError::OutOfRangeParameter(
                TrailConfigField::TorqueConstantNmPerA
            ))
        );

        let invalid_combined_ff = TrailConfigV1 {
            ff_load_gain: 0.35,
            ff_hit_gain: 0.30,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            invalid_combined_ff.validate(),
            Err(TrailConfigError::OutOfRangeParameter(
                TrailConfigField::CombinedFeedforwardGain
            ))
        );

        // Erased EEPROM is rejected on magic immediately without matching CRC.
        assert_eq!(
            TrailConfigV1::decode(&[0xff; TrailConfigV1::BYTES]),
            Err(TrailConfigError::InvalidMagic(0xffff_ffff))
        );

        assert_eq!(
            PropulsionGain::try_from(f32::NAN),
            Err(PropulsionGainError::NonFinite)
        );
        assert_eq!(
            PropulsionGain::try_from(0.0),
            Err(PropulsionGainError::NonPositive)
        );
        assert_eq!(
            PropulsionGain::try_from(-0.1),
            Err(PropulsionGainError::NonPositive)
        );
    }

    #[test]
    fn request_and_response_frames_round_trip() {
        assert_eq!(encode_get_trail_config_request(), [101, 44]);
        let cfg = TrailConfigV1 {
            mode: TrailMode::ObserverOnly,
            calibration_id: 7,
            ..TrailConfigV1::DEFAULT
        };
        let set_req = encode_set_trail_config_request(&cfg);
        assert_eq!(&set_req[..2], &[101, 45]);
        assert_eq!(TrailConfigV1::decode(&set_req[2..]), Ok(cfg));

        let mut get_resp = encode_get_trail_config_response(&cfg);
        assert_eq!(decode_get_trail_config_response(&get_resp), Ok(cfg));

        get_resp[0] = 99;
        assert_eq!(
            decode_get_trail_config_response(&get_resp),
            Err(TrailConfigError::Frame(
                crate::app_data::FixedAppDataRequestError::PackageId { value: 99 }
            ))
        );
        get_resp[0] = FLOAT_OUT_BOY_PACKAGE_ID;
        get_resp[1] = 12;
        assert_eq!(
            decode_get_trail_config_response(&get_resp),
            Err(TrailConfigError::Frame(
                crate::app_data::FixedAppDataRequestError::Command { value: 12 }
            ))
        );

        let set_resp =
            encode_set_trail_config_response(TrailConfigAckStatus::AppliedAndPersisted, &cfg);
        assert_eq!(
            decode_set_trail_config_response(&set_resp),
            Ok((TrailConfigAckStatus::AppliedAndPersisted, cfg))
        );
    }

    #[test]
    fn migrate_from_legacy_maps_bounds_and_keeps_fail_closed_mode() {
        let migrated = TrailConfigV1::migrate_from_legacy(LegacyTrailMigrationInput {
            atr_strength_up: 1.4,
            atr_strength_down: 1.0,
            atr_angle_limit_deg: 6.5,
            torque_tilt_angle_limit_deg: 4.0,
            brake_tilt_strength: 2.0,
            turn_tilt_strength: 5.0,
        });
        assert_eq!(migrated.mode, TrailMode::Disabled);
        assert!(!migrated.shadow_eval);
        assert!(!migrated.gains_enable);
        assert!(migrated.validate().is_ok());
        assert!((migrated.load_gain_deg_per_m_s2 - 1.02).abs() < 1e-4);
        assert!((migrated.theta_load_max_deg - 6.5).abs() < 1e-4);
        assert!((migrated.theta_brake_max_deg - 1.2).abs() < 1e-4);
        assert!((migrated.turn_k_deg_per_g - 4.0).abs() < 1e-4);

        // Extreme or non-finite legacy inputs clamp cleanly to validated bounds.
        let extreme = TrailConfigV1::migrate_from_legacy(LegacyTrailMigrationInput {
            atr_strength_up: 100.0,
            atr_strength_down: f32::NAN,
            atr_angle_limit_deg: 45.0,
            torque_tilt_angle_limit_deg: 0.0,
            brake_tilt_strength: 50.0,
            turn_tilt_strength: f32::INFINITY,
        });
        assert_eq!(extreme.mode, TrailMode::Disabled);
        assert!(extreme.validate().is_ok());
        assert!((extreme.theta_load_max_deg - 12.0).abs() < 1e-4);
        assert!((extreme.theta_brake_max_deg - 5.0).abs() < 1e-4);
    }

    #[test]
    fn derive_ka_prior_matches_hub_motor_physics_and_rejects_invalid_inputs() {
        // 30 total poles, 0.027 Wb, 11.5" wheel (0.2921 m), 1:1 direct drive, 100 kg -> ~0.0416 (m/s^2)/A.
        let prior = derive_ka_prior(0.2921, 30, 1.0, 0.027, 100.0).expect("valid prior");
        assert!((prior.as_m_s2_per_a() - 0.041_595).abs() < 1e-5);
        // Gear reduction multiplies effective wheel torque and k_a proportionally.
        let geared = derive_ka_prior(0.2921, 30, 2.0, 0.027, 100.0).expect("valid geared");
        assert!((geared.as_m_s2_per_a() - 2.0 * prior.as_m_s2_per_a()).abs() < 1e-5);
        // Invalid or old-firmware (< 0.001 Wb) inputs return None cleanly.
        assert!(derive_ka_prior(0.2921, 0, 1.0, 0.027, 100.0).is_none());
        assert!(derive_ka_prior(0.2921, 30, 1.0, 0.0005, 100.0).is_none());
        assert!(derive_ka_prior(0.0, 30, 1.0, 0.027, 100.0).is_none());
        assert!(derive_ka_prior(0.2921, 30, 0.0, 0.027, 100.0).is_none());
        assert!(derive_ka_prior(0.2921, 30, 1.0, 0.027, f32::NAN).is_none());
    }
}
