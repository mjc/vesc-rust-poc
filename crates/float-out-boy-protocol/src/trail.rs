//! Shared `no_std` wire and EEPROM serialization for Trail Feel configuration.

use vesc_protocol::app_data::{FixedAppDataRequestError, parse_fixed_app_data_request};
use vesc_protocol::buffer::{LeReader, LeWriter};

pub use crate::trail_presets::TrailRidePreset;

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

/// IEEE CRC-32 digest over a serialized [`TrailConfigV1`] image body.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct ConfigCrc32(u32);

impl ConfigCrc32 {
    /// Zero sentinel CRC-32 digest.
    pub const ZERO: Self = Self(0);

    /// Wrap a raw `u32` CRC-32 digest.
    #[must_use]
    pub const fn from_raw(raw: u32) -> Self {
        Self(raw)
    }

    /// Return the underlying `u32` CRC-32 value.
    #[must_use]
    pub const fn as_u32(self) -> u32 {
        self.0
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::LowerHex for ConfigCrc32 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::LowerHex::fmt(&self.0, f)
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::UpperHex for ConfigCrc32 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::UpperHex::fmt(&self.0, f)
    }
}

#[cfg(any(test, feature = "fmt"))]
impl core::fmt::Display for ConfigCrc32 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "0x{:08x}", self.0)
    }
}

/// First companion EEPROM word offset reserved after the 320-byte legacy config.
pub const TRAIL_EEPROM_START_WORD: usize = 80;
/// Maximum companion EEPROM budget in bytes (`words 80..128`).
pub const TRAIL_CONFIG_MAX_BYTES: usize = 192;

vesc_protocol::wire_enum! {
    /// Trail Feel operating mode.
    #[derive(Default)]
    pub enum TrailMode {
        /// Active Trail Feel balance and terrain control path.
        #[default]
        TrailFeel = 2,
    }
}

vesc_protocol::wire_enum! {
    /// Persistence policy attached to a `SetTrailConfig` request.
    #[derive(Default)]
    pub enum TrailConfigWriteMode {
        /// Apply in RAM immediately without writing or arming companion EEPROM persistence.
        ApplyInMemoryOnly = 0,
        /// Apply in RAM immediately and persist to companion EEPROM only while parked.
        SaveWhenParked = 1,
        /// Legacy 184-byte `SetTrailConfig`: persist when stopped or defer until stopped.
        #[default]
        ApplyAndDeferPersist = 2,
    }
}

vesc_protocol::wire_enum! {
    /// Status byte returned in `SetTrailConfig` replies.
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
}

crate::trail_bitmask! {
    /// Typed `u8` feature-flag bitfield stored in [`TrailConfigV1`] wire/EEPROM images.
    pub struct TrailConfigFlags(u8);
    /// Enable smooth gain scheduling and feedback-only anti-windup in `TrailFeel`.
    const GAINS_ENABLE = 1 << 1;
    /// Enable stock-firmware `I_q` unloaded spin-up drive capping on traction loss.
    const UNLOADED_SPINUP_CAP_ENABLE = 1 << 2;
    /// Enable stock-firmware `I_q` airborne drive capping during confirmed freefall.
    const AIRBORNE_IQ_CAP_ENABLE = 1 << 3;
    /// Enable early high-voltage pushback based on regen headroom margin.
    const EARLY_HV_PUSHBACK_ENABLE = 1 << 4;
    /// Promote kinematics-aided AHRS into active balance attitude estimation.
    const AIDED_AHRS_ENABLE = 1 << 5;
    /// Enable lightweight `slip_imu` traction control for loose surfaces and snow.
    const SLIP_TC_ENABLE = 1 << 6;
    /// Enable bounded hill-immune online `k_a` auto-calibration into `LongitudinalLoadObserver`.
    const AUTO_CALIBRATE_KA_ENABLE = 1 << 7;
}

impl TryFrom<u8> for TrailConfigFlags {
    type Error = TrailConfigError;

    fn try_from(bits: u8) -> Result<Self, Self::Error> {
        Self::try_from_bits(bits).ok_or(TrailConfigError::InvalidFlags(bits))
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
    /// Uphill longitudinal load gain `load_gain_up_deg_per_m_s2`.
    LoadGainUpDegPerMS2,
    /// Speed-proportional load damping `load_velocity_damping_deg_per_m_s`.
    LoadVelocityDampingDegPerMS,
    /// Load acceleration deadband `load_deadband_m_s2`.
    LoadDeadbandMS2,
    /// Maximum uphill longitudinal load tilt `theta_load_max_up_deg`.
    ThetaLoadMaxUpDeg,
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
    /// Kinematics-aided AHRS subtraction strength `aided_ahrs_strength`.
    AidedAhrsStrength,
    /// Model-free slip traction-control trigger threshold `slip_tc_threshold_m_s2`.
    SlipTcThresholdMS2,
    /// Maximum forward-drive traction-control derate fraction `slip_tc_derate_max`.
    SlipTcDerateMax,
    /// Downhill longitudinal load gain `load_gain_down_deg_per_m_s2`.
    LoadGainDownDegPerMS2,
    /// Transient bump lead gain `load_bump_gain_deg_per_m_s2`.
    LoadBumpGainDegPerMS2,
    /// Maximum downhill longitudinal load tilt `theta_load_max_down_deg`.
    ThetaLoadMaxDownDeg,
    /// Grade-reversal slew boost multiplier `theta_load_reversal_boost`.
    ThetaLoadReversalBoost,
    /// High-speed uphill/bump shaping boost `load_speed_boost`.
    LoadSpeedBoost,
    /// Nonlinear steep-climb quadratic shaping weight `load_steep_ramp`.
    LoadSteepRamp,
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
            Self::LoadGainUpDegPerMS2 => "load_gain_up_deg_per_m_s2",
            Self::LoadVelocityDampingDegPerMS => "load_velocity_damping_deg_per_m_s",
            Self::LoadDeadbandMS2 => "load_deadband_m_s2",
            Self::ThetaLoadMaxUpDeg => "theta_load_max_up_deg",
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
            Self::AidedAhrsStrength => "aided_ahrs_strength",
            Self::SlipTcThresholdMS2 => "slip_tc_threshold_m_s2",
            Self::SlipTcDerateMax => "slip_tc_derate_max",
            Self::LoadGainDownDegPerMS2 => "load_gain_down_deg_per_m_s2",
            Self::LoadBumpGainDegPerMS2 => "load_bump_gain_deg_per_m_s2",
            Self::ThetaLoadMaxDownDeg => "theta_load_max_down_deg",
            Self::ThetaLoadReversalBoost => "theta_load_reversal_boost",
            Self::LoadSpeedBoost => "load_speed_boost",
            Self::LoadSteepRamp => "load_steep_ramp",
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
    Frame(FixedAppDataRequestError),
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
    /// Unknown `SetTrailConfig` persistence write-mode byte.
    InvalidWriteMode(u8),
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
            Self::InvalidWriteMode(mode) => {
                write!(f, "invalid trail config write mode: {mode}")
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

/// Validated effective loaded wheel radius in meters (`0.05..=0.50`).
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct WheelRadius(f32);

impl WheelRadius {
    /// Minimum accepted wheel radius in meters.
    pub const MIN_M: f32 = 0.05;
    /// Maximum accepted wheel radius in meters.
    pub const MAX_M: f32 = 0.50;
    /// Default fallback wheel radius (`0.133 m`, ~10.5" Pint tire) when neither
    /// config override nor firmware `si_wheel_diameter` is valid.
    pub const DEFAULT: Self = Self(0.133);

    /// Construct a validated wheel radius in meters.
    #[must_use]
    pub const fn try_new(meters: f32) -> Option<Self> {
        if meters.is_finite() && meters >= Self::MIN_M && meters <= Self::MAX_M {
            Some(Self(meters))
        } else {
            None
        }
    }

    /// Return the validated radius in meters.
    #[must_use]
    pub const fn as_meters(self) -> f32 {
        self.0
    }
}

impl Default for WheelRadius {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Validated motor torque constant in N*m/A (`0.05..=5.0`).
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct TorqueConstant(f32);

impl TorqueConstant {
    /// Minimum accepted motor torque constant in N*m/A.
    pub const MIN_NM_PER_A: f32 = 0.05;
    /// Maximum accepted motor torque constant in N*m/A.
    pub const MAX_NM_PER_A: f32 = 5.0;
    /// Default Refloat-compatible torque constant (`1.5 * 15 * 0.027 = 0.6075 N*m/A`).
    pub const DEFAULT: Self = Self(0.6075);

    /// Construct a validated motor torque constant in N*m/A.
    #[must_use]
    pub const fn try_new(nm_per_a: f32) -> Option<Self> {
        if nm_per_a.is_finite() && nm_per_a >= Self::MIN_NM_PER_A && nm_per_a <= Self::MAX_NM_PER_A
        {
            Some(Self(nm_per_a))
        } else {
            None
        }
    }

    /// Return the validated motor torque constant in N*m/A.
    #[must_use]
    pub const fn as_nm_per_a(self) -> f32 {
        self.0
    }
}

impl Default for TorqueConstant {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Minimal companion configuration stored in EEPROM words `80..128`.
#[expect(
    clippy::struct_excessive_bools,
    reason = "Wire flags_byte unpacks seven independent binary toggles directly into public config fields."
)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailConfigV1 {
    /// Active operating mode (`TrailFeel` only).
    pub mode: TrailMode,
    /// Enable smooth gain scheduling and feedback-only anti-windup in `TrailFeel`.
    pub gains_enable: bool,
    /// Enable stock-firmware `I_q` unloaded spin-up drive capping on traction loss.
    pub unloaded_spinup_cap_enable: bool,
    /// Enable stock-firmware `I_q` airborne drive capping during confirmed freefall.
    pub airborne_iq_cap_enable: bool,
    /// Enable early high-voltage pushback based on regen headroom margin.
    pub early_hv_pushback_enable: bool,
    /// Promote kinematics-aided AHRS into active balance attitude estimation.
    pub aided_ahrs_enable: bool,
    /// Enable lightweight `slip_imu` traction control for loose surfaces and snow.
    pub slip_tc_enable: bool,
    /// Enable bounded hill-immune online `k_a` auto-calibration into `LongitudinalLoadObserver`.
    pub auto_calibrate_ka_enable: bool,
    /// Opaque rider/board calibration profile ID recorded into telemetry & CSV.
    pub calibration_id: u32,
    /// Effective loaded tire radius in meters (`0.0` = derive `si_wheel_diameter / 2` from firmware motor config, or `0.05..=0.50`).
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
    /// Uphill longitudinal load gain `k_a_up` in deg / (m/s^2) (`0.0..=10.0`).
    pub load_gain_up_deg_per_m_s2: f32,
    /// Speed-proportional load damping `k_v` in deg / (m/s) (`0.0..=5.0`).
    pub load_velocity_damping_deg_per_m_s: f32,
    /// Load acceleration deadband in m/s^2 (`0.0..=5.0`).
    pub load_deadband_m_s2: f32,
    /// Uphill magnitude bound `theta_load_max_up` in degrees (`0.0..=15.0`).
    pub theta_load_max_up_deg: f32,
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
    /// Kinematics-aided AHRS subtraction scale factor (`0.0..=1.0`, default `1.0`).
    pub aided_ahrs_strength: f32,
    /// Model-free `|slip_imu|` traction-control trigger threshold in `m/s^2` (`0.3..=4.0`, default `0.9`).
    pub slip_tc_threshold_m_s2: f32,
    /// Maximum forward-drive traction-control ceiling derate fraction (`0.0..=0.8`, default `0.5`).
    pub slip_tc_derate_max: f32,
    /// Downhill longitudinal load gain `k_a_down` in deg / (m/s^2) (`0.0..=10.0`, default `0.8`).
    pub load_gain_down_deg_per_m_s2: f32,
    /// Transient bump lead gain in deg / (m/s^2) (`0.0..=6.0`, default `0.0`).
    pub load_bump_gain_deg_per_m_s2: f32,
    /// Downhill magnitude bound `theta_load_max_down` in degrees (`0.0..=15.0`, default `3.0`).
    pub theta_load_max_down_deg: f32,
    /// Grade-reversal slew boost multiplier (`1.0..=4.0`, default `1.0`).
    pub theta_load_reversal_boost: f32,
    /// High-speed uphill/bump shaping boost (`-0.5..=1.0`, default `0.0`).
    pub load_speed_boost: f32,
    /// Nonlinear steep-climb quadratic shaping weight (`0.0..=1.0`, default `0.0`).
    pub load_steep_ramp: f32,
}

impl TrailConfigV1 {
    /// Companion image magic tag (`"TRL1"` little-endian `u32`).
    pub const MAGIC: u32 = u32::from_le_bytes(*b"TRL1");
    /// Image schema version handled by this codec.
    pub const VERSION: u16 = 3;
    /// Fixed serialized length in bytes (`184` bytes = `46` 32-bit EEPROM words).
    pub const BYTES: usize = 184;
    /// Extended `SetTrailConfig` command payload length (`BYTES + 1` write-mode byte).
    pub const SET_WITH_MODE_PAYLOAD_BYTES: usize = Self::BYTES + 1;
    /// Serialized request payload length (`2 + BYTES`).
    pub const SET_REQUEST_BYTES: usize = 2 + Self::BYTES;
    /// Serialized extended request payload length (`3 + BYTES`) with trailing write-mode byte.
    pub const SET_WITH_MODE_REQUEST_BYTES: usize = 2 + Self::SET_WITH_MODE_PAYLOAD_BYTES;
    /// Serialized `GetTrailConfig` response payload length (`2 + BYTES`).
    pub const GET_RESPONSE_BYTES: usize = 2 + Self::BYTES;
    /// Serialized `SetTrailConfig` response payload length (`3 + BYTES`).
    pub const SET_RESPONSE_BYTES: usize = 3 + Self::BYTES;

    /// Default companion configuration (`TrailMode::TrailFeel`, `gains_enable = true`).
    pub const DEFAULT: Self = Self {
        mode: TrailMode::TrailFeel,
        gains_enable: true,
        unloaded_spinup_cap_enable: false,
        airborne_iq_cap_enable: false,
        early_hv_pushback_enable: false,
        aided_ahrs_enable: false,
        slip_tc_enable: false,
        auto_calibrate_ka_enable: false,
        calibration_id: 0,
        wheel_radius_m: 0.0,
        mass_kg: 85.0,
        torque_constant_nm_per_a: 0.0,
        rolling_resistance_accel_m_s2: 0.18,
        aero_drag_coeff_n_per_mps2: 0.0,
        observer_tau_s: 0.12,
        load_gain_up_deg_per_m_s2: 0.8,
        load_velocity_damping_deg_per_m_s: 0.0,
        load_deadband_m_s2: 0.35,
        theta_load_max_up_deg: 3.0,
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
        aided_ahrs_strength: 1.0,
        slip_tc_threshold_m_s2: 0.9,
        slip_tc_derate_max: 0.5,
        load_gain_down_deg_per_m_s2: 0.8,
        load_bump_gain_deg_per_m_s2: 0.0,
        theta_load_max_down_deg: 3.0,
        theta_load_reversal_boost: 1.0,
        load_speed_boost: 0.0,
        load_steep_ramp: 0.0,
    };

    /// Fail-closed companion configuration (`TrailMode::TrailFeel` with neutral zeroed terrain gains).
    ///
    /// Used when an existing companion EEPROM image is corrupt or interrupted by a torn write,
    /// disabling terrain/feedforward compensation while keeping safety protections enabled.
    pub const FAIL_CLOSED: Self = Self {
        mode: TrailMode::TrailFeel,
        gains_enable: false,
        unloaded_spinup_cap_enable: true,
        airborne_iq_cap_enable: true,
        early_hv_pushback_enable: true,
        aided_ahrs_enable: false,
        slip_tc_enable: false,
        auto_calibrate_ka_enable: false,
        load_gain_up_deg_per_m_s2: 0.0,
        load_velocity_damping_deg_per_m_s: 0.0,
        theta_load_max_up_deg: 0.0,
        ff_load_gain: 0.0,
        ff_hit_gain: 0.0,
        theta_brake_max_deg: 0.0,
        turn_k_deg_per_g: 0.0,
        load_gain_down_deg_per_m_s2: 0.0,
        load_bump_gain_deg_per_m_s2: 0.0,
        theta_load_max_down_deg: 0.0,
        ..Self::DEFAULT
    };

    /// Return the typed [`TrailConfigFlags`] wire bitfield for this configuration.
    #[must_use]
    pub const fn flags(&self) -> TrailConfigFlags {
        TrailConfigFlags::EMPTY
            .with_set(TrailConfigFlags::GAINS_ENABLE, self.gains_enable)
            .with_set(
                TrailConfigFlags::UNLOADED_SPINUP_CAP_ENABLE,
                self.unloaded_spinup_cap_enable,
            )
            .with_set(
                TrailConfigFlags::AIRBORNE_IQ_CAP_ENABLE,
                self.airborne_iq_cap_enable,
            )
            .with_set(
                TrailConfigFlags::EARLY_HV_PUSHBACK_ENABLE,
                self.early_hv_pushback_enable,
            )
            .with_set(TrailConfigFlags::AIDED_AHRS_ENABLE, self.aided_ahrs_enable)
            .with_set(TrailConfigFlags::SLIP_TC_ENABLE, self.slip_tc_enable)
            .with_set(
                TrailConfigFlags::AUTO_CALIBRATE_KA_ENABLE,
                self.auto_calibrate_ka_enable,
            )
    }

    /// Return the explicit wheel radius override when configured, or `None` when set to `0.0` (auto).
    #[must_use]
    pub const fn wheel_radius_override(&self) -> Option<WheelRadius> {
        WheelRadius::try_new(self.wheel_radius_m)
    }

    /// Return the explicit torque constant override (`0.05..=5.0 N*m/A`), or `None` when auto (`0.0`).
    #[must_use]
    pub const fn torque_constant_override(&self) -> Option<TorqueConstant> {
        TorqueConstant::try_new(self.torque_constant_nm_per_a)
    }

    const fn f32_fields(self) -> [f32; 42] {
        [
            self.wheel_radius_m,
            self.mass_kg,
            self.torque_constant_nm_per_a,
            self.rolling_resistance_accel_m_s2,
            self.aero_drag_coeff_n_per_mps2,
            self.observer_tau_s,
            self.load_gain_up_deg_per_m_s2,
            self.load_velocity_damping_deg_per_m_s,
            self.load_deadband_m_s2,
            self.theta_load_max_up_deg,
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
            self.aided_ahrs_strength,
            self.slip_tc_threshold_m_s2,
            self.slip_tc_derate_max,
            self.load_gain_down_deg_per_m_s2,
            self.load_bump_gain_deg_per_m_s2,
            self.theta_load_max_down_deg,
            self.theta_load_reversal_boost,
            self.load_speed_boost,
            self.load_steep_ramp,
        ]
    }

    /// Validate physical bounds on every parameter.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError::OutOfRangeParameter`] on any non-finite or out-of-range value.
    pub fn validate(&self) -> Result<(), TrailConfigError> {
        Self::validate_floats(&self.f32_fields())
    }

    fn validate_floats(floats: &[f32; 42]) -> Result<(), TrailConfigError> {
        use TrailConfigField as F;

        let &[wheel_radius_m, mass_kg, torque_constant_nm_per_a, ..] = floats;
        if wheel_radius_m.to_bits() != 0.0_f32.to_bits()
            && WheelRadius::try_new(wheel_radius_m).is_none()
        {
            return Err(TrailConfigError::OutOfRangeParameter(F::WheelRadiusM));
        }
        check_range(F::MassKg, mass_kg, 20.0, 250.0)?;
        if torque_constant_nm_per_a.to_bits() != 0.0_f32.to_bits()
            && TorqueConstant::try_new(torque_constant_nm_per_a).is_none()
        {
            return Err(TrailConfigError::OutOfRangeParameter(
                F::TorqueConstantNmPerA,
            ));
        }
        if let Some((_, rest)) = floats.split_first_chunk::<3>()
            && let Some((pre_ff, post_ff)) = rest.split_first_chunk::<12>()
        {
            check_bound_slice(pre_ff, &PRE_FF_FIELDS, &PRE_FF_RANGES)?;
            if floats[13] + floats[14] >= 0.6 {
                return Err(TrailConfigError::OutOfRangeParameter(
                    F::CombinedFeedforwardGain,
                ));
            }
            check_bound_slice(post_ff, &POST_FF_FIELDS, &POST_FF_RANGES)?;
        }
        Ok(())
    }

    /// Encode this configuration into `out` (must be at least `Self::BYTES` bytes).
    ///
    /// Returns `Some(Self::BYTES)` on success or `None` if `out` is too short.
    #[must_use]
    pub fn encode_into(&self, out: &mut [u8]) -> Option<usize> {
        let (image, _) = out.split_at_mut_checked(Self::BYTES)?;
        let (body, crc_slot) = image.split_at_mut_checked(Self::BYTES - 4)?;

        let mut writer = LeWriter::new(body);
        writer.write_u32(Self::MAGIC).ok()?;
        writer.write_u16(Self::VERSION).ok()?;
        writer.write_u8(self.mode.id()).ok()?;
        writer.write_u8(self.flags().bits()).ok()?;
        writer.write_u32(self.calibration_id).ok()?;
        for value in self.f32_fields() {
            writer.write_f32(value).ok()?;
        }
        if !writer.is_empty() {
            return None;
        }

        let crc = crc32_ieee(body);
        let mut crc_writer = LeWriter::new(crc_slot);
        crc_writer.write_u32(crc).ok()?;
        Some(Self::BYTES)
    }

    /// Encode this configuration into its fixed 184-byte little-endian EEPROM/wire image.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::BYTES] {
        let mut out = [0_u8; Self::BYTES];
        let _ = self.encode_into(&mut out);
        out
    }

    /// Return the IEEE CRC-32 of [`Self::encode`].
    #[must_use]
    pub fn crc32(&self) -> ConfigCrc32 {
        let encoded = self.encode();
        ConfigCrc32::from_raw(
            encoded
                .last_chunk::<4>()
                .copied()
                .map_or(0, u32::from_le_bytes),
        )
    }

    /// Return `true` when both configs serialize to identical wire bytes (including `-0.0` vs `+0.0`).
    #[must_use]
    pub fn wire_eq(&self, other: &Self) -> bool {
        self.mode == other.mode
            && self.flags().bits() == other.flags().bits()
            && self.calibration_id == other.calibration_id
            && self
                .f32_fields()
                .iter()
                .zip(other.f32_fields())
                .all(|(lhs, rhs)| lhs.to_bits() == rhs.to_bits())
    }

    /// Decode and validate a 184-byte v3 Trail Feel wire image.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] when length, magic, version, CRC, mode, flags, or field bounds fail.
    pub fn decode(bytes: &[u8]) -> Result<Self, TrailConfigError> {
        Self::decode_inner(bytes, false)
    }

    /// Split a `SetTrailConfig` payload (`184` or `185` bytes) into image bytes and [`TrailConfigWriteMode`].
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] when payload length or write-mode byte is invalid.
    pub fn split_set_payload(
        payload: &[u8],
    ) -> Result<(&[u8], TrailConfigWriteMode), TrailConfigError> {
        match payload.len() {
            Self::BYTES => Ok((payload, TrailConfigWriteMode::ApplyAndDeferPersist)),
            Self::SET_WITH_MODE_PAYLOAD_BYTES => {
                let Some((mode_byte, config_bytes)) = payload.split_last() else {
                    return Err(TrailConfigError::InvalidLength {
                        actual: payload.len(),
                    });
                };
                let write_mode = TrailConfigWriteMode::from_wire_id(*mode_byte)
                    .ok_or(TrailConfigError::InvalidWriteMode(*mode_byte))?;
                Ok((config_bytes, write_mode))
            }
            actual => Err(TrailConfigError::InvalidLength { actual }),
        }
    }

    /// Decode a `SetTrailConfig` payload (`184` legacy bytes or `185` bytes with write mode).
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] when length, write mode, header, CRC, or fields are invalid.
    pub fn decode_set_payload(
        payload: &[u8],
    ) -> Result<(Self, TrailConfigWriteMode), TrailConfigError> {
        let (config_bytes, write_mode) = Self::split_set_payload(payload)?;
        Ok((Self::decode(config_bytes)?, write_mode))
    }

    /// Decode and migrate a persisted 184-byte v3 Trail Feel EEPROM image.
    ///
    /// Clears the retired shadow bit (`0x01`) while preserving all active `TrailFeel` settings,
    /// and migrates legacy `Disabled` (`0`) / `ObserverOnly` (`1`) images to `TrailFeel` with
    /// neutral zeroed terrain gains instead of failing closed.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] when length, magic, version, CRC, unknown flags, or field bounds fail.
    pub fn decode_persisted(bytes: &[u8]) -> Result<Self, TrailConfigError> {
        Self::decode_inner(bytes, true)
    }

    fn decode_inner(bytes: &[u8], migrate_legacy_v3: bool) -> Result<Self, TrailConfigError> {
        const LEGACY_MODE_DISABLED: u8 = 0;
        const LEGACY_MODE_OBSERVER_ONLY: u8 = 1;
        const LEGACY_SHADOW_EVAL_BIT: u8 = 1 << 0;

        let image: &[u8; Self::BYTES] =
            bytes
                .try_into()
                .map_err(|_| TrailConfigError::InvalidLength {
                    actual: bytes.len(),
                })?;
        let length_err = |_| TrailConfigError::InvalidLength {
            actual: bytes.len(),
        };

        let mut reader = LeReader::new(image);
        let magic = reader.read_u32().map_err(length_err)?;
        if magic != Self::MAGIC {
            return Err(TrailConfigError::InvalidMagic(magic));
        }

        let Some((body, crc_bytes)) = image.split_last_chunk::<4>() else {
            return Err(TrailConfigError::InvalidLength {
                actual: bytes.len(),
            });
        };
        let expected_crc = crc32_ieee(body);
        let actual_crc = u32::from_le_bytes(*crc_bytes);
        if expected_crc != actual_crc {
            return Err(TrailConfigError::CrcMismatch {
                expected: expected_crc,
                actual: actual_crc,
            });
        }

        let version = reader.read_u16().map_err(length_err)?;
        if version != Self::VERSION {
            return Err(TrailConfigError::UnsupportedVersion(version));
        }

        let mode_byte = reader.read_u8().map_err(length_err)?;
        let raw_flags = reader.read_u8().map_err(length_err)?;
        let calibration_id = reader.read_u32().map_err(length_err)?;
        let mut floats = [0.0_f32; 42];
        for slot in &mut floats {
            *slot = reader.read_f32().map_err(length_err)?;
        }
        Self::validate_floats(&floats)?;

        if !migrate_legacy_v3 {
            let mode = TrailMode::from_wire_id(mode_byte)
                .ok_or(TrailConfigError::InvalidMode(mode_byte))?;
            let flags = TrailConfigFlags::try_from(raw_flags)?;
            return Ok(Self::from_f32_fields(mode, flags, calibration_id, floats));
        }

        let flags = TrailConfigFlags::try_from(raw_flags & !LEGACY_SHADOW_EVAL_BIT)?;
        if mode_byte == LEGACY_MODE_DISABLED || mode_byte == LEGACY_MODE_OBSERVER_ONLY {
            let decoded =
                Self::from_f32_fields(TrailMode::TrailFeel, flags, calibration_id, floats);
            return Ok(Self {
                mode: TrailMode::TrailFeel,
                gains_enable: false,
                aided_ahrs_enable: false,
                slip_tc_enable: false,
                auto_calibrate_ka_enable: false,
                load_gain_up_deg_per_m_s2: Self::FAIL_CLOSED.load_gain_up_deg_per_m_s2,
                load_velocity_damping_deg_per_m_s: Self::FAIL_CLOSED
                    .load_velocity_damping_deg_per_m_s,
                theta_load_max_up_deg: Self::FAIL_CLOSED.theta_load_max_up_deg,
                ff_load_gain: Self::FAIL_CLOSED.ff_load_gain,
                ff_hit_gain: Self::FAIL_CLOSED.ff_hit_gain,
                theta_brake_max_deg: Self::FAIL_CLOSED.theta_brake_max_deg,
                turn_k_deg_per_g: Self::FAIL_CLOSED.turn_k_deg_per_g,
                load_gain_down_deg_per_m_s2: Self::FAIL_CLOSED.load_gain_down_deg_per_m_s2,
                load_bump_gain_deg_per_m_s2: Self::FAIL_CLOSED.load_bump_gain_deg_per_m_s2,
                theta_load_max_down_deg: Self::FAIL_CLOSED.theta_load_max_down_deg,
                ..decoded
            });
        }
        let mode =
            TrailMode::from_wire_id(mode_byte).ok_or(TrailConfigError::InvalidMode(mode_byte))?;
        Ok(Self::from_f32_fields(mode, flags, calibration_id, floats))
    }

    const fn from_f32_fields(
        mode: TrailMode,
        flags: TrailConfigFlags,
        calibration_id: u32,
        floats: [f32; 42],
    ) -> Self {
        let [
            wheel_radius_m,
            mass_kg,
            torque_constant_nm_per_a,
            rolling_resistance_accel_m_s2,
            aero_drag_coeff_n_per_mps2,
            observer_tau_s,
            load_gain_up_deg_per_m_s2,
            load_velocity_damping_deg_per_m_s,
            load_deadband_m_s2,
            theta_load_max_up_deg,
            theta_load_rate_deg_per_s,
            theta_load_release_rate_deg_per_s,
            min_speed_m_s,
            ff_load_gain,
            ff_hit_gain,
            ff_slew_a_per_s,
            r_pack_default_ohm,
            hv_margin_v,
            theta_brake_max_deg,
            brake_i_deadband_a,
            brake_i_ref_a,
            brake_k_descent,
            brake_descent_floor,
            turn_k_deg_per_g,
            turn_c_max_g,
            turn_atten_up,
            turn_atten_down,
            turn_ff_derate_gain,
            gain_sched_delta_p,
            gain_sched_delta_r,
            gain_sched_delta_i,
            gain_sched_tau_s,
            anti_windup_gain,
            aided_ahrs_strength,
            slip_tc_threshold_m_s2,
            slip_tc_derate_max,
            load_gain_down_deg_per_m_s2,
            load_bump_gain_deg_per_m_s2,
            theta_load_max_down_deg,
            theta_load_reversal_boost,
            load_speed_boost,
            load_steep_ramp,
        ] = floats;

        Self {
            mode,
            gains_enable: flags.contains(TrailConfigFlags::GAINS_ENABLE),
            unloaded_spinup_cap_enable: flags
                .contains(TrailConfigFlags::UNLOADED_SPINUP_CAP_ENABLE),
            airborne_iq_cap_enable: flags.contains(TrailConfigFlags::AIRBORNE_IQ_CAP_ENABLE),
            early_hv_pushback_enable: flags.contains(TrailConfigFlags::EARLY_HV_PUSHBACK_ENABLE),
            aided_ahrs_enable: flags.contains(TrailConfigFlags::AIDED_AHRS_ENABLE),
            slip_tc_enable: flags.contains(TrailConfigFlags::SLIP_TC_ENABLE),
            auto_calibrate_ka_enable: flags.contains(TrailConfigFlags::AUTO_CALIBRATE_KA_ENABLE),
            calibration_id,
            wheel_radius_m,
            mass_kg,
            torque_constant_nm_per_a,
            rolling_resistance_accel_m_s2,
            aero_drag_coeff_n_per_mps2,
            observer_tau_s,
            load_gain_up_deg_per_m_s2,
            load_velocity_damping_deg_per_m_s,
            load_deadband_m_s2,
            theta_load_max_up_deg,
            theta_load_rate_deg_per_s,
            theta_load_release_rate_deg_per_s,
            min_speed_m_s,
            ff_load_gain,
            ff_hit_gain,
            ff_slew_a_per_s,
            r_pack_default_ohm,
            hv_margin_v,
            theta_brake_max_deg,
            brake_i_deadband_a,
            brake_i_ref_a,
            brake_k_descent,
            brake_descent_floor,
            turn_k_deg_per_g,
            turn_c_max_g,
            turn_atten_up,
            turn_atten_down,
            turn_ff_derate_gain,
            gain_sched_delta_p,
            gain_sched_delta_r,
            gain_sched_delta_i,
            gain_sched_tau_s,
            anti_windup_gain,
            aided_ahrs_strength,
            slip_tc_threshold_m_s2,
            slip_tc_derate_max,
            load_gain_down_deg_per_m_s2,
            load_bump_gain_deg_per_m_s2,
            theta_load_max_down_deg,
            theta_load_reversal_boost,
            load_speed_boost,
            load_steep_ramp,
        }
    }
}

impl Default for TrailConfigV1 {
    fn default() -> Self {
        Self::DEFAULT
    }
}

const _: () = assert!(TrailConfigV1::BYTES <= TRAIL_CONFIG_MAX_BYTES);

const PRE_FF_FIELDS: [TrailConfigField; 12] = [
    TrailConfigField::RollingResistanceAccelMS2,
    TrailConfigField::AeroDragCoeffNPerMps2,
    TrailConfigField::ObserverTauS,
    TrailConfigField::LoadGainUpDegPerMS2,
    TrailConfigField::LoadVelocityDampingDegPerMS,
    TrailConfigField::LoadDeadbandMS2,
    TrailConfigField::ThetaLoadMaxUpDeg,
    TrailConfigField::ThetaLoadRateDegPerS,
    TrailConfigField::ThetaLoadReleaseRateDegPerS,
    TrailConfigField::MinSpeedMS,
    TrailConfigField::FfLoadGain,
    TrailConfigField::FfHitGain,
];

const PRE_FF_RANGES: [(f32, f32); 12] = [
    (0.0, 2.0),
    (0.0, 5.0),
    (0.01, 2.0),
    (0.0, 10.0),
    (0.0, 5.0),
    (0.0, 5.0),
    (0.0, 15.0),
    (0.1, 100.0),
    (0.1, 100.0),
    (0.0, 5.0),
    (0.0, 0.55),
    (0.0, 0.55),
];

const POST_FF_FIELDS: [TrailConfigField; 27] = [
    TrailConfigField::FfSlewAPerS,
    TrailConfigField::RPackDefaultOhm,
    TrailConfigField::HvMarginV,
    TrailConfigField::ThetaBrakeMaxDeg,
    TrailConfigField::BrakeIDeadbandA,
    TrailConfigField::BrakeIRefA,
    TrailConfigField::BrakeKDescent,
    TrailConfigField::BrakeDescentFloor,
    TrailConfigField::TurnKDegPerG,
    TrailConfigField::TurnCMaxG,
    TrailConfigField::TurnAttenUp,
    TrailConfigField::TurnAttenDown,
    TrailConfigField::TurnFfDerateGain,
    TrailConfigField::GainSchedDeltaP,
    TrailConfigField::GainSchedDeltaR,
    TrailConfigField::GainSchedDeltaI,
    TrailConfigField::GainSchedTauS,
    TrailConfigField::AntiWindupGain,
    TrailConfigField::AidedAhrsStrength,
    TrailConfigField::SlipTcThresholdMS2,
    TrailConfigField::SlipTcDerateMax,
    TrailConfigField::LoadGainDownDegPerMS2,
    TrailConfigField::LoadBumpGainDegPerMS2,
    TrailConfigField::ThetaLoadMaxDownDeg,
    TrailConfigField::ThetaLoadReversalBoost,
    TrailConfigField::LoadSpeedBoost,
    TrailConfigField::LoadSteepRamp,
];

const POST_FF_RANGES: [(f32, f32); 27] = [
    (10.0, 2000.0),
    (0.01, 2.0),
    (0.0, 10.0),
    (0.0, 5.0),
    (0.0, 20.0),
    (5.0, 150.0),
    (0.0, 5.0),
    (0.0, 1.0),
    (0.0, 15.0),
    (0.1, 2.0),
    (0.0, 1.0),
    (0.0, 1.0),
    (0.0, 1.5),
    (0.0, 0.5),
    (0.0, 0.5),
    (0.0, 0.5),
    (0.02, 2.0),
    (0.0, 30.0),
    (0.0, 1.0),
    (0.3, 4.0),
    (0.0, 0.8),
    (0.0, 10.0),
    (0.0, 6.0),
    (0.0, 15.0),
    (1.0, 4.0),
    (-0.5, 1.0),
    (0.0, 1.0),
];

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

fn check_bound_slice(
    values: &[f32],
    fields: &[TrailConfigField],
    ranges: &[(f32, f32)],
) -> Result<(), TrailConfigError> {
    for ((&value, &field), &(min, max)) in values.iter().zip(fields.iter()).zip(ranges.iter()) {
        check_range(field, value, min, max)?;
    }
    Ok(())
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

/// Encode a `SetTrailConfig` custom-app-data packet `[101, 45, ...image]` into `out`.
#[must_use]
pub fn encode_set_trail_config_request_into(
    config: &TrailConfigV1,
    out: &mut [u8],
) -> Option<usize> {
    let (header, body) = out.split_at_mut_checked(2)?;
    let mut writer = LeWriter::new(header);
    writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
    writer.write_u8(SET_TRAIL_CONFIG_COMMAND).ok()?;
    config
        .encode_into(body)
        .map(|written| written.saturating_add(2))
}

/// Build a `SetTrailConfig` custom-app-data packet `[101, 45, ...image]`.
#[must_use]
pub fn encode_set_trail_config_request(
    config: &TrailConfigV1,
) -> [u8; TrailConfigV1::SET_REQUEST_BYTES] {
    let mut out = [0_u8; TrailConfigV1::SET_REQUEST_BYTES];
    let _ = encode_set_trail_config_request_into(config, &mut out);
    out
}

/// Encode an extended `SetTrailConfig` packet `[101, 45, ...image, write_mode]` into `out`.
#[must_use]
pub fn encode_set_trail_config_with_mode_request_into(
    config: &TrailConfigV1,
    write_mode: TrailConfigWriteMode,
    out: &mut [u8],
) -> Option<usize> {
    let written = encode_set_trail_config_request_into(config, out)?;
    let slot = out.get_mut(written)?;
    *slot = write_mode.id();
    Some(written.saturating_add(1))
}

/// Build an extended `SetTrailConfig` packet `[101, 45, ...image, write_mode]`.
#[must_use]
pub fn encode_set_trail_config_with_mode_request(
    config: &TrailConfigV1,
    write_mode: TrailConfigWriteMode,
) -> [u8; TrailConfigV1::SET_WITH_MODE_REQUEST_BYTES] {
    let mut out = [0_u8; TrailConfigV1::SET_WITH_MODE_REQUEST_BYTES];
    let _ = encode_set_trail_config_with_mode_request_into(config, write_mode, &mut out);
    out
}

/// Encode a `GetTrailConfig` response into `out` (`GET_RESPONSE_BYTES`), returning written bytes.
#[must_use]
pub fn encode_get_trail_config_response_into(
    config: &TrailConfigV1,
    out: &mut [u8],
) -> Option<usize> {
    let (header, body) = out.split_at_mut_checked(2)?;
    let mut writer = LeWriter::new(header);
    writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
    writer.write_u8(GET_TRAIL_CONFIG_COMMAND).ok()?;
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
    let payload = parse_fixed_app_data_request::<{ TrailConfigV1::BYTES }>(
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
    let (header, body) = out.split_at_mut_checked(3)?;
    let mut writer = LeWriter::new(header);
    writer.write_u8(FLOAT_OUT_BOY_PACKAGE_ID).ok()?;
    writer.write_u8(SET_TRAIL_CONFIG_COMMAND).ok()?;
    writer.write_u8(status.id()).ok()?;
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
    let payload = parse_fixed_app_data_request::<{ 1 + TrailConfigV1::BYTES }>(
        response,
        FLOAT_OUT_BOY_PACKAGE_ID,
        SET_TRAIL_CONFIG_COMMAND,
    )
    .map_err(TrailConfigError::Frame)?;
    let [status_byte, config_bytes @ ..] = payload;
    let status = TrailConfigAckStatus::from_wire_id(*status_byte)
        .ok_or(TrailConfigError::InvalidAckStatus(*status_byte))?;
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
            gains_enable: true,
            unloaded_spinup_cap_enable: true,
            airborne_iq_cap_enable: true,
            early_hv_pushback_enable: true,
            calibration_id: 42,
            wheel_radius_m: 0.135,
            mass_kg: 92.5,
            torque_constant_nm_per_a: 0.42,
            rolling_resistance_accel_m_s2: 0.22,
            aero_drag_coeff_n_per_mps2: 0.15,
            observer_tau_s: 0.14,
            load_gain_up_deg_per_m_s2: 1.1,
            load_velocity_damping_deg_per_m_s: 0.25,
            load_deadband_m_s2: 0.3,
            theta_load_max_up_deg: 4.5,
            theta_load_rate_deg_per_s: 15.0,
            theta_load_release_rate_deg_per_s: 20.0,
            min_speed_m_s: 0.6,
            load_gain_down_deg_per_m_s2: 0.65,
            load_bump_gain_deg_per_m_s2: 0.55,
            theta_load_max_down_deg: 3.2,
            theta_load_reversal_boost: 1.75,
            load_speed_boost: 0.25,
            load_steep_ramp: 0.3,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            cfg.flags(),
            TrailConfigFlags::GAINS_ENABLE
                | TrailConfigFlags::UNLOADED_SPINUP_CAP_ENABLE
                | TrailConfigFlags::AIRBORNE_IQ_CAP_ENABLE
                | TrailConfigFlags::EARLY_HV_PUSHBACK_ENABLE
        );
        let encoded = cfg.encode();
        assert_eq!(TrailConfigV1::decode(&encoded), Ok(cfg));
    }

    #[test]
    fn trail_config_flags_cover_all_seven_active_bits_and_v3_rejects_other_versions() {
        assert_eq!(
            TrailConfigFlags::try_from(0xFE),
            Ok(TrailConfigFlags::GAINS_ENABLE
                | TrailConfigFlags::UNLOADED_SPINUP_CAP_ENABLE
                | TrailConfigFlags::AIRBORNE_IQ_CAP_ENABLE
                | TrailConfigFlags::EARLY_HV_PUSHBACK_ENABLE
                | TrailConfigFlags::AIDED_AHRS_ENABLE
                | TrailConfigFlags::SLIP_TC_ENABLE
                | TrailConfigFlags::AUTO_CALIBRATE_KA_ENABLE)
        );
        assert_eq!(
            TrailConfigFlags::try_from(0x01),
            Err(TrailConfigError::InvalidFlags(0x01))
        );

        let mut old_ver = TrailConfigV1::DEFAULT.encode();
        old_ver[4..6].copy_from_slice(&2_u16.to_le_bytes());
        let crc = crc32_ieee(&old_ver[..TrailConfigV1::BYTES - 4]);
        old_ver[TrailConfigV1::BYTES - 4..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(
            TrailConfigV1::decode(&old_ver),
            Err(TrailConfigError::UnsupportedVersion(2))
        );
    }

    #[test]
    fn wheel_radius_m_defaults_to_auto_and_validates_zero_or_in_range_overrides() {
        assert_eq!(TrailConfigV1::VERSION, 3);
        assert_eq!(TrailConfigV1::BYTES, 184);
        assert_eq!(
            TrailConfigV1::DEFAULT.wheel_radius_m.to_bits(),
            0.0_f32.to_bits()
        );
        assert!(TrailConfigV1::DEFAULT.validate().is_ok());
        assert_eq!(
            TrailConfigV1::decode(&TrailConfigV1::DEFAULT.encode()),
            Ok(TrailConfigV1::DEFAULT)
        );

        for valid_radius in [0.0_f32, 0.05, 0.133, 0.50] {
            let cfg = TrailConfigV1 {
                wheel_radius_m: valid_radius,
                ..TrailConfigV1::DEFAULT
            };
            assert!(
                cfg.validate().is_ok(),
                "expected valid radius {valid_radius}"
            );
            assert_eq!(TrailConfigV1::decode(&cfg.encode()), Ok(cfg));
        }

        for invalid_radius in [-0.0_f32, -0.1, -1.0e-5, 0.04, 0.51, f32::NAN, f32::INFINITY] {
            let cfg = TrailConfigV1 {
                wheel_radius_m: invalid_radius,
                ..TrailConfigV1::DEFAULT
            };
            assert_eq!(
                cfg.validate(),
                Err(TrailConfigError::OutOfRangeParameter(
                    TrailConfigField::WheelRadiusM
                )),
                "expected rejection for radius {invalid_radius:?}"
            );
        }
        assert_eq!(
            TrailConfigV1 {
                torque_constant_nm_per_a: -0.0,
                ..TrailConfigV1::DEFAULT
            }
            .validate(),
            Err(TrailConfigError::OutOfRangeParameter(
                TrailConfigField::TorqueConstantNmPerA
            ))
        );
    }

    #[test]
    fn guard_flags_encode_expected_bits_and_reject_reserved_bits() {
        for (idx, cfg) in [
            TrailConfigV1 {
                unloaded_spinup_cap_enable: true,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigV1 {
                airborne_iq_cap_enable: true,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigV1 {
                early_hv_pushback_enable: true,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigV1 {
                aided_ahrs_enable: true,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigV1 {
                slip_tc_enable: true,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigV1 {
                auto_calibrate_ka_enable: true,
                ..TrailConfigV1::DEFAULT
            },
        ]
        .into_iter()
        .enumerate()
        {
            let encoded = cfg.encode();
            assert_eq!(
                encoded[7],
                (1_u8 << (idx + 2)) | TrailConfigFlags::GAINS_ENABLE.bits()
            );
            assert_eq!(TrailConfigV1::decode(&encoded), Ok(cfg));
        }

        assert_eq!(
            TrailConfigV1::DEFAULT.encode()[7],
            TrailConfigFlags::GAINS_ENABLE.bits()
        );
    }

    #[test]
    fn shaping_fields_validate_exact_bounds() {
        let valid_cases = [
            TrailConfigV1 {
                load_gain_down_deg_per_m_s2: 10.0,
                load_bump_gain_deg_per_m_s2: 6.0,
                theta_load_max_down_deg: 15.0,
                theta_load_reversal_boost: 4.0,
                load_speed_boost: -0.5,
                load_steep_ramp: 1.0,
                ..TrailConfigV1::DEFAULT
            },
            TrailConfigV1 {
                load_speed_boost: 1.0,
                ..TrailConfigV1::DEFAULT
            },
        ];
        for cfg in valid_cases {
            assert!(cfg.validate().is_ok());
            assert_eq!(TrailConfigV1::decode(&cfg.encode()), Ok(cfg));
        }

        let invalid_cases = [
            (
                TrailConfigV1 {
                    load_gain_down_deg_per_m_s2: -0.1,
                    ..TrailConfigV1::DEFAULT
                },
                TrailConfigField::LoadGainDownDegPerMS2,
            ),
            (
                TrailConfigV1 {
                    load_bump_gain_deg_per_m_s2: 6.1,
                    ..TrailConfigV1::DEFAULT
                },
                TrailConfigField::LoadBumpGainDegPerMS2,
            ),
            (
                TrailConfigV1 {
                    theta_load_max_down_deg: 15.1,
                    ..TrailConfigV1::DEFAULT
                },
                TrailConfigField::ThetaLoadMaxDownDeg,
            ),
            (
                TrailConfigV1 {
                    theta_load_reversal_boost: 0.99,
                    ..TrailConfigV1::DEFAULT
                },
                TrailConfigField::ThetaLoadReversalBoost,
            ),
            (
                TrailConfigV1 {
                    load_speed_boost: -0.51,
                    ..TrailConfigV1::DEFAULT
                },
                TrailConfigField::LoadSpeedBoost,
            ),
            (
                TrailConfigV1 {
                    load_steep_ramp: 1.01,
                    ..TrailConfigV1::DEFAULT
                },
                TrailConfigField::LoadSteepRamp,
            ),
        ];
        for (cfg, field) in invalid_cases {
            assert_eq!(
                cfg.validate(),
                Err(TrailConfigError::OutOfRangeParameter(field))
            );
        }
    }

    #[test]
    fn torque_constant_newtype_enforces_valid_bounds() {
        assert!(TorqueConstant::try_new(0.0).is_none());
        assert!(TorqueConstant::try_new(-0.0).is_none());
        assert!(TorqueConstant::try_new(0.049).is_none());
        assert!(TorqueConstant::try_new(5.01).is_none());
        assert!(TorqueConstant::try_new(f32::NAN).is_none());
        assert!(TorqueConstant::try_new(f32::INFINITY).is_none());

        let low = TorqueConstant::try_new(TorqueConstant::MIN_NM_PER_A).expect("min K_t");
        let high = TorqueConstant::try_new(TorqueConstant::MAX_NM_PER_A).expect("max K_t");
        assert!((low.as_nm_per_a() - 0.05).abs() < 1e-6);
        assert!((high.as_nm_per_a() - 5.0).abs() < 1e-6);
        assert!((TorqueConstant::DEFAULT.as_nm_per_a() - 0.6075).abs() < 1e-6);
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
            load_gain_up_deg_per_m_s2: f32::NAN,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            invalid_nan.validate(),
            Err(TrailConfigError::OutOfRangeParameter(
                TrailConfigField::LoadGainUpDegPerMS2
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
    }

    #[test]
    fn request_and_response_frames_round_trip() {
        assert_eq!(encode_get_trail_config_request(), [101, 44]);
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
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
                FixedAppDataRequestError::PackageId { value: 99 }
            ))
        );
        get_resp[0] = FLOAT_OUT_BOY_PACKAGE_ID;
        get_resp[1] = 12;
        assert_eq!(
            decode_get_trail_config_response(&get_resp),
            Err(TrailConfigError::Frame(FixedAppDataRequestError::Command {
                value: 12
            }))
        );

        let set_resp =
            encode_set_trail_config_response(TrailConfigAckStatus::AppliedAndPersisted, &cfg);
        assert_eq!(
            decode_set_trail_config_response(&set_resp),
            Ok((TrailConfigAckStatus::AppliedAndPersisted, cfg))
        );
    }

    #[test]
    fn decode_persisted_migrates_legacy_shadow_flag_and_retired_modes_without_failing_closed() {
        let base = TrailConfigV1 {
            unloaded_spinup_cap_enable: true,
            mass_kg: 92.5,
            calibration_id: 42,
            ..TrailConfigV1::DEFAULT
        };

        let mut with_shadow = base.encode();
        with_shadow[7] |= 0x01;
        let crc = crc32_ieee(&with_shadow[..TrailConfigV1::BYTES - 4]);
        with_shadow[TrailConfigV1::BYTES - 4..].copy_from_slice(&crc.to_le_bytes());

        assert_eq!(
            TrailConfigV1::decode(&with_shadow),
            Err(TrailConfigError::InvalidFlags(base.flags().bits() | 0x01))
        );
        assert_eq!(TrailConfigV1::decode_persisted(&with_shadow), Ok(base));

        for legacy_mode in [0_u8, 1_u8] {
            let mut legacy = base.encode();
            legacy[6] = legacy_mode;
            legacy[7] |= 0x01;
            let crc = crc32_ieee(&legacy[..TrailConfigV1::BYTES - 4]);
            legacy[TrailConfigV1::BYTES - 4..].copy_from_slice(&crc.to_le_bytes());

            assert_eq!(
                TrailConfigV1::decode(&legacy),
                Err(TrailConfigError::InvalidMode(legacy_mode))
            );
            let migrated =
                TrailConfigV1::decode_persisted(&legacy).expect("legacy v3 EEPROM migrates");
            assert_eq!(migrated.mode, TrailMode::TrailFeel);
            assert!(!migrated.gains_enable);
            assert_eq!(
                migrated.load_gain_up_deg_per_m_s2.to_bits(),
                0.0_f32.to_bits()
            );
            assert_eq!(migrated.mass_kg.to_bits(), 92.5_f32.to_bits());
            assert_eq!(migrated.calibration_id, 42);
            assert!(migrated.unloaded_spinup_cap_enable);
        }
    }

    #[test]
    fn decode_set_payload_supports_legacy_and_explicit_write_modes() {
        let cfg = TrailConfigV1::DEFAULT;
        assert_eq!(
            TrailConfigV1::decode_set_payload(&cfg.encode()),
            Ok((cfg, TrailConfigWriteMode::ApplyAndDeferPersist))
        );

        let ram_pkt = encode_set_trail_config_with_mode_request(
            &cfg,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        );
        assert_eq!(ram_pkt.len(), TrailConfigV1::SET_WITH_MODE_REQUEST_BYTES);
        assert_eq!(
            TrailConfigV1::decode_set_payload(&ram_pkt[2..]),
            Ok((cfg, TrailConfigWriteMode::ApplyInMemoryOnly))
        );

        let save_pkt =
            encode_set_trail_config_with_mode_request(&cfg, TrailConfigWriteMode::SaveWhenParked);
        assert_eq!(
            TrailConfigV1::decode_set_payload(&save_pkt[2..]),
            Ok((cfg, TrailConfigWriteMode::SaveWhenParked))
        );

        let defer_pkt = encode_set_trail_config_with_mode_request(
            &cfg,
            TrailConfigWriteMode::ApplyAndDeferPersist,
        );
        assert_eq!(
            TrailConfigV1::decode_set_payload(&defer_pkt[2..]),
            Ok((cfg, TrailConfigWriteMode::ApplyAndDeferPersist))
        );

        let mut bad_mode = save_pkt;
        bad_mode[TrailConfigV1::SET_WITH_MODE_REQUEST_BYTES - 1] = 3;
        assert_eq!(
            TrailConfigV1::decode_set_payload(&bad_mode[2..]),
            Err(TrailConfigError::InvalidWriteMode(3))
        );
    }
}
