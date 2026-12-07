//! Shared `no_std` wire and EEPROM serialization for Trail Feel configuration.

use vesc_protocol::app_data::{FixedAppDataRequestError, parse_fixed_app_data_request};
use vesc_protocol::buffer::{LeReader, LeWriter};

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

vesc_protocol::wire_enum! {
    /// Trail Feel operating mode.
    #[derive(Default)]
    pub enum TrailMode {
        /// Fail-closed default: observer, setpoint, and shadow remain inactive.
        #[default]
        Disabled = 0,
        /// Run the longitudinal load observer and telemetry without setpoint offset.
        ObserverOnly = 1,
        /// Compute active longitudinal load compensation (bounded Phase 1 path).
        TrailFeel = 2,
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
    /// Enable shadow-branch evaluation for offline active-vs-shadow comparison.
    const SHADOW_EVAL = 1 << 0;
    /// Enable smooth gain scheduling and feedback-only anti-windup in `TrailFeel`.
    const GAINS_ENABLE = 1 << 1;
}

impl TrailConfigFlags {
    /// Build a [`TrailConfigFlags`] bitfield from boolean feature flags.
    #[must_use]
    pub const fn from_config(shadow_eval: bool, gains_enable: bool) -> Self {
        Self::EMPTY
            .with_set(Self::SHADOW_EVAL, shadow_eval)
            .with_set(Self::GAINS_ENABLE, gains_enable)
    }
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

    /// Return the typed [`TrailConfigFlags`] wire bitfield for this configuration.
    #[must_use]
    pub const fn flags(&self) -> TrailConfigFlags {
        TrailConfigFlags::from_config(self.shadow_eval, self.gains_enable)
    }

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
        let (image, _) = out.split_at_mut_checked(Self::BYTES)?;
        let (body, crc_slot) = image.split_at_mut_checked(Self::BYTES - 4)?;

        let mut writer = LeWriter::new(body);
        writer.write_u32(Self::MAGIC).ok()?;
        writer.write_u16(Self::VERSION).ok()?;
        writer.write_u8(self.mode.id()).ok()?;
        writer.write_u8(self.flags().bits()).ok()?;
        writer.write_u32(self.calibration_id).ok()?;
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

    /// Encode this configuration into its fixed 148-byte little-endian EEPROM/wire image.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::BYTES] {
        let mut out = [0_u8; Self::BYTES];
        let _ = self.encode_into(&mut out);
        out
    }

    /// Return the IEEE CRC-32 of [`Self::encode`].
    #[must_use]
    pub fn crc32(&self) -> u32 {
        let encoded = self.encode();
        encoded
            .last_chunk::<4>()
            .copied()
            .map_or(0, u32::from_le_bytes)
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
        let mode =
            TrailMode::from_wire_id(mode_byte).ok_or(TrailConfigError::InvalidMode(mode_byte))?;
        let flags = TrailConfigFlags::try_from(reader.read_u8().map_err(length_err)?)?;

        let config = Self {
            mode,
            shadow_eval: flags.contains(TrailConfigFlags::SHADOW_EVAL),
            gains_enable: flags.contains(TrailConfigFlags::GAINS_ENABLE),
            calibration_id: reader.read_u32().map_err(length_err)?,
            wheel_radius_m: reader.read_f32().map_err(length_err)?,
            mass_kg: reader.read_f32().map_err(length_err)?,
            torque_constant_nm_per_a: reader.read_f32().map_err(length_err)?,
            rolling_resistance_accel_m_s2: reader.read_f32().map_err(length_err)?,
            aero_drag_coeff_n_per_mps2: reader.read_f32().map_err(length_err)?,
            observer_tau_s: reader.read_f32().map_err(length_err)?,
            load_gain_deg_per_m_s2: reader.read_f32().map_err(length_err)?,
            load_velocity_damping_deg_per_m_s: reader.read_f32().map_err(length_err)?,
            load_deadband_m_s2: reader.read_f32().map_err(length_err)?,
            theta_load_max_deg: reader.read_f32().map_err(length_err)?,
            theta_load_rate_deg_per_s: reader.read_f32().map_err(length_err)?,
            theta_load_release_rate_deg_per_s: reader.read_f32().map_err(length_err)?,
            min_speed_m_s: reader.read_f32().map_err(length_err)?,
            ff_load_gain: reader.read_f32().map_err(length_err)?,
            ff_hit_gain: reader.read_f32().map_err(length_err)?,
            ff_slew_a_per_s: reader.read_f32().map_err(length_err)?,
            r_pack_default_ohm: reader.read_f32().map_err(length_err)?,
            hv_margin_v: reader.read_f32().map_err(length_err)?,
            theta_brake_max_deg: reader.read_f32().map_err(length_err)?,
            brake_i_deadband_a: reader.read_f32().map_err(length_err)?,
            brake_i_ref_a: reader.read_f32().map_err(length_err)?,
            brake_k_descent: reader.read_f32().map_err(length_err)?,
            brake_descent_floor: reader.read_f32().map_err(length_err)?,
            turn_k_deg_per_g: reader.read_f32().map_err(length_err)?,
            turn_c_max_g: reader.read_f32().map_err(length_err)?,
            turn_atten_up: reader.read_f32().map_err(length_err)?,
            turn_atten_down: reader.read_f32().map_err(length_err)?,
            turn_ff_derate_gain: reader.read_f32().map_err(length_err)?,
            gain_sched_delta_p: reader.read_f32().map_err(length_err)?,
            gain_sched_delta_r: reader.read_f32().map_err(length_err)?,
            gain_sched_delta_i: reader.read_f32().map_err(length_err)?,
            gain_sched_tau_s: reader.read_f32().map_err(length_err)?,
            anti_windup_gain: reader.read_f32().map_err(length_err)?,
        };
        let _crc = reader.read_u32().map_err(length_err)?;
        config.validate()?;
        Ok(config)
    }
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
            shadow_eval: true,
            gains_enable: true,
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
        assert_eq!(
            cfg.flags(),
            TrailConfigFlags::SHADOW_EVAL | TrailConfigFlags::GAINS_ENABLE
        );
        let encoded = cfg.encode();
        assert_eq!(TrailConfigV1::decode(&encoded), Ok(cfg));
    }

    #[test]
    fn trail_config_flags_reject_reserved_bits() {
        assert_eq!(
            TrailConfigFlags::try_from(0x03),
            Ok(TrailConfigFlags::SHADOW_EVAL | TrailConfigFlags::GAINS_ENABLE)
        );
        assert_eq!(
            TrailConfigFlags::try_from(0x04),
            Err(TrailConfigError::InvalidFlags(0x04))
        );

        let mut encoded = TrailConfigV1::DEFAULT.encode();
        encoded[7] = 0x80;
        let (body, crc_slot) = encoded.split_at_mut(TrailConfigV1::BYTES - 4);
        let crc = crc32_ieee(body).to_le_bytes();
        crc_slot.copy_from_slice(&crc);
        assert_eq!(
            TrailConfigV1::decode(&encoded),
            Err(TrailConfigError::InvalidFlags(0x80))
        );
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
}
