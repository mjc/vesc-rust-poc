//! Shared `no_std` wire codecs for Trail Feel session info and interval-latched telemetry.

use crate::trail::{
    FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND, TRAIL_TELEMETRY_COMMAND,
    TrailConfigError, TrailConfigV1, TrailMode, crc32_ieee, read_array, read_f32_le, write_bytes,
};

/// Active schema version for [`TrailSessionInfoV1`] and [`TrailTelemetryV1`].
pub const TRAIL_TELEMETRY_SCHEMA_VERSION: u16 = 1;

/// `gate_mask` bit 0: configured `TrailMode` is `ObserverOnly` or `TrailFeel`.
pub const TRAIL_GATE_MODE_ENABLED: u32 = 1 << 0;
/// `gate_mask` bit 1: `run_state` is `Running`.
pub const TRAIL_GATE_RUNNING: u32 = 1 << 1;
/// `gate_mask` bit 2: ride mode is `Normal` or `HandTest`.
pub const TRAIL_GATE_MODE_ELIGIBLE: u32 = 1 << 2;
/// `gate_mask` bit 3: board orientation is `Upright`.
pub const TRAIL_GATE_UPRIGHT: u32 = 1 << 3;
/// `gate_mask` bit 4: `ReverseStop` is inactive.
pub const TRAIL_GATE_NOT_REVERSE_STOP: u32 = 1 << 4;
/// `gate_mask` bit 5: observer is primed and emitting valid `a_load`.
pub const TRAIL_GATE_OBSERVER_VALID: u32 = 1 << 5;
/// `gate_mask` bit 6: `shadow_eval` enabled in config.
pub const TRAIL_GATE_SHADOW_ENABLED: u32 = 1 << 6;
/// `gate_mask` bit 7: active `TrailFeel` compensation loop permitted.
pub const TRAIL_GATE_TRAIL_FEEL_ACTIVE: u32 = 1 << 7;
/// `gate_mask` bit 31: fault or active protection condition observed (tests bit-31 `u32` preservation).
pub const TRAIL_GATE_PROTECTION_OR_FAULT_PRESENT: u32 = 1 << 31;

/// `limit_mask` bit 0: wheelslip detected.
pub const TRAIL_LIMIT_WHEELSLIP: u32 = 1 << 0;
/// `limit_mask` bit 1: duty pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_DUTY: u32 = 1 << 1;
/// `limit_mask` bit 2: speed pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_SPEED: u32 = 1 << 2;
/// `limit_mask` bit 3: high/low voltage pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_VOLTAGE: u32 = 1 << 3;
/// `limit_mask` bit 4: thermal pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_TEMP: u32 = 1 << 4;
/// `limit_mask` bit 5: error pushback adjustment active.
pub const TRAIL_LIMIT_PUSHBACK_ERROR: u32 = 1 << 5;
/// `limit_mask` bit 6: startup centering active.
pub const TRAIL_LIMIT_CENTERING: u32 = 1 << 6;
/// `limit_mask` bit 7: `theta_load` clamped to `theta_load_max_deg`.
pub const TRAIL_LIMIT_THETA_CLAMPED: u32 = 1 << 7;
/// `limit_mask` bit 8: `theta_load` rate limited by slew ceiling.
pub const TRAIL_LIMIT_SLEW_LIMITED: u32 = 1 << 8;
/// `limit_mask` bit 9: first tick after activation masked by protection/init guard.
pub const TRAIL_LIMIT_FIRST_TICK_MASKED: u32 = 1 << 9;
/// `limit_mask` bit 10: releasing toward zero under protective state.
pub const TRAIL_LIMIT_PROTECTION_RELEASE: u32 = 1 << 10;
/// `limit_mask` bit 31: diagnostic high-bit limit latch marker.
pub const TRAIL_LIMIT_HIGH_BIT_DIAG: u32 = 1 << 31;

/// `experiments_valid_mask` bit 0: 620 Hz IMU experiments active with finite vectors.
pub const TRAIL_EXP_IMU_VALID: u32 = 1 << 0;
/// `experiments_valid_mask` bit 1: speed and steady-accel gates pass for `curvature_grad_rate`.
pub const TRAIL_EXP_CURVATURE_VALID: u32 = 1 << 1;
/// `experiments_valid_mask` bit 2: shadow AHRS comparators are primed.
pub const TRAIL_EXP_AHRS_VALID: u32 = 1 << 2;
/// `experiments_valid_mask` bit 3: shadow aided AHRS applied kinematic subtraction on tick.
pub const TRAIL_EXP_AHRS_AIDED: u32 = 1 << 3;
/// `experiments_valid_mask` bit 4: observability-gated 3-param RLS has converged/updated.
pub const TRAIL_EXP_RLS_VALID: u32 = 1 << 4;
/// `experiments_valid_mask` bit 5: `r_pack_ohm` step estimator has a valid resistance estimate.
pub const TRAIL_EXP_RPACK_VALID: u32 = 1 << 5;
/// `experiments_valid_mask` bit 6: low-speed steady `r_s_est_ohm` estimator has a valid estimate.
pub const TRAIL_EXP_RS_VALID: u32 = 1 << 6;
/// `experiments_valid_mask` bit 31: diagnostic high-bit mask marker.
pub const TRAIL_EXP_HIGH_BIT_DIAG: u32 = 1 << 31;

/// Session-level Trail Feel configuration summary returned by `TrailSessionInfo`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailSessionInfoV1 {
    /// Telemetry/CSV wire schema version (`1`).
    pub schema_version: u16,
    /// Active [`TrailMode`].
    pub mode: TrailMode,
    /// True when shadow-branch computation is enabled.
    pub shadow_eval: bool,
    /// Active calibration identifier.
    pub calibration_id: u32,
    /// IEEE CRC-32 of active [`TrailConfigV1::encode()`].
    pub config_crc32: u32,
    /// Configured loaded wheel radius in meters.
    pub wheel_radius_m: f32,
    /// Configured rider + board mass in kilograms.
    pub mass_kg: f32,
    /// Effective torque constant override (`0.0` means auto-derived from motor config).
    pub torque_constant_nm_per_a: f32,
    /// Observer filter time constant in seconds.
    pub observer_tau_s: f32,
    /// Longitudinal load gain `k_a` in `deg / (m/s^2)`.
    pub load_gain_deg_per_m_s2: f32,
    /// Symmetric compensation bound `theta_load_max_deg` in degrees.
    pub theta_load_max_deg: f32,
}

impl TrailSessionInfoV1 {
    /// Wire length of the full `[101, 46, ...]` `TrailSessionInfo` reply (`38` bytes).
    pub const RESPONSE_BYTES: usize = 38;

    /// Build session metadata directly from active [`TrailConfigV1`].
    #[must_use]
    pub fn from_config(config: &TrailConfigV1) -> Self {
        let encoded = config.encode();
        Self {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            mode: config.mode,
            shadow_eval: config.shadow_eval,
            calibration_id: config.calibration_id,
            config_crc32: crc32_ieee(&encoded),
            wheel_radius_m: config.wheel_radius_m,
            mass_kg: config.mass_kg,
            torque_constant_nm_per_a: config.torque_constant_nm_per_a,
            observer_tau_s: config.observer_tau_s,
            load_gain_deg_per_m_s2: config.load_gain_deg_per_m_s2,
            theta_load_max_deg: config.theta_load_max_deg,
        }
    }

    /// Encode `[101, 46, ...]` into `out`, returning bytes written (`38`).
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::RESPONSE_BYTES {
            return None;
        }
        let mut cursor = 0_usize;
        write_bytes(
            out,
            &mut cursor,
            &[FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND],
        );
        write_bytes(out, &mut cursor, &self.schema_version.to_le_bytes());
        write_bytes(
            out,
            &mut cursor,
            &[u8::from(self.mode), u8::from(self.shadow_eval)],
        );
        write_bytes(out, &mut cursor, &self.calibration_id.to_le_bytes());
        write_bytes(out, &mut cursor, &self.config_crc32.to_le_bytes());
        for value in [
            self.wheel_radius_m,
            self.mass_kg,
            self.torque_constant_nm_per_a,
            self.observer_tau_s,
            self.load_gain_deg_per_m_s2,
            self.theta_load_max_deg,
        ] {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        Some(cursor)
    }

    /// Encode the complete `[101, 46, ...]` response array.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Decode a `[101, 46, ...]` `TrailSessionInfo` response.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] when header, schema version, mode byte, or length fails.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailConfigError> {
        let raw: &[u8; Self::RESPONSE_BYTES] =
            response
                .try_into()
                .map_err(|_| TrailConfigError::InvalidLength {
                    actual: response.len(),
                })?;
        let pkg = *raw.first().ok_or(TrailConfigError::UnexpectedHeader)?;
        let cmd = *raw.get(1).ok_or(TrailConfigError::UnexpectedHeader)?;
        if pkg != FLOAT_OUT_BOY_PACKAGE_ID || cmd != TRAIL_SESSION_INFO_COMMAND {
            return Err(TrailConfigError::UnexpectedHeader);
        }
        let schema_version = u16::from_le_bytes(read_array::<2>(raw, 2)?);
        if schema_version != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailConfigError::UnsupportedVersion(schema_version));
        }
        let mode_byte = *raw
            .get(4)
            .ok_or(TrailConfigError::InvalidLength { actual: raw.len() })?;
        let shadow_byte = *raw
            .get(5)
            .ok_or(TrailConfigError::InvalidLength { actual: raw.len() })?;
        Ok(Self {
            schema_version,
            mode: TrailMode::try_from(mode_byte)?,
            shadow_eval: shadow_byte != 0,
            calibration_id: u32::from_le_bytes(read_array::<4>(raw, 6)?),
            config_crc32: u32::from_le_bytes(read_array::<4>(raw, 10)?),
            wheel_radius_m: read_f32_le(raw, 14)?,
            mass_kg: read_f32_le(raw, 18)?,
            torque_constant_nm_per_a: read_f32_le(raw, 22)?,
            observer_tau_s: read_f32_le(raw, 26)?,
            load_gain_deg_per_m_s2: read_f32_le(raw, 30)?,
            theta_load_max_deg: read_f32_le(raw, 34)?,
        })
    }
}

/// Instantaneous + interval-latched Trail Feel telemetry packet (`188` bytes total).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TrailTelemetryV1 {
    /// Telemetry schema version (`1`).
    pub schema_version: u16,
    /// Monotonic device elapsed microseconds accumulated on firmware clock.
    pub device_time_us: u64,
    /// Cumulative IMU control callback counter.
    pub imu_seq: u32,
    /// Cumulative main-thread control tick counter.
    pub main_seq: u32,
    /// Age of the latest motor sample in milliseconds when captured.
    pub motor_sample_age_ms: u16,
    /// Number of control ticks accumulated since the previous telemetry poll.
    pub interval_sample_count: u16,
    /// Active configured [`TrailMode`].
    pub mode: TrailMode,
    /// Non-zero (`1`) when observer output is primed and valid on the latest tick.
    pub observer_valid: bool,
    /// Raw packed ride-state word (`u16::from_le_bytes(ride_state.into())`).
    pub ride_state_raw: u16,
    /// Latest tick eligibility/gate `u32` bitmask.
    pub gate_mask: u32,
    /// Latest tick limiter/protection `u32` bitmask.
    pub limit_mask: u32,
    /// Bitwise OR of `gate_mask` across all ticks in the poll interval.
    pub latched_gate_mask: u32,
    /// Bitwise OR of `limit_mask` across all ticks in the poll interval.
    pub latched_limit_mask: u32,
    /// Raw uncompensated VESC wheel speed `r_raw_vesc` in m/s.
    pub v_vesc_m_s: f32,
    /// Projected board pitch-axis angular velocity `gyro_axle` in rad/s.
    pub gyro_axle_rad_s: f32,
    /// Kinematics-corrected board speed `v = v_vesc - r * gyro` in m/s.
    pub v_board_m_s: f32,
    /// Measured directional motor q-axis current in Amps.
    pub i_q_meas_a: f32,
    /// Filtered measured longitudinal acceleration `a_meas_board` in m/s^2.
    pub a_meas_board_m_s2: f32,
    /// Filtered predicted free-rolling acceleration `a_free_board` in m/s^2.
    pub a_free_board_m_s2: f32,
    /// Estimated longitudinal load acceleration `a_load` in m/s^2.
    pub a_load_m_s2: f32,
    /// Speed confidence factor `s_v` in `[0.0, 1.0]`.
    pub s_v: f32,
    /// Active applied `theta_load` offset in degrees (`0.0` in observer-only).
    pub theta_load_active_deg: f32,
    /// Shadow-branch computed `theta_load` in degrees (`0.0` when shadow disabled).
    pub theta_load_shadow_deg: f32,
    /// Active total board setpoint in degrees.
    pub setpoint_active_deg: f32,
    /// Shadow-branch total setpoint in degrees.
    pub setpoint_shadow_deg: f32,
    /// Active commanded PID current in Amps.
    pub i_cmd_active_a: f32,
    /// Shadow-branch commanded PID current in Amps.
    pub i_cmd_shadow_a: f32,
    /// Interval minimum observed `a_load` in m/s^2.
    pub a_load_min_m_s2: f32,
    /// Interval maximum observed `a_load` in m/s^2.
    pub a_load_max_m_s2: f32,
    /// Interval minimum measured `i_q_meas` in Amps.
    pub i_q_meas_min_a: f32,
    /// Interval maximum measured `i_q_meas` in Amps.
    pub i_q_meas_max_a: f32,
    /// Interval peak absolute `theta_load_active_deg` in degrees.
    pub theta_load_peak_abs_deg: f32,
    /// Bitwise OR validity/gate mask for shadow Phase-1 experiments (`TRAIL_EXP_*`).
    pub experiments_valid_mask: u32,
    /// Latest specific force magnitude `||f_b||` in `g`.
    pub accel_norm_g: f32,
    /// Interval minimum specific force magnitude in `g` (retains transient free-falls).
    pub accel_norm_min_g: f32,
    /// Latest world vertical specific force `f_z_world` in m/s^2.
    pub f_z_world_mps2: f32,
    /// Interval maximum world vertical specific force in m/s^2 (retains landing spikes).
    pub f_z_world_max_mps2: f32,
    /// Matched-filtered IMU vs wheel slip discrepancy in m/s^2.
    pub slip_imu_mps2: f32,
    /// Grade-rate / vertical curvature proxy `(f_z_world - g) / max(|v|, v_min)` in rad/s.
    pub curvature_grad_rate: f32,
    /// Kinematics-aided shadow `AxisMahony` pitch in degrees.
    pub pitch_aided_deg: f32,
    /// Kinematics-aided shadow `AxisMahony` roll in degrees.
    pub roll_aided_deg: f32,
    /// Unaided shadow `AxisMahony` pitch in degrees.
    pub pitch_unaided_deg: f32,
    /// Unaided shadow `AxisMahony` roll in degrees.
    pub roll_unaided_deg: f32,
    /// Online RLS estimated propulsion gain `k_a` in `m / (s^2 * A)`.
    pub rls_k_a_est: f32,
    /// Online RLS estimated rolling resistance deceleration in `m/s^2`.
    pub rls_a_rr_est: f32,
    /// Online RLS estimated aerodynamic factor `c_aero / m` in `1/m`.
    pub rls_k_v_est: f32,
    /// Online step-estimated battery pack resistance in Ohm.
    pub r_pack_ohm: f32,
    /// Online low-speed steady stator resistance estimate in Ohm.
    pub r_s_est_ohm: f32,
    /// Predicted FOC SVPWM modulation duty magnitude in `[0.0, 1.0]`.
    pub foc_duty_pred: f32,
}

impl TrailTelemetryV1 {
    /// Fixed wire size of a complete `[101, 47, ...]` telemetry reply (`188` bytes).
    pub const RESPONSE_BYTES: usize = 188;

    /// Encode `[101, 47, ...]` into `out`, returning `Some(RESPONSE_BYTES)` (`188`).
    pub fn encode_response_into(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::RESPONSE_BYTES {
            return None;
        }
        let mut cursor = 0_usize;
        write_bytes(
            out,
            &mut cursor,
            &[FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_TELEMETRY_COMMAND],
        );
        write_bytes(out, &mut cursor, &self.schema_version.to_le_bytes());
        write_bytes(out, &mut cursor, &self.device_time_us.to_le_bytes());
        write_bytes(out, &mut cursor, &self.imu_seq.to_le_bytes());
        write_bytes(out, &mut cursor, &self.main_seq.to_le_bytes());
        write_bytes(out, &mut cursor, &self.motor_sample_age_ms.to_le_bytes());
        write_bytes(out, &mut cursor, &self.interval_sample_count.to_le_bytes());
        write_bytes(
            out,
            &mut cursor,
            &[u8::from(self.mode), u8::from(self.observer_valid)],
        );
        write_bytes(out, &mut cursor, &self.ride_state_raw.to_le_bytes());
        write_bytes(out, &mut cursor, &self.gate_mask.to_le_bytes());
        write_bytes(out, &mut cursor, &self.limit_mask.to_le_bytes());
        write_bytes(out, &mut cursor, &self.latched_gate_mask.to_le_bytes());
        write_bytes(out, &mut cursor, &self.latched_limit_mask.to_le_bytes());
        for value in [
            self.v_vesc_m_s,
            self.gyro_axle_rad_s,
            self.v_board_m_s,
            self.i_q_meas_a,
            self.a_meas_board_m_s2,
            self.a_free_board_m_s2,
            self.a_load_m_s2,
            self.s_v,
            self.theta_load_active_deg,
            self.theta_load_shadow_deg,
            self.setpoint_active_deg,
            self.setpoint_shadow_deg,
            self.i_cmd_active_a,
            self.i_cmd_shadow_a,
            self.a_load_min_m_s2,
            self.a_load_max_m_s2,
            self.i_q_meas_min_a,
            self.i_q_meas_max_a,
            self.theta_load_peak_abs_deg,
        ] {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        write_bytes(out, &mut cursor, &self.experiments_valid_mask.to_le_bytes());
        for value in [
            self.accel_norm_g,
            self.accel_norm_min_g,
            self.f_z_world_mps2,
            self.f_z_world_max_mps2,
            self.slip_imu_mps2,
            self.curvature_grad_rate,
            self.pitch_aided_deg,
            self.roll_aided_deg,
            self.pitch_unaided_deg,
            self.roll_unaided_deg,
            self.rls_k_a_est,
            self.rls_a_rr_est,
            self.rls_k_v_est,
            self.r_pack_ohm,
            self.r_s_est_ohm,
            self.foc_duty_pred,
        ] {
            write_bytes(out, &mut cursor, &value.to_le_bytes());
        }
        Some(cursor)
    }

    /// Encode the full 188-byte telemetry response packet.
    #[must_use]
    pub fn encode_response(&self) -> [u8; Self::RESPONSE_BYTES] {
        let mut out = [0_u8; Self::RESPONSE_BYTES];
        let _ = self.encode_response_into(&mut out);
        out
    }

    /// Decode a 188-byte `[101, 47, ...]` telemetry response packet.
    ///
    /// # Errors
    ///
    /// Returns [`TrailConfigError`] if length, header, schema version, or mode byte is invalid.
    pub fn decode_response(response: &[u8]) -> Result<Self, TrailConfigError> {
        let raw: &[u8; Self::RESPONSE_BYTES] =
            response
                .try_into()
                .map_err(|_| TrailConfigError::InvalidLength {
                    actual: response.len(),
                })?;
        let pkg = *raw.first().ok_or(TrailConfigError::UnexpectedHeader)?;
        let cmd = *raw.get(1).ok_or(TrailConfigError::UnexpectedHeader)?;
        if pkg != FLOAT_OUT_BOY_PACKAGE_ID || cmd != TRAIL_TELEMETRY_COMMAND {
            return Err(TrailConfigError::UnexpectedHeader);
        }
        let schema_version = u16::from_le_bytes(read_array::<2>(raw, 2)?);
        if schema_version != TRAIL_TELEMETRY_SCHEMA_VERSION {
            return Err(TrailConfigError::UnsupportedVersion(schema_version));
        }
        let mode_byte = *raw
            .get(24)
            .ok_or(TrailConfigError::InvalidLength { actual: raw.len() })?;
        let valid_byte = *raw
            .get(25)
            .ok_or(TrailConfigError::InvalidLength { actual: raw.len() })?;
        Ok(Self {
            schema_version,
            device_time_us: u64::from_le_bytes(read_array::<8>(raw, 4)?),
            imu_seq: u32::from_le_bytes(read_array::<4>(raw, 12)?),
            main_seq: u32::from_le_bytes(read_array::<4>(raw, 16)?),
            motor_sample_age_ms: u16::from_le_bytes(read_array::<2>(raw, 20)?),
            interval_sample_count: u16::from_le_bytes(read_array::<2>(raw, 22)?),
            mode: TrailMode::try_from(mode_byte)?,
            observer_valid: valid_byte != 0,
            ride_state_raw: u16::from_le_bytes(read_array::<2>(raw, 26)?),
            gate_mask: u32::from_le_bytes(read_array::<4>(raw, 28)?),
            limit_mask: u32::from_le_bytes(read_array::<4>(raw, 32)?),
            latched_gate_mask: u32::from_le_bytes(read_array::<4>(raw, 36)?),
            latched_limit_mask: u32::from_le_bytes(read_array::<4>(raw, 40)?),
            v_vesc_m_s: read_f32_le(raw, 44)?,
            gyro_axle_rad_s: read_f32_le(raw, 48)?,
            v_board_m_s: read_f32_le(raw, 52)?,
            i_q_meas_a: read_f32_le(raw, 56)?,
            a_meas_board_m_s2: read_f32_le(raw, 60)?,
            a_free_board_m_s2: read_f32_le(raw, 64)?,
            a_load_m_s2: read_f32_le(raw, 68)?,
            s_v: read_f32_le(raw, 72)?,
            theta_load_active_deg: read_f32_le(raw, 76)?,
            theta_load_shadow_deg: read_f32_le(raw, 80)?,
            setpoint_active_deg: read_f32_le(raw, 84)?,
            setpoint_shadow_deg: read_f32_le(raw, 88)?,
            i_cmd_active_a: read_f32_le(raw, 92)?,
            i_cmd_shadow_a: read_f32_le(raw, 96)?,
            a_load_min_m_s2: read_f32_le(raw, 100)?,
            a_load_max_m_s2: read_f32_le(raw, 104)?,
            i_q_meas_min_a: read_f32_le(raw, 108)?,
            i_q_meas_max_a: read_f32_le(raw, 112)?,
            theta_load_peak_abs_deg: read_f32_le(raw, 116)?,
            experiments_valid_mask: u32::from_le_bytes(read_array::<4>(raw, 120)?),
            accel_norm_g: read_f32_le(raw, 124)?,
            accel_norm_min_g: read_f32_le(raw, 128)?,
            f_z_world_mps2: read_f32_le(raw, 132)?,
            f_z_world_max_mps2: read_f32_le(raw, 136)?,
            slip_imu_mps2: read_f32_le(raw, 140)?,
            curvature_grad_rate: read_f32_le(raw, 144)?,
            pitch_aided_deg: read_f32_le(raw, 148)?,
            roll_aided_deg: read_f32_le(raw, 152)?,
            pitch_unaided_deg: read_f32_le(raw, 156)?,
            roll_unaided_deg: read_f32_le(raw, 160)?,
            rls_k_a_est: read_f32_le(raw, 164)?,
            rls_a_rr_est: read_f32_le(raw, 168)?,
            rls_k_v_est: read_f32_le(raw, 172)?,
            r_pack_ohm: read_f32_le(raw, 176)?,
            r_s_est_ohm: read_f32_le(raw, 180)?,
            foc_duty_pred: read_f32_le(raw, 184)?,
        })
    }
}

/// Encode a `TrailSessionInfo` request packet `[101, 46]`.
#[must_use]
pub const fn encode_trail_session_info_request() -> [u8; 2] {
    [FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_SESSION_INFO_COMMAND]
}

/// Encode a `TrailTelemetry` request packet `[101, 47]`.
#[must_use]
pub const fn encode_trail_telemetry_request() -> [u8; 2] {
    [FLOAT_OUT_BOY_PACKAGE_ID, TRAIL_TELEMETRY_COMMAND]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn session_info_round_trips_exact_fields_and_crc() {
        let cfg = TrailConfigV1 {
            mode: TrailMode::TrailFeel,
            shadow_eval: true,
            calibration_id: 77,
            wheel_radius_m: 0.135,
            mass_kg: 90.0,
            torque_constant_nm_per_a: 0.45,
            observer_tau_s: 0.11,
            load_gain_deg_per_m_s2: 1.2,
            theta_load_max_deg: 4.0,
            ..TrailConfigV1::DEFAULT
        };
        let info = TrailSessionInfoV1::from_config(&cfg);
        let wire = info.encode_response();
        assert_eq!(wire.len(), TrailSessionInfoV1::RESPONSE_BYTES);
        assert_eq!(TrailSessionInfoV1::decode_response(&wire), Ok(info));
    }

    #[test]
    fn telemetry_packet_round_trips_and_preserves_bit_31_u32_masks() {
        let sample = TrailTelemetryV1 {
            schema_version: TRAIL_TELEMETRY_SCHEMA_VERSION,
            device_time_us: 12_345_678_901,
            imu_seq: 99_100,
            main_seq: 49_550,
            motor_sample_age_ms: 2,
            interval_sample_count: 10,
            mode: TrailMode::ObserverOnly,
            observer_valid: true,
            ride_state_raw: 0x0312,
            gate_mask: 0x8000_005F,
            limit_mask: 0x8000_0101,
            latched_gate_mask: 0x8000_00FF,
            latched_limit_mask: 0x8000_03FF,
            v_vesc_m_s: 4.25,
            gyro_axle_rad_s: -0.35,
            v_board_m_s: 4.296_55,
            i_q_meas_a: 28.5,
            a_meas_board_m_s2: 0.12,
            a_free_board_m_s2: 1.95,
            a_load_m_s2: 1.83,
            s_v: 1.0,
            theta_load_active_deg: 1.45,
            theta_load_shadow_deg: 1.60,
            setpoint_active_deg: 1.45,
            setpoint_shadow_deg: 1.60,
            i_cmd_active_a: 29.0,
            i_cmd_shadow_a: 30.2,
            a_load_min_m_s2: -0.4,
            a_load_max_m_s2: 2.3,
            i_q_meas_min_a: -5.0,
            i_q_meas_max_a: 35.0,
            theta_load_peak_abs_deg: 2.1,
            experiments_valid_mask: TRAIL_EXP_HIGH_BIT_DIAG
                | TRAIL_EXP_IMU_VALID
                | TRAIL_EXP_RLS_VALID,
            accel_norm_g: 1.02,
            accel_norm_min_g: 0.35,
            f_z_world_mps2: 10.0,
            f_z_world_max_mps2: 19.2,
            slip_imu_mps2: -0.15,
            curvature_grad_rate: 0.42,
            pitch_aided_deg: 2.1,
            roll_aided_deg: -14.5,
            pitch_unaided_deg: 6.4,
            roll_unaided_deg: -8.0,
            rls_k_a_est: 0.088,
            rls_a_rr_est: 0.16,
            rls_k_v_est: 0.0045,
            r_pack_ohm: 0.24,
            r_s_est_ohm: 0.055,
            foc_duty_pred: 0.41,
        };
        let wire = sample.encode_response();
        assert_eq!(wire.len(), TrailTelemetryV1::RESPONSE_BYTES);
        let decoded = TrailTelemetryV1::decode_response(&wire).expect("valid telemetry");
        assert_eq!(decoded, sample);
        assert_eq!(decoded.gate_mask, 0x8000_005F_u32);
        assert_eq!(decoded.limit_mask, 0x8000_0101_u32);
        assert_eq!(decoded.latched_gate_mask, 0x8000_00FF_u32);
        assert_eq!(decoded.latched_limit_mask, 0x8000_03FF_u32);
        assert_eq!(
            decoded.experiments_valid_mask,
            TRAIL_EXP_HIGH_BIT_DIAG | TRAIL_EXP_IMU_VALID | TRAIL_EXP_RLS_VALID
        );
    }
}
