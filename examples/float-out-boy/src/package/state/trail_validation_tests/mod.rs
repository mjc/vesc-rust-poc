//! End-to-end validation matrix (`O1`–`O7`, `S1`–`S2`, `F1`–`F2`, `B1`, `T1`–`T2`, `G1`, `C1`–`C2`, `L1`),
//! two-rate 500 Hz / 620 Hz interleaved host tests, and a deterministic 1-DOF closed-loop plant.
//!
//! # Closed-Loop Plant Scope Limitation
//! The lightweight 1-DOF board plant in this module models longitudinal translation,
//! calibrated gravity grade, viscous/aero/rolling losses, motor torque->current dynamics,
//! and rigid pitch response. It does not model rider center-of-mass pendulum lag
//! (3–6x transient hub inertia mismatch) or sustained centrifugal AHRS tilt washout;
//! companion Phase 1 shadow CSV rides remain necessary before enabling `TrailMode::TrailFeel` by default.

mod caps_and_experiments;
mod config_and_regressions;
mod early_hv;
mod observer_and_rates;

use super::*;
use crate::package::test_support::sample_all_data_payloads_with_ride_state;
use crate::protocol::FloatOutBoyFootpadSample;
use crate::trail::{DirectionalMotorCurrent, TrailConfigV1, TrailMode, VehicleSpeed};
use vescpkg_rs::*;

fn quat_wxyz(w: f32, x: f32, y: f32, z: f32) -> ImuQuaternion {
    ImuQuaternion::from_components(
        ImuQuaternionW::new(w),
        ImuQuaternionX::new(x),
        ImuQuaternionY::new(y),
        ImuQuaternionZ::new(z),
    )
}

const GRAVITY_M_S2: f32 = 9.806_65;
const PLANT_MASS_KG: f32 = 85.0;
const PLANT_WHEEL_R_M: f32 = 0.133;
const PLANT_KT_NM_PER_A: f32 = 0.45;
const PLANT_AERO_C: f32 = 0.28;
const PLANT_RR_A: f32 = 0.18;
const PLANT_K_A: f32 = PLANT_KT_NM_PER_A / (PLANT_WHEEL_R_M * PLANT_MASS_KG);

fn calibrated_trail_config(mode: TrailMode) -> TrailConfigV1 {
    TrailConfigV1 {
        mode,
        gains_enable: true,
        wheel_radius_m: PLANT_WHEEL_R_M,
        mass_kg: PLANT_MASS_KG,
        torque_constant_nm_per_a: PLANT_KT_NM_PER_A,
        rolling_resistance_accel_m_s2: PLANT_RR_A,
        aero_drag_coeff_n_per_mps2: PLANT_AERO_C,
        observer_tau_s: 0.05,
        load_gain_up_deg_per_m_s2: 1.5,
        theta_load_max_up_deg: 5.0,
        ff_load_gain: 0.25,
        ff_hit_gain: 0.20,
        ff_slew_a_per_s: 400.0,
        ..TrailConfigV1::DEFAULT
    }
}

struct Plant1Dof {
    v_true_m_s: f32,
    v_pll_m_s: f32,
    pitch_deg: f32,
    pitch_rate_deg_s: f32,
}

impl Plant1Dof {
    const fn new(v0_m_s: f32) -> Self {
        Self {
            v_true_m_s: v0_m_s,
            v_pll_m_s: v0_m_s,
            pitch_deg: 0.0,
            pitch_rate_deg_s: 0.0,
        }
    }

    fn step_longitudinal(
        &mut self,
        i_motor_a: f32,
        grade_rad: f32,
        bump_load_m_s2: f32,
        tau_pll_s: f32,
        dt_s: f32,
    ) {
        let f_drive = (PLANT_KT_NM_PER_A * i_motor_a) / PLANT_WHEEL_R_M;
        let f_aero = PLANT_AERO_C * self.v_true_m_s * self.v_true_m_s.abs();
        let dir = if self.v_true_m_s > 0.05 {
            1.0
        } else if self.v_true_m_s < -0.05 {
            -1.0
        } else {
            self.v_true_m_s / 0.05
        };
        let a_grav = GRAVITY_M_S2 * vescpkg_rs::sin(grade_rad);
        let a_true =
            (f_drive - f_aero) / PLANT_MASS_KG - PLANT_RR_A * dir - a_grav - bump_load_m_s2;
        self.v_true_m_s += a_true * dt_s;
        if tau_pll_s > 1.0e-5 {
            let alpha_pll = 1.0 - vescpkg_rs::exp(-dt_s / tau_pll_s);
            self.v_pll_m_s += alpha_pll * (self.v_true_m_s - self.v_pll_m_s);
        } else {
            self.v_pll_m_s = self.v_true_m_s;
        }
    }

    fn step_closed_loop_pitch(&mut self, i_motor_a: f32, rider_lean_deg: f32, dt_s: f32) {
        // Simple 1-DOF inverted pendulum around wheel contact patch with pitch damping.
        let alpha_deg_s2 = 22.0 * (self.pitch_deg - rider_lean_deg) - 2.4 * self.pitch_rate_deg_s
            + 3.5 * i_motor_a;
        self.pitch_rate_deg_s += alpha_deg_s2 * dt_s;
        self.pitch_deg += self.pitch_rate_deg_s * dt_s;
    }
}

fn phase3_test_firmware(
    erpm: f32,
    v_mps: f32,
    i_motor_a: f32,
    i_batt_a: f32,
    duty: f32,
    v_in_v: f32,
) -> vescpkg_rs::test_support::FirmwareTest {
    let fw = vescpkg_rs::test_support::FirmwareTest::new()
        .with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(60.0)),
            MotorCurrentLimit::new(Current::from_amps(-60.0)),
        )
        .with_input_current_limits(
            InputCurrentLimit::new(Current::from_amps(45.0)),
            InputCurrentLimit::new(Current::from_amps(-35.0)),
        )
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_mps)),
            TotalMotorCurrent::new(Current::from_amps(i_motor_a)),
            InputCurrent::new(Current::from_amps(i_batt_a)),
            DutyCycle::new(SignedRatio::from_ratio_const(duty)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(i_motor_a)))
        .with_battery_current_unfiltered(InputCurrent::new(Current::from_amps(i_batt_a)))
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(v_in_v)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
    fw.set_imu_ready(true);
    fw.set_imu_attitude(Angle::ZERO, Angle::ZERO, Angle::ZERO);
    fw
}

fn phase3_running_state(
    firmware: &vescpkg_rs::test_support::FirmwareTest,
    initial_duty: f32,
    trail_config: TrailConfigV1,
) -> FloatOutBoyPackageState {
    let mut state = FloatOutBoyPackageState::from_persisted_config(
        sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        )
        .with_footpad(FloatOutBoyFootpadSample::new(
            Voltage::from_volts(3.0),
            Voltage::from_volts(3.0),
            FloatOutBoyFootpadState::Both,
        ))
        .with_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(initial_duty))),
    );
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    state.trail_config = trail_config;
    state.trail_active_config = trail_config;
    state
}

fn step_phase3_ticks_dt(
    state: &mut FloatOutBoyPackageState,
    firmware: &vescpkg_rs::test_support::FirmwareTest,
    sample: vescpkg_rs::ImuReadSample,
    pitch: Angle,
    tick_ms: &mut u32,
    (tick_step, count): (u32, usize),
) {
    let tick_step_u16 = u16::try_from(tick_step).expect("test tick step fits u16");
    let elapsed = vescpkg_rs::VescSeconds::from_seconds(f32::from(tick_step_u16) / 10_000.0);
    let adc = AdcVoltage::new(Voltage::from_volts(3.0));
    for _ in 0..count {
        *tick_ms += tick_step;
        state.handle_imu_control_sample_with_inputs(
            sample,
            pitch,
            Angle::ZERO,
            &firmware.motor(),
            TimestampTicks::from_ticks(*tick_ms),
        );
        let _ = crate::package::threads::tick_float_out_boy_main_thread_with_elapsed(
            state,
            &firmware.telemetry(),
            &firmware.imu(),
            &firmware.motor(),
            adc,
            adc,
            TimestampTicks::from_ticks(*tick_ms),
            elapsed,
        );
    }
}

fn step_phase3_ticks(
    state: &mut FloatOutBoyPackageState,
    firmware: &vescpkg_rs::test_support::FirmwareTest,
    sample: vescpkg_rs::ImuReadSample,
    pitch: Angle,
    tick_ms: &mut u32,
    count: usize,
) {
    step_phase3_ticks_dt(state, firmware, sample, pitch, tick_ms, (20, count));
}

fn phase3_freefall_imu_sample() -> vescpkg_rs::ImuReadSample {
    vescpkg_rs::ImuReadSample::from_parts(
        vescpkg_rs::ImuAcceleration::from_axes(
            vescpkg_rs::ImuAccelerationX::new(vescpkg_rs::AccelerationG::from_g(0.0)),
            vescpkg_rs::ImuAccelerationY::new(vescpkg_rs::AccelerationG::from_g(0.0)),
            vescpkg_rs::ImuAccelerationZ::new(vescpkg_rs::AccelerationG::from_g(0.1)),
        ),
        vescpkg_rs::ImuAngularRate::from_axes(
            vescpkg_rs::ImuAngularRateRoll::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRatePitch::new(AngularVelocity::ZERO),
            vescpkg_rs::ImuAngularRateYaw::new(AngularVelocity::ZERO),
        ),
        vescpkg_rs::ImuMagneticField::from_axes(
            vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
            vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

fn phase3_with_motor_state(
    firmware: vescpkg_rs::test_support::FirmwareTest,
    erpm: f32,
    v_mps: f32,
    i_dir_a: f32,
    i_batt_a: f32,
    duty: f32,
) -> vescpkg_rs::test_support::FirmwareTest {
    firmware
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(erpm)),
            VehicleSpeed::new(Speed::from_meters_per_second(v_mps)),
            TotalMotorCurrent::new(Current::from_amps(i_dir_a.abs())),
            InputCurrent::new(Current::from_amps(i_batt_a)),
            DutyCycle::new(SignedRatio::from_ratio_const(duty)),
        )
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(i_dir_a)))
        .with_battery_current_unfiltered(InputCurrent::new(Current::from_amps(i_batt_a)))
}
