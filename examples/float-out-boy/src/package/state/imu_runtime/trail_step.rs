use super::super::{
    Angle, FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoySetpointAdjustment,
    FloatOutBoyWheelSlipState,
};
use super::{ImuRuntimeSnapshot, TransitionPhase};
use vescpkg_rs::prelude::VescSeconds;

/// Shared ceiling for the applied sum of load, brake, and turn references.
const TRAIL_OPTIONAL_REFERENCE_RATE_DEG_S: f32 = 60.0;

pub(super) fn reset_trail_runtime_state(state: &mut FloatOutBoyPackageState) {
    state.reset_trail_estimates();
    state.trail_gains.reset();
    state.trail_setpoint.reset();
    state.trail_setpoint_output = crate::trail::SetpointOutput::default();
    state.trail_applied_optional_angle = Angle::ZERO;
    state.trail_brake.reset();
    state.trail_brake_output = crate::trail::BrakeOutput::default();
    state.trail_turn.reset();
    state.trail_turn_output = crate::trail::TurnOutput::default();
    state.trail_landing.reset();
    state.trail_landing_boost = 1.0;
    state.trail_landing_output = crate::trail::LandingOutput::default();
    state.trail_allocator.reset();
    state.trail_allocator_output = crate::trail::AllocatorOutput::default();
    state.reset_trail_protection_runtime();
    state.trail_voc_estimator.reset();
    let hw = state.trail_hardware_headroom_input();
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw,
        crate::trail::BoardSpeed::ZERO,
        state.all_data_payloads.ride_state().mode(),
    );
    end_contact_interval(state);
    state.trail_online_id_output = state.trail_online_id.persisted_output(&state.trail_config);
}

fn end_contact_interval(state: &mut FloatOutBoyPackageState) {
    if state.trail_contact_activity == super::super::TrailContactActivity::Active {
        state.trail_contact_activity = super::super::TrailContactActivity::Idle;
        state.trail_contact_telemetry.note_reset();
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn record_trail_telemetry_tick(state: &mut FloatOutBoyPackageState) {
    let active_setpoint = state.all_data_payloads.setpoints().board();
    let active_current = state.balance_loop.balance_current;
    let mut limit_flags = state.trail_setpoint_output.limit_flags;
    limit_flags.insert(state.trail_unloaded_guard_output.limit_flags());
    if state.trail_early_hv_status.is_active() {
        limit_flags.insert(float_out_boy_protocol::trail_telemetry::TRAIL_LIMIT_EARLY_HV_PUSHBACK);
    }
    state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
        theta_load_active: state.trail_setpoint_output.theta_load,
        setpoint_active: active_setpoint,
        i_cmd_active: active_current,
        limit_flags,
        brake_demand: state.trail_brake_output.brake_demand,
        theta_brake: state.trail_brake_output.theta_brake,
        a_lat: state.trail_turn_output.a_lat,
        turn_conf: state.trail_turn_output.turn_conf,
        ff_derate: state.trail_turn_output.ff_derate,
        theta_turn: state.trail_turn_output.theta_turn,
        m_p: state.trail_allocator_output.applied_gains.m_p,
        m_r: state.trail_allocator_output.applied_gains.m_r,
        m_i: state.trail_allocator_output.applied_gains.m_i,
        allocator: state.trail_allocator_output,
        config_persist_failed: state.is_trail_config_persist_failed(),
    });
}

// The observer, modifiers and contact recorder consume one acquisition and ride state.
pub(super) struct TrailTick<'a> {
    imu: &'a ImuRuntimeSnapshot,
    phase: &'a TransitionPhase,
    elapsed: VescSeconds,
    plant: super::super::TrailPlantParams,
    running: bool,
    imu_valid: bool,
    eligible: bool,
}

impl<'a> TrailTick<'a> {
    pub(super) fn new(
        state: &FloatOutBoyPackageState,
        imu: &'a ImuRuntimeSnapshot,
        phase: &'a TransitionPhase,
        elapsed: VescSeconds,
        running: bool,
    ) -> Self {
        let imu_valid = imu.is_ready && state.trail_inputs_fresh();
        Self {
            imu,
            phase,
            elapsed: state
                .trail_motor_sample
                .and_then(|sample| sample.interval)
                .unwrap_or(elapsed),
            plant: state.trail_plant_params(&state.trail_config),
            running,
            imu_valid,
            eligible: running
                && imu_valid
                && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible(),
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn update_trail_control(
    state: &mut FloatOutBoyPackageState,
    tick: &TrailTick<'_>,
    above_duty_limit: bool,
) {
    let TrailTick {
        imu,
        phase,
        elapsed,
        plant,
        eligible,
        ..
    } = *tick;
    let iq = state
        .all_data_payloads
        .directional_motor_current()
        .current();
    let previous = state.trail_previous_iq.replace(iq).unwrap_or(iq);
    // The wheel derivative spans the previous and current acquisitions.
    let mean_iq = vescpkg_rs::DirectionalMotorCurrent::new(
        vescpkg_rs::prelude::Current::from_amps(0.5 * (previous.as_amps() + iq.as_amps())),
    );
    // Wheel speed is relative to the physical body Y axle, even on a bank.
    let gyro_axle = imu.angular_rate.pitch();
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let propulsion_gain_override = state
        .trail_online_id
        .active_propulsion_gain(&state.trail_config);
    let observer = state.trail_observer.step_with_propulsion_gain(
        &state.trail_config,
        crate::trail::ObserverInput {
            dt: elapsed,
            eligible,
            wheelslip,
            v_vesc: state.all_data_payloads.vehicle_speed(),
            gyro_axle,
            i_q_meas: mean_iq,
            torque_constant: plant.torque_constant,
            wheel_radius: plant.wheel_radius,
        },
        propulsion_gain_override,
    );
    state.trail_observer_output = observer;

    let softstart_complete = state.balance_loop.softstart_pid_limit.current()
        >= state.motor_config.motor_current_limits.positive().current();
    let control_phase = if !eligible || phase.ride_state.mode() != FloatOutBoyMode::Normal {
        TrailControlPhase::Inactive
    } else if observer.is_primed() && softstart_complete {
        TrailControlPhase::Applied
    } else {
        TrailControlPhase::Monitoring
    };
    let centering =
        phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::Centering;
    let non_wheelslip_protection =
        phase.ride_state.setpoint_adjustment().is_pushback() || above_duty_limit || centering;
    let protection_active = wheelslip || non_wheelslip_protection;

    let setpoint_out = state.trail_setpoint.step(
        &state.trail_config,
        crate::trail::SetpointInput {
            dt: elapsed,
            // Keep internal filters alive during soft start and protection. Applied
            // angles are masked below; protection still drives the load filter toward zero.
            active_permitted: eligible,
            protection_active,
            observer,
        },
    );
    state.trail_setpoint_output = setpoint_out;

    update_trail_ahrs_and_imu_experiments(state, tick, wheelslip);

    apply_trail_active_setpoints(
        state,
        tick,
        TrailControlGates {
            control_phase,
            protection_active,
            landing_protection_active: non_wheelslip_protection,
        },
        setpoint_out.theta_load,
    );

    update_trail_online_id_experiment(
        state,
        tick,
        wheelslip || state.trail_unloaded_guard_output.slip_tc_active,
    );
    if !eligible {
        state.trail_contact.reset();
        state.trail_contact_output = crate::trail::ContactOutput::default();
        end_contact_interval(state);
    }
}

fn active_aiding_enabled(state: &FloatOutBoyPackageState) -> bool {
    state.trail_config.aided_ahrs_enable && state.trail_config.aided_ahrs_strength > 0.0
}

fn trail_orientation(state: &FloatOutBoyPackageState) -> crate::trail::ImuOrientationSource {
    use crate::trail::ImuOrientationSource::{Aided, Unaided};
    let active = state
        .trail_active_ahrs_orientation
        .filter(|_| active_aiding_enabled(state));
    active
        .or_else(|| shadow_orientation(state))
        .map_or_else(|| Unaided(state.balance_filter.orientation()), Aided)
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn update_trail_contact(state: &mut FloatOutBoyPackageState, tick: &TrailTick<'_>) {
    let recording = state.recording_trail_contact();
    if !tick.eligible && !recording {
        return;
    }
    let imu = tick.imu;
    let orientation = trail_orientation(state);
    let observer = state.trail_observer_output;
    let accel = crate::trail::BodyAccelG::from_imu(imu.acceleration);
    let latched = state.trail_imu_fast_latch.peek_landing_interval();
    let landing_fallback = if latched.is_some() {
        None
    } else {
        crate::trail::accel_norm_and_fz_world(accel, orientation.as_imu_orientation())
            .and_then(|(norm_g, f_z_w)| crate::trail::LandingSample::try_new(norm_g, f_z_w))
    };
    let ka_converged =
        state.trail_config.calibration_id != 0 || state.trail_online_id_output.rls_valid;
    let contact_in = crate::trail::ContactInput {
        dt: tick.elapsed,
        eligible: tick.eligible,
        observer_valid: observer.is_primed(),
        wheelslip_stock: tick.phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected,
        orientation,
        accel,
        gyro: crate::trail::BodyGyroRadS::from_imu(imu.angular_rate),
        rho_body: state.trail_rho_body,
        latched,
        landing_fallback,
        v_vesc: state.all_data_payloads.vehicle_speed(),
        i_q_meas: state.all_data_payloads.directional_motor_current(),
        a_free_raw: observer.a_free_raw,
        propulsion_gain: observer.propulsion_gain,
        ka_converged,
        wheel_radius: tick.plant.wheel_radius,
        r_slow: observer.r_slow,
        held_dir: observer.held_dir,
        any_ahrs_timed_out: state.trail_shadow_ahrs.timed_out(),
    };
    if tick.eligible {
        let out = state.trail_contact.step(&contact_in);
        state.trail_contact_activity = super::super::TrailContactActivity::Active;
        state.trail_contact_output = out;
        state.trail_contact_telemetry.record_tick(out, tick.elapsed);
    }
    if recording {
        sample_trail_contact(state, &contact_in, tick.imu_valid, tick.running);
    }
}

fn build_contact_latched_sample(
    latched: Option<crate::trail::experiments_imu::LatchedLandingInterval>,
) -> Option<float_out_boy_protocol::trail_contact::TrailContactLatchedSample> {
    use float_out_boy_protocol::trail_contact::{TrailContactLatchedSample, duration_s_to_wire_us};
    latched.map(|interval| {
        let post_lead = interval.post_leading_f_z_max.as_meters_per_second_squared();
        let post_arm = interval
            .post_self_arm_f_z_max
            .as_meters_per_second_squared();
        TrailContactLatchedSample {
            accel_norm_min_g: Some(interval.accel_norm_min.as_g()),
            f_z_world_max_mps2: Some(interval.f_z_world_max.as_meters_per_second_squared()),
            had_non_low_g: interval.had_non_low_g,
            post_leading_f_z_max_mps2: post_lead.is_finite().then_some(post_lead),
            post_self_arm_f_z_max_mps2: post_arm.is_finite().then_some(post_arm),
            leading_low_g_us: duration_s_to_wire_us(interval.leading_low_g_s),
            trailing_low_g_us: duration_s_to_wire_us(interval.trailing_low_g_s),
            max_contiguous_low_g_us: duration_s_to_wire_us(interval.max_contiguous_low_g_s),
        }
    })
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn sample_trail_contact(
    state: &mut FloatOutBoyPackageState,
    input: &crate::trail::ContactInput,
    imu_valid: bool,
    running: bool,
) {
    use float_out_boy_protocol::trail_contact::{
        TrailContactFallbackSample, TrailContactSampleFlags, TrailContactSampleV1,
    };
    let elapsed_s = input.dt.as_seconds();
    let dt_us = if elapsed_s.is_finite() && elapsed_s > 0.0 {
        let rounded =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(elapsed_s * 1_000_000.0 + 0.5)
                .clamp(1, u32::from(u16::MAX));
        u16::try_from(rounded).unwrap_or(u16::MAX)
    } else {
        0
    };
    let quat = input
        .orientation
        .as_imu_orientation()
        .quaternion()
        .normalized()
        .map(|q| {
            [
                q.w().as_f32(),
                q.x().as_f32(),
                q.y().as_f32(),
                q.z().as_f32(),
            ]
        });
    let mut flags = TrailContactSampleFlags::EMPTY;
    if input.eligible {
        flags.insert(TrailContactSampleFlags::ELIGIBLE);
    }
    if running && input.observer_valid {
        flags.insert(TrailContactSampleFlags::OBSERVER_VALID);
    }
    if input.wheelslip_stock {
        flags.insert(TrailContactSampleFlags::WHEELSLIP);
    }
    if input.orientation.is_aided() {
        flags.insert(TrailContactSampleFlags::IS_AIDED);
    }
    if input.ka_converged {
        flags.insert(TrailContactSampleFlags::KA_CONVERGED);
    }
    if imu_valid {
        flags.insert(TrailContactSampleFlags::IMU_VALID);
    }
    if input.any_ahrs_timed_out {
        flags.insert(TrailContactSampleFlags::ANY_AHRS_TIMED_OUT);
    }
    let latched_wire = build_contact_latched_sample(input.latched);
    let fallback_wire = input.landing_fallback.map(|fb| TrailContactFallbackSample {
        accel_norm_min_g: Some(fb.accel_norm_min().as_g()),
        f_z_world_max_mps2: Some(fb.f_z_world_max().as_meters_per_second_squared()),
    });
    let sample = TrailContactSampleV1 {
        ts_us: u32::try_from(state.trail_device_time_us & u64::from(u32::MAX)).unwrap_or(0),
        seq: u16::try_from(state.trail_main_seq & u32::from(u16::MAX)).unwrap_or(0),
        dt_us,
        flags,
        a_free_raw_m_s2: (running && input.propulsion_gain.is_some())
            .then_some(input.a_free_raw.as_meters_per_second_squared()),
        accel_g: input.accel.as_array(),
        gyro_rad_s: input.gyro.as_array(),
        quat_wxyz: quat,
        v_vesc_m_s: input.v_vesc.speed().as_meters_per_second(),
        i_q_meas_a: input.i_q_meas.current().as_amps(),
        propulsion_gain_m_s2_per_a: input
            .propulsion_gain
            .map(crate::trail::PropulsionGain::as_m_s2_per_a),
        r_slow_m_s2: running.then_some(input.r_slow.as_meters_per_second_squared()),
        latched: latched_wire,
        landing_fallback: fallback_wire,
        held_dir: if running { input.held_dir } else { 1.0 },
    };
    state.sample_trail_contact_data_recorder(sample);
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TrailControlPhase {
    Inactive,
    Monitoring,
    Applied,
}

#[derive(Clone, Copy)]
struct TrailControlGates {
    control_phase: TrailControlPhase,
    protection_active: bool,
    landing_protection_active: bool,
}

impl TrailControlGates {
    const fn is_active(self) -> bool {
        !matches!(self.control_phase, TrailControlPhase::Inactive)
    }

    const fn setpoint_permitted(self) -> bool {
        matches!(self.control_phase, TrailControlPhase::Applied)
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn apply_trail_active_setpoints(
    state: &mut FloatOutBoyPackageState,
    tick: &TrailTick<'_>,
    gates: TrailControlGates,
    theta_load: Angle,
) {
    let base_setpoints = state.all_data_payloads.setpoints();
    let (brake_out, turn_out) = step_trail_modifiers(state, tick, gates, base_setpoints.board());
    // Slew from zero on re-entry even when the individual filters were still decaying.
    let theta_total = next_applied_optional_reference(
        state.trail_applied_optional_angle,
        theta_load + brake_out.theta_brake + turn_out.theta_turn,
        gates.setpoint_permitted(),
        gates.protection_active,
        tick.elapsed,
    );
    state.trail_applied_optional_angle = theta_total;
    let adjusted = crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints::new(
        base_setpoints.board() + theta_total,
        brake_out.theta_brake,
        turn_out.theta_turn,
        base_setpoints.remote(),
    );
    state.all_data_payloads.set_setpoints(adjusted);
}

fn next_applied_optional_reference(
    previous: Angle,
    target: Angle,
    permitted: bool,
    protection_active: bool,
    elapsed: VescSeconds,
) -> Angle {
    let dt_s = elapsed.as_seconds();
    if !permitted || protection_active || !dt_s.is_finite() || dt_s <= 0.0 {
        return Angle::ZERO;
    }
    let (degrees, _) = crate::trail::slew_towards_rate_flagged(
        previous.as_degrees(),
        target.as_degrees().clamp(-15.0, 15.0),
        TRAIL_OPTIONAL_REFERENCE_RATE_DEG_S,
        dt_s,
    );
    Angle::from_degrees(degrees)
}

fn compute_brake_kp_eff(state: &FloatOutBoyPackageState) -> vescpkg_rs::AngleCurrentGain {
    let torque_k = state
        .motor_torque_constant()
        .as_newton_meters_per_amp()
        .max(1.0e-3);
    let m_p = if state.trail_config.gains_enable {
        state.trail_allocator_output.applied_gains.m_p
    } else {
        1.0
    };
    let torque_ratio =
        crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT.as_newton_meters_per_amp() / torque_k;
    state
        .serialized_config
        .balance()
        .kp()
        .scaled_by(vescpkg_rs::PidScale::new(torque_ratio * m_p))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn step_trail_modifiers(
    state: &mut FloatOutBoyPackageState,
    tick: &TrailTick<'_>,
    gates: TrailControlGates,
    stock: Angle,
) -> (crate::trail::BrakeOutput, crate::trail::TurnOutput) {
    let wheelslip = tick.phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let observer = state.trail_observer_output;
    // Measure lean against the same base reference as feedback-only current.
    // Optional load, braking and turn angles cannot establish rider intent.
    let kp_eff = compute_brake_kp_eff(state);

    let brake_out = state.trail_brake.step(
        &state.trail_config,
        crate::trail::BrakeInput {
            dt: tick.elapsed,
            mode_enabled: gates.is_active(),
            protection_active: gates.protection_active,
            s_v: observer.s_v,
            held_dir: observer.held_dir,
            confidence: observer.confidence,
            r_slow: observer.r_slow,
            balance_pitch: tick.phase.balance_pitch,
            setpoint_brake_free: stock,
            i_fb_filtered: if state.traction_control {
                crate::trail::RideCurrent::ZERO
            } else {
                crate::trail::RideCurrent::from_motor_current(
                    tick.phase.ride_state.darkride(),
                    state.trail_allocator_output.feedback_ema_motor,
                )
            },
            kp_eff,
        },
    );
    state.trail_brake_output = brake_out;

    let quat = state.balance_filter.orientation().quaternion();
    let gyro = crate::trail::BodyGyroRadS::from_imu(tick.imu.angular_rate);
    let turn_out = state.trail_turn.step(
        &state.trail_config,
        crate::trail::TurnInput {
            dt: tick.elapsed,
            mode_enabled: gates.is_active(),
            protection_active: gates.protection_active,
            quat,
            gyro,
            roll: tick.phase.imu_roll,
            wheelslip,
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            r_transient: observer.r_transient,
        },
    );
    state.trail_turn_output = turn_out;

    state.trail_gain_target = crate::trail::TrailGainScheduler::target(
        &state.trail_config,
        crate::trail::GainScheduleInput {
            dt: tick.elapsed,
            active: gates.setpoint_permitted(),
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            confidence: observer.confidence,
        },
    );
    step_trail_landing_guard_and_bounds(state, tick, gates, wheelslip);

    (brake_out, turn_out)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn step_trail_landing_guard_and_bounds(
    state: &mut FloatOutBoyPackageState,
    tick: &TrailTick<'_>,
    gates: TrailControlGates,
    wheelslip: bool,
) {
    let centering =
        tick.phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::Centering;
    let landing_boost_allowed = !gates.landing_protection_active;
    let landing_active = gates.is_active() && !centering;
    let landing_out = step_trail_landing(state, tick.imu, tick.elapsed, landing_active);
    // Only a new, eligible impact starts a pulse. Reacquiring a motor
    // sample must never replay the detector's last touchdown.
    if !state.trail_config.gains_enable
        || !landing_boost_allowed
        || landing_out.phase != crate::trail::LandingPhase::TouchdownBoost
    {
        state.trail_landing_boost = 1.0;
    } else if gates.setpoint_permitted()
        && landing_out.m_land_r > state.trail_landing_output.m_land_r
    {
        state.trail_landing_boost = landing_out.m_land_r;
    }
    state.trail_landing_output = landing_out;
    let motor_current_max = state
        .motor_config
        .motor_current_limits
        .positive()
        .current()
        .abs();
    let latched_imu = state.trail_imu_fast_latch.peek();
    let accel_norm_min = latched_imu.map(|(min_g, _)| min_g).or_else(|| {
        state
            .trail_imu_exp_output
            .valid
            .then_some(state.trail_imu_exp_output.accel_norm)
    });
    let f_z_world_max =
        latched_imu.map_or(state.trail_imu_exp_output.f_z_world, |(_, f_z_max)| f_z_max);
    state.trail_unloaded_guard_output = state.trail_unloaded_guard.step(
        &state.trail_config,
        crate::trail::SpinupGuardInput {
            dt: tick.elapsed,
            active: gates.is_active(),
            wheelslip,
            motor_accel: tick.phase.motor_acceleration,
            landing_phase: landing_out.phase,
            motor_current_max,
            observer_valid: state.trail_observer_output.is_primed(),
            slip_imu: state.trail_imu_exp_output.slip_imu,
            accel_norm_min,
            f_z_world_max,
            v_board: state.trail_observer_output.v_board,
            held_dir: state.trail_observer_output.held_dir,
            i_q_meas: state.all_data_payloads.directional_motor_current(),
        },
    );
    let hw = state.trail_hardware_headroom_input();
    state.trail_bounds = crate::trail::precompute_motor_bounds(
        &state.trail_config,
        &hw,
        state.trail_observer_output.v_board,
        tick.phase.ride_state.mode(),
    );
}

fn step_trail_landing(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    elapsed: VescSeconds,
    active: bool,
) -> crate::trail::LandingOutput {
    let imu_accel = crate::trail::BodyAccelG::from_imu(imu.acceleration);
    let interval = state.trail_imu_fast_latch.peek_landing_interval();
    let sample = interval
        .and_then(|latched| {
            crate::trail::LandingSample::try_new(latched.accel_norm_min, latched.f_z_world_max)
        })
        .or_else(|| {
            crate::trail::accel_norm_and_fz_world(imu_accel, state.balance_filter.orientation())
                .and_then(|(norm_g, f_z_w)| crate::trail::LandingSample::try_new(norm_g, f_z_w))
        });
    state.trail_landing.step_with_interval(
        crate::trail::LandingInput {
            dt: elapsed,
            active,
            sample,
        },
        interval,
    )
}

const ZERO_MAG: vescpkg_rs::ImuMagneticField = vescpkg_rs::ImuMagneticField::from_axes(
    vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
    vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
    vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
);

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_ahrs_and_imu_experiments(
    state: &mut FloatOutBoyPackageState,
    tick: &TrailTick<'_>,
    wheelslip: bool,
) {
    let imu = tick.imu;
    let elapsed = tick.elapsed;
    let observer = state.trail_observer_output;
    let slip_consumers_active =
        state.trail_config.slip_tc_enable || state.trail_config.auto_calibrate_ka_enable;
    let imu_exp_active = slip_consumers_active && tick.eligible;
    // Keep shadow AHRS primed for Slip TC even if active aiding is on. The active balance
    // aid still falls back during Slip TC, while this shadow can reacquire fresh evidence
    // after stock wheelslip clears without waiting for Slip TC itself to release.
    let shadow_ahrs_active =
        tick.eligible && (slip_consumers_active || active_aiding_enabled(state));

    let accel = imu.acceleration;
    let accel_body = crate::trail::BodyAccelG::from_imu(accel);
    let gyro_body = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate);
    let balance_orientation = state.balance_filter.orientation();

    // Only the unaided tracker supplies the gravity term for this cross-check.
    // The wheel-corrected attitude must not certify its own traction evidence.
    state.trail_unaided_slip = if shadow_ahrs_active && observer.is_primed() && !wheelslip {
        state.unaided_slip_residual(accel_body)
    } else {
        None
    };
    let ahrs_sample =
        vescpkg_rs::ImuReadSample::from_parts(accel, imu.angular_rate, ZERO_MAG, elapsed);
    state.trail_shadow_ahrs_output = state.trail_shadow_ahrs.step(crate::trail::ShadowAhrsInput {
        eligible: shadow_ahrs_active,
        active_orientation: balance_orientation,
        gains: state.balance_filter.configured_gains(),
        accel_smoothing: state.balance_filter_accel_smoothing,
        sample: ahrs_sample,
        observer_valid: observer.is_primed(),
        wheelslip,
        v_board: observer.v_board,
        a_meas_board: observer.a_meas_board,
        strength: 1.0,
    });

    let imu_orientation = trail_orientation(state);
    state.trail_imu_exp_output = state.trail_imu_exp.step(crate::trail::ImuExperimentsInput {
        dt: elapsed,
        eligible: imu_exp_active,
        orientation: imu_orientation,
        accel: accel_body,
        gyro: gyro_body,
        v_board: observer.v_board,
        a_meas_board: observer.a_meas_board,
        observer_valid: observer.is_primed(),
        wheelslip,
        observer_tau_s: state.trail_config.observer_tau_s,
        min_speed_m_s: state.trail_config.min_speed_m_s,
        rho_body: crate::trail::BodyLeverArmM::ZERO,
    });
    let threshold = state.trail_config.slip_tc_threshold_m_s2;
    state.trail_imu_exp_output.slip_imu = state.trail_imu_exp_output.slip_imu.filter(|slip| {
        state.trail_unaided_slip.is_some_and(|raw| {
            let aided = slip.as_mps2();
            (raw.abs() < threshold && aided.abs() < threshold)
                || (raw * aided > 0.0 && raw.abs() >= threshold && aided.abs() >= threshold)
        })
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_online_id_experiment(
    state: &mut FloatOutBoyPackageState,
    tick: &TrailTick<'_>,
    wheelslip: bool,
) {
    let observer = state.trail_observer_output;
    let online_id_active = state.trail_config.auto_calibrate_ka_enable && tick.eligible;
    if !online_id_active {
        state.trail_online_id.reset_ride_filters();
        state.trail_online_id_output = state.trail_online_id.persisted_output(&state.trail_config);
        return;
    }

    let motor = state.trail_motor_id_sample;
    let (roll, yaw_rate) = online_id_roll_and_world_yaw_rate(state, tick.imu, tick.phase.imu_roll);
    let f_z_world_max = state
        .trail_imu_fast_latch
        .peek()
        .map_or(state.trail_imu_exp_output.f_z_world, |(_, f_z_max)| f_z_max);
    state.trail_online_id_output = state.trail_online_id.step(
        &state.trail_config,
        crate::trail::OnlineIdInput {
            dt: tick.elapsed,
            eligible: online_id_active,
            observer_valid: observer.is_primed(),
            wheelslip,
            v_board: observer.v_board,
            a_meas_board: observer.a_meas_board,
            held_dir: observer.held_dir,
            i_q_meas: state.all_data_payloads.directional_motor_current(),
            torque_constant: tick.plant.torque_constant,
            wheel_radius: tick.plant.wheel_radius,
            yaw_rate,
            roll,
            v_bus: motor.v_bus,
            i_batt_unfiltered: motor.i_batt_unfiltered,
            foc_i_d: motor.foc_i_d,
            foc_i_q: motor.foc_i_q,
            foc_v_d: motor.foc_v_d,
            foc_v_q: motor.foc_v_q,
            electrical_speed: vescpkg_rs::ElectricalSpeed::new(tick.phase.motor_erpm),
            foc_motor_l: state.motor_config.foc_motor_l,
            foc_motor_flux_linkage: state.motor_config.foc_motor_flux_linkage,
            foc_motor_r: state.motor_config.foc_motor_r,
            f_z_world_max: Some(f_z_world_max),
            slip_imu: state.trail_imu_exp_output.slip_imu,
        },
    );
}

fn shadow_orientation(
    state: &FloatOutBoyPackageState,
) -> Option<crate::trail::KinematicsAidedOrientation> {
    state
        .trail_shadow_ahrs_output
        .valid
        .then(|| state.trail_shadow_ahrs.aided_orientation())
        .flatten()
}

pub(super) fn online_id_roll_and_world_yaw_rate(
    state: &FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    unaided_roll: Angle,
) -> (Angle, crate::trail::WorldYawRate) {
    let aided = state
        .trail_active_ahrs_orientation
        .or_else(|| shadow_orientation(state));
    let orientation = aided.map_or_else(
        || state.balance_filter.orientation(),
        crate::trail::KinematicsAidedOrientation::as_imu_orientation,
    );
    let roll = aided.map_or(unaided_roll, |ori| ori.as_imu_orientation().roll());
    let yaw_rate = orientation.world_yaw_rate(imu.angular_rate).unwrap_or(
        crate::trail::WorldYawRate::from_radians_per_second(f32::NAN),
    );
    (roll, yaw_rate)
}

#[cfg(test)]
mod applied_reference_tests {
    use super::*;

    #[test]
    fn braking_requires_lean_past_the_feedback_reference_in_both_directions() {
        use super::super::{TimestampTicks, evaluate_transition_phase};
        let fw = vescpkg_rs::test_support::FirmwareTest::new();
        let imu = ImuRuntimeSnapshot::sample(&fw.imu());
        let dt = VescSeconds::from_seconds(0.002);
        let gates = TrailControlGates {
            control_phase: TrailControlPhase::Applied,
            protection_active: false,
            landing_protection_active: false,
        };
        for dir in [-1.0, 1.0] {
            let mut state = FloatOutBoyPackageState::default();
            let mut phase =
                evaluate_transition_phase(&mut state, &imu, TimestampTicks::from_ticks(1), dt);
            state.trail_observer_output.held_dir = dir;
            state.trail_observer_output.confidence = 1.0;
            state.trail_observer_output.s_v = 1.0;
            state.trail_allocator_output.feedback_ema_motor =
                vescpkg_rs::MotorCurrent::from_amps(-dir * 35.0);
            // Net -1 degree from -3 degrees of load and +2 degrees of brake.
            // Neither optional angle is evidence of a rider leaning back.
            state.trail_applied_optional_angle = Angle::from_degrees(-dir);
            state.trail_allocator_output.shaping_request =
                vescpkg_rs::MotorCurrent::from_amps(-dir * 5.0);
            state.trail_allocator_output.optional_granted =
                state.trail_allocator_output.shaping_request;
            let stock = Angle::from_degrees(dir * 1.5);
            for lean in [0.0, 2.5] {
                phase.balance_pitch = stock + Angle::from_degrees(dir * lean);
                let tick = TrailTick::new(&state, &imu, &phase, dt, true);
                for _ in 0..100 {
                    step_trail_modifiers(&mut state, &tick, gates, stock);
                }
                let demand = state.trail_brake_output.brake_demand;
                if lean > 0.0 {
                    assert!(demand > 0.1, "{dir} {demand}");
                } else {
                    assert_f32_eq!(demand, 0.0);
                }
            }
        }
    }

    #[test]
    fn optional_reference_masks_immediately_and_slews_from_zero_on_reentry() {
        let dt = VescSeconds::from_seconds(0.002);
        let target = Angle::from_degrees(4.0);
        let protected =
            next_applied_optional_reference(Angle::from_degrees(2.0), target, true, true, dt);
        assert_eq!(protected, Angle::ZERO);

        let reentry = next_applied_optional_reference(protected, target, true, false, dt);
        assert!((reentry.as_degrees() - 0.12).abs() < 1.0e-5);
        assert!(reentry.as_degrees() < target.as_degrees());
    }
}
