use super::super::{
    Angle, FloatOutBoyMode, FloatOutBoyPackageState, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStateTransitionEffect, FloatOutBoyWheelSlipState,
};
use super::{ImuRuntimeSnapshot, TransitionPhase};
use vescpkg_rs::prelude::VescSeconds;

/// Shared ceiling for the applied sum of load, brake, and turn references.
const TRAIL_OPTIONAL_REFERENCE_RATE_DEG_S: f32 = 60.0;

pub(super) fn reset_trail_runtime_state(state: &mut FloatOutBoyPackageState) {
    state.trail_previous_iq = None;
    state.trail_observer.reset();
    state.trail_observer_output = crate::trail::ObserverOutput::default();
    state.trail_setpoint.reset();
    state.trail_setpoint_output = crate::trail::SetpointOutput::default();
    state.trail_applied_optional_angle = Angle::ZERO;
    state.trail_brake_free_angle = Angle::ZERO;
    state.trail_brake.reset();
    state.trail_brake_output = crate::trail::BrakeOutput::default();
    state.trail_turn.reset();
    state.trail_turn_output = crate::trail::TurnOutput::default();
    state.trail_gains.reset();
    state.trail_gains_output = crate::trail::GainScheduleOutput::default();
    state.trail_landing.reset();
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
    state.trail_contact.reset();
    state.trail_contact_output = crate::trail::ContactOutput::default();
    if state.trail_contact_activity == super::super::TrailContactActivity::Active {
        state.trail_contact_activity = super::super::TrailContactActivity::Idle;
        state.trail_contact_telemetry.note_reset();
    }
    reset_trail_experiments(state);
    state.sync_trail_active_config();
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
        m_p: state.trail_gains_output.m_p,
        m_r: state.trail_gains_output.m_r,
        m_i: state.trail_gains_output.m_i,
        allocator: state.trail_allocator_output,
        config_persist_failed: state.is_trail_config_persist_failed(),
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn update_trail_control(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    above_duty_limit: bool,
) {
    let eligible = crate::trail::trail_control_eligibility(phase.ride_state).is_eligible()
        && imu.is_ready
        && state.trail_inputs_fresh();
    let iq = state
        .all_data_payloads
        .directional_motor_current()
        .current();
    let previous = state.trail_previous_iq.replace(iq).unwrap_or(iq);
    // The wheel derivative spans the previous and current acquisitions.
    let mean_iq = vescpkg_rs::DirectionalMotorCurrent::new(
        vescpkg_rs::prelude::Current::from_amps(0.5 * (previous.as_amps() + iq.as_amps())),
    );
    let plant = state.trail_plant_params(&state.trail_config);
    let angular_rate = imu.angular_rate;
    // Wheel speed is relative to the physical body Y axle, even on a bank.
    let gyro_axle = angular_rate.pitch();
    let propulsion_gain_override = state
        .trail_online_id
        .active_propulsion_gain(&state.trail_config);
    let observer = state.trail_observer.step_with_propulsion_gain(
        &state.trail_config,
        crate::trail::ObserverInput {
            dt: elapsed,
            eligible,
            wheelslip: phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected,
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
    let trail_feel_permitted = eligible;
    // A gap invalidates the slew origin. Keep the old offset until this point
    // so callbacks can subtract it from the previously published board angle.
    let trail_setpoint_permitted = trail_feel_permitted
        && observer.is_primed()
        && phase.run_state == FloatOutBoyRunState::Running
        && phase.ride_state.mode() == FloatOutBoyMode::Normal
        && softstart_complete;
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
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
            active_permitted: trail_feel_permitted
                && phase.run_state == FloatOutBoyRunState::Running,
            protection_active,
            observer,
        },
    );
    state.trail_setpoint_output = setpoint_out;

    update_trail_ahrs_and_imu_experiments(state, imu, phase, elapsed, wheelslip, observer);

    let stock_setpoints = state.all_data_payloads.setpoints();
    apply_trail_active_setpoints(
        state,
        imu,
        phase,
        elapsed,
        TrailPhase2Gates {
            control_phase: if !trail_feel_permitted {
                TrailControlPhase::Inactive
            } else if trail_setpoint_permitted {
                TrailControlPhase::Applied
            } else {
                TrailControlPhase::Monitoring
            },
            protection_active,
            landing_protection_active: non_wheelslip_protection,
        },
        setpoint_out.theta_load,
        stock_setpoints,
    );

    update_trail_online_id_experiment(
        state,
        imu,
        phase,
        elapsed,
        wheelslip || state.trail_unloaded_guard_output.slip_tc_active,
        observer,
        plant,
    );
    update_trail_contact_observer(state, imu, phase, elapsed, wheelslip, observer, plant);
    state.sync_trail_active_config();
}

fn resolve_contact_tick_context(
    state: &FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
) -> (
    bool,
    crate::trail::ImuOrientationSource,
    Option<crate::trail::experiments_imu::LatchedLandingInterval>,
    Option<crate::trail::LandingSample>,
    bool,
) {
    let eligible = imu.is_ready
        && state.trail_inputs_fresh()
        && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let active_aided =
        state.trail_config.aided_ahrs_enable && state.trail_config.aided_ahrs_strength > 0.0;
    let orientation = if let Some(active_aided_ori) = active_aided
        .then_some(state.trail_active_ahrs_orientation)
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(active_aided_ori)
    } else if let Some(aided_orientation) = state
        .trail_shadow_ahrs_output
        .valid
        .then(|| state.trail_shadow_ahrs.aided_orientation())
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(aided_orientation)
    } else {
        crate::trail::ImuOrientationSource::Unaided(state.balance_filter.orientation())
    };
    let latched = state.trail_imu_fast_latch.peek_landing_interval();
    let landing_fallback = if latched.is_some() {
        None
    } else {
        crate::trail::accel_norm_and_fz_world(
            crate::trail::BodyAccelG::from_imu(imu.acceleration),
            orientation.as_imu_orientation(),
        )
        .and_then(|(norm_g, f_z_w)| crate::trail::LandingSample::try_new(norm_g, f_z_w))
    };
    let ka_converged =
        state.trail_config.calibration_id != 0 || state.trail_online_id_output.rls_valid;
    (
        eligible,
        orientation,
        latched,
        landing_fallback,
        ka_converged,
    )
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_contact_observer(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
    plant: super::super::TrailPlantParams,
) {
    let (eligible, orientation, latched, landing_fallback, ka_converged) =
        resolve_contact_tick_context(state, imu, phase);
    if !eligible {
        state.trail_contact.reset();
        state.trail_contact_output = crate::trail::ContactOutput::default();
        if state.trail_contact_activity == super::super::TrailContactActivity::Active {
            state.trail_contact_activity = super::super::TrailContactActivity::Idle;
            state.trail_contact_telemetry.note_reset();
        }
        return;
    }

    let contact_in = crate::trail::ContactInput {
        dt: elapsed,
        eligible,
        observer_valid: observer.is_primed(),
        wheelslip_stock: wheelslip,
        orientation,
        accel: crate::trail::BodyAccelG::from_imu(imu.acceleration),
        gyro: crate::trail::BodyGyroRadS::from_imu(imu.angular_rate),
        rho_body: state.trail_rho_body,
        latched,
        landing_fallback,
        v_vesc: state.all_data_payloads.vehicle_speed(),
        i_q_meas: state.all_data_payloads.directional_motor_current(),
        a_free_raw: observer.a_free_raw,
        propulsion_gain: observer.propulsion_gain,
        ka_converged,
        wheel_radius: plant.wheel_radius,
        r_slow: observer.r_slow,
        held_dir: observer.held_dir,
        any_ahrs_timed_out: state.trail_shadow_ahrs.timed_out(),
    };
    let out = state.trail_contact.step(&contact_in);
    state.trail_contact_activity = super::super::TrailContactActivity::Active;
    state.trail_contact_output = out;
    state.trail_contact_telemetry.record_tick(out, elapsed);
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
pub(super) fn sample_trail_contact_from_runtime(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
) {
    use float_out_boy_protocol::trail_contact::{
        TrailContactFallbackSample, TrailContactSampleFlags, TrailContactSampleV1,
    };
    let (eligible, orientation, latched, landing_fallback, ka_converged) =
        resolve_contact_tick_context(state, imu, phase);
    let elapsed_s = elapsed.as_seconds();
    let dt_us = if elapsed_s.is_finite() && elapsed_s > 0.0 {
        let rounded =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(elapsed_s * 1_000_000.0 + 0.5)
                .clamp(1, u32::from(u16::MAX));
        u16::try_from(rounded).unwrap_or(u16::MAX)
    } else {
        0
    };
    let running = phase.run_state == FloatOutBoyRunState::Running
        && phase.transition_effect == FloatOutBoyStateTransitionEffect::Unchanged;
    let observer = state.trail_observer_output;
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let accel_arr = crate::trail::BodyAccelG::from_imu(imu.acceleration).as_array();
    let gyro_arr = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate).as_array();
    let quat = orientation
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
    if eligible && running {
        flags.insert(TrailContactSampleFlags::ELIGIBLE);
    }
    if running && observer.is_primed() {
        flags.insert(TrailContactSampleFlags::OBSERVER_VALID);
    }
    if wheelslip {
        flags.insert(TrailContactSampleFlags::WHEELSLIP);
    }
    if orientation.is_aided() {
        flags.insert(TrailContactSampleFlags::IS_AIDED);
    }
    if ka_converged {
        flags.insert(TrailContactSampleFlags::KA_CONVERGED);
    }
    if imu.is_ready && state.trail_inputs_fresh() {
        flags.insert(TrailContactSampleFlags::IMU_VALID);
    }
    if state.trail_shadow_ahrs.timed_out() {
        flags.insert(TrailContactSampleFlags::ANY_AHRS_TIMED_OUT);
    }
    let latched_wire = build_contact_latched_sample(latched);
    let fallback_wire = landing_fallback.map(|fb| TrailContactFallbackSample {
        accel_norm_min_g: Some(fb.accel_norm_min().as_g()),
        f_z_world_max_mps2: Some(fb.f_z_world_max().as_meters_per_second_squared()),
    });
    let sample = TrailContactSampleV1 {
        ts_us: u32::try_from(state.trail_device_time_us & u64::from(u32::MAX)).unwrap_or(0),
        seq: u16::try_from(state.trail_main_seq & u32::from(u16::MAX)).unwrap_or(0),
        dt_us,
        flags,
        a_free_raw_m_s2: (running && observer.propulsion_gain.is_some())
            .then_some(observer.a_free_raw.as_meters_per_second_squared()),
        accel_g: accel_arr,
        gyro_rad_s: gyro_arr,
        quat_wxyz: quat,
        v_vesc_m_s: state
            .all_data_payloads
            .vehicle_speed()
            .speed()
            .as_meters_per_second(),
        i_q_meas_a: state
            .all_data_payloads
            .directional_motor_current()
            .current()
            .as_amps(),
        propulsion_gain_m_s2_per_a: observer
            .propulsion_gain
            .map(crate::trail::PropulsionGain::as_m_s2_per_a),
        r_slow_m_s2: running.then_some(observer.r_slow.as_meters_per_second_squared()),
        latched: latched_wire,
        landing_fallback: fallback_wire,
        held_dir: if running { observer.held_dir } else { 1.0 },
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
struct TrailPhase2Gates {
    control_phase: TrailControlPhase,
    protection_active: bool,
    landing_protection_active: bool,
}

impl TrailPhase2Gates {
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
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    gates: TrailPhase2Gates,
    theta_load: Angle,
    stock_setpoints: crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints,
) {
    let (brake_out, turn_out, _gains_out) =
        step_trail_phase2_modules(state, imu, phase, elapsed, gates, stock_setpoints.board());
    {
        // Internal filters can continue to decay while masked. Independently slew
        // the combined reference from zero on re-entry so retained filter state
        // cannot create a one-tick step.
        let theta_target = if gates.setpoint_permitted() && !gates.protection_active {
            Angle::from_degrees(
                (theta_load + brake_out.theta_brake + turn_out.theta_turn)
                    .as_degrees()
                    .clamp(-15.0, 15.0),
            )
        } else {
            Angle::ZERO
        };
        let theta_total = next_applied_optional_reference(
            state.trail_applied_optional_angle,
            theta_target,
            gates.setpoint_permitted(),
            gates.protection_active,
            elapsed,
        );
        state.trail_applied_optional_angle = theta_total;
        // Run the same governor without braking. Subtracting the raw brake
        // target would misattribute opposing or slew-limited contributions.
        state.trail_brake_free_angle = next_applied_optional_reference(
            state.trail_brake_free_angle,
            Angle::from_degrees(
                (theta_load + turn_out.theta_turn)
                    .as_degrees()
                    .clamp(-15.0, 15.0),
            ),
            gates.setpoint_permitted(),
            gates.protection_active,
            elapsed,
        );
        let adjusted = crate::protocol::FloatOutBoyRealtimeRuntimeSetpoints::new(
            stock_setpoints.board() + theta_total,
            stock_setpoints.atr(),
            brake_out.theta_brake,
            stock_setpoints.torque_tilt(),
            turn_out.theta_turn,
            stock_setpoints.remote(),
        );
        state.all_data_payloads.set_setpoints(adjusted);
    }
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
        target.as_degrees(),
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
        state.trail_gains_output.m_p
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
fn step_trail_phase2_modules(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    gates: TrailPhase2Gates,
    stock: Angle,
) -> (
    crate::trail::BrakeOutput,
    crate::trail::TurnOutput,
    crate::trail::GainScheduleOutput,
) {
    let wheelslip = phase.ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
    let phase2_active = gates.is_active() && phase.ride_state.mode() == FloatOutBoyMode::Normal;
    // These filters continue to decay during protection and soft start. Their outputs
    // are telemetry/shadow state until the application gate admits them.
    let phase2_angle_active = phase2_active;
    let observer = state.trail_observer_output;
    // Use the last admitted reference, excluding its brake share.
    let allocation = state.trail_allocator_output;
    let request = allocation.shaping_request.as_amps();
    let fraction = if request.abs() > 1.0e-6 {
        allocation.shaping_granted.as_amps() / request
    } else {
        0.0
    };
    let setpoint_brake_free =
        stock + Angle::from_degrees(state.trail_brake_free_angle.as_degrees() * fraction);
    let kp_eff = compute_brake_kp_eff(state);

    let brake_out = state.trail_brake.step(
        &state.trail_config,
        crate::trail::BrakeInput {
            dt: elapsed,
            mode_enabled: phase2_angle_active,
            protection_active: gates.protection_active,
            s_v: observer.s_v,
            held_dir: observer.held_dir,
            confidence: observer.confidence,
            r_slow: observer.r_slow,
            balance_pitch: phase.balance_pitch,
            setpoint_brake_free,
            i_fb_filtered: if state.traction_control {
                crate::trail::RideCurrent::ZERO
            } else {
                crate::trail::RideCurrent::from_motor_current(
                    phase.ride_state.darkride(),
                    state.trail_allocator_output.feedback_ema_motor,
                )
            },
            kp_eff,
        },
    );
    state.trail_brake_output = brake_out;

    let quat = state.balance_filter.orientation().quaternion();
    let gyro = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate);
    let turn_out = state.trail_turn.step(
        &state.trail_config,
        crate::trail::TurnInput {
            dt: elapsed,
            mode_enabled: phase2_angle_active,
            protection_active: gates.protection_active,
            quat,
            gyro,
            roll: phase.imu_roll,
            wheelslip,
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            r_transient: observer.r_transient,
        },
    );
    state.trail_turn_output = turn_out;

    let gains_out = state.trail_gains.step(
        &state.trail_config,
        crate::trail::GainScheduleInput {
            dt: elapsed,
            active: phase2_active && gates.setpoint_permitted(),
            v_board: observer.v_board,
            held_dir: observer.held_dir,
            r_slow: observer.r_slow,
            confidence: observer.confidence,
        },
    );
    let gains_out = step_trail_landing_guard_and_bounds(
        state, imu, phase, gates, elapsed, wheelslip, gains_out,
    );

    (brake_out, turn_out, gains_out)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn step_trail_landing_guard_and_bounds(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    gates: TrailPhase2Gates,
    elapsed: VescSeconds,
    wheelslip: bool,
    mut gains_out: crate::trail::GainScheduleOutput,
) -> crate::trail::GainScheduleOutput {
    let phase2_active = gates.is_active() && phase.ride_state.mode() == FloatOutBoyMode::Normal;
    let centering =
        phase.ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::Centering;
    let landing_boost_allowed = !gates.landing_protection_active;
    let landing_active = phase2_active && !centering;
    let landing_out = step_trail_landing(state, imu, elapsed, landing_active);
    if state.trail_config.gains_enable && landing_boost_allowed && gates.setpoint_permitted() {
        gains_out.m_r = crate::trail::compose_rate_multiplier(gains_out.m_r, landing_out.m_land_r);
    }
    state.trail_gains_output = gains_out;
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
            dt: elapsed,
            active: phase2_active,
            wheelslip,
            motor_accel: phase.motor_acceleration,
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
        phase.ride_state.mode(),
    );
    gains_out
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
    let landing_out = state.trail_landing.step_with_interval(
        crate::trail::LandingInput {
            dt: elapsed,
            active,
            sample,
        },
        interval,
    );
    state.trail_landing_output = landing_out;
    landing_out
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn reset_trail_experiments(state: &mut FloatOutBoyPackageState) {
    state.trail_unaided_slip = None;
    state.trail_imu_exp.reset();
    state.trail_imu_exp_output = crate::trail::ImuExperimentsOutput::default();
    state.trail_shadow_ahrs.reset();
    state.trail_shadow_ahrs_output = crate::trail::ShadowAhrsOutput::default();
    state.trail_active_ahrs_orientation = None;
    state.trail_online_id.reset_ride_filters();
    state.trail_online_id_output = state.trail_online_id.persisted_output(&state.trail_config);
}

const ZERO_MAG: vescpkg_rs::ImuMagneticField = vescpkg_rs::ImuMagneticField::from_axes(
    vescpkg_rs::ImuMagneticFieldX::new(vescpkg_rs::MagneticFluxDensity::ZERO),
    vescpkg_rs::ImuMagneticFieldY::new(vescpkg_rs::MagneticFluxDensity::ZERO),
    vescpkg_rs::ImuMagneticFieldZ::new(vescpkg_rs::MagneticFluxDensity::ZERO),
);

#[cfg_attr(target_arch = "arm", inline(never))]
fn update_trail_ahrs_and_imu_experiments(
    state: &mut FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
) {
    let ride_eligible = imu.is_ready
        && state.trail_inputs_fresh()
        && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let active_aided =
        state.trail_config.aided_ahrs_enable && state.trail_config.aided_ahrs_strength > 0.0;
    let slip_consumers_active =
        state.trail_config.slip_tc_enable || state.trail_config.auto_calibrate_ka_enable;
    let imu_exp_active = slip_consumers_active && ride_eligible;
    // Keep shadow AHRS primed for Slip TC even if active aiding is on. The active balance
    // aid still falls back during Slip TC, while this shadow can reacquire fresh evidence
    // after stock wheelslip clears without waiting for Slip TC itself to release.
    let shadow_ahrs_active = ride_eligible && (imu_exp_active || active_aided);
    let shadow_ahrs_strength = 1.0_f32;

    let accel = imu.acceleration;
    let accel_body = crate::trail::BodyAccelG::from_imu(accel);
    let gyro_body = crate::trail::BodyGyroRadS::from_imu(imu.angular_rate);
    let balance_orientation = state.balance_filter.orientation();

    // Only the unaided tracker supplies the gravity term for this cross-check.
    // The wheel-corrected attitude must not certify its own traction evidence.
    state.trail_unaided_slip = state
        .trail_shadow_ahrs
        .unaided_orientation()
        .filter(|_| shadow_ahrs_active && observer.is_primed() && !wheelslip)
        .and_then(|ori| {
            let gravity =
                crate::trail::physics::WorldAccelMps2::GRAVITY.rotate_to_body(ori.quaternion());
            let raw =
                crate::trail::physics::forward_tangent_accel(accel_body.to_mps2().sub(gravity));
            let residual = (raw - observer.a_meas_board).as_meters_per_second_squared();
            residual.is_finite().then_some(residual)
        });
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
        strength: shadow_ahrs_strength,
    });

    let imu_orientation = if let Some(active_aided_ori) = active_aided
        .then_some(state.trail_active_ahrs_orientation)
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(active_aided_ori)
    } else if let Some(aided_orientation) = state
        .trail_shadow_ahrs_output
        .valid
        .then(|| state.trail_shadow_ahrs.aided_orientation())
        .flatten()
    {
        crate::trail::ImuOrientationSource::Aided(aided_orientation)
    } else {
        crate::trail::ImuOrientationSource::Unaided(balance_orientation)
    };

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
    imu: &ImuRuntimeSnapshot,
    phase: &TransitionPhase,
    elapsed: VescSeconds,
    wheelslip: bool,
    observer: crate::trail::ObserverOutput,
    plant: super::super::TrailPlantParams,
) {
    let ride_eligible = imu.is_ready
        && state.trail_inputs_fresh()
        && crate::trail::trail_control_eligibility(phase.ride_state).is_eligible();
    let online_id_active = state.trail_config.auto_calibrate_ka_enable && ride_eligible;

    if !online_id_active {
        state.trail_online_id.reset_ride_filters();
        state.trail_online_id_output = state.trail_online_id.persisted_output(&state.trail_config);
        return;
    }

    let motor = state.trail_motor_id_sample;
    let (roll, yaw_rate) = online_id_roll_and_world_yaw_rate(state, imu, phase.imu_roll);
    let f_z_world_max = state
        .trail_imu_fast_latch
        .peek()
        .map_or(state.trail_imu_exp_output.f_z_world, |(_, f_z_max)| f_z_max);
    state.trail_online_id_output = state.trail_online_id.step(
        &state.trail_config,
        crate::trail::OnlineIdInput {
            dt: elapsed,
            eligible: online_id_active,
            observer_valid: observer.is_primed(),
            wheelslip,
            v_board: observer.v_board,
            a_meas_board: observer.a_meas_board,
            held_dir: observer.held_dir,
            i_q_meas: state.all_data_payloads.directional_motor_current(),
            torque_constant: plant.torque_constant,
            wheel_radius: plant.wheel_radius,
            yaw_rate,
            roll,
            v_bus: motor.v_bus,
            i_batt_unfiltered: motor.i_batt_unfiltered,
            foc_i_d: motor.foc_i_d,
            foc_i_q: motor.foc_i_q,
            foc_v_d: motor.foc_v_d,
            foc_v_q: motor.foc_v_q,
            electrical_speed: vescpkg_rs::ElectricalSpeed::new(phase.motor_erpm),
            foc_motor_l: state.motor_config.foc_motor_l,
            foc_motor_flux_linkage: state.motor_config.foc_motor_flux_linkage,
            foc_motor_r: state.motor_config.foc_motor_r,
            f_z_world_max: Some(f_z_world_max),
            slip_imu: state.trail_imu_exp_output.slip_imu,
        },
    );
}

fn online_id_aided_orientation(
    state: &FloatOutBoyPackageState,
) -> Option<crate::trail::KinematicsAidedOrientation> {
    state.trail_active_ahrs_orientation.or_else(|| {
        state
            .trail_shadow_ahrs_output
            .valid
            .then(|| state.trail_shadow_ahrs.aided_orientation())
            .flatten()
    })
}

pub(super) fn online_id_roll_and_world_yaw_rate(
    state: &FloatOutBoyPackageState,
    imu: &ImuRuntimeSnapshot,
    unaided_roll: Angle,
) -> (Angle, crate::trail::WorldYawRate) {
    let aided = online_id_aided_orientation(state);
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
