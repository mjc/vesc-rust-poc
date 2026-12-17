//! Property-based tests for `vescpkg-rs`.
#![cfg(all(not(target_arch = "arm"), feature = "test-support"))]

use core::num::{NonZeroU8, NonZeroU16, NonZeroU32};
use proptest::prelude::*;
use std::collections::VecDeque;
use vescpkg_rs::{
    Angle, AngularVelocity, BeginRead, BeginWrite, BmsSample, BmsTemperature, DataRecorder,
    DataRecorderFlags, DataRecorderProtocol, DataRecorderReply, DecimatedRecordRing,
    DeferredPersistence, FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier, FixedRecordRing,
    Frequency, HapticBeatDuration, HapticPlayback, HapticPulsePattern, HapticPulsePlayer,
    HapticStrengthCurve, HapticStrengthCurveError, Ratio, ReadToken, SampleRate, SampleRateTracker,
    SampleRateTrackingPolicy, SampleRateTrackingPolicyError, SmoothSetpoint, SmoothSetpointConfig,
    SmoothSetpointDirection, SmoothSetpointMultiplier, Speed, SystemInstant, VescSeconds,
    WrappedAngleMotion, WriteOutcome, ema_alpha, ema_alpha_elapsed, haptic_strength_scale,
};

proptest! {
    #![proptest_config(ProptestConfig { cases: 96, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn persistence_command_stream_preserves_revision_and_exclusion(commands in proptest::collection::vec((0_u8..8, any::<u16>()), 0..160)) {
        let mut state = DeferredPersistence::<u16>::default();
        let mut writing = None;
        let mut reading: Option<ReadToken> = None;
        for (command, value) in commands {
            match command {
                0 => state.request(value),
                1 => if let BeginWrite::Started { token, .. } = state.begin_pending() { writing = Some(token); },
                2 | 3 => if let Some(token) = writing.take() { let outcome = if command == 2 { WriteOutcome::Stored } else { WriteOutcome::Failed }; let _ = state.finish(token, outcome); },
                4 => {
                    if reading.is_none()
                        && let BeginRead::Started(token) = state.begin_read()
                    {
                        reading = Some(token);
                    }
                }
                5 => if let Some(token) = reading.take() { let _ = state.finish_read(token); },
                6 => state.supersede(value),
                _ => state.retry_failed(),
            }
            if writing.is_some() || reading.is_some() {
                prop_assert!(matches!(state.begin_read(), BeginRead::Blocked(_)) || writing.is_none());
                if reading.is_some() { prop_assert!(matches!(state.begin_pending(), BeginWrite::Blocked(_))); }
            }
            if let Some(revision) = state.stored_revision() { prop_assert!(revision <= state.requested_revision()); }
        }
        let mut moved = Box::new(state);
        if let Some(token) = writing.take() {
            let _ = moved.finish(token, WriteOutcome::Stored);
        }
        if let Some(token) = reading.take() {
            let _ = moved.finish_read(token);
        }
        let moved_again = *moved;
        prop_assert!(
            moved_again
                .stored_revision()
                .is_none_or(|revision| revision <= moved_again.requested_revision())
        );
    }

    #[test]
    fn fixed_record_ring_matches_oldest_first_vecdeque(records in proptest::collection::vec(any::<[u8; 4]>(), 0..200), clear_at in any::<usize>()) {
        let mut ring = FixedRecordRing::<_, 4>::new([0_u8; 40]);
        let mut reference = VecDeque::new();
        for (i, record) in records.iter().enumerate() {
            if i == clear_at % (records.len().max(1)) { ring.clear(); reference.clear(); }
            prop_assert!(ring.push(record));
            if reference.len() == 10 { let _ = reference.pop_front(); }
            reference.push_back(*record);
            prop_assert_eq!(ring.len(), reference.len());
            for (index, expected) in reference.iter().enumerate() {
                prop_assert_eq!(ring.get(index), Some(*expected));
            }
        }
    }

    #[test]
    fn bms_telemetry_and_temperature_bytes_obey_checked_bounds(low in -100.0_f32..100.0, high_delta in -20.0_f32..20.0, low_temp in any::<i32>(), high_temp in any::<i32>(), age in -2.0_f32..1000.0) {
        let high = low + high_delta;
        let sample = BmsSample::try_from_telemetry(low, high, low_temp, high_temp, 0, age);
        prop_assert_eq!(sample.is_some(), low <= high && age >= 0.0);

        let temperature = BmsTemperature::from_degrees_celsius(low_temp);
        let encoded = temperature.to_config_byte();
        let clamped = low_temp.clamp(i32::from(i8::MIN), i32::from(i8::MAX));
        prop_assert_eq!(BmsTemperature::from_config_byte(encoded), BmsTemperature::from_degrees_celsius(clamped));
        prop_assert_eq!(temperature.try_to_config_byte().is_some(), (i32::from(i8::MIN)..=i32::from(i8::MAX)).contains(&low_temp));
    }

    #[test]
    fn decimated_ring_matches_manual_sample_schedule(records in proptest::collection::vec(any::<[u8; 4]>(), 0..200), factor in 1_u8..=16) {
        let mut ring = DecimatedRecordRing::<_, 4>::new([0_u8; 40], NonZeroU16::new(100).expect("nonzero"));
        ring.set_decimation(NonZeroU8::new(factor).expect("nonzero"));
        let mut expected = VecDeque::new();
        for (index, record) in records.iter().enumerate() {
            if ring.sample_due() {
                prop_assert!(ring.push(record));
                if expected.len() == 10 { let _ = expected.pop_front(); }
                expected.push_back(*record);
            }
            prop_assert_eq!(ring.len(), expected.len());
            if index % 17 == 16 {
                ring.replace_storage([0; 40]);
                expected.clear();
            }
            for (slot, value) in expected.iter().enumerate() {
                prop_assert_eq!(ring.get(slot), Some(*value));
            }
        }
    }

    #[test]
    fn filtered_slew_never_exceeds_the_requested_rate_cap(target in -720.0_f32..720.0, speed in 0.0_f32..500.0, elapsed in 0.0001_f32..0.2) {
        let mut slew = FilteredSlew::default();
        slew.configure(FilteredSlewConfig {
            time_constant: VescSeconds::from_seconds(0.1),
            engaging_time_constant: VescSeconds::from_seconds(0.1),
            disengaging_time_constant: VescSeconds::from_seconds(0.1),
            winddown_time_constant: VescSeconds::from_seconds(0.1),
        }, SampleRate::from_hertz(500.0));
        slew.update(Angle::from_degrees(target), AngularVelocity::from_degrees_per_second(speed), FilteredSlewMultiplier::ONE, VescSeconds::from_seconds(elapsed));
        prop_assert!(slew.value().as_degrees().is_finite());
        prop_assert!(slew.value().as_degrees().abs() <= speed * elapsed + 0.001);
    }
}

fn wrap_degrees_signed(degrees: f32) -> f32 {
    let wrapped = degrees.rem_euclid(360.0);
    if wrapped > 180.0 {
        wrapped - 360.0
    } else {
        wrapped
    }
}

fn maybe_bad_f32() -> impl Strategy<Value = f32> {
    prop_oneof![
        -1000.0_f32..1000.0,
        Just(0.0_f32),
        Just(-0.0_f32),
        Just(f32::NAN),
        Just(f32::INFINITY),
        Just(f32::NEG_INFINITY),
    ]
}

fn assert_data_recorder_reply(
    reply: &[u8],
    payload: &[u8],
    has_storage: bool,
    recorder: &DataRecorder<Option<[u8; 32]>, 4>,
) -> Result<(), TestCaseError> {
    prop_assert!(reply.len() >= 2);
    prop_assert_eq!(reply[0], 101);
    match reply[1] {
        41 => {
            prop_assert_eq!(reply.len(), 7);
            prop_assert_eq!(reply[2], u8::from(has_storage));
            prop_assert_eq!(reply[4], recorder.records().decimation().get());
        }
        42 => {
            prop_assert!(has_storage);
            prop_assert_eq!(reply.len(), 10);
            prop_assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
            let count = u32::from_be_bytes([reply[2], reply[3], reply[4], reply[5]]);
            prop_assert_eq!(usize::try_from(count), Ok(recorder.records().len()));
        }
        43 => {
            prop_assert!(has_storage);
            prop_assert!(!recorder.records().is_empty());
            prop_assert!(reply.len() >= 6 && reply.len() <= 26);
            prop_assert_eq!((reply.len() - 6) % 4, 0);
            prop_assert!(payload.len() >= 6 && payload[0] == 2 && payload[1] == 2);
            prop_assert_eq!(&reply[2..6], &payload[2..6]);
        }
        other => {
            return Err(TestCaseError::fail(format!(
                "unexpected recorder command id: {other}"
            )));
        }
    }
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 128, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn wrapped_angle_motion_stays_continuous_across_wrap_boundaries(
        start_deg in -180.0_f32..=180.0,
        step_degs in proptest::collection::vec(-30.0_f32..30.0, 1..32),
        elapsed_s in 0.002_f32..0.05,
        rate_limit_dps in 100.0_f32..500.0,
        smoothing_raw in 0.0_f32..=1.0,
        threshold_dps in 0.0_f32..50.0,
    ) {
        let elapsed = VescSeconds::from_seconds(elapsed_s);
        let rate_limit = AngularVelocity::from_degrees_per_second(rate_limit_dps);
        let smoothing = Ratio::clamped(smoothing_raw);
        let threshold = AngularVelocity::from_degrees_per_second(threshold_dps);
        let start = Angle::from_degrees(start_deg);
        let mut unwrapped = WrappedAngleMotion::from_parts(start, AngularVelocity::ZERO, Angle::ZERO);
        let mut wrapped = WrappedAngleMotion::from_parts(start, AngularVelocity::ZERO, Angle::ZERO);

        let mut cumulative = start_deg;
        for step in step_degs {
            cumulative += step;
            unwrapped.observe(Angle::from_degrees(cumulative), elapsed, rate_limit, smoothing, threshold);
            wrapped.observe(Angle::from_degrees(wrap_degrees_signed(cumulative)), elapsed, rate_limit, smoothing, threshold);

            let wrapped_rate = wrapped.rate().as_degrees_per_second();
            let unwrapped_rate = unwrapped.rate().as_degrees_per_second();
            prop_assert!(wrapped_rate.is_finite());
            prop_assert!(wrapped_rate.abs() <= rate_limit_dps + 1.0e-3);
            prop_assert!((wrapped_rate - unwrapped_rate).abs() < 0.5);
        }

        let mut crossing = WrappedAngleMotion::from_parts(
            Angle::from_degrees(179.9),
            AngularVelocity::ZERO,
            Angle::ZERO,
        );
        crossing.observe(
            Angle::from_degrees(-179.9),
            VescSeconds::from_seconds(0.01),
            AngularVelocity::from_degrees_per_second(1000.0),
            Ratio::FULL,
            AngularVelocity::ZERO,
        );
        prop_assert!((crossing.rate().as_degrees_per_second() - 20.0).abs() < 0.1);
        prop_assert!((crossing.aggregate().as_degrees() - 0.2).abs() < 1.0e-3);
    }

    #[test]
    fn ema_alpha_and_smooth_setpoint_stay_finite_and_bounded(
        cutoff in maybe_bad_f32(),
        rate in maybe_bad_f32(),
        elapsed in maybe_bad_f32(),
        tc_target in maybe_bad_f32(),
        tc_on in maybe_bad_f32(),
        tc_off in maybe_bad_f32(),
        tc_winddown in maybe_bad_f32(),
        on_speed in 0.0_f32..300.0,
        off_speed in 0.0_f32..300.0,
        steps in proptest::collection::vec((-180.0_f32..180.0, any::<bool>(), 0.0_f32..2.0, 0.0005_f32..0.05, any::<bool>()), 1..40),
    ) {
        let alpha = ema_alpha(Frequency::from_hertz(cutoff), SampleRate::from_hertz(rate));
        prop_assert!(alpha.is_finite());
        prop_assert!((0.0_f32..=1.0).contains(&alpha));
        if !cutoff.is_finite() || cutoff <= 0.0 || !rate.is_finite() || rate <= 0.0 {
            prop_assert_eq!(alpha.to_bits(), 0.0_f32.to_bits());
        }

        let elapsed_alpha = ema_alpha_elapsed(Frequency::from_hertz(cutoff), VescSeconds::from_seconds(elapsed));
        prop_assert!(elapsed_alpha.is_finite());
        prop_assert!((0.0_f32..=1.0).contains(&elapsed_alpha));
        if !cutoff.is_finite() || cutoff <= 0.0 || !elapsed.is_finite() || elapsed <= 0.0 {
            prop_assert_eq!(elapsed_alpha.to_bits(), 0.0_f32.to_bits());
        }

        let mut setpoint = SmoothSetpoint::default();
        let config = SmoothSetpointConfig::symmetric(
            VescSeconds::from_seconds(tc_target),
            VescSeconds::from_seconds(tc_on),
            VescSeconds::from_seconds(tc_off),
            VescSeconds::from_seconds(tc_winddown),
            AngularVelocity::from_degrees_per_second(on_speed),
            AngularVelocity::from_degrees_per_second(off_speed),
        );
        setpoint.configure(config, SampleRate::from_hertz(rate));

        let speed_cap = on_speed.max(off_speed);
        for (target_deg, forward, mult_raw, dt_s, wind_down) in steps {
            let before = setpoint.value().as_degrees();
            if wind_down {
                setpoint.wind_down();
                let after = setpoint.value().as_degrees();
                prop_assert!(after.is_finite());
                prop_assert!(after.abs() <= before.abs() + 1.0e-5);
            } else {
                let multiplier = SmoothSetpointMultiplier::from_factor(mult_raw)
                    .unwrap_or(SmoothSetpointMultiplier::ONE);
                setpoint.update(
                    Angle::from_degrees(target_deg),
                    SmoothSetpointDirection::from_forward(forward),
                    multiplier,
                    VescSeconds::from_seconds(dt_s),
                );
                let after = setpoint.value().as_degrees();
                prop_assert!(after.is_finite());
                prop_assert!((after - before).abs() <= speed_cap * dt_s * mult_raw + 1.0e-3);
            }
        }
    }

    #[test]
    fn haptic_strength_curve_validates_bounds_and_scales_monotonically(
        min_ratio in 0.0_f32..=1.0,
        curvature_ratio in 0.0_f32..=1.0,
        max_speed in 0.1_f32..200.0,
        speed_a in 0.0_f32..300.0,
        speed_b in 0.0_f32..300.0,
        bad_max_speed in prop_oneof![
            Just(0.0_f32),
            -100.0_f32..-1.0e-6,
            Just(f32::NAN),
            Just(f32::INFINITY),
            Just(f32::NEG_INFINITY),
        ],
        any_speed in maybe_bad_f32(),
    ) {
        let minimum = Ratio::clamped(min_ratio);
        let curvature = Ratio::clamped(curvature_ratio);
        prop_assert_eq!(
            HapticStrengthCurve::try_new(minimum, Speed::from_meters_per_second(bad_max_speed), curvature),
            Err(HapticStrengthCurveError::InvalidMaximumSpeed)
        );

        let curve = HapticStrengthCurve::try_new(minimum, Speed::from_meters_per_second(max_speed), curvature)
            .expect("positive finite max_speed");
        let any_scaled = haptic_strength_scale(Speed::from_meters_per_second(any_speed), curve);
        prop_assert!(any_scaled.is_finite());
        prop_assert!((0.0_f32..=1.0).contains(&any_scaled.as_ratio()));

        let (low, high) = if speed_a <= speed_b { (speed_a, speed_b) } else { (speed_b, speed_a) };
        let scaled_low = curve.scale(Speed::from_meters_per_second(low));
        let scaled_high = curve.scale(Speed::from_meters_per_second(high));
        let scaled_neg = curve.scale(Speed::from_meters_per_second(-low));
        prop_assert_eq!(scaled_low.as_ratio().to_bits(), scaled_neg.as_ratio().to_bits());
        prop_assert!(scaled_low <= scaled_high);
        prop_assert!(curve.scale(Speed::ZERO).as_ratio() >= min_ratio - 1.0e-6);
        prop_assert!((curve.scale(Speed::from_meters_per_second(max_speed)).as_ratio() - 1.0).abs() < 1.0e-4);
        prop_assert_eq!(curve.scale(Speed::from_meters_per_second(max_speed * 2.0)), Ratio::FULL);
    }

    #[test]
    fn haptic_pulse_player_preserves_transition_invariants_across_wrapping_time(
        beat_ticks in 1_u32..50_000,
        beats_count in 1_u32..=12,
        start_ticks in any::<u32>(),
        events in proptest::collection::vec((0_u8..4, 0_u32..200_000), 0..100),
    ) {
        prop_assert_eq!(HapticBeatDuration::from_ticks(0), None);
        let beat = HapticBeatDuration::from_ticks(beat_ticks).expect("nonzero beat ticks");
        let beats = NonZeroU32::new(beats_count).expect("nonzero beats");
        let half_beats = NonZeroU32::new((beats_count / 2).max(1)).expect("nonzero half beats");

        let mut player = HapticPulsePlayer::<u8>::new();
        let mut now_ticks = start_ticks;
        let mut was_playing = false;
        let mut is_idle = true;

        for (command, dt_ticks) in events {
            now_ticks = now_ticks.wrapping_add(dt_ticks);
            let requested = match command {
                0 => None,
                1 => Some(0_u8),
                2 => Some(1_u8),
                _ => Some(2_u8),
            };
            let prev_playing = was_playing;
            let prev_idle = is_idle;
            let playback = player.update(requested, SystemInstant::from_ticks(now_ticks), |kind| match kind {
                0 => HapticPulsePattern::Continuous,
                1 => HapticPulsePattern::repeating(beat, beats),
                _ => HapticPulsePattern::repeating(beat, half_beats),
            });
            match playback {
                HapticPlayback::Silent => {
                    prop_assert!(!prev_playing);
                    was_playing = false;
                }
                HapticPlayback::Stop => {
                    prop_assert!(prev_playing);
                    was_playing = false;
                }
                HapticPlayback::Play(kind) => {
                    prop_assert!(kind <= 2);
                    was_playing = true;
                    is_idle = false;
                }
            }
            if prev_idle {
                if requested == Some(0) {
                    prop_assert_eq!(playback, HapticPlayback::Play(0));
                } else if requested.is_none() {
                    prop_assert_eq!(playback, HapticPlayback::Silent);
                }
            }
            if requested.is_none() && matches!(playback, HapticPlayback::Silent | HapticPlayback::Stop) && prev_idle {
                is_idle = true;
            }
        }
    }

    #[test]
    fn sample_rate_tracker_preserves_positive_finite_rates_and_policy_invariants(
        seed_hz in 10.0_f32..2000.0,
        cutoff_hz in 0.1_f32..20.0,
        settle_secs in 1_u32..=10,
        min_rel_change in 0.0_f32..=0.5,
        start_ticks in any::<u32>(),
        ops in proptest::collection::vec(
            (
                0_u8..5,
                any::<bool>(),
                0_u32..60_000,
                prop_oneof![
                    0.0002_f32..0.05,
                    Just(0.0_f32),
                    Just(-0.01_f32),
                    Just(f32::NAN),
                    Just(f32::INFINITY),
                ],
                50.0_f32..1000.0,
            ),
            0..96,
        ),
    ) {
        prop_assert_eq!(
            SampleRateTrackingPolicy::try_new(Frequency::ZERO, NonZeroU32::MIN, Ratio::ZERO),
            Err(SampleRateTrackingPolicyError::InvalidCutoff)
        );
        let settle = NonZeroU32::new(settle_secs).expect("nonzero settle");
        let policy = SampleRateTrackingPolicy::try_new(
            Frequency::from_hertz(cutoff_hz),
            settle,
            Ratio::clamped(min_rel_change),
        )
        .expect("valid tracking policy");

        let mut now_ticks = start_ticks;
        let mut tracker = SampleRateTracker::new(
            SampleRate::from_hertz(seed_hz),
            SystemInstant::from_ticks(now_ticks),
            policy,
        );

        for (op, running, dt_ticks, dt_s, recal_hz) in ops {
            now_ticks = now_ticks.wrapping_add(dt_ticks);
            let now = SystemInstant::from_ticks(now_ticks);
            match op {
                0 | 1 => {
                    let prev_freq = tracker.frequency().as_hertz();
                    let prev_elapsed = tracker.elapsed().as_seconds();
                    tracker.update(VescSeconds::from_seconds(dt_s));
                    if !dt_s.is_finite() || dt_s <= 0.0 {
                        prop_assert_eq!(tracker.frequency().as_hertz().to_bits(), prev_freq.to_bits());
                        prop_assert_eq!(tracker.elapsed().as_seconds().to_bits(), prev_elapsed.to_bits());
                    }
                }
                2 | 3 => {
                    let prev_filter = tracker.filter_frequency();
                    if let Some(adopted) = tracker.check(running, now, policy) {
                        prop_assert!(adopted.is_finite() && adopted.is_positive());
                        prop_assert_eq!(adopted, tracker.filter_frequency());
                        let rel = (1.0 - adopted / prev_filter).abs();
                        prop_assert!(rel > min_rel_change - 1.0e-6);
                    }
                }
                _ => {
                    let next_rate = SampleRate::from_hertz(recal_hz);
                    tracker.recalibrate(next_rate, now);
                    prop_assert_eq!(tracker.frequency(), next_rate);
                }
            }
            prop_assert!(tracker.frequency().is_finite() && tracker.frequency().is_positive());
            prop_assert!(tracker.filter_frequency().is_finite() && tracker.filter_frequency().is_positive());
        }
    }

    #[test]
    fn data_recorder_wire_queries_never_panic_and_emit_bounded_replies(
        has_storage in any::<bool>(),
        reported_cap in proptest::option::of(0_usize..1000),
        ops in proptest::collection::vec((0_u8..5, proptest::collection::vec(any::<u8>(), 0..32), any::<[u8; 4]>()), 0..96),
    ) {
        let protocol = DataRecorderProtocol::<10, 26>::new(101, 41, 42, 43, [101, 0, 0, 0, 0, 0, 0, 0, 0, 9]);
        let storage = has_storage.then_some([0_u8; 32]);
        let mut recorder = DataRecorder::<Option<[u8; 32]>, 4>::new(
            storage,
            NonZeroU16::new(200).expect("nonzero sample rate"),
        );

        for (op, payload, sample_bytes) in ops {
            match op {
                0 => {
                    recorder.start();
                    prop_assert_eq!(recorder.flags().contains(DataRecorderFlags::RECORDING), has_storage);
                }
                1 => {
                    recorder.stop();
                    prop_assert!(!recorder.flags().contains(DataRecorderFlags::RECORDING));
                }
                2 => {
                    let _accepted = recorder.sample(sample_bytes);
                    prop_assert!(recorder.records().len() <= 8);
                }
                _ => {
                    let mut shadow = recorder;
                    let reply_kind = shadow.handle_request(&payload);
                    let is_control = payload.len() >= 2 && payload.first() == Some(&1);
                    if !has_storage && !is_control {
                        prop_assert_eq!(reply_kind, DataRecorderReply::None);
                    }

                    let mut replies = Vec::new();
                    recorder.reply_to_request(&payload, &protocol, reported_cap, &mut |bytes| {
                        replies.push(bytes.to_vec());
                        true
                    });
                    prop_assert!(replies.len() <= 1);
                    if let Some(reply) = replies.first() {
                        assert_data_recorder_reply(reply, &payload, has_storage, &recorder)?;
                    } else {
                        prop_assert!(
                            reply_kind == DataRecorderReply::None
                                || (matches!(reply_kind, DataRecorderReply::Data(_)) && recorder.records().is_empty())
                        );
                    }
                }
            }
        }
    }
}

#[cfg(feature = "math")]
mod ahrs_proptests {
    use proptest::prelude::*;
    use vescpkg_rs::{
        AccelerationG, AngularVelocity, AttitudeStep, AxisMahony, BodyFrame, CentripetalAttitude,
        ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
        ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuMagneticField,
        ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuOrientation, ImuQuaternion,
        ImuQuaternionW, ImuQuaternionX, ImuQuaternionY, ImuQuaternionZ, ImuReadSample, Madgwick,
        MagneticFluxDensity, MahonyPitchGain, MahonyRollGain, Ratio, Unitless, Vec3, VescSeconds,
    };

    fn make_imu_sample(accel_g: [f32; 3], gyro_rad_s: [f32; 3], period_s: f32) -> ImuReadSample {
        ImuReadSample::from_parts(
            ImuAcceleration::from_axes(
                ImuAccelerationX::new(AccelerationG::from_g(accel_g[0])),
                ImuAccelerationY::new(AccelerationG::from_g(accel_g[1])),
                ImuAccelerationZ::new(AccelerationG::from_g(accel_g[2])),
            ),
            ImuAngularRate::from_axes(
                ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(gyro_rad_s[0])),
                ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(gyro_rad_s[1])),
                ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(gyro_rad_s[2])),
            ),
            ImuMagneticField::from_axes(
                ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(1.0)),
                ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
                ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
            ),
            VescSeconds::from_seconds(period_s),
        )
    }

    fn normalize_quat(raw: [f32; 4]) -> [f32; 4] {
        let norm_sq = raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2] + raw[3] * raw[3];
        if !norm_sq.is_finite() || norm_sq <= 1.0e-4 {
            [1.0, 0.0, 0.0, 0.0]
        } else {
            let norm = norm_sq.sqrt();
            raw.map(|component| component / norm)
        }
    }

    fn quat_array(orientation: ImuOrientation) -> [f32; 4] {
        let quat = orientation.quaternion();
        [
            quat.w().as_f32(),
            quat.x().as_f32(),
            quat.y().as_f32(),
            quat.z().as_f32(),
        ]
    }

    fn assert_unit_quat(quat: [f32; 4]) -> Result<(), TestCaseError> {
        for component in quat {
            prop_assert!(component.is_finite());
        }
        let norm_sq = quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3];
        prop_assert!((norm_sq - 1.0).abs() < 1.0e-4);
        Ok(())
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 128, failure_persistence: None, .. ProptestConfig::default() })]

        #[test]
        fn centripetal_attitude_preserves_unit_norm_and_rejects_bad_dt(
            raw_q in [-10.0_f32..10.0, -10.0_f32..10.0, -10.0_f32..10.0, -10.0_f32..10.0],
            init_speed in -30.0_f32..30.0,
            steps in proptest::collection::vec(
                (
                    [-15.0_f32..15.0, -15.0_f32..15.0, -15.0_f32..15.0],
                    [-4.0_f32..4.0, -4.0_f32..4.0, -4.0_f32..4.0],
                    -30.0_f32..30.0,
                    0.0005_f32..=0.02,
                ),
                1..48,
            ),
            bad_dt in prop_oneof![
                Just(0.0_f32),
                -10.0_f32..-1.0e-6,
                0.020_01_f32..10.0,
                Just(f32::NAN),
                Just(f32::INFINITY),
                Just(f32::NEG_INFINITY),
            ],
        ) {
            let unit_q = normalize_quat(raw_q);

            let mut uninit = CentripetalAttitude::default();
            prop_assert_eq!(uninit.step([0.0; 3], [0.0, 0.0, 1.0], 0.0, bad_dt, unit_q), AttitudeStep::Rejected);
            prop_assert!(!uninit.is_initialized());

            let mut attitude = CentripetalAttitude::default();
            prop_assert!(attitude.sync(unit_q, init_speed));
            prop_assert!(attitude.is_initialized());
            assert_unit_quat(attitude.quaternion())?;

            for (gyro, accel, speed, dt) in steps {
                match attitude.step(gyro, accel, speed, dt, unit_q) {
                    AttitudeStep::Updated(estimate) => {
                        prop_assert!(estimate.pitch_rad.is_finite());
                        prop_assert!(estimate.roll_rad.is_finite());
                        prop_assert!(estimate.vertical_mps2.is_finite());
                        prop_assert!(estimate.pitch_rate_rad_s.is_finite());
                    }
                    AttitudeStep::Rejected => {
                        return Err(TestCaseError::fail("valid centripetal step rejected"));
                    }
                }
                assert_unit_quat(attitude.quaternion())?;
            }

            let saved_q = attitude.quaternion();
            prop_assert!(!attitude.update([0.5, -0.3, 0.2], [0.0, 0.0, 1.0], 2.0, bad_dt, unit_q));
            prop_assert_eq!(attitude.quaternion().map(f32::to_bits), saved_q.map(f32::to_bits));
            prop_assert_eq!(
                attitude.step([0.5, -0.3, 0.2], [0.0, 0.0, 1.0], 2.0, bad_dt, unit_q),
                AttitudeStep::Rejected
            );
            prop_assert_eq!(attitude.quaternion().map(f32::to_bits), saved_q.map(f32::to_bits));
        }

        #[test]
        fn madgwick_and_axis_mahony_preserve_unit_norm_and_reject_non_finite(
            beta in 0.0_f32..2.0,
            pitch_gain in 0.0_f32..5.0,
            roll_gain in 0.0_f32..5.0,
            accel_smoothing in 0.0_f32..=1.0,
            confidence_falloff in 0.0_f32..2.0,
            steps in proptest::collection::vec(
                (
                    [-4.0_f32..4.0, -4.0_f32..4.0, -4.0_f32..4.0],
                    [-15.0_f32..15.0, -15.0_f32..15.0, -15.0_f32..15.0],
                    0.0005_f32..=0.05,
                ),
                1..48,
            ),
            bad_scalar in prop_oneof![Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY)],
            bad_dt in prop_oneof![
                Just(0.0_f32),
                -1.0_f32..-1.0e-6,
                Just(f32::NAN),
                Just(f32::INFINITY),
                Just(f32::NEG_INFINITY),
            ],
        ) {
            let mut madgwick = Madgwick::with_beta(beta).expect("non-negative finite beta");
            let mut mahony = AxisMahony::default();
            mahony.configure(MahonyPitchGain::new(pitch_gain), MahonyRollGain::new(roll_gain));
            let smoothing = Ratio::clamped(accel_smoothing);

            for (accel, gyro, dt) in steps {
                let sample = make_imu_sample(accel, gyro, dt);
                madgwick.update(sample);
                mahony.update(sample, smoothing, confidence_falloff);
                assert_unit_quat(quat_array(madgwick.orientation()))?;
                assert_unit_quat(quat_array(mahony.orientation()))?;
            }

            let saved_madgwick = quat_array(madgwick.orientation());
            let saved_mahony = quat_array(mahony.orientation());
            let bad_gyro_sample = make_imu_sample([0.0, 0.0, 1.0], [bad_scalar, 0.1, -0.2], 0.01);
            let bad_dt_sample = make_imu_sample([0.0, 0.0, 1.0], [0.2, -0.1, 0.3], bad_dt);

            for bad_sample in [bad_gyro_sample, bad_dt_sample] {
                madgwick.update(bad_sample);
                mahony.update(bad_sample, smoothing, confidence_falloff);
                prop_assert_eq!(quat_array(madgwick.orientation()).map(f32::to_bits), saved_madgwick.map(f32::to_bits));
                prop_assert_eq!(quat_array(mahony.orientation()).map(f32::to_bits), saved_mahony.map(f32::to_bits));
            }
        }

        #[test]
        fn vec3_rotation_preserves_norm_and_round_trips_for_unit_quaternions(
            raw_q in [-10.0_f32..10.0, -10.0_f32..10.0, -10.0_f32..10.0, -10.0_f32..10.0],
            vec_raw in [-50.0_f32..50.0, -50.0_f32..50.0, -50.0_f32..50.0],
            bad_component in prop_oneof![
                Just(0.0_f32),
                Just(f32::NAN),
                Just(f32::INFINITY),
                Just(f32::NEG_INFINITY),
            ],
        ) {
            let [qw, qx, qy, qz] = normalize_quat(raw_q);
            let unit_q = ImuQuaternion::from_components(
                ImuQuaternionW::new(qw),
                ImuQuaternionX::new(qx),
                ImuQuaternionY::new(qy),
                ImuQuaternionZ::new(qz),
            );
            let body_vec = Vec3::<BodyFrame, Unitless>::new(vec_raw);
            let world_vec = body_vec
                .try_rotate_to_world(unit_q)
                .expect("normalized quaternion rotates to world");
            prop_assert!(world_vec.is_finite());
            prop_assert!(
                (world_vec.norm_sq() - body_vec.norm_sq()).abs()
                    <= 1.0e-3 * body_vec.norm_sq().max(1.0)
            );

            let round_trip = world_vec
                .try_rotate_to_body(unit_q)
                .expect("normalized quaternion rotates back to body");
            for (orig, back) in body_vec.as_array().into_iter().zip(round_trip.as_array()) {
                prop_assert!((orig - back).abs() <= 1.0e-3 * orig.abs().max(1.0));
            }

            let invalid_q = ImuQuaternion::from_components(
                ImuQuaternionW::new(bad_component),
                ImuQuaternionX::new(0.0),
                ImuQuaternionY::new(0.0),
                ImuQuaternionZ::new(0.0),
            );
            prop_assert_eq!(body_vec.try_rotate_to_world(invalid_q), None);
            prop_assert_eq!(world_vec.try_rotate_to_body(invalid_q), None);
        }
    }
}
