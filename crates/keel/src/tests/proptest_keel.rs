extern crate std;

use std::vec::Vec;

use keel_core::ride::{EquilibriumMode, RawBoardParams};
use keel_protocol::{StopReason, TimingReply, TraceSummaryReply, TraceTargetsReply};
use proptest::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{EepromWordOffset, FirmwareFault};

use super::*;
use crate::config_store::{
    VESC_TOOL_CONFIG_LEN, decode_image, decode_vesc_tool_config, encode_image,
    encode_vesc_tool_config, load_or_calibrate, persist,
};
use crate::leds::{
    FootpadState, LED_COUNT, LedActivity, StatusLedSnapshot, StatusLeds, encode_status_bar,
};
use crate::sample_handoff::SampleHandoff;
use crate::settings::{ConfigParseError, KeelSettings, RawElectricalLimits, SettingsSource};
use crate::timing::Timing;
use crate::trace::{Trace, TraceRequest};

const TRACE_CAPACITY: usize = (448 * 24) / 26;
const KEEL_EEPROM_START_WORD: EepromWordOffset = EepromWordOffset::from_index(112);

fn arb_keel_settings() -> impl Strategy<Value = KeelSettings> {
    (
        (
            prop_oneof![
                Just(EquilibriumMode::Physical),
                Just(EquilibriumMode::Integral),
            ],
            1_u16..=128,
            0.05_f32..=0.50,
            0.05_f32..=5.0,
            25.0_f32..=250.0,
            0.005_f32..=0.50,
            prop_oneof![Just(0.0_f32), 1e-6_f32..=30.0],
        ),
        (
            1.0_f32..=200.0,
            1.0_f32..=200.0,
            1.0_f32..=200.0,
            prop_oneof![Just(0.0_f32), 1e-6_f32..=200.0],
            1.0_f32..=140.0,
            0.5_f32..=10.0,
            0.005_f32..=0.5,
        ),
    )
        .prop_map(
            |(
                (mode, pole_pairs, radius_m, kt_nm_per_a, mass_kg, wheel_inertia_kg_m2, posture),
                (drive_a, brake_a, discharge_a, charge_a, min_v, v_span, resistance_ohm),
            )| {
                let raw_board = RawBoardParams {
                    radius_m,
                    kt_nm_per_a,
                    mass_kg,
                    wheel_inertia_kg_m2,
                    posture_gain_deg_per_grade: posture,
                    pole_pairs,
                    mode,
                };
                let raw_electrical = RawElectricalLimits {
                    drive_a,
                    brake_a,
                    discharge_a,
                    charge_a,
                    min_v,
                    max_v: min_v + v_span,
                };
                KeelSettings::parse_stored(raw_board, raw_electrical, resistance_ohm)
                    .expect("generated settings must be valid")
            },
        )
}

fn assert_settings_bit_eq(actual: KeelSettings, expected: KeelSettings) {
    let a_board = actual.board();
    let e_board = expected.board();
    assert_eq!(a_board.mode(), e_board.mode());
    assert_eq!(a_board.pole_pairs(), e_board.pole_pairs());
    assert_eq!(a_board.radius_m().to_bits(), e_board.radius_m().to_bits());
    assert_eq!(
        a_board.kt_nm_per_a().to_bits(),
        e_board.kt_nm_per_a().to_bits()
    );
    assert_eq!(a_board.mass_kg().to_bits(), e_board.mass_kg().to_bits());
    assert_eq!(
        a_board.wheel_inertia_kg_m2().to_bits(),
        e_board.wheel_inertia_kg_m2().to_bits()
    );
    assert_eq!(
        a_board.posture_gain_deg_per_grade().to_bits(),
        e_board.posture_gain_deg_per_grade().to_bits()
    );
    assert_eq!(actual.drive_a().to_bits(), expected.drive_a().to_bits());
    assert_eq!(actual.brake_a().to_bits(), expected.brake_a().to_bits());
    assert_eq!(
        actual.discharge_a().to_bits(),
        expected.discharge_a().to_bits()
    );
    assert_eq!(actual.charge_a().to_bits(), expected.charge_a().to_bits());
    assert_eq!(actual.min_v().to_bits(), expected.min_v().to_bits());
    assert_eq!(actual.max_v().to_bits(), expected.max_v().to_bits());
    assert_eq!(
        actual.resistance_ohm().to_bits(),
        expected.resistance_ohm().to_bits()
    );
}

#[derive(Clone, Copy, Debug)]
enum HandoffOp {
    Publish(u32),
    CheckPending,
    ConsumeLatest,
}

fn arb_handoff_op() -> impl Strategy<Value = HandoffOp> {
    prop_oneof![
        any::<u32>().prop_map(HandoffOp::Publish),
        Just(HandoffOp::CheckPending),
        Just(HandoffOp::ConsumeLatest),
    ]
}

fn make_reading(
    acquired: SystemInstant,
    dt_us: u32,
    pitch: f32,
    rate: f32,
    speed: f32,
    iq: f32,
) -> Reading {
    Reading {
        frame: Frame {
            sample: Observation {
                pitch: Angle::from_radians(pitch),
                rate: AngularVelocity::from_radians_per_second(rate),
                speed: Speed::from_meters_per_second(speed),
                iq: Current::from_amps(iq),
                dt: VescSeconds::from_seconds(
                    f32::from(u16::try_from(dt_us).unwrap_or(u16::MAX)) * 1e-6,
                ),
            },
            acquired,
            vertical: Acceleration::ZERO,
            roll: Angle::ZERO,
            pads: Pads::Released,
            protection: Protection::Available(Bounds::try_symmetric(7.0).unwrap()),
        },
        adc: [Voltage::ZERO; 2],
        volts: Voltage::from_volts(59.0),
        erpm: Rpm::ZERO,
        margin: Ratio::FULL,
        brake_margin: brake_margin_for(Ratio::FULL),
        duty: SignedRatio::ZERO,
        motor_temp: Temperature::from_degrees_celsius(25.0),
        fet_temp: Temperature::from_degrees_celsius(25.0),
        drive_current_limit: Current::ZERO,
        firmware_fault: FirmwareFault::None,
        config_generation: 0,
    }
}

fn arb_footpads() -> impl Strategy<Value = FootpadState> {
    prop_oneof![
        Just(FootpadState::None),
        Just(FootpadState::Left),
        Just(FootpadState::Right),
        Just(FootpadState::Both),
    ]
}

fn arb_stop_reason() -> impl Strategy<Value = Option<StopReason>> {
    prop_oneof![
        Just(None),
        Just(Some(StopReason::Timing)),
        Just(Some(StopReason::Sensor)),
        Just(Some(StopReason::Contact)),
        Just(Some(StopReason::Attitude)),
        Just(Some(StopReason::Speed)),
        Just(Some(StopReason::Bounds)),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 160, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn config_store_round_trips_eeprom_and_vesc_tool_bytes(settings in arb_keel_settings()) {
        let image = encode_image(settings);
        let decoded_image = decode_image(&image).expect("valid KL02 image");
        assert_settings_bit_eq(decoded_image, settings);

        let tool_bytes: [u8; VESC_TOOL_CONFIG_LEN] = encode_vesc_tool_config(settings);
        let decoded_tool = decode_vesc_tool_config(&tool_bytes).expect("valid VESC tool config");
        assert_settings_bit_eq(decoded_tool, settings);
    }

    #[test]
    fn config_store_rejects_any_single_bit_flip_in_eeprom_image(
        settings in arb_keel_settings(),
        byte_idx in 0_usize..64,
        bit_idx in 0_u8..8,
    ) {
        let mut image = encode_image(settings);
        image[byte_idx] ^= 1_u8 << bit_idx;
        let err = decode_image(&image).expect_err("single-bit corruption must be rejected");
        match byte_idx {
            0..=3 => prop_assert_eq!(err, ConfigParseError::InvalidSignature),
            4 => prop_assert_eq!(err, ConfigParseError::UnsupportedVersion),
            56..=59 => prop_assert_eq!(err, ConfigParseError::NonZeroReserved),
            _ => prop_assert_eq!(err, ConfigParseError::ChecksumMismatch),
        }
    }

    #[test]
    fn sample_handoff_model_holds_across_u32_wraparound(
        start_seq in prop_oneof![Just(0_u32), Just(u32::MAX - 4), any::<u32>()],
        ops in proptest::collection::vec(arb_handoff_op(), 1..80),
    ) {
        let mut handoff = SampleHandoff::<u32>::default();
        handoff.set_sequence_for_test(start_seq);
        let mut consumed = start_seq;
        let mut model_seq = start_seq;
        let mut model_latest: Option<u32> = None;

        for op in ops {
            match op {
                HandoffOp::Publish(val) => {
                    handoff.publish(val);
                    model_seq = model_seq.wrapping_add(1);
                    model_latest = Some(val);
                    prop_assert_eq!(handoff.sequence(), model_seq);
                    prop_assert_eq!(handoff.latest(), model_latest);
                }
                HandoffOp::CheckPending => {
                    let expected = model_latest.is_some() && model_seq != consumed;
                    prop_assert_eq!(handoff.has_pending(consumed), expected);
                }
                HandoffOp::ConsumeLatest => {
                    let delivery = handoff.latest_after(consumed);
                    if let Some(expected_val) = model_latest.filter(|_| model_seq != consumed) {
                        let d = delivery.expect("pending sample must be delivered");
                        prop_assert_eq!(d.value, expected_val);
                        prop_assert_eq!(d.sequence, model_seq);
                        prop_assert_eq!(d.missed, model_seq.wrapping_sub(consumed).wrapping_sub(1));
                        consumed = d.sequence;
                        prop_assert!(!handoff.has_pending(consumed));
                        prop_assert!(handoff.latest_after(consumed).is_none());
                    } else {
                        prop_assert!(delivery.is_none());
                    }
                }
            }
        }
    }

    #[test]
    fn timing_counters_and_peaks_are_monotonic_and_shift_invariant(
        start_a in prop_oneof![Just(u32::MAX - 10), Just(0_u32), any::<u32>()],
        start_b in any::<u32>(),
        steps in proptest::collection::vec(
            (0_u32..400, 0_u32..400, 0_u32..400, 200_u32..10_000, 0_u32..8, any::<bool>(), 0_u32..2_000),
            1..40,
        ),
        armed in any::<bool>(),
    ) {
        let mut timing_a = Timing::default();
        let mut timing_b = Timing::default();
        let mut cursor_a = SystemInstant::from_ticks(start_a);
        let mut cursor_b = SystemInstant::from_ticks(start_b);

        let mut prev_reply: Option<TimingReply> = None;
        for (idx, (gap_ticks, wait_ticks, age_ticks, dt_us, skipped, superseded, cb_us)) in
            steps.into_iter().enumerate()
        {
            let prev_a = cursor_a;
            let prev_b = cursor_b;
            cursor_a = cursor_a.wrapping_add(TickDuration::from_ticks(gap_ticks));
            cursor_b = cursor_b.wrapping_add(TickDuration::from_ticks(gap_ticks));

            let frame_a = make_reading(cursor_a, dt_us, 0.01, 0.0, 0.0, 0.0).frame;
            let frame_b = make_reading(cursor_b, dt_us, 0.01, 0.0, 0.0, 0.0).frame;

            let cb = VescSeconds::from_seconds(f32::from(u16::try_from(cb_us).unwrap_or(u16::MAX)) * 1e-6);
            timing_a.record_callback(cb);
            timing_b.record_callback(cb);

            timing_a.acquire(prev_a, &frame_a);
            timing_b.acquire(prev_b, &frame_b);

            let take_a = cursor_a.wrapping_add(TickDuration::from_ticks(wait_ticks));
            let take_b = cursor_b.wrapping_add(TickDuration::from_ticks(wait_ticks));
            timing_a.take(take_a, cursor_a, skipped);
            timing_b.take(take_b, cursor_b, skipped);

            let age = TickDuration::from_ticks(age_ticks);
            timing_a.finish(age, superseded);
            timing_b.finish(age, superseded);

            let count = u32::try_from(idx + 1).expect("step count fits u32");
            let bytes_a = timing_a.encode(count, armed);
            let bytes_b = timing_b.encode(count, armed);
            prop_assert_eq!(bytes_a, bytes_b);

            let reply = TimingReply::decode(&bytes_a).expect("valid timing reply");
            prop_assert!(reply.min_callback_gap_ticks <= reply.max_callback_gap_ticks);
            if let Some(prev) = prev_reply {
                prop_assert!(reply.max_callback_gap_ticks >= prev.max_callback_gap_ticks);
                prop_assert!(reply.min_callback_gap_ticks <= prev.min_callback_gap_ticks);
                prop_assert!(reply.max_period_error_us >= prev.max_period_error_us);
                prop_assert!(reply.period_errors >= prev.period_errors);
                prop_assert!(reply.max_wait_ticks >= prev.max_wait_ticks);
                prop_assert!(reply.max_age_ticks >= prev.max_age_ticks);
                prop_assert!(reply.late >= prev.late);
                prop_assert!(reply.skipped >= prev.skipped);
                prop_assert!(reply.superseded >= prev.superseded);
                prop_assert!(reply.max_worker_gap_ticks >= prev.max_worker_gap_ticks);
                prop_assert!(reply.worker_gaps >= prev.worker_gaps);
                prop_assert!(reply.callback_gaps >= prev.callback_gaps);
                prop_assert!(reply.max_sensor_period_us >= prev.max_sensor_period_us);
            }
            prev_reply = Some(reply);
        }
    }

    #[test]
    fn leds_render_bounded_pixels_and_respect_priority_order(
        fault in any::<bool>(),
        mode_kind in 0_u8..4,
        warning in any::<bool>(),
        footpads in arb_footpads(),
        battery_raw in -0.5_f32..=1.5,
        timestamp in any::<u32>(),
    ) {
        let battery = Ratio::clamped(battery_raw);
        let activity = match mode_kind {
            0 => LedActivity::Disarmed { footpads },
            1 => LedActivity::ArmedIdle { footpads },
            2 => LedActivity::Driving {
                ride_mode: false,
                warning,
                footpads,
            },
            _ => LedActivity::Driving {
                ride_mode: true,
                warning,
                footpads,
            },
        };
        let snapshot = StatusLedSnapshot::from_activity(activity, fault, battery);
        let mut pixels = [[0_u8; 3]; LED_COUNT];
        encode_status_bar(snapshot, &mut pixels);

        prop_assert_eq!(pixels.len(), LED_COUNT);
        if fault {
            prop_assert_eq!(snapshot, StatusLedSnapshot::Fault);
            prop_assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);
        } else if matches!(activity, LedActivity::Driving { warning: true, .. }) {
            prop_assert_eq!(snapshot, StatusLedSnapshot::DrivingWarning);
            prop_assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);
        } else if mode_kind == 2 {
            prop_assert_eq!(pixels, [[48, 80, 64]; LED_COUNT]);
        } else if mode_kind == 3 {
            match footpads {
                FootpadState::None | FootpadState::Both => {
                    prop_assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);
                }
                FootpadState::Left => {
                    prop_assert_eq!(&pixels[5..], &[[0, 0, 0]; 5]);
                    prop_assert!(pixels[0] != [0, 0, 0] && pixels[0] != [42, 89, 65]);
                }
                FootpadState::Right => {
                    prop_assert_eq!(&pixels[..5], &[[0, 0, 0]; 5]);
                    prop_assert!(pixels[9] != [0, 0, 0] && pixels[9] != [42, 89, 65]);
                }
            }
        }

        let mut leds = StatusLeds::new();
        prop_assert!(!leds.paint(snapshot, SystemInstant::from_ticks(timestamp)));
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn kl02_legacy_and_foreign_images_fall_back_to_calibration_and_migrate_cleanly(
        sig in any::<[u8; 4]>(),
        version in any::<u8>(),
        reserved in any::<[u8; 4]>(),
        payload_noise in proptest::collection::vec(any::<u8>(), 64),
        next_settings in arb_keel_settings(),
    ) {
        prop_assume!(&sig != b"KL02" || version != 1 || reserved != [0; 4]);

        let mut legacy = [0_u8; 64];
        legacy.copy_from_slice(&payload_noise);
        legacy[0..4].copy_from_slice(&sig);
        legacy[4] = version;
        legacy[56..60].copy_from_slice(&reserved);
        prop_assert!(decode_image(&legacy).is_err());

        let fw = FirmwareTest::new();
        fw.eeprom()
            .with_effects(fw.effects())
            .write_image_at(KEEL_EEPROM_START_WORD, &legacy)
            .expect("write legacy image");
        let loaded = load_or_calibrate(*fw.firmware(), fw.effects());
        prop_assert_eq!(loaded.source, SettingsSource::Calibrated);
        assert_settings_bit_eq(
            loaded.settings,
            KeelSettings::calibrate_from_firmware(fw.settings()),
        );

        prop_assert!(persist(*fw.firmware(), fw.effects(), next_settings));
        let migrated = load_or_calibrate(*fw.firmware(), fw.effects());
        prop_assert_eq!(migrated.source, SettingsSource::Persisted);
        assert_settings_bit_eq(migrated.settings, next_settings);
    }

    #[test]
    fn trace_ring_wraparound_paging_targets_and_freeze_immutability(
        row_count in 0_usize..900,
        extra_after_freeze in 1_usize..20,
        start_ticks in (u32::MAX - 500)..=u32::MAX,
        stop in arb_stop_reason(),
        pitch in -0.5_f32..=0.5,
        rate in -2.0_f32..=2.0,
        speed in -10.0_f32..=10.0,
        iq in -40.0_f32..=40.0,
        target_rad in prop_oneof![Just(None), (-0.3_f32..=0.3).prop_map(|v| Some(Angle::from_radians(v)))],
    ) {
        let mut trace = Trace::new().expect("allocate trace");
        prop_assert!(!trace.frozen());

        for idx in 0..row_count {
            let tick = start_ticks.wrapping_add(u32::try_from(idx * 20).expect("tick offset fits u32"));
            let acquired = SystemInstant::from_ticks(tick);
            let reading = make_reading(acquired, 2_000, pitch, rate, speed, iq);
            let prev = (idx > 0).then(|| {
                (
                    SystemInstant::from_ticks(tick.wrapping_sub(15)),
                    Current::from_amps(iq * 0.5),
                )
            });
            trace.record_with_target(reading, prev, target_rad);
        }

        if let Some(reason) = stop {
            trace.freeze(Some(reason));
        }
        let summary_bytes = trace
            .packet(TraceRequest::Summary)
            .expect("summary packet must be available");
        prop_assert!(trace.frozen());

        let summary = TraceSummaryReply::decode(&summary_bytes).expect("valid summary reply");
        let expected_rows = row_count.min(TRACE_CAPACITY);
        prop_assert_eq!(summary.offset, 0);
        prop_assert_eq!(usize::from(summary.row_count), expected_rows);
        prop_assert_eq!(summary.stopped, stop.is_some());

        let mut pages_before: Vec<[u8; 64]> = Vec::new();
        for start in (0..summary.row_count).step_by(2) {
            let page_bytes = trace
                .packet(TraceRequest::Page {
                    id: summary.id,
                    start,
                    count: 2,
                })
                .expect("in-bounds trace page");
            let page = TraceSummaryReply::decode(&page_bytes).expect("valid page reply");
            prop_assert_eq!(page.id, summary.id);
            prop_assert_eq!(page.row_count, summary.row_count);
            prop_assert_eq!(page.offset, start);
            prop_assert_eq!(page.stopped, summary.stopped);
            prop_assert_eq!(page.stop, summary.stop);
            pages_before.push(page_bytes);
        }
        prop_assert!(
            trace
                .packet(TraceRequest::Page {
                    id: summary.id,
                    start: summary.row_count,
                    count: 2,
                })
                .is_none(),
            "out-of-bounds trace page must be rejected"
        );
        prop_assert!(
            trace
                .packet(TraceRequest::Page {
                    id: summary.id.wrapping_add(1),
                    start: 0,
                    count: 2,
                })
                .is_none(),
            "mismatched trace snapshot id must be rejected"
        );

        let mut targets_before: Vec<[u8; 64]> = Vec::new();
        for offset in (0..summary.row_count).step_by(24) {
            let target_bytes = trace
                .packet(TraceRequest::Targets {
                    id: summary.id,
                    offset,
                })
                .expect("in-bounds targets page");
            let targets = TraceTargetsReply::decode(&target_bytes).expect("valid targets reply");
            prop_assert_eq!(targets.id, summary.id);
            prop_assert_eq!(targets.row_count, summary.row_count);
            prop_assert_eq!(targets.offset, offset);
            let remaining = usize::from(summary.row_count - offset).min(24);
            for slot in remaining..24 {
                let raw = i16::from_le_bytes([targets.rows[slot * 2], targets.rows[slot * 2 + 1]]);
                prop_assert_eq!(raw, i16::MIN);
            }
            targets_before.push(target_bytes);
        }
        prop_assert!(
            trace
                .packet(TraceRequest::Targets {
                    id: summary.id,
                    offset: summary.row_count,
                })
                .is_none(),
            "out-of-bounds targets page must be rejected"
        );

        // Post-freeze public recording must leave the frozen snapshot immutable.
        for extra in 0..extra_after_freeze {
            let tick = start_ticks.wrapping_add(u32::try_from((row_count + extra) * 20).expect("fit"));
            let reading = make_reading(SystemInstant::from_ticks(tick), 2_000, -pitch, -rate, -speed, -iq);
            trace.record(reading, None);
            trace.record_with_target(reading, None, Some(Angle::from_radians(0.1)));
        }

        let summary_after = trace
            .packet(TraceRequest::Summary)
            .expect("summary remains available");
        prop_assert_eq!(summary_after, summary_bytes);
        for (idx, start) in (0..summary.row_count).step_by(2).enumerate() {
            let page_bytes = trace
                .packet(TraceRequest::Page {
                    id: summary.id,
                    start,
                    count: 2,
                })
                .expect("page remains available");
            prop_assert_eq!(page_bytes, pages_before[idx]);
        }
        for (idx, offset) in (0..summary.row_count).step_by(24).enumerate() {
            let target_bytes = trace
                .packet(TraceRequest::Targets {
                    id: summary.id,
                    offset,
                })
                .expect("targets remain available");
            prop_assert_eq!(target_bytes, targets_before[idx]);
        }

        // Wrong resume ID is rejected; matching ID resets capture and invalidates the old snapshot.
        prop_assert!(
            trace
                .packet(TraceRequest::Resume {
                    id: summary.id.wrapping_add(1),
                })
                .is_none(),
            "wrong resume id must be rejected"
        );
        let ack = trace
            .packet(TraceRequest::Resume { id: summary.id })
            .expect("matching resume ack");
        prop_assert_eq!(&ack[..6], b"KEEL\x02\x08");
        prop_assert_eq!(&ack[8..12], &summary.id.to_le_bytes());
        prop_assert!(!trace.frozen());
        prop_assert!(
            trace
                .packet(TraceRequest::Page {
                    id: summary.id,
                    start: 0,
                    count: 2,
                })
                .is_none(),
            "old snapshot page must fail after resume"
        );
    }
}
