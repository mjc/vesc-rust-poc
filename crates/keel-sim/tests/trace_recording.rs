//! Integration tests for importing shared Keel recordings into the simulator.

use keel_sim::recording::TraceRecording;
use vescpkg_rs_units::mechanics::{Current, Seconds};

const TRACE_CSV: &str = "# snapshot_id=42 count=3 stop_stage=false stop_reason=0\ntime_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v\n4294967280,0.002,, -0.25,-0.1,1.5,100,-3,2,1.2,1.3\n44,0.002,3,0.5,0.2,-2,-200,4,-5,2.1,2.2\n64,0.002,4,-0.75,-0.3,3,300,-6,7,3.1,3.2\n";

#[test]
fn recording_import_preserves_signs_identity_and_wrapping_time_order() {
    let recording = TraceRecording::from_csv(TRACE_CSV).expect("valid fixture");

    assert_eq!(recording.snapshot_id(), 42);
    assert_eq!(recording.samples().len(), 3);

    let [first, second, third] = recording.samples() else {
        panic!("fixture row count");
    };
    assert_eq!(first.row_index, 0);
    assert_eq!(second.row_index, 1);
    assert_eq!(third.row_index, 2);
    assert_eq!(first.time, Seconds::from_seconds(0.0));
    assert_eq!(second.time, Seconds::from_seconds(0.006));
    assert_eq!(third.time, Seconds::from_seconds(0.008));
    assert!(
        (second.sample_period.unwrap().as_seconds() - 0.002).abs() < 1e-9,
        "recorded period remains distinct from the 6 ms gap"
    );
    assert_eq!(first.measured_motor_current, Current::from_amps(-3.0));
    assert_eq!(first.commanded_motor_current, Current::from_amps(2.0));
    assert_eq!(first.command_age_ticks, None);
    assert_eq!(first.command_time, None);
    assert_eq!(first.target_pitch, None);
    assert_eq!(second.command_age_ticks, Some(3));
    assert!((second.speed.as_meters_per_second() + 2.0).abs() < 1e-9);
    assert!((second.pitch.as_radians() - 0.5).abs() < 1e-9);
}

#[test]
fn recording_import_accepts_legacy_header_and_reports_unknown_versions() {
    let legacy =
        "time_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a\n10,0.1,0.2,1,100,-2,3\n";
    let recording = TraceRecording::from_csv(legacy).expect("legacy header remains supported");
    assert_eq!(recording.snapshot_id(), 0);
    assert_eq!(recording.samples().len(), 1);
    assert_eq!(recording.samples()[0].sample_period, None);
    assert_eq!(recording.samples()[0].command_age_ticks, None);

    let unsupported =
        "# keel_trace_version=99\ntime_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a\n";
    let error = TraceRecording::from_csv(unsupported).expect_err("unknown version rejected");
    assert!(
        error
            .to_string()
            .contains("unsupported Keel trace CSV version 99")
    );

    let ambiguous_clock = "time_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a\n0,0,0,0,0,0,0\n4294967295,0,0,0,0,0,0\n";
    let error = TraceRecording::from_csv(ambiguous_clock).expect_err("ambiguous rollover rejected");
    assert!(error.to_string().contains("ambiguous clock ordering"));
}

#[test]
fn aligned_v2_import_keeps_target_sign_and_command_time_before_capture_start() {
    let csv = "# keel_trace_version=2\n# snapshot_id=7 count=3 stop_stage=false stop_reason=0\ntime_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v,elapsed_s,cmd_time_s,target_pitch_rad\n100,0.002,20,0.1,0,0,0,0,0,,,0.0,-0.002,-0.125\n120,0.002,,0.2,0,0,0,0,0,,,0.002,,\n140,0.002,65534,0.3,0,0,0,0,0,,,0.004,,0.25\n";
    let recording = TraceRecording::from_csv(csv).expect("valid aligned v2 fixture");
    let [first, second, third] = recording.samples() else {
        panic!("fixture row count");
    };
    assert_eq!(
        first.target_pitch,
        Some(vescpkg_rs_units::mechanics::Angle::from_radians(-0.125))
    );
    assert_eq!(first.command_time, Some(Seconds::from_seconds(-0.002)));
    assert_eq!(second.command_time, None);
    assert_eq!(third.command_time, None);
    assert_eq!(
        third.target_pitch,
        Some(vescpkg_rs_units::mechanics::Angle::from_radians(0.25))
    );
}

#[test]
fn aligned_output_markers_import_as_typed_brake_and_park_state() {
    let csv = "# keel_trace_version=2\n# snapshot_id=8 count=2 stop_stage=true stop_reason=8\ntime_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v,elapsed_s,cmd_time_s,target_pitch_rad,brake_a,park_zero_duty\n100,0.002,10,0.1,0,0,0,2,0,,,0.0,-0.001,,6.000,\n120,0.002,10,0.1,0,0,0,0,0,,,0.002,0.001,,,true\n";
    let recording = TraceRecording::from_csv(csv).expect("valid aligned output marker fixture");
    let [braking, parked] = recording.samples() else {
        panic!("fixture row count");
    };
    assert_eq!(braking.target_pitch, None);
    assert_eq!(braking.brake_current, Some(Current::from_amps(6.0)));
    assert_eq!(braking.park_zero_duty, None);
    assert_eq!(braking.measured_motor_current, Current::from_amps(2.0));
    assert_eq!(braking.commanded_motor_current, Current::from_amps(0.0));
    assert_eq!(braking.command_time, Some(Seconds::from_seconds(-0.001)));
    assert_eq!(parked.target_pitch, None);
    assert_eq!(parked.brake_current, None);
    assert_eq!(parked.park_zero_duty, Some(true));
}
