extern crate std;
use super::*;
use alloc::vec::Vec;
use vescpkg_rs::{
    InputVoltage,
    test_support::{FirmwareTest, TestPackage, TestWorker},
};

#[derive(Clone, Copy)]
enum Plot {
    Off,
    On,
    Unavailable,
}

#[derive(Debug, PartialEq, Eq)]
struct Event {
    stage: u8,
    current_count: usize,
    current_bits: u32,
    releases: usize,
    tones: usize,
    tone_hz: u32,
}

struct Replay<'a> {
    fw: &'a FirmwareTest,
    package: &'a TestPackage<Keel>,
    worker: TestWorker<'a, Worker>,
}

impl<'a> Replay<'a> {
    fn start(fw: &'a FirmwareTest, package: &'a TestPackage<Keel>, plot: Plot) -> Self {
        fw.set_imu_ready(true);
        fw.set_plot_available(!matches!(plot, Plot::Unavailable));
        let worker = package.worker::<Worker>().expect("registered worker");
        if !matches!(plot, Plot::Off) {
            assert!(package.dispatch_terminal(&[c"plot", c"on"]));
        }
        Self {
            fw,
            package,
            worker,
        }
    }

    fn select_controller(&mut self, decide: Option<fn(Observation) -> Current>) {
        let (generation, params) = self
            .package
            .with_state(|s| (s.generation, s.settings.board()))
            .unwrap();
        let worker = self.worker.inner_mut();
        worker.generation = generation;
        let mut ride = keel_core::ride::Ride::with_params(params);
        if let Some(decide) = decide {
            ride = ride.with_replay_controller(decide);
        }
        worker.rolling = Some(keel_core::lifecycle::Rolling::with_ride(ride));
    }

    fn sample(&self, pressed: bool) {
        let pad = if pressed { 2.4 } else { 0.0 };
        self.sample_pads(pad, pad);
    }

    fn sample_pads(&self, left: f32, right: f32) {
        self.fw.advance_us(2_000);
        self.fw.set_analog_voltages(left, right);
        assert!(self.package.dispatch_imu_read(pitch_rate_imu_sample()));
    }

    fn step(&mut self) -> Event {
        self.worker.step().expect("worker running");
        Event {
            stage: self.package.with_state(|s| s.control.stage()).unwrap(),
            current_count: self.fw.current_command_count(),
            current_bits: self.fw.commanded_current().current().as_amps().to_bits(),
            releases: self.fw.motor_release_count(),
            tones: self.fw.foc_tone_command_count(),
            tone_hz: self.fw.commanded_foc_tone_frequency().as_hertz().to_bits(),
        }
    }

    fn mount(&mut self) -> Vec<Event> {
        let events = self.play_mount();
        assert_eq!(self.package.with_state(Session::is_driving), Some(true));
        events
    }

    fn play_mount(&mut self) -> Vec<Event> {
        (0..160)
            .map(|i| {
                self.sample(i >= 60);
                self.step()
            })
            .collect()
    }
}

fn firmware() -> FirmwareTest {
    FirmwareTest::new().with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)))
}

fn trace(plot: Plot) -> Vec<Event> {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, plot);
    let mut events = replay.mount();
    assert_eq!(fw.current_command_count(), 25);
    fw.set_analog_voltages(2.4, 0.);
    fw.advance_us(2_000);
    assert!(package.dispatch_imu_read(pitch_rate_imu_sample()));
    let warning = replay.step();
    assert_eq!(warning.tones, 1);
    assert_eq!(warning.tone_hz, 340.0_f32.to_bits());
    events.push(warning);
    assert_eq!(fw.reset_timeout_count(), fw.current_command_count());
    assert_eq!(!fw.plot_points().is_empty(), matches!(plot, Plot::On));

    // Overrun the single slot beyond the driving tolerance.
    for _ in 0..4 {
        replay.sample(true);
    }
    let before = fw.current_command_count();
    let stopped = replay.step();
    assert_eq!(stopped.current_count, before);
    assert_eq!(stopped.releases, 1);
    assert_eq!(
        package.with_state(|s| s.timing.stop.wire_code()),
        Some(crate::timing::Cause::Skipped.wire_code())
    );
    events.push(stopped);
    drop(replay);
    assert!(package.stop());
    assert_eq!(fw.motor_release_count(), 1);
    events
}

#[test]
fn registered_worker_matches_standalone_rolling_through_current_reversal() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    let board = package.with_state(|s| s.settings.board()).unwrap();
    let mut reference = keel_core::lifecycle::Rolling::with_params(board);
    let mut positive = false;
    let mut negative = false;
    let mut requests = 0;
    for i in 0..260 {
        fw.advance_us(2_000);
        let pad = if i < 60 { 0.0 } else { 2.4 };
        fw.set_analog_voltages(pad, pad);
        let rate = match i {
            0..160 => 0.0,
            160..200 => 4.0,
            _ => -6.0,
        };
        assert!(package.dispatch_imu_read(imu_sample_at_pitch_rate(rate)));
        let reading = package.with_state(|s| s.reading().unwrap()).unwrap();
        let mut frame = reading.frame;
        // The fake rotor is stationary relative to the deck. The standalone
        // controller expects ground speed including the deck's rotation.
        frame.sample.speed = Speed::from_meters_per_second(
            board.radius_m() * frame.sample.rate.as_radians_per_second(),
        );
        let expected = reference.tick(frame, frame.acquired, reading.margin);
        let actual = replay.step();
        let stage = match expected {
            Decision::Waiting => IdleStage::Waiting.code(),
            Decision::Ready => IdleStage::Ready.code(),
            Decision::Settling => IdleStage::Settling.code(),
            Decision::Stopped(reason) => panic!("unexpected stop at {i}: {reason:?}"),
            Decision::Request(current) => {
                requests += 1;
                positive |= current > Current::ZERO;
                negative |= current < Current::ZERO;
                assert_eq!(
                    actual.current_bits,
                    current.as_amps().to_bits(),
                    "frame {i}"
                );
                4
            }
        };
        assert_eq!(actual.stage, stage, "frame {i}");
        assert_eq!(actual.current_count, requests, "frame {i}");
        assert_eq!(actual.releases, 0);
    }
    assert!(positive && negative);
    assert_eq!(fw.reset_timeout_count(), requests);
    drop(replay);
    assert!(package.stop());
    assert_eq!(fw.motor_release_count(), 1);
}

#[test]
fn plot_availability_preserves_commands_and_warnings_through_overrun() {
    let baseline = trace(Plot::Off);
    if std::env::var_os("KEEL_PRINT_REPLAY").is_some() {
        std::println!("TRACE={baseline:?}");
    }
    assert_eq!(trace(Plot::On), baseline);
    assert_eq!(trace(Plot::Unavailable), baseline);
}

#[test]
fn live_limit_trip_releases_before_worker_and_requires_a_fresh_mount() {
    use vescpkg_rs::{MosfetTemperature, MotorTemperature, Temperature};

    for (volts, fet, motor) in [(44., 25., 25.), (59.8, 76., 25.), (59.8, 25., 86.)] {
        let fw = firmware();
        let set_inputs = |volts, fet, motor| {
            fw.set_input_voltage_and_temperatures(
                InputVoltage::new(Voltage::from_volts(volts)),
                MosfetTemperature::new(Temperature::from_degrees_celsius(fet)),
                MotorTemperature::new(Temperature::from_degrees_celsius(motor)),
            );
        };
        let package = fw.start_package::<Keel>().unwrap();
        let mut replay = Replay::start(&fw, &package, Plot::Off);
        replay.mount();
        let commands = fw.current_command_count();
        assert!(commands > 0);
        set_inputs(volts, fet, motor);
        replay.sample(true);
        assert_eq!(fw.motor_release_count(), 1);
        assert_eq!(
            package.with_state(|s| s.control.stage()),
            Some(
                IdleStage::Stopped(Stop::Limit(
                    keel_core::lifecycle::RollingLimit::UnderVoltage
                ))
                .code()
            )
        );
        replay.step();
        set_inputs(59.8, 25., 25.);
        for _ in 0..160 {
            replay.sample(true);
            let event = replay.step();
            assert_eq!(event.current_count, commands);
            assert_eq!(event.releases, 1);
        }
        replay.mount();
        assert!(fw.current_command_count() > commands);
        drop(replay);
        assert!(package.stop());
        assert_eq!(fw.motor_release_count(), 2);
    }
}

#[test]
fn missing_imu_wakeup_releases_once_and_never_replays_current() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    let commands = fw.current_command_count();
    fw.fail_semaphore_timeout();
    fw.advance_us(10_100);
    for _ in 0..2 {
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(event.releases, 1);
    }
    assert_eq!(package.with_state(Session::is_driving), Some(false));
    drop(replay);
    assert!(package.stop());
    assert_eq!(fw.motor_release_count(), 1);
}

#[test]
fn delayed_speed_read_counts_against_callback_time_and_driving_deadline() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    let issued = fw.current_command_count();
    fw.set_timer_ticks(u32::MAX - 100);
    fw.delay_next_speed_read_us(11_000);
    replay.sample(true);
    assert_eq!(fw.motor_release_count(), 1);
    assert_eq!(package.with_state(Session::is_driving), Some(false));
    assert_eq!(replay.step().current_count, issued);
    replay.sample(false);
    assert!(package.dispatch_terminal(&[c"status"]));
    let mut buffer = [0; 256];
    let len = fw.copy_last_log(&mut buffer);
    let status = core::str::from_utf8(&buffer[..len]).unwrap();
    assert!(
        status.contains("max_work_us=0 max_callback_us=11000"),
        "{status}"
    );
    drop(replay);
    assert!(package.stop());
}

fn replay_controller(decide: Option<fn(Observation) -> Current>) -> Vec<Event> {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.select_controller(decide);
    let mut events = replay.mount();
    let status = package.dispatch_app_data(b"KEEL\x02\x00").unwrap();
    assert_eq!(status.as_bytes().unwrap().len(), 64);
    assert_eq!(fw.reset_timeout_count(), fw.current_command_count());
    let disarm = package.dispatch_app_data(b"KEEL\x02\x03").unwrap();
    assert!(disarm.as_bytes().is_some());
    assert_eq!(fw.motor_release_count(), 1);
    events.push(replay.step());
    drop(replay);
    assert!(package.stop());
    assert_eq!(fw.motor_release_count(), 1);
    events
}

#[test]
fn replay_swaps_only_the_engaged_current_decision() {
    let production = replay_controller(None);
    let alternative = replay_controller(Some(|sample| {
        assert!(sample.rate.as_radians_per_second().abs() > 0.0);
        Current::from_amps(0.25)
    }));
    assert_eq!(production.len(), alternative.len());
    assert!(
        production
            .iter()
            .any(|event| event.current_count > 0 && event.current_bits != 0.25_f32.to_bits())
    );
    for (expected, actual) in production.iter().zip(&alternative) {
        assert_eq!(actual.stage, expected.stage);
        assert_eq!(actual.current_count, expected.current_count);
        assert_eq!(actual.releases, expected.releases);
        if actual.current_count > 0 && actual.releases == 0 {
            assert_eq!(actual.current_bits, 0.25_f32.to_bits());
        }
    }
}

#[test]
fn partial_service_startup_releases_resources_before_restart() {
    let fw = firmware();
    fw.set_ws2812_fail_setup(true);
    fw.fail_semaphore_creation();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Unavailable);
    assert!(replay.worker.inner().imu_signal.is_none());
    replay.mount();
    drop(replay);
    assert_eq!(fw.motor_release_count(), 1);
    assert!(package.stop());
    assert_eq!(fw.ws2812_retained_buffer_count(), 0);
    fw.set_ws2812_fail_setup(false);
    let restarted = fw.start_package::<Keel>().unwrap();
    let worker = restarted.worker::<Worker>().unwrap();
    assert!(restarted.dispatch_terminal(&[c"status"]));
    drop(worker);
    assert!(restarted.stop());
    assert_eq!(fw.ws2812_retained_buffer_count(), 0);
    assert_eq!(fw.motor_release_count(), 1);
}

#[test]
fn unavailable_plot_retries_only_on_the_next_frame() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Unavailable);
    replay.sample(false);
    replay.step();
    fw.set_plot_available(true);
    for _ in 0..24 {
        replay.sample(false);
        replay.step();
    }
    assert!(fw.plot_points().is_empty());
    replay.sample(false);
    replay.step();
    assert_eq!(fw.plot_points().len(), 5);
    drop(replay);
    assert!(package.stop());
}

#[test]
fn alternate_controller_cannot_exceed_output_authority() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.select_controller(Some(|_| Current::from_amps(500.0)));
    let events = replay.play_mount();
    assert!(events.iter().all(|event| event.current_count == 0));
    assert!(events.iter().any(|event| event.stage == 7));
    drop(replay);
    assert!(package.stop());
}

#[test]
fn measure_host_handler_work() {
    use std::time::{Duration, Instant};
    const SAMPLES: u32 = 100;
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::On);
    replay.mount();
    let sample = pitch_rate_imu_sample();
    let mut callback = Duration::ZERO;
    let mut worker = Duration::ZERO;
    let before = fw.current_command_count();
    for _ in 0..SAMPLES {
        fw.advance_us(2_000);
        let start = Instant::now();
        assert!(package.dispatch_imu_read(sample));
        callback += start.elapsed();
        let start = Instant::now();
        replay.worker.step().unwrap();
        worker += start.elapsed();
    }
    assert_eq!(
        fw.current_command_count() - before,
        usize::try_from(SAMPLES).unwrap()
    );
    std::println!(
        "host mean over {SAMPLES} driving frames, IMU {:?}, worker {:?}",
        callback / SAMPLES,
        worker / SAMPLES
    );
    drop(replay);
    assert!(package.stop());
}

#[test]
fn firmware_brake_refreshes_timeout_and_voltage_trip_releases_before_worker() {
    use vescpkg_rs::{
        DutyCycle, ElectricalSpeed, InputCurrent, MosfetTemperature, MotorTemperature,
        TotalMotorCurrent, VehicleSpeed,
    };
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-12_265.)),
        VehicleSpeed::new(Speed::from_meters_per_second(-11.346)),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::clamped(-0.45)),
    );
    for _ in 0..125 {
        replay.sample(false);
        assert_eq!(replay.step().stage, 4);
    }
    let commands = fw.current_command_count();
    for count in 1..=3 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.stage, 13);
        assert_eq!(event.current_count, commands);
        assert_eq!(event.releases, 1);
        assert_eq!(fw.brake_current_command_count(), count);
        assert_eq!(
            fw.commanded_brake_current().current(),
            Current::from_amps(6.)
        );
        assert_eq!(fw.reset_timeout_count(), commands + count);
    }
    fw.set_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(70.)),
        MosfetTemperature::new(Temperature::from_degrees_celsius(25.)),
        MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
    );
    replay.sample(false);
    assert_eq!(fw.motor_release_count(), 2);
    assert_eq!(replay.step().stage, 7);
    assert_eq!(fw.brake_current_command_count(), 3);
    assert_eq!(fw.current_command_count(), commands);
}

fn pintv_motion(fw: &FirmwareTest, duty: f32) {
    use vescpkg_rs::{DutyCycle, ElectricalSpeed, InputCurrent, TotalMotorCurrent, VehicleSpeed};
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-10_033.)),
        VehicleSpeed::new(Speed::from_meters_per_second(-9.28)),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::clamped(duty)),
    );
}

fn pintv_positive_motion(fw: &FirmwareTest, duty: f32) {
    use vescpkg_rs::{DutyCycle, ElectricalSpeed, InputCurrent, TotalMotorCurrent, VehicleSpeed};
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(10_033.)),
        VehicleSpeed::new(Speed::from_meters_per_second(9.28)),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::clamped(duty)),
    );
}

fn pintv_slow_motion(fw: &FirmwareTest, duty: f32) {
    use vescpkg_rs::{DutyCycle, ElectricalSpeed, InputCurrent, TotalMotorCurrent, VehicleSpeed};
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-100.)),
        VehicleSpeed::new(Speed::from_meters_per_second(-0.1)),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::clamped(duty)),
    );
}

fn assert_status_contains(fw: &FirmwareTest, package: &TestPackage<Keel>, expected: &str) {
    assert!(package.dispatch_terminal(&[c"status"]));
    let mut buffer = [0; 256];
    let len = fw.copy_last_log(&mut buffer);
    let status = core::str::from_utf8(&buffer[..len]).unwrap();
    assert!(status.contains(expected), "{status}");
}

fn trace_stop_reason(package: &TestPackage<Keel>) -> u8 {
    let reply = package
        .dispatch_app_data(b"KEEL\x02\x06")
        .expect("trace summary reply");
    let bytes = reply.as_bytes().expect("trace summary packet");
    keel_protocol::TraceSummaryReply::decode(bytes)
        .expect("valid trace summary")
        .stop
}

fn assert_duty_coasting(fw: &FirmwareTest, package: &TestPackage<Keel>) {
    assert_status_contains(fw, package, "stage=7");
    assert_status_contains(fw, package, "last_limit=duty");
    assert_eq!(
        package.with_state(|session| matches!(session.control, ControlState::Coasting { .. })),
        Some(true)
    );
}

#[test]
fn pintv_duty_cut_releases_drive_and_preserves_the_original_dismount_deadline() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..12 {
        replay.sample(false);
        assert_eq!(replay.step().stage, 4);
    }
    // The capture has 24 ms from the last falling edge to Limits.
    // Duty is an injected cause because the recording lacks this field.
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(fw.motor_release_count(), 1);
    assert_eq!(replay.step().stage, 7);
    assert_duty_coasting(&fw, &package);
    pintv_motion(&fw, -0.45);
    for _ in 13..125 {
        replay.sample(false);
        replay.step();
        assert_eq!(fw.current_command_count(), commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
    replay.sample(false);
    assert_eq!(replay.step().stage, 13);
    assert_eq!(fw.brake_current_command_count(), 1);
    assert_eq!(
        fw.commanded_brake_current().current(),
        Current::from_amps(6.)
    );
    assert_eq!(fw.current_command_count(), commands);
}

#[test]
fn duty_still_blocking_at_dismount_deadline_does_not_brake_when_it_later_clears() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..12 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_eq!(fw.motor_release_count(), 1);
    assert_duty_coasting(&fw, &package);

    // Keep the sole rolling limit active through and beyond the deadline.
    for _ in 0..130 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.stage, 7);
        assert_eq!(event.current_count, commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }

    pintv_motion(&fw, -0.45);
    for _ in 0..40 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(event.releases, 1);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
    assert_eq!(
        trace_stop_reason(&package),
        keel_protocol::StopReason::Duty.id()
    );
}

#[test]
fn positive_direction_duty_cut_coasts_without_delayed_braking() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_positive_motion(&fw, 0.45);
    for _ in 0..12 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_positive_motion(&fw, 0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_duty_coasting(&fw, &package);
    for _ in 0..150 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.stage, 7);
        assert_eq!(event.current_count, commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
    pintv_positive_motion(&fw, 0.45);
    for _ in 0..40 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(event.releases, 1);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
}

#[test]
fn duty_cut_at_the_dismount_deadline_releases_once_without_later_braking() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..125 {
        replay.sample(false);
        assert_eq!(replay.step().stage, 4);
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_eq!(fw.motor_release_count(), 1);
    assert_status_contains(&fw, &package, "stage=7");
    assert_status_contains(&fw, &package, "last_limit=duty");
    let trace_reply = package
        .dispatch_app_data(b"KEEL\x02\x06")
        .expect("trace request is accepted");
    assert!(trace_reply.as_bytes().is_some());
    pintv_motion(&fw, -0.45);
    for _ in 0..150 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(event.releases, 1);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
}

#[test]
fn low_speed_duty_cut_releases_once_and_never_brakes_after_speed_recovers() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_slow_motion(&fw, -0.45);
    for _ in 0..125 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_slow_motion(&fw, -0.98);
    replay.sample(false);
    let cut = replay.step();
    assert_eq!(cut.stage, 7);
    assert_eq!(cut.releases, 1);
    let trace_reply = package
        .dispatch_app_data(b"KEEL\x02\x06")
        .expect("trace request is accepted");
    assert!(trace_reply.as_bytes().is_some());
    pintv_motion(&fw, -0.45);
    for _ in 0..150 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(event.releases, 1);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
}

#[test]
fn voltage_after_duty_cut_cancels_braking_and_recovery_does_not_restart_output() {
    use vescpkg_rs::{MosfetTemperature, MotorTemperature, Temperature};

    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..12 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_eq!(fw.motor_release_count(), 1);
    assert_duty_coasting(&fw, &package);

    fw.set_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(44.)),
        MosfetTemperature::new(Temperature::from_degrees_celsius(25.)),
        MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
    );
    replay.sample(false);
    let veto = replay.step();
    assert_eq!(veto.current_count, commands);
    assert_eq!(veto.releases, 1);
    assert_eq!(fw.brake_current_command_count(), 0);
    assert_status_contains(&fw, &package, "last_limit=under_voltage");
    assert_eq!(
        trace_stop_reason(&package),
        keel_protocol::StopReason::Duty.id()
    );

    fw.set_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(59.8)),
        MosfetTemperature::new(Temperature::from_degrees_celsius(25.)),
        MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
    );
    pintv_motion(&fw, -0.45);
    for _ in 0..140 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
    assert_eq!(fw.motor_release_count(), 1);
}

#[test]
fn simultaneous_duty_and_low_voltage_stop_keeps_the_specific_voltage_cause() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..12 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    fw.set_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(44.)),
        vescpkg_rs::MosfetTemperature::new(Temperature::from_degrees_celsius(25.)),
        vescpkg_rs::MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
    );
    replay.sample(false);
    let stopped = replay.step();
    assert_eq!(stopped.stage, 7);
    assert_eq!(stopped.current_count, commands);
    assert_eq!(stopped.releases, 1);
    assert_eq!(fw.brake_current_command_count(), 0);
    assert_status_contains(&fw, &package, "last_limit=under_voltage");
    assert_eq!(
        trace_stop_reason(&package),
        keel_protocol::StopReason::UnderVoltage.id()
    );
}

#[test]
fn brief_pad_pulse_starts_a_fresh_clear_pads_braking_interval() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..8 {
        replay.sample(false);
        replay.step();
    }
    replay.sample_pads(2.4, 0.0);
    let recontact = replay.step();
    assert_eq!(recontact.current_count, fw.current_command_count());
    for _ in 0..11 {
        replay.sample(false);
        assert_eq!(replay.step().stage, 4);
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_duty_coasting(&fw, &package);
    pintv_motion(&fw, -0.45);
    for _ in 12..125 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
    replay.sample(false);
    assert_eq!(replay.step().stage, 13);
    assert_eq!(fw.brake_current_command_count(), 1);
    assert_eq!(
        fw.commanded_brake_current().current(),
        Current::from_amps(6.)
    );
}

#[test]
fn stale_coasting_worker_cancels_pending_braking_after_later_healthy_samples() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..12 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_duty_coasting(&fw, &package);

    fw.fail_semaphore_timeout();
    fw.advance_us(10_100);
    let stale = replay.step();
    assert_eq!(stale.stage, 5);
    assert_eq!(stale.current_count, commands);
    assert_eq!(fw.brake_current_command_count(), 0);
    pintv_motion(&fw, -0.45);
    for _ in 0..150 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
}

#[test]
fn reverse_direction_during_coasting_cancels_braking_after_direction_recovers() {
    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion(&fw, -0.45);
    for _ in 0..12 {
        replay.sample(false);
        replay.step();
    }
    let commands = fw.current_command_count();
    pintv_motion(&fw, -0.98);
    replay.sample(false);
    assert_eq!(replay.step().stage, 7);
    assert_duty_coasting(&fw, &package);

    pintv_positive_motion(&fw, 0.45);
    replay.sample(false);
    let reversed = replay.step();
    assert_eq!(reversed.current_count, commands);
    assert_eq!(fw.brake_current_command_count(), 0);
    pintv_motion(&fw, -0.45);
    for _ in 0..150 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.current_count, commands);
        assert_eq!(fw.brake_current_command_count(), 0);
    }
}
