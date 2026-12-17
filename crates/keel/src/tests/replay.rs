extern crate std;
use super::*;
use alloc::vec::Vec;
use vescpkg_rs::{
    DutyCycle, InputVoltage,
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
        self.sample_pads_with_imu(left, right, pitch_rate_imu_sample());
    }

    fn sample_pads_with_imu(&self, left: f32, right: f32, sample: vescpkg_rs::ImuReadSample) {
        self.fw.advance_us(2_000);
        self.fw.set_analog_voltages(left, right);
        assert!(self.package.dispatch_imu_read(sample));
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

    fn mount_with_imu(&mut self, sample: vescpkg_rs::ImuReadSample) -> Vec<Event> {
        let events = (0..160)
            .map(|i| {
                self.fw.advance_us(2_000);
                let pad = if i >= 60 { 2.4 } else { 0.0 };
                self.fw.set_analog_voltages(pad, pad);
                assert!(self.package.dispatch_imu_read(sample));
                self.step()
            })
            .collect();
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
fn registered_footpads_require_more_than_two_volts_to_mount() {
    for voltage in [1.5, 2.0] {
        let fw = firmware();
        let package = fw.start_package::<Keel>().unwrap();
        let mut replay = Replay::start(&fw, &package, Plot::Off);
        for _ in 0..60 {
            replay.sample(false);
            replay.step();
        }
        for _ in 0..100 {
            replay.sample_pads(voltage, voltage);
            replay.step();
        }
        assert_eq!(package.with_state(Session::is_driving), Some(false));
        assert_eq!(fw.current_command_count(), 0, "{voltage} V");
        assert_eq!(
            package.with_state(|s| s.reading().unwrap().frame.pads),
            Some(Pads::Indeterminate)
        );
        drop(replay);
        assert!(package.stop());
    }

    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    for _ in 0..60 {
        replay.sample(false);
        replay.step();
    }
    for _ in 0..100 {
        replay.sample_pads(2.001, 2.001);
        replay.step();
    }
    assert_eq!(package.with_state(Session::is_driving), Some(true));
    assert!(fw.current_command_count() > 0);
    drop(replay);
    assert!(package.stop());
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
        assert_eq!(event.releases, 0);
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
    assert_eq!(fw.motor_release_count(), 1);
    assert_eq!(replay.step().stage, 7);
    assert_eq!(fw.brake_current_command_count(), 3);
    assert_eq!(fw.current_command_count(), commands);
}

#[test]
fn firmware_braking_thermal_trip_releases_and_does_not_retry_after_clear_pads() {
    use vescpkg_rs::{MosfetTemperature, MotorTemperature, Temperature};

    let fw = firmware();
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    replay.mount();
    pintv_motion_at(&fw, -11.346, -0.45);
    for _ in 0..126 {
        replay.sample(false);
        replay.step();
    }
    assert_eq!(package.with_state(|s| s.control.stage()), Some(13));
    assert_eq!(fw.brake_current_command_count(), 1);
    assert_eq!(
        fw.commanded_brake_current().current(),
        Current::from_amps(6.)
    );

    fw.set_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(59.8)),
        MosfetTemperature::new(Temperature::from_degrees_celsius(76.)),
        MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
    );
    replay.sample(false);
    assert_eq!(fw.motor_release_count(), 1);
    assert_eq!(fw.brake_current_command_count(), 1);
    assert_eq!(package.with_state(|s| s.control.stage()), Some(7));

    fw.set_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(59.8)),
        MosfetTemperature::new(Temperature::from_degrees_celsius(25.)),
        MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
    );
    for _ in 0..160 {
        replay.sample(false);
        let event = replay.step();
        assert_eq!(event.releases, 1);
        assert_eq!(fw.brake_current_command_count(), 1);
    }
    drop(replay);
    assert!(package.stop());
}

fn pintv_motion_at(fw: &FirmwareTest, speed: f32, duty: f32) {
    use vescpkg_rs::{DutyCycle, ElectricalSpeed, InputCurrent, TotalMotorCurrent, VehicleSpeed};
    let board = keel_core::ride::BoardParams::pint();
    let rpm =
        speed * f32::from(board.pole_pairs()) * 60. / (core::f32::consts::TAU * board.radius_m());
    fw.set_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(rpm)),
        VehicleSpeed::new(Speed::from_meters_per_second(speed)),
        TotalMotorCurrent::new(Current::ZERO),
        InputCurrent::new(Current::ZERO),
        DutyCycle::new(SignedRatio::clamped(duty)),
    );
}

#[test]
fn high_duty_ride_brakes_directly_after_final_clear_pad_delay_in_both_directions() {
    for (speed, duty) in [(-3., -0.98), (3., 0.98)] {
        let fw = firmware();
        let package = fw.start_package::<Keel>().unwrap();
        let mut replay = Replay::start(&fw, &package, Plot::Off);
        replay.mount();
        pintv_motion_at(&fw, speed, duty);

        // Approximate the final 9.7 ms one-zone pulse from the recording.
        for _ in 0..23 {
            replay.sample(false);
            assert_eq!(replay.step().stage, 4);
            assert_eq!(fw.motor_release_count(), 0);
            assert_eq!(fw.brake_current_command_count(), 0);
        }
        for _ in 0..5 {
            replay.sample_pads(2.4, 0.0);
            assert_eq!(replay.step().stage, 4);
            assert_eq!(fw.motor_release_count(), 0);
            assert_eq!(fw.brake_current_command_count(), 0);
        }
        for _ in 0..125 {
            replay.sample(false);
            assert_eq!(replay.step().stage, 4);
            assert_eq!(fw.motor_release_count(), 0);
            assert_eq!(fw.brake_current_command_count(), 0);
        }
        let drive_commands = fw.current_command_count();
        replay.sample(false);
        let brake = replay.step();
        assert_eq!(brake.stage, 13);
        assert_eq!(brake.current_count, drive_commands);
        assert_eq!(brake.releases, 0);
        assert_eq!(fw.brake_current_command_count(), 1);
        assert_eq!(
            fw.commanded_brake_current().current(),
            Current::from_amps(6.)
        );
    }
}

#[test]
fn duty_fade_at_75_and_85_percent_keeps_full_moving_brake_authority() {
    for speed in [-3., 3.] {
        for magnitude in [0.75_f32, 0.85] {
            let fw = firmware();
            let package = fw.start_package::<Keel>().unwrap();
            let mut replay = Replay::start(&fw, &package, Plot::Off);
            replay.mount();
            pintv_motion_at(&fw, speed, magnitude.copysign(speed));
            for _ in 0..125 {
                replay.sample(false);
                assert_eq!(replay.step().stage, 4);
                assert_eq!(fw.motor_release_count(), 0);
                assert_eq!(fw.brake_current_command_count(), 0);
            }
            let drive_commands = fw.current_command_count();
            replay.sample(false);
            let brake = replay.step();
            assert_eq!(brake.stage, 13);
            assert_eq!(brake.current_count, drive_commands);
            assert_eq!(brake.releases, 0);
            assert_eq!(fw.brake_current_command_count(), 1);
            assert_eq!(
                fw.commanded_brake_current().current(),
                Current::from_amps(6.)
            );
        }
    }
}

#[test]
fn reduced_voltage_or_thermal_margin_vetoes_braking_without_a_retry() {
    use vescpkg_rs::{MosfetTemperature, MotorTemperature, Temperature};

    for (volts, fet, motor) in [(46.5, 25., 25.), (59.8, 74., 25.)] {
        let fw = firmware();
        let package = fw.start_package::<Keel>().unwrap();
        let mut replay = Replay::start(&fw, &package, Plot::Off);
        replay.mount();
        pintv_motion_at(&fw, -3., -0.85);
        fw.set_input_voltage_and_temperatures(
            InputVoltage::new(Voltage::from_volts(volts)),
            MosfetTemperature::new(Temperature::from_degrees_celsius(fet)),
            MotorTemperature::new(Temperature::from_degrees_celsius(motor)),
        );
        for _ in 0..125 {
            replay.sample(false);
            assert_eq!(replay.step().stage, 4);
        }
        assert_eq!(
            package.with_state(|session| {
                let reading = session.reading().unwrap();
                reading.frame.pads == Pads::Released
                    && matches!(reading.frame.protection, Protection::Available(_))
                    && matches!(reading.brake_margin, BrakeMargin::Inhibited(_))
            }),
            Some(true)
        );
        let commands = fw.current_command_count();
        replay.sample(false);
        let stopped = replay.step();
        assert_ne!(stopped.stage, 13);
        assert_eq!(stopped.current_count, commands);
        assert_eq!(fw.motor_release_count(), 1);
        assert_eq!(fw.brake_current_command_count(), 0);

        fw.set_input_voltage_and_temperatures(
            InputVoltage::new(Voltage::from_volts(59.8)),
            MosfetTemperature::new(Temperature::from_degrees_celsius(25.)),
            MotorTemperature::new(Temperature::from_degrees_celsius(25.)),
        );
        pintv_motion_at(&fw, -3., -0.45);
        for _ in 0..150 {
            replay.sample(false);
            let event = replay.step();
            assert_eq!(event.current_count, commands);
            assert_eq!(event.releases, 1);
            assert_eq!(fw.brake_current_command_count(), 0);
        }
    }
}

#[test]
#[expect(
    clippy::too_many_lines,
    clippy::cast_possible_truncation,
    reason = "the simulation keeps its complete output and motion trace in one scenario"
)]
fn simulated_free_spin_braking_slows_the_wheel_without_a_release_gap() {
    use keel_sim::units::{Current as SimCurrent, Seconds};
    use keel_sim::{CurrentAuthority, Drive, FiniteCurrent, MotorLag, TimeStep};
    use vescpkg_rs::{ElectricalSpeed, InputCurrent, TotalMotorCurrent, VehicleSpeed};

    let mut prior_handoff_erpm: Option<f64> = None;
    for direction in [-1.0_f64, 1.0] {
        let fw = firmware();
        let package = fw.start_package::<Keel>().unwrap();
        let mut replay = Replay::start(&fw, &package, Plot::Off);
        let pitch = Angle::from_degrees(-3. * direction as f32);
        let half_pitch = 0.5 * pitch.as_radians();
        fw.set_imu_orientation(vescpkg_rs::ImuOrientation::from_quaternion(
            vescpkg_rs::ImuQuaternion::from_components(
                vescpkg_rs::ImuQuaternionW::new(half_pitch.cos()),
                vescpkg_rs::ImuQuaternionX::new(0.0),
                vescpkg_rs::ImuQuaternionY::new(half_pitch.sin()),
                vescpkg_rs::ImuQuaternionZ::new(0.0),
            ),
        ));
        let static_imu = static_tilt_imu_sample(pitch);
        replay.mount_with_imu(static_imu);

        let board = keel_core::ride::BoardParams::pint();
        let radius = f64::from(board.radius_m());
        let pole_pairs = f64::from(board.pole_pairs());
        let wheel_inertia = f64::from(board.wheel_inertia_kg_m2());
        let torque_per_amp = f64::from(board.kt_nm_per_a());
        let dt = TimeStep::try_new(Seconds::from_seconds(0.002)).unwrap();
        let lag = MotorLag::try_new(Seconds::from_seconds(0.04)).unwrap();
        let mut drive = Drive::<0>::default();
        let mut speed = direction * 0.25;
        let mut iq = 0.0_f64;

        let publish = |speed: f64, iq: f64| {
            let rpm = speed * pole_pairs * 60. / (core::f64::consts::TAU * radius);
            let motor_voltage = torque_per_amp * speed / radius + iq * 0.05;
            fw.set_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(rpm as f32)),
                VehicleSpeed::new(Speed::from_meters_per_second(speed as f32)),
                TotalMotorCurrent::new(Current::from_amps(iq as f32)),
                InputCurrent::new(Current::from_amps(iq as f32)),
                DutyCycle::new(SignedRatio::clamped((motor_voltage / 58.) as f32)),
            );
        };
        let advance = |drive: &mut Drive<0>, speed: &mut f64, iq: &mut f64, request: f64| {
            let omega = *speed / radius;
            let back_emf = (torque_per_amp * omega).abs();
            let current_limit = if request * *speed < 0. {
                55.
            } else {
                ((58. - back_emf) / 0.05).clamp(0., 55.)
            };
            let authority =
                CurrentAuthority::symmetric(SimCurrent::from_amps(current_limit)).unwrap();
            let requested = FiniteCurrent::try_new(SimCurrent::from_amps(request)).unwrap();
            let delivered = drive.advance(requested, authority, dt, lag);
            let acceleration = delivered.mean().as_amps() * torque_per_amp * radius / wheel_inertia;
            *speed += acceleration * 0.002;
            *iq = delivered.end().as_amps();
        };

        publish(speed, iq);
        for _ in 0..125 {
            replay.sample_pads_with_imu(0.0, 0.0, static_imu);
            assert_eq!(replay.step().stage, 4);
            assert_eq!(fw.motor_release_count(), 0);
            advance(
                &mut drive,
                &mut speed,
                &mut iq,
                f64::from(fw.commanded_current().current().as_amps()),
            );
            publish(speed, iq);
        }
        replay.sample_pads_with_imu(0.0, 0.0, static_imu);
        let handoff = replay.step();
        assert_eq!(handoff.stage, 13);
        assert!(fw.brake_current_command_count() > 0);
        assert_eq!(fw.motor_release_count(), 0);

        let handoff_speed = speed.abs();
        assert!(
            handoff_speed > 0.01,
            "wheel was not moving at handoff: {speed}"
        );
        let handoff_erpm = speed * pole_pairs * 60. / (core::f64::consts::TAU * radius);
        assert!(handoff_erpm * direction > 0.);
        if let Some(prior) = prior_handoff_erpm {
            assert!(handoff_erpm * prior < 0.);
        }
        prior_handoff_erpm = Some(handoff_erpm);
        let handoff_duty = (torque_per_amp * speed / radius + iq * 0.05) / 58.;
        let mut duty_count = fw.duty_command_count();
        let mut reached_idle_parking = false;
        let mut parking_after_steps = 0;
        for step in 0..20_000 {
            replay.sample_pads_with_imu(0.0, 0.0, static_imu);
            let prior_brake_count = fw.brake_current_command_count();
            let event = replay.step();
            assert_eq!(event.releases, 0);
            let speed_before = speed.abs();
            let previous_duty_count = duty_count;
            duty_count = fw.duty_command_count();
            let braking = duty_count == previous_duty_count;
            if braking {
                assert_eq!(fw.brake_current_command_count(), prior_brake_count + 1);
                let signed_brake =
                    -speed.signum() * f64::from(fw.commanded_brake_current().current().as_amps());
                advance(&mut drive, &mut speed, &mut iq, signed_brake);
            } else {
                reached_idle_parking = true;
                parking_after_steps = step;
                assert!(
                    speed.abs() < 0.05,
                    "parking duty began above 50 ERPM: {speed}"
                );
                break;
            }
            publish(speed, iq);
            if braking {
                assert!(speed.abs() <= speed_before + 0.05);
            }
        }
        assert!(
            reached_idle_parking,
            "firmware mock never received idle parking duty"
        );
        assert!(
            speed.abs() < handoff_speed,
            "braking did not reduce wheel speed"
        );
        std::println!(
            "direction={direction:+} handoff_erpm={handoff_erpm:+.1} handoff_duty={handoff_duty:+.3} parking_after_ms={:.1}",
            f64::from(parking_after_steps) * 2.0,
        );
        assert_eq!(fw.motor_release_count(), 0);

        for _ in 0..501 {
            publish(0., 0.);
            replay.sample(false);
            let event = replay.step();
            assert_eq!(event.releases, 0);
        }
        assert_eq!(
            package.with_state(|session| session.control.stage()),
            Some(8)
        );
    }
}

#[test]
fn registered_worker_applies_transient_support_on_rolling_loads() {
    use vescpkg_rs::{
        DirectionalMotorCurrent, DutyCycle, ElectricalSpeed, InputCurrent, Rpm, SignedRatio,
        TotalMotorCurrent, VehicleSpeed,
    };

    let fw = firmware()
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(20.0)));
    let package = fw.start_package::<Keel>().unwrap();
    let mut replay = Replay::start(&fw, &package, Plot::Off);
    let board = package.with_state(|s| s.settings.board()).unwrap();
    let mut reference = keel_core::lifecycle::Rolling::with_params(board);
    let mut baseline =
        keel_core::lifecycle::Rolling::with_ride(keel_core::ride::Ride::with_params(board));
    assert!(reference.ride().has_transient_support());
    assert!(!baseline.ride().has_transient_support());

    let publish = |speed: f32, iq: f32| {
        let rpm = speed * f32::from(board.pole_pairs()) * 60.0
            / (core::f32::consts::TAU * board.radius_m());
        fw.set_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(rpm)),
            VehicleSpeed::new(Speed::from_meters_per_second(speed)),
            TotalMotorCurrent::new(Current::from_amps(iq)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::clamped(0.35)),
        );
    };

    let level_imu = static_tilt_imu_sample(Angle::ZERO);
    let tilted_imu = static_tilt_imu_sample(Angle::from_degrees(1.0));
    let mut requests = 0_usize;
    let mut saw_divergence = false;

    for i in 0_u16..2600 {
        let (pad, speed, imu) = if i < 60 {
            (0.0, 0.0, level_imu)
        } else if i < 160 {
            (2.4, 0.0, level_imu)
        } else if i < 2410 {
            // Physically consistent 1.0 m/s^2 climb ramp under 20 A motor current -> 4.5 m/s.
            let fraction = f32::from(i - 160) / 2250.0;
            (2.4, 4.5 * fraction, level_imu)
        } else if i < 2520 {
            (2.4, 4.5, level_imu)
        } else {
            (2.4, 4.5, tilted_imu)
        };
        publish(speed, 20.0);
        replay.sample_pads_with_imu(pad, pad, imu);
        let reading = package.with_state(|s| s.reading().unwrap()).unwrap();
        let mut frame = reading.frame;
        frame.sample.speed = Speed::from_meters_per_second(
            frame.sample.speed.as_meters_per_second()
                + board.radius_m() * frame.sample.rate.as_radians_per_second(),
        );
        let expected = reference.tick(frame, frame.acquired, reading.margin);
        let base_expected = baseline.tick(frame, frame.acquired, reading.margin);
        let actual = replay.step();
        if let (Decision::Request(req), Decision::Request(base_req)) = (expected, base_expected) {
            requests += 1;
            assert_eq!(actual.current_bits, req.as_amps().to_bits(), "frame {i}");
            if (req.as_amps() - base_req.as_amps()).abs() > 0.5 {
                saw_divergence = true;
            }
        }
    }

    assert!(requests > 2000, "expected driving requests, got {requests}");
    assert!(
        saw_divergence,
        "rolling worker should apply transient load support distinct from unassisted Ride"
    );
    drop(replay);
    assert!(package.stop());
}
