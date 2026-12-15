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

    fn sample(&self, pressed: bool) {
        self.fw.advance_us(2_000);
        let pad = if pressed { 2.4 } else { 0.0 };
        self.fw.set_analog_voltages(pad, pad);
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
        let events = (0..160)
            .map(|i| {
                self.sample(i >= 60);
                self.step()
            })
            .collect();
        assert_eq!(self.package.with_state(Session::is_driving), Some(true));
        events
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
fn plot_availability_preserves_commands_and_warnings_through_overrun() {
    let baseline = trace(Plot::Off);
    if std::env::var_os("KEEL_PRINT_REPLAY").is_some() {
        std::println!("TRACE={baseline:?}");
    }
    assert_eq!(trace(Plot::On), baseline);
    assert_eq!(trace(Plot::Unavailable), baseline);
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
