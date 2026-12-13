//! End-to-end coverage for the package attribute macro.
#![forbid(unsafe_code)]
#![deny(warnings, clippy::pedantic)]
#![cfg(feature = "config-derive")]

use core::sync::atomic::{AtomicUsize, Ordering};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    AppReadings, AppSimulator, ElectricalSpeed, EventQueue, ImuAcceleration, ImuAccelerationX,
    ImuAccelerationY, ImuAccelerationZ, ImuAngularRate, ImuAngularRatePitch, ImuAngularRateRoll,
    ImuAngularRateYaw, ImuMagneticField, ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ,
    ImuReadSample, MetricSlot, Reading, VescInputs, VescMessage, VescSeconds, Voltage,
};

static STOP_CALLS: AtomicUsize = AtomicUsize::new(0);
static COUNTER_STOP_CALLS: AtomicUsize = AtomicUsize::new(0);

#[vescpkg_rs::package(library, package_type = PingPackage)]
mod ping {
    #[raw_request]
    fn respond(request: &[u8]) -> Option<&[u8]> {
        (request == b"ping").then_some(&b"pong"[..])
    }
}

#[vescpkg_rs::package(library, package_type = CounterPackage)]
mod counter {
    #[state]
    #[derive(Default)]
    /// Mutable state for the raw request fixture.
    pub struct Counter {
        value: u8,
    }

    #[raw_request]
    fn increment(state: &mut Counter, request: &[u8], reply: &mut ::vescpkg_rs::AppDataReply<'_>) {
        if request == b"increment" {
            state.value = state.value.saturating_add(1);
            let _ = reply.write(&[state.value]);
        }
    }

    #[periodic(ms = 20, working_area = 4096)]
    fn update(_state: &mut Counter) {}

    #[stop]
    fn stop(_state: &mut Counter) {
        super::COUNTER_STOP_CALLS.fetch_add(1, super::Ordering::SeqCst);
    }
}

#[vescpkg_rs::package(library)]
mod dashboard {
    use super::*;

    #[choice]
    #[repr(u8)]
    /// A dashboard display mode.
    pub enum Mode {
        /// Disable dashboard output.
        #[label("Off")]
        #[default]
        Off = 0,
    }

    #[settings(preview = true, check = Self::validate)]
    /// Dashboard configuration.
    pub struct Preferences {
        #[setting(default = 4000, min = 100, max = 20_000)]
        /// Electrical speed threshold.
        pub erpm_limit: u16,
        #[setting(default = 40.0, min = 0.0, max = 100.0)]
        /// Battery cutoff threshold.
        pub cutoff: f32,
        #[setting(default = 48.0, min = 0.0, max = 100.0)]
        /// Battery warning threshold.
        pub warning: f32,
    }

    impl Preferences {
        fn validate(&self) -> Result<(), vescpkg_rs::ConfigError> {
            if self.cutoff < self.warning {
                Ok(())
            } else {
                Err(vescpkg_rs::ConfigError::InvalidValue("cutoff"))
            }
        }
    }

    #[derive(VescInputs)]
    /// Signals sampled by the dashboard update.
    pub struct Signals {
        #[required]
        /// Electrical motor speed.
        pub erpm: Reading<ElectricalSpeed>,
        #[required]
        /// Filtered battery voltage.
        pub battery: Reading<Voltage>,
    }

    #[telemetry]
    /// Dashboard measurements.
    pub struct Live {
        #[metric(id = 1, name = "motor.erpm")]
        /// Electrical motor speed telemetry.
        pub erpm: MetricSlot<f32>,
        #[metric(id = 2, name = "battery.voltage")]
        /// Battery voltage telemetry.
        pub voltage: MetricSlot<f32>,
        #[metric(id = 3, name = "battery.filtered")]
        /// Filtered battery voltage telemetry.
        pub filtered: MetricSlot<f32>,
    }

    #[events(capacity = 8)]
    /// Dashboard events.
    pub enum Alert {
        /// Speed threshold exceeded.
        #[event(id = 1)]
        SpeedExceeded,
        /// Battery voltage is low.
        #[event(id = 2)]
        LowBattery,
    }

    #[request(id = 0x4101, reply = StatusReply)]
    /// Query dashboard state.
    pub struct GetStatus {
        #[field]
        /// Whether any samples have been processed.
        pub sampled: bool,
    }

    #[message(id = 0x4102)]
    #[derive(Debug, PartialEq)]
    /// Dashboard status response.
    pub struct StatusReply {
        #[field]
        /// Whether any samples have been processed.
        pub sampled: bool,
    }

    #[request(id = 0x4103, reply = Accepted)]
    #[derive(Clone, Copy)]
    /// Set the dashboard speed threshold.
    pub struct SetAlert {
        #[field]
        /// New electrical speed threshold.
        pub erpm_limit: u16,
    }

    #[message(id = 0x4104)]
    #[derive(Debug, PartialEq)]
    /// Acknowledgement of a settings update.
    pub struct Accepted {
        #[field]
        /// Whether the settings update was accepted.
        pub accepted: bool,
    }

    #[request(id = 0x4105, reply = Accepted)]
    /// Check read-only settings access.
    pub struct CheckSettings {
        #[field]
        /// Request marker.
        pub marker: bool,
    }

    #[state]
    #[derive(Default)]
    /// Dashboard live state.
    pub struct Dashboard {
        /// Whether a periodic sample has been processed.
        pub sampled: bool,
        mode: Mode,
    }

    #[periodic(ms = 100)]
    fn update(
        state: &mut Dashboard,
        signals: &Signals,
        update: &mut vescpkg_rs::Update<'_, Preferences, Live, EventQueue<Alert, 8>>,
    ) {
        let _ = state.mode;
        if let Ok(speed) = signals.erpm {
            let erpm = speed.value.as_revolutions_per_minute();
            update.telemetry().erpm.set(erpm);
            state.sampled = true;
            if erpm > f32::from(update.settings().erpm_limit) {
                let _ = update.emit(Alert::SpeedExceeded);
            }
        }
        if let Ok(voltage) = signals.battery {
            let volts = voltage.value.as_volts();
            update.telemetry().voltage.set(volts);
            update.telemetry().filtered.set(volts);
            if volts < update.settings().warning {
                let _ = update.emit(Alert::LowBattery);
            }
        }
    }

    #[handle]
    fn status(state: &Dashboard, _request: GetStatus) -> Option<StatusReply> {
        state.sampled.then_some(StatusReply { sampled: true })
    }

    #[handle]
    fn set_alert(settings: &mut vescpkg_rs::Settings<Preferences>, request: SetAlert) -> Accepted {
        let accepted = settings
            .edit(|candidate| candidate.erpm_limit = request.erpm_limit)
            .is_ok();
        Accepted { accepted }
    }

    #[handle]
    fn check_settings(settings: &Preferences, _request: CheckSettings) -> Accepted {
        Accepted {
            accepted: settings.cutoff < settings.warning,
        }
    }
}

#[vescpkg_rs::package(library)]
mod workers {
    use super::*;

    #[state]
    #[derive(Default)]
    /// State shared by the package workers and IMU callback.
    pub struct WorkerState {
        /// Number of worker startup calls.
        pub starts: u8,
        /// Number of IMU samples received.
        pub samples: u8,
    }

    #[periodic(ms = 25, working_area = 4096, name = "primary")]
    fn primary(_state: &mut WorkerState) {}

    #[worker_start(primary)]
    fn primary_start(context: &mut vescpkg_rs::ThreadContext<WorkerState>) {
        let _ = context.with_state_mut(|state| state.starts = state.starts.saturating_add(1));
    }

    #[periodic(ms = 50, working_area = 3072, schedule = fixed_rate)]
    fn secondary(_state: &mut WorkerState) {}

    #[worker_start(secondary)]
    fn secondary_start(state: &mut WorkerState) {
        state.starts = state.starts.saturating_add(1);
    }

    #[imu]
    fn on_imu(state: &mut WorkerState, _sample: ImuReadSample) {
        state.samples = state.samples.saturating_add(1);
    }

    #[stop]
    fn stop(_state: &mut WorkerState) {
        STOP_CALLS.fetch_add(1, Ordering::SeqCst);
    }
}

#[test]
fn stateless_raw_package_runs_through_firmware_test() {
    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<ping::PingPackage>().unwrap();
    assert_eq!(
        package
            .app_data::<ping::PingPackage>(b"ping")
            .unwrap()
            .reply(),
        Some(&b"pong"[..])
    );
    assert_eq!(
        package.app_data::<ping::PingPackage>(b"").unwrap().reply(),
        None
    );
    assert!(package.stop());
}

#[test]
fn stateful_raw_route_mutates_package_state() {
    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<counter::CounterPackage>().unwrap();
    assert_eq!(firmware.thread_spawn_count(), 1);
    assert_eq!(
        package
            .app_data::<counter::CounterPackage>(b"increment")
            .unwrap()
            .reply(),
        Some(&[1][..])
    );
    assert_eq!(
        package
            .app_data::<counter::CounterPackage>(b"increment")
            .unwrap()
            .reply(),
        Some(&[2][..])
    );
    assert!(package.stop());
    assert_eq!(COUNTER_STOP_CALLS.load(Ordering::SeqCst), 1);
}

#[test]
fn dashboard_periodic_updates_messages_and_settings_share_state() {
    let mut simulator = AppSimulator::<dashboard::App>::new();
    assert_eq!(
        simulator
            .send_message::<_, dashboard::StatusReply>(&dashboard::GetStatus { sampled: false })
            .unwrap(),
        None
    );
    simulator.step_readings(
        100,
        AppReadings {
            electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(8_000.0)),
            battery_voltage: Some(vescpkg_rs::InputVoltage::new(Voltage::from_volts(45.0))),
            ..AppReadings::default()
        },
    );
    assert_eq!(
        simulator
            .send_message::<_, dashboard::StatusReply>(&dashboard::GetStatus { sampled: false })
            .unwrap(),
        Some(dashboard::StatusReply { sampled: true })
    );
    assert_eq!(
        simulator
            .send_message::<_, dashboard::Accepted>(&dashboard::SetAlert { erpm_limit: 9_000 })
            .unwrap(),
        Some(dashboard::Accepted { accepted: true })
    );
    assert_eq!(simulator.settings().erpm_limit, 9_000);
    assert_eq!(simulator.settings().cutoff.to_bits(), 40.0_f32.to_bits());
    assert_eq!(simulator.settings().warning.to_bits(), 48.0_f32.to_bits());
    assert_eq!(
        simulator
            .send_message::<_, dashboard::Accepted>(&dashboard::CheckSettings { marker: true })
            .unwrap(),
        Some(dashboard::Accepted { accepted: true })
    );
    assert!(
        simulator
            .settings_mut()
            .edit(|settings| settings.cutoff = 52.0)
            .is_err()
    );
    let snapshot = simulator.snapshots().last().copied().unwrap();
    assert_eq!(snapshot.outputs.telemetry_name(0), Some("motor.erpm"));
    assert_eq!(snapshot.outputs.telemetry_name(1), Some("battery.voltage"));
    assert_eq!(snapshot.outputs.telemetry_name(2), Some("battery.filtered"));
    assert_eq!(snapshot.outputs.event_name(0), Some("SpeedExceeded"));
    assert_eq!(snapshot.outputs.event_name(1), Some("LowBattery"));

    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<dashboard::Package>().unwrap();
    let mut request = vec![0; dashboard::GetStatus::LEN];
    dashboard::GetStatus { sampled: false }
        .encode(&mut request)
        .unwrap();
    assert_eq!(
        package
            .app_data::<dashboard::Package>(&request)
            .unwrap()
            .reply(),
        None
    );
    package
        .with_state_mut(|runtime| runtime.state.sampled = true)
        .unwrap();
    let response_outcome = package.app_data::<dashboard::Package>(&request).unwrap();
    let response = response_outcome.reply().unwrap();
    assert_eq!(
        dashboard::StatusReply::decode(response).unwrap(),
        dashboard::StatusReply { sampled: true }
    );
    let mut alert_request = vec![0; dashboard::SetAlert::LEN];
    dashboard::SetAlert { erpm_limit: 9_500 }
        .encode(&mut alert_request)
        .unwrap();
    let alert_outcome = package
        .app_data::<dashboard::Package>(&alert_request)
        .unwrap();
    let alert_reply = alert_outcome.reply().unwrap();
    assert_eq!(
        dashboard::Accepted::decode(alert_reply).unwrap(),
        dashboard::Accepted { accepted: true }
    );
    assert_eq!(
        package.with_state(|runtime| runtime.settings.erpm_limit),
        Some(9_500)
    );
    assert!(package.stop());
}

#[test]
fn workers_start_and_imu_callback_are_registered() {
    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<workers::Package>().unwrap();
    assert_eq!(firmware.thread_spawn_count(), 2);
    let sample = ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::from_g(0.0),
            ImuAccelerationY::from_g(0.0),
            ImuAccelerationZ::from_g(1.0),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::from_degrees_per_second(0.0),
            ImuAngularRatePitch::from_degrees_per_second(0.0),
            ImuAngularRateYaw::from_degrees_per_second(0.0),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::from_microteslas(0.0),
            ImuMagneticFieldY::from_microteslas(0.0),
            ImuMagneticFieldZ::from_microteslas(0.0),
        ),
        VescSeconds::from_seconds(0.01),
    );
    assert_eq!(package.imu_read::<workers::Package>(sample), Some(1));
    assert_eq!(package.with_state(|state| state.samples), Some(1));
    assert!(package.stop());
    assert_eq!(STOP_CALLS.load(Ordering::SeqCst), 1);
}
