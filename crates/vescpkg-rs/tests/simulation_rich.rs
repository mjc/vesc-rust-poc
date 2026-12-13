//! Rich simulator replay and built-in scenario integration coverage.
#![cfg(not(target_arch = "arm"))]

use vescpkg_rs::{
    AppContext, AppInputs, AppReadings, AppSimulator, CsvRideReplay, SimulationScenario, VescApp,
};
#[cfg(feature = "config-derive")]
use vescpkg_rs::{Settings, VescConfig};

#[derive(Default)]
struct Probe {
    seen: Vec<AppReadings>,
    deltas: Vec<u128>,
}
impl VescApp for Probe {
    fn start() -> Self {
        Self::default()
    }
    fn update_with_context(&mut self, ctx: &mut AppContext<'_>) {
        let r = ctx.readings();
        assert_eq!(ctx.motor().current(), r.motor_current);
        assert_eq!(ctx.battery().current(), r.battery_current);
        assert_eq!(ctx.imu().orientation(), r.imu_orientation);
        self.seen.push(r);
        self.deltas.push(ctx.clock().delta.as_millis());
    }
}

#[cfg(feature = "config-derive")]
#[derive(Debug, PartialEq, VescConfig)]
struct SimConfig {
    #[vesc(default = 1.0, min = 0.0, max = 10.0)]
    gain: f32,
}

#[cfg(feature = "config-derive")]
struct ConfiguredProbe {
    settings: Settings<SimConfig>,
}

#[cfg(feature = "config-derive")]
impl VescApp for ConfiguredProbe {
    fn start() -> Self {
        Self {
            settings: Settings::default(),
        }
    }
}

#[cfg(feature = "config-derive")]
vescpkg_rs::vesc_app!(
    ConfiguredProbePackage,
    state = ConfiguredProbe,
    config = (settings, SimConfig),
    library
);

#[test]
fn rich_and_legacy_csv_parse_and_replay() {
    let csv = "timestamp_ms,gyro_yaw_rps,battery_current,erpm,input_voltage,pitch_radians,motor_current,duty_cycle,mosfet_temp_c,motor_temp_c,battery_level,imu_roll_rad,imu_yaw_rad,gyro_roll_rps,gyro_pitch_rps\n0,0.3,28,3200,49.5,0.12,45,0.65,45,50,0.8,0.01,0.02,0.1,0.2\n100,0.4,30,3100,49,0.13,48,0.7,50,55,0.79,0.02,0.03,0.2,0.3";
    let replay = CsvRideReplay::parse(csv).unwrap();
    let mut sim = AppSimulator::<Probe>::new();
    sim.run_replay(&replay);
    assert_eq!(sim.state().seen.len(), 2);
    let rich = sim.state().seen[0];
    assert!((rich.motor_current.unwrap().as_amps() - 45.0).abs() < f32::EPSILON);
    assert!((rich.battery_current.unwrap().as_amps() - 28.0).abs() < f32::EPSILON);
    assert!((rich.motor_temperature.unwrap().as_degrees_celsius() - 50.0).abs() < f32::EPSILON);
    assert!(rich.imu_orientation.is_some() && rich.imu_gyro.is_some());
    assert_eq!(sim.state().deltas, [0, 100]);
    let legacy =
        CsvRideReplay::parse("timestamp_ms,erpm,input_voltage,pitch_radians\n0,1,2,3").unwrap();
    assert_eq!(
        legacy.frames()[0].inputs,
        AppInputs {
            erpm: Some(1.0),
            input_voltage: Some(2.0),
            pitch_radians: Some(3.0)
        }
    );
}

#[test]
fn rich_builtin_scenarios_have_monotonic_clock_and_readings() {
    for scenario in [
        SimulationScenario::thermal_throttle(3, 50).unwrap(),
        SimulationScenario::regen_braking(3, 50).unwrap(),
    ] {
        assert!(
            scenario
                .frames()
                .windows(2)
                .all(|w| w[0].timestamp_ms < w[1].timestamp_ms)
        );
        let mut sim = AppSimulator::<Probe>::new();
        sim.run_scenario(&scenario);
        assert_eq!(sim.state().deltas, [0, 50, 50]);
        assert!(sim.state().seen.iter().all(|r| r.motor_current.is_some()
            && r.battery_current.is_some()
            && r.duty_cycle.is_some()));
        let first = scenario.frame_readings(0).unwrap();
        let last = scenario.frame_readings(2).unwrap();
        if scenario.name() == "thermal-throttle" {
            assert!(
                last.motor_temperature.unwrap().as_degrees_celsius()
                    > first.motor_temperature.unwrap().as_degrees_celsius()
            );
            assert!(last.motor_current.unwrap().as_amps() > first.motor_current.unwrap().as_amps());
        } else {
            assert!(last.motor_current.unwrap().as_amps() < first.motor_current.unwrap().as_amps());
            assert!(
                last.battery_current.unwrap().as_amps() < first.battery_current.unwrap().as_amps()
            );
        }
    }
}

#[test]
#[cfg(feature = "config-derive")]
fn field_overrides_initialize_a_configurable_simulator_with_validated_settings() {
    let mut config = SimConfig::default();
    config.set_field_str("gain", "2.5").unwrap();
    let simulator = AppSimulator::<ConfiguredProbe>::with_settings(config).unwrap();
    assert_eq!(simulator.settings().gain.to_bits(), 2.5_f32.to_bits());

    let mut invalid = SimConfig::default();
    invalid.set_field_str("gain", "11").unwrap();
    assert!(AppSimulator::<ConfiguredProbe>::with_settings(invalid).is_err());
}
