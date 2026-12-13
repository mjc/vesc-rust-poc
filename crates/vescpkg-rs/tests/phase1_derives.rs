//! End-to-end coverage for Phase 1 telemetry, event and typed-input derives.
#![cfg(feature = "config-derive")]
#![allow(dead_code)]

use vescpkg_rs::{
    AppReadings, Current, ElectricalSpeed, EventQueue, EventSchema, HostInputSource, InputSignal,
    MetricSlot, MosfetTemperature, OverflowPolicy, Reading, RequiredAbi, TelemetrySchema,
    TimestampTicks, TypedInputs, Unavailable, VescEvent, VescInputs, VescTelemetry, Voltage,
};

#[derive(VescInputs)]
struct Inputs {
    #[required]
    speed: Reading<ElectricalSpeed>,
    #[required]
    voltage: Reading<Voltage>,
    #[optional]
    current: Reading<Current>,
    #[optional]
    mosfet: Reading<MosfetTemperature>,
}

#[derive(VescTelemetry)]
struct Metrics {
    #[metric(id = 1, name = "voltage")]
    voltage: MetricSlot<Voltage>,
    #[metric(id = 2, name = "current")]
    current: Option<Current>,
    #[metric(id = 3, name = "custom", unit = "custom")]
    custom: Voltage,
}

#[derive(Clone, Copy, VescEvent)]
enum Event {
    #[event(id = 1)]
    Started,
    #[event(id = 2)]
    Value(u8),
    #[event(id = 3)]
    Named { value: u8 },
}

#[test]
fn typed_input_derive_tracks_only_required_abi_and_samples_values() {
    let required = Inputs::required_abi();
    assert!(required.contains(vescpkg_rs_sys::VescIfAbi::MC_GET_RPM));
    assert!(required.contains(vescpkg_rs_sys::VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED));
    assert!(!required.contains(vescpkg_rs_sys::VescIfAbi::MC_GET_TOT_CURRENT_FILTERED));
    let mut presence = [0_u32; vescpkg_rs_sys::VescIfAbi::FIELD_COUNT];
    presence[vescpkg_rs_sys::VescIfAbi::MC_GET_RPM.slot_index()] = 1;
    presence[vescpkg_rs_sys::VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED.slot_index()] = 1;
    assert!(Inputs::check_presence(vescpkg_rs_sys::VescIfPresence::from_words(&presence)).is_ok());
    let source = HostInputSource::new(
        TimestampTicks::from_ticks(12),
        AppReadings {
            electrical_speed: Some(ElectricalSpeed::from_revolutions_per_minute(120.0)),
            battery_voltage: Some(vescpkg_rs::InputVoltage::new(Voltage::from_volts(48.0))),
            motor_current: Some(vescpkg_rs::TotalMotorCurrent::from_amps(8.0)),
            ..AppReadings::default()
        },
    )
    .with_unsupported(InputSignal::MotorCurrent.required_abi());
    let input = Inputs::sample_from(&source);
    assert_eq!(
        input.speed.unwrap().value,
        ElectricalSpeed::from_revolutions_per_minute(120.0)
    );
    assert_eq!(input.voltage.unwrap().value, Voltage::from_volts(48.0));
    assert_eq!(input.current, Err(Unavailable::Unsupported));
    assert_eq!(input.mosfet, Err(Unavailable::NotReady));
    let missing = Inputs::check_presence(vescpkg_rs_sys::VescIfPresence::empty()).unwrap_err();
    assert!(missing.contains(vescpkg_rs_sys::VescIfAbi::MC_GET_RPM));
    assert!(missing.contains(vescpkg_rs_sys::VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED));
    assert!(!missing.contains(vescpkg_rs_sys::VescIfAbi::MC_GET_TOT_CURRENT_FILTERED));
}

#[cfg(feature = "test-support")]
#[derive(VescInputs)]
struct FirmwareInputs {
    #[required]
    speed: Reading<ElectricalSpeed>,
    #[optional]
    mech: Reading<vescpkg_rs::MechanicalSpeed>,
    #[optional]
    voltage: Reading<Voltage>,
    #[optional]
    fet_temp: Reading<MosfetTemperature>,
}

#[cfg(feature = "test-support")]
#[derive(VescInputs)]
struct SpeedOnly {
    #[required]
    speed: Reading<ElectricalSpeed>,
}

#[cfg(feature = "test-support")]
#[test]
fn firmware_input_source_samples_declared_slots_and_derives_mechanical_speed() {
    use vescpkg_rs::{
        DutyCycle, FirmwareInputSource, InputCurrent, InputVoltage, MechanicalSpeed, VehicleSpeed,
        test_support::FirmwareTest,
    };

    let fixture = FirmwareTest::new();
    let fixture = fixture
        .with_runtime_motor(
            ElectricalSpeed::from_revolutions_per_minute(700.0),
            VehicleSpeed::from_meters_per_second(0.0),
            vescpkg_rs::TotalMotorCurrent::from_amps(0.0),
            InputCurrent::from_amps(0.0),
            DutyCycle::from_ratio(0.0).unwrap(),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(48.0)));
    fixture.set_clock_ticks(1234);
    let mut words = [0_u32; vescpkg_rs_sys::VescIfAbi::FIELD_COUNT];
    for slot in [
        vescpkg_rs_sys::VescIfAbi::MC_GET_RPM,
        vescpkg_rs_sys::VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED,
        vescpkg_rs_sys::VescIfAbi::GET_CFG_INT,
        vescpkg_rs_sys::VescIfAbi::SYSTEM_TIME_TICKS,
    ] {
        words[slot.slot_index()] = 1;
    }
    fixture.set_presence(vescpkg_rs_sys::VescIfPresence::from_words(&words));
    let presence = fixture.capabilities().presence();
    let firmware = *fixture.firmware();
    let now = TimestampTicks::from_ticks(1234);
    let source = FirmwareInputSource::new(firmware, now, presence);
    assert!(FirmwareInputs::check_presence(presence).is_ok());
    let input = FirmwareInputs::sample_from(&source);
    assert_eq!(
        input.speed.unwrap().value,
        ElectricalSpeed::from_revolutions_per_minute(700.0)
    );
    assert_eq!(input.speed.unwrap().sampled_at, now);
    assert_eq!(
        input.mech.unwrap().value,
        MechanicalSpeed::from_revolutions_per_minute(100.0)
    );
    assert_eq!(input.mech.unwrap().sampled_at, now);
    assert_eq!(input.voltage.unwrap().value, Voltage::from_volts(48.0));
    assert_eq!(input.voltage.unwrap().sampled_at, now);
    assert_eq!(input.fet_temp, Err(Unavailable::Unsupported));

    words[vescpkg_rs_sys::VescIfAbi::MC_GET_INPUT_VOLTAGE_FILTERED.slot_index()] = 0;
    fixture.set_presence(vescpkg_rs_sys::VescIfPresence::from_words(&words));
    let presence = fixture.capabilities().presence();
    assert!(SpeedOnly::check_presence(presence).is_ok());
    assert_eq!(
        SpeedOnly::sample_from(&FirmwareInputSource::new(firmware, now, presence))
            .speed
            .unwrap()
            .value,
        ElectricalSpeed::from_revolutions_per_minute(700.0)
    );
}

#[test]
fn derives_describe_telemetry_and_events() {
    assert_eq!(Metrics::FIELDS[0].unit, "V");
    assert_eq!(Metrics::FIELDS[1].unit, "A");
    assert_eq!(Metrics::FIELDS[2].unit, "custom");
    assert_eq!(Event::VARIANTS.len(), 3);
    assert_eq!(Event::Value(4).event_id(), 2);
    let mut queue = EventQueue::<Event, 2>::new(OverflowPolicy::DropNewest);
    assert!(queue.emit(Event::Started));
    assert_eq!(queue.pop().map(EventSchema::event_id), Some(1));
    let _ = InputSignal::ElectricalSpeed;
    let _ = RequiredAbi::empty();
}
