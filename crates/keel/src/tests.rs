use super::control::Command;
use super::*;

impl Session {
    fn can_edit_or_read_trace(&self) -> bool {
        matches!(self.control.panel_access(), PanelAccess::Available)
    }

    fn is_ride(&self) -> bool {
        self.armed_mode() == Some(ArmedMode::Ride)
    }

    fn challenge_token(&self) -> Option<u32> {
        match self.control {
            ControlState::Disarmed { challenge } => challenge.map(|c| c.token),
            _ => None,
        }
    }

    fn challenge_timer(&self) -> Option<vescpkg_rs::WrappingTimer> {
        match self.control {
            ControlState::Disarmed { challenge } => challenge.and_then(|c| c.timer),
            _ => None,
        }
    }
}

#[test]
fn pdv_control_state_and_indicator_paths_preserve_typed_activity() {
    let mut session = Session::default();
    assert!(!session.is_armed());
    assert!(!session.is_driving());
    assert!(!session.is_ride());
    assert_eq!(session.mode_code(), 0);
    assert!(session.can_edit_or_read_trace());

    session.control = ControlState::waiting(ArmedMode::Handtest);
    assert!(session.is_armed());
    assert!(!session.is_driving());
    assert!(!session.is_ride());
    assert_eq!(session.mode_code(), 1);
    assert!(session.can_edit_or_read_trace());

    session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: Command {
            time: 1024,
            issued: 2.,
        },
    };
    assert!(session.is_armed() && session.is_driving() && session.is_ride());
    assert_eq!(session.mode_code(), 2);
    assert!(!session.can_edit_or_read_trace());
    session.control = ControlState::waiting(ArmedMode::Ride);
    assert!(session.can_edit_or_read_trace());
    session.control = ControlState::Disarmed {
        challenge: Some(ArmChallenge {
            token: 99,
            timer: None,
        }),
    };
    assert!(!session.is_armed() && !session.is_driving() && !session.is_ride());
    assert_eq!(session.mode_code(), 0);
    assert!(session.can_edit_or_read_trace());

    let stamp = vescpkg_rs::TimestampTicks::from_ticks(100);
    let mut guard = bms_guard::BmsGuard::new();
    assert_eq!(
        guard.status().availability(),
        bms_guard::BmsAvailability::Disabled
    );
    guard.enable(stamp);
    assert_eq!(
        guard.status().availability(),
        bms_guard::BmsAvailability::Grace
    );
    let sample = vescpkg_rs::BmsSample::try_from_telemetry(3.5, 4.30, 20, 20, 20, 0.0)
        .expect("valid BMS telemetry");
    guard.record_sample(sample, stamp);
    let bms = guard.refresh(stamp);
    assert!(bms.is_available());
    assert!(bms.warning_active() && bms.hv_alert());
    assert!(!bms.lv_alert() && !bms.over_temp() && !bms.connection_lost());

    let mut haptics = feedback::HapticFeedback::new();
    let warning = haptics.select_warning_full(
        feedback::WarningConditions {
            pads: Pads::Both,
            margin: 0.5,
            duty: Ratio::clamped(0.2),
            motor_temp: Temperature::from_degrees_celsius(25.0),
            fet_temp: Temperature::from_degrees_celsius(25.0),
            battery_voltage: Voltage::from_volts(63.0),
            min_voltage: Voltage::from_volts(45.0),
            max_voltage: Voltage::from_volts(66.0),
            current: Current::from_amps(10.0),
            current_limit: Current::from_amps(20.0),
            bms: feedback::BmsWarningFlags {
                high_voltage: bms.hv_alert(),
                low_voltage: bms.lv_alert(),
                over_temp: bms.over_temp(),
            },
        },
        stamp,
    );
    assert_eq!(warning, Some(feedback::WarningKind::Voltage));

    let mut pixels = [[0; 3]; leds::LED_COUNT];
    leds::encode_status_bar(
        leds::StatusLedSnapshot {
            activity: leds::LedActivity::Driving {
                ride_mode: true,
                warning: warning.is_some(),
            },
            fault: false,
            battery_fraction: 0.5,
        },
        &mut pixels,
    );
    assert_eq!(pixels[0], [255, 72, 0]);
}

#[test]
fn passive_timing_separates_sensor_interval_from_worker_latency() {
    let mut rig = Rig::default();
    let target = rig.input.acquired_us;
    let status = rig
        .session
        .packet(b"KEEL\x02\x00", target, &rig.motor)
        .unwrap();
    // A late callback followed by an early one. Both sensor intervals are 2 ms.
    rig.input.acquired_us = target.wrapping_add(300);
    rig.run(1, Pads::Released);
    rig.input.acquired_us = rig.input.acquired_us.wrapping_sub(300);
    rig.run(1, Pads::Released);
    let bytes = rig
        .session
        .packet(b"KEEL\x02\x05", rig.input.acquired_us, &rig.motor)
        .unwrap();
    let word = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
    assert_eq!(&bytes[..8], b"KEEL\x02\x05\0\0");
    assert_eq!(word(12), 2300);
    assert_eq!(word(16), 300);
    assert_eq!(word(20), 2);
    assert_eq!(word(28), 400);
    assert_eq!(word(32), 0);
    assert_eq!(
        rig.session.challenge_token(),
        Some(u32::from_le_bytes(status[8..12].try_into().unwrap()))
    );
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn firmware_test_starts_real_package_and_worker_callbacks() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel package");
    let mut worker = package.worker::<Worker>().expect("start Keel worker");

    let default_image = package
        .current_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>()
        .expect("installed custom config");
    assert_eq!(default_image.len(), config_store::VESC_TOOL_CONFIG_LEN);

    fw.set_clock_ticks(20);
    assert!(
        package
            .imu_read::<Sample>(pitch_rate_imu_sample())
            .is_some()
    );
    assert!(worker.step().is_some());

    let status = package
        .dispatch_app_data(b"KEEL\x02\x00")
        .expect("registered Panel callback");
    assert_eq!(status.as_bytes().unwrap().len(), 64);

    let mut settings = config_store::decode_vesc_tool_config(&default_image)
        .expect("decode installed VESC Tool config");
    settings = settings::KeelSettings::parse_stored(
        settings.board().to_raw(),
        settings::RawElectricalLimits {
            drive_a: 54.0,
            brake_a: settings.brake_a(),
            discharge_a: settings.discharge_a(),
            charge_a: 0.0,
            min_v: settings.min_v(),
            max_v: settings.max_v(),
        },
        settings.resistance_ohm(),
    )
    .expect("valid VESC Tool edit");
    let updated = config_store::encode_vesc_tool_config(settings);
    assert!(
        package
            .set_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(&updated)
            .is_some_and(|result| result.is_ok())
    );
    assert_eq!(
        package.current_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(),
        Some(updated)
    );
    assert_eq!(
        package.with_state(|state| state.settings.charge_a().to_bits()),
        Some(0.0_f32.to_bits())
    );
    package.with_state_mut(|state| {
        state.control = ControlState::Driving {
            mode: ArmedMode::Ride,
            command: Command {
                time: 0,
                issued: 0.,
            },
        };
    });
    assert!(
        package
            .set_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(&updated)
            .is_some_and(|result| result.is_err())
    );
    package.with_state_mut(|state| state.control = ControlState::waiting(ArmedMode::Ride));
    let mut foreign = updated;
    foreign[..4].copy_from_slice(b"FOB1");
    assert!(
        package
            .set_custom_config::<config_store::KeelCustomConfig, { config_store::VESC_TOOL_CONFIG_LEN }>(&foreign)
            .is_some_and(|result| result.is_err())
    );

    assert!(package.stop());
}

#[test]
fn zero_charge_app_data_edit_persists_through_worker_and_package_restart() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_analog_voltages(0.0, 0.0);
    let package = fw.start_package::<Keel>().expect("start Keel");
    let mut worker = package.worker::<Worker>().expect("start worker");
    fw.set_clock_ticks(20);
    assert!(
        package
            .imu_read::<Sample>(pitch_rate_imu_sample())
            .is_some()
    );
    assert!(worker.step().is_some());

    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    request[6] = 0;
    let values = [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 41.0, 35.0, 22.0, 0.0, 45.0, 66.0,
    ];
    for (index, value) in values.into_iter().enumerate() {
        request[8 + index * 4..12 + index * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let accepted_reply = package
        .dispatch_app_data(&request)
        .expect("production app-data callback");
    let accepted = accepted_reply.as_bytes().expect("config reply");
    assert_eq!(accepted[6], 1);
    assert_eq!(accepted[8..12], 0.133_f32.to_le_bytes());

    request[28..32].copy_from_slice(&42.0_f32.to_le_bytes());
    let second_edit = package
        .dispatch_app_data(&request)
        .expect("second production config edit");
    assert_eq!(second_edit.as_bytes().expect("config reply")[6], 1);

    fw.set_clock_ticks(40);
    assert!(worker.step().is_some());
    let saved_reply = package
        .dispatch_app_data(b"KEEL\x02\x0d")
        .expect("persistence reply");
    let saved = saved_reply.as_bytes().expect("status bytes");
    assert_eq!(saved[7], ConfigPersistenceStatus::Saved as u8);
    assert_eq!(u32::from_le_bytes(saved[8..12].try_into().unwrap()), 3);
    assert_eq!(saved[12], 1);
    assert_eq!(u32::from_le_bytes(saved[13..17].try_into().unwrap()), 3);

    request[28..32].copy_from_slice(&43.0_f32.to_le_bytes());
    let third_edit = package
        .dispatch_app_data(&request)
        .expect("third production config edit");
    assert_eq!(third_edit.as_bytes().expect("config reply")[6], 1);
    fw.fail_eeprom_write_after(0);
    fw.set_clock_ticks(60);
    assert!(worker.step().is_some());
    let failed_reply = package
        .dispatch_app_data(b"KEEL\x02\x0d")
        .expect("failed persistence reply");
    let failed = failed_reply.as_bytes().expect("status bytes");
    assert_eq!(failed[7], ConfigPersistenceStatus::Failed as u8);
    assert_eq!(u32::from_le_bytes(failed[8..12].try_into().unwrap()), 4);
    assert_eq!(failed[12], 1);
    assert_eq!(u32::from_le_bytes(failed[13..17].try_into().unwrap()), 3);

    fw.set_clock_ticks(80);
    assert!(worker.step().is_some());
    let retried_reply = package
        .dispatch_app_data(b"KEEL\x02\x0d")
        .expect("retried persistence reply");
    let retried = retried_reply.as_bytes().expect("status bytes");
    assert_eq!(retried[7], ConfigPersistenceStatus::Saved as u8);
    assert_eq!(u32::from_le_bytes(retried[8..12].try_into().unwrap()), 4);
    assert_eq!(retried[12], 1);
    assert_eq!(u32::from_le_bytes(retried[13..17].try_into().unwrap()), 4);

    let restored =
        fw.with_effects(|effects| config_store::load_or_calibrate(*fw.firmware(), effects));
    assert_eq!(restored.source, settings::SettingsSource::Persisted);
    assert_eq!(restored.settings.charge_a().to_bits(), 0.0_f32.to_bits());
    assert_eq!(restored.settings.drive_a().to_bits(), 43.0_f32.to_bits());

    drop(worker);
    assert!(package.stop());
    let restarted = fw.start_package::<Keel>().expect("restart Keel");
    let mut restarted_worker = restarted.worker::<Worker>().expect("restart worker");
    assert_eq!(
        restarted.with_state(|state| state.settings.charge_a().to_bits()),
        Some(0.0_f32.to_bits())
    );
    assert_eq!(
        restarted.with_state(|state| state.settings.drive_a().to_bits()),
        Some(43.0_f32.to_bits())
    );
    restarted_worker.step();
}

#[test]
fn worker_starts_and_steps_when_terminal_slot_is_already_owned() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    let terminal = fw
        .terminal()
        .register_stateful::<terminal_cmd::KeelTerminal>(c"other", c"occupied", c"")
        .expect("claim terminal slot");
    let package = fw.start_package::<Keel>().expect("start package");
    let mut worker = package
        .worker::<Worker>()
        .expect("start worker despite busy terminal");
    assert!(worker.step().is_some());
    drop(terminal);
    assert!(package.stop());
}

#[test]
fn worker_ingests_bms_sample_at_firmware_clock_time() {
    use vescpkg_rs::{BmsSample, TimestampTicks, test_support::FirmwareTest};

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_clock_ticks(1234);
    let package = fw.start_package::<Keel>().expect("start package");
    let mut worker = package.worker::<Worker>().expect("start worker");
    let sample =
        BmsSample::try_from_telemetry(3.2, 4.35, 20, 25, 30, 0.0).expect("valid BMS sample");
    package.with_state_mut(|session| session.record_bms_sample(sample));

    assert!(worker.step().is_some());
    let bms = worker
        .inner_mut()
        .bms
        .refresh(TimestampTicks::from_ticks(1234));
    assert!(bms.hv_alert());
    assert!(bms.warning_active());
    assert!(package.stop());
}

#[test]
fn worker_led_inputs_use_live_reading_and_firmware_battery_level() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new().with_ride_totals(
        vescpkg_rs::OdometerMeters::from_meters(0),
        vescpkg_rs::AmpHoursDischarged::from_amp_hours(0.0),
        vescpkg_rs::AmpHoursCharged::from_amp_hours(0.0),
        vescpkg_rs::WattHoursDischarged::from_watt_hours(0.0),
        vescpkg_rs::WattHoursCharged::from_watt_hours(0.0),
        vescpkg_rs::BatteryLevel::from_fraction(0.5),
    );
    fw.set_imu_ready(true);
    fw.set_analog_voltages(2.0, 0.2);
    let package = fw.start_package::<Keel>().expect("start package");
    fw.set_clock_ticks(20);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    package.with_state_mut(|session| {
        assert!(session.is_armed());
        session.reading.as_mut().unwrap().volts = 55.5;
    });
    let mut worker = package.worker::<Worker>().expect("start worker");
    assert!(worker.step().is_some());
    assert!((worker.inner().battery_fraction - 0.05).abs() < 1e-6);

    let mut pixels = [[0; 3]; leds::LED_COUNT];
    let snapshot = package
        .with_state_mut(|s| leds::StatusLedSnapshot {
            activity: leds::LedActivity::ArmedIdle {
                pad_left: s.reading.unwrap().adc[0] >= 1.5,
                pad_right: s.reading.unwrap().adc[1] >= 1.5,
            },
            fault: false,
            battery_fraction: worker.inner().battery_fraction,
        })
        .unwrap();
    leds::encode_status_bar(snapshot, &mut pixels);
    assert_eq!(pixels[0], [0, 90, 255]);
    assert_eq!(pixels[5], [220, 0, 0]);
    assert!(package.stop());
}

#[test]
fn worker_enables_and_emits_real_plot_sample() {
    use vescpkg_rs::test_support::FirmwareTest;

    let fw = FirmwareTest::new();
    fw.set_imu_ready(true);
    fw.set_clock_ticks(20);
    let package = fw.start_package::<Keel>().expect("start package");
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    package.with_state_mut(|session| {
        session.plot_enabled = true;
        let reading = session.reading.as_mut().unwrap();
        reading.frame.sample.pitch = 0.1;
        session.diagnostics.equilibrium = 12.0;
        session.diagnostics.attitude = -3.0;
        session.diagnostics.margin = 0.4;
        session.diagnostics.pushback = 1.5;
    });
    let mut worker = package.worker::<Worker>().expect("start worker");
    worker.inner_mut().last = package.with_state_mut(|session| session.count).unwrap();
    assert!(worker.step().is_some());
    assert!(worker.inner().plot.is_enabled());
    assert!(
        package
            .with_state_mut(|session| {
                let sample = rt_plot::PlotSample {
                    pitch_deg: session.reading.unwrap().frame.sample.pitch.to_degrees(),
                    eq_amps: session.diagnostics.equilibrium,
                    att_amps: session.diagnostics.attitude,
                    margin: session.diagnostics.margin,
                    pushback_deg: session.diagnostics.pushback,
                };
                sample.pitch_deg != 0.0
                    && sample.eq_amps != 0.0
                    && sample.att_amps != 0.0
                    && sample.margin != 0.0
                    && sample.pushback_deg != 0.0
            })
            .unwrap()
    );
    assert!(package.stop());
}

#[test]
fn ready_timing_stop_survives_disarm_until_next_session() {
    for expected in [1, 3, 6] {
        let mut rig = Rig::default();
        rig.arm();
        rig.run(60, Pads::Released);
        assert_eq!(rig.session.control.stage(), 2);
        match expected {
            1 => rig.input.acquired_us = rig.input.acquired_us.wrapping_add(1100),
            3 => rig.session.count += 1,
            // Move the next callback to 400 us after the last one.
            _ => rig.input.acquired_us = rig.input.acquired_us.wrapping_sub(1600),
        }
        rig.run(1, Pads::Released);
        assert!(!rig.session.is_driving());
        assert!(rig.session.is_armed());
        assert_eq!(rig.session.mode_code(), 1);
        let time = rig.input.acquired_us;
        rig.session
            .packet(b"KEEL\x02\x03", time, &rig.motor)
            .unwrap();
        let report = rig
            .session
            .packet(b"KEEL\x02\x05", time, &rig.motor)
            .unwrap();
        assert_eq!(report[7], expected);
        rig.run(3, Pads::Released);
        rig.arm();
        let report = rig
            .session
            .packet(
                b"KEEL\x02\x05",
                rig.input.acquired_us.wrapping_add(600),
                &rig.motor,
            )
            .unwrap();
        assert_eq!(&report[6..8], &[1, 0]);
        assert_eq!(rig.motor.calls.get(), 0);
    }
}

#[test]
fn callback_jitter_is_reported_without_interrupting_the_handtest() {
    let mut rig = Rig::default();
    rig.arm();
    rig.run(60, Pads::Released);
    rig.input.sample.dt = 0.001_688;
    rig.run(1, Pads::Released);
    assert_eq!(rig.session.control.stage(), 2);
    assert_eq!(rig.motor.calls.get(), 0);
    rig.input.sample.dt = 0.002;
    rig.run(75, Pads::Both);
    assert_eq!(rig.motor.calls.get(), 0);
    rig.run(5, Pads::Both);
    let before = rig.motor.calls.get();
    assert!(before > 0);
    rig.input.sample.dt = 0.0016;
    rig.run(1, Pads::Both);
    assert_eq!(rig.motor.calls.get(), before + 1);
    let report = rig
        .session
        .packet(
            b"KEEL\x02\x05",
            rig.input.acquired_us.wrapping_add(500),
            &rig.motor,
        )
        .unwrap();
    assert_eq!(&report[6..8], &[1, 0]);
    assert_eq!(u32::from_le_bytes(report[20..24].try_into().unwrap()), 2);
    rig.run(1, Pads::One);
    assert_eq!(rig.motor.releases.get(), 0);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert_eq!(rig.session.mode_code(), 1);
}

#[test]
fn status_pairs_both_angles_with_acquisition_across_clock_wrap() {
    let mut rig = Rig::default();
    rig.input.acquired_us = u32::MAX - 2200;
    for (pitch, roll) in [(-0.01_f32, 0.04_f32), (0.012, -0.04)] {
        rig.input.sample.pitch = pitch;
        rig.input.roll = roll;
        rig.run(1, Pads::Released);
        let acquired = rig.input.acquired_us;
        let reply = acquired.wrapping_add(500);
        let packet = rig
            .session
            .packet(b"KEEL\x02\x00", reply, &rig.motor)
            .unwrap();
        let bytes = packet.as_slice();
        assert_eq!(bytes.len(), 64);
        let word = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
        assert_eq!(word(8), reply);
        assert_eq!(word(32), (-pitch).to_degrees().to_bits());
        assert_eq!(word(56), roll.to_degrees().to_bits());
        assert_eq!(word(60), acquired);
        assert_eq!(rig.motor.calls.get(), 0);
    }
}

#[test]
fn no_motion_on_startup_or_held_contact() {
    let mut rig = Rig::default();
    rig.run(300, Pads::Both);
    assert_eq!(rig.motor.calls.get(), 0);
    rig.arm();
    rig.run(150, Pads::Both);
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn handtest_requires_release_then_contact_and_disengages_cleanly_on_loss() {
    for direction in [-1., 1.] {
        let mut rig = Rig::default();
        rig.input.sample.pitch = direction * 0.03;
        rig.arm();
        rig.run(60, Pads::Released);
        rig.run(70, Pads::Both);
        assert_eq!(rig.motor.calls.get(), 0);
        rig.run(20, Pads::Both);
        assert!(rig.motor.calls.get() > 0);
        assert!(rig.session.control.issued() * direction > 0.);
        assert!(rig.motor.peak.get() <= 7.);
        rig.run(126, Pads::One);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.mode_code(), 1);
        assert_eq!(rig.motor.releases.get(), 1);
        let calls = rig.motor.calls.get();
        rig.run(160, Pads::Both);
        assert_eq!(rig.motor.calls.get(), calls);
    }
}

use core::cell::Cell;
use keel_core::balance::Bounds;
extern crate alloc;

#[test]
fn boot_in_place_initializes_armed_ride_state() {
    use alloc::boxed::Box;
    use vescpkg_rs::pin_init::PtrPinWith;

    let session = *core::pin::Pin::into_inner(
        Box::pin_with(Session::boot_in_place()).expect("infallible initializer"),
    );
    assert!(session.is_armed());
    assert!(session.is_ride());
    assert_eq!(session.control.stage(), 1);
    assert!(session.settings == settings::KeelSettings::DEFAULT);
    assert_eq!(
        session.settings.resistance_ohm().to_bits(),
        0.05_f32.to_bits()
    );
}

#[test]
fn deferred_eeprom_persist_waits_until_stationary_and_retries_failures() {
    let mut pending = vescpkg_rs::DeferredPersistence::default();
    assert_eq!(pending.request(42_u32, false), None);
    assert_eq!(pending.begin_pending(false), None);
    let value = pending.begin_pending(true).unwrap();
    pending.finish(value, false);
    assert_eq!(pending.begin_pending(true), None);
    pending.retry_failed();
    let value = pending.begin_pending(true).unwrap();
    assert_eq!(value, 42);
    pending.finish(42, true);
    assert_eq!(pending.begin_pending(true), None);
}

#[test]
fn ride_attitude_stays_level_through_a_banked_carve() {
    let mut rig = Rig::engaged();
    rig.arm_ride();
    rig.session.attitude = vescpkg_rs::CentripetalAttitude::default();

    let bank = 25_f32.to_radians();
    let half = bank / 2.;
    let q = [half.cos(), half.sin(), 0., 0.];
    let speed = 6.;
    let yaw_rate = 9.81 * bank.tan() / speed;
    for _ in 0..1000 {
        let current = rig.session.attitude.quaternion();
        let u = [
            2. * (current[1] * current[3] - current[0] * current[2]),
            2. * (current[0] * current[1] + current[2] * current[3]),
            1. - 2. * (current[1] * current[1] + current[2] * current[2]),
        ];
        let yz = (u[1] * u[1] + u[2] * u[2]).sqrt();
        let gyro = [0., yaw_rate * u[1] / yz, yaw_rate * u[2] / yz];
        let lateral = [0., u[2] / yz, -u[1] / yz];
        let accel = core::array::from_fn(|i| u[i] + speed * yaw_rate / 9.81 * lateral[i]);
        let ok = rig.session.attitude.update(gyro, accel, speed, 0.002, q);
        assert!(ok);
        let attitude = &rig.session.attitude;
        rig.input.sample.pitch = attitude.pitch_rad();
        rig.input.sample.rate = attitude.pitch_rate_rad_s(gyro);
        rig.input.sample.speed = speed;
        rig.input.sample.dt = 0.002;
        rig.input.vertical = attitude.vertical_mps2(accel);
        rig.input.roll = attitude.roll_rad();
        rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
        rig.run(1, Pads::Both);
    }

    assert!(
        rig.session.attitude.pitch_rad().to_degrees().abs() < 0.15,
        "pitch={}",
        rig.session.attitude.pitch_rad().to_degrees()
    );
    assert!(rig.session.diagnostics.equilibrium.abs() < 0.5);
    assert!(rig.session.control.issued().abs() < 1.5);
}

#[derive(Default)]
struct Recorder {
    calls: Cell<u32>,
    peak: Cell<f32>,
    last: Cell<Option<f32>>,
    releases: Cell<u32>,
    fail: Cell<bool>,
}
impl Output for Recorder {
    fn apply(&self, current: AuthorizedCurrent) -> Result<(), OutputFailed> {
        self.calls.set(self.calls.get() + 1);
        self.peak.set(self.peak.get().max(current.amps().abs()));
        if self.fail.get() {
            Err(OutputFailed)
        } else {
            self.last.set(Some(current.amps()));
            Ok(())
        }
    }
    fn release(&self) {
        self.releases.set(self.releases.get() + 1);
    }
}
struct Rig {
    session: Session,
    motor: Recorder,
    input: Frame,
    worker: Worker,
}
impl Default for Rig {
    fn default() -> Self {
        let session = Session {
            trace: super::trace::Trace::new().unwrap(),
            ..Session::default()
        };
        let mut rig = Self {
            session,
            motor: Recorder::default(),
            worker: Worker::default(),
            input: Frame {
                sample: Observation {
                    pitch: 0.01,
                    rate: 0.,
                    speed: 0.,
                    iq: 0.,
                    dt: 0.002,
                },
                acquired_us: u32::MAX - 150_000,
                vertical: 0.,
                roll: 0.,
                pads: Pads::Released,
                protection: Protection::Available(Bounds::try_symmetric(7.).unwrap()),
            },
        };
        rig.run(2, Pads::Released);
        rig
    }
}
impl Rig {
    fn arm(&mut self) {
        let t = self.input.acquired_us.wrapping_add(500);
        let status = self
            .session
            .packet(b"KEEL\x02\x00", t, &self.motor)
            .unwrap();
        let mut packet = *b"KEEL\x02\x04\0\0\0\0";
        packet[6..].copy_from_slice(&status[8..12]);
        self.session.packet(&packet, t, &self.motor).unwrap();
    }
    fn run(&mut self, n: usize, pads: Pads) {
        for _ in 0..n {
            self.input.acquired_us = self.input.acquired_us.wrapping_add(2000);
            self.input.pads = pads;
            let time = self.input.acquired_us;
            self.session.publish(
                Reading {
                    frame: self.input,
                    adc: [0.; 2],
                    volts: 59.,
                    erpm: 0.,
                    margin: 1.,
                    duty: 0.,
                    motor_c: 25.,
                    fet_c: 25.,
                    unloaded: false,
                    config_generation: self.session.generation,
                },
                time,
                &self.motor,
            );
            let Some(job) = self.worker.take(&mut self.session, time, &self.motor) else {
                // A callback stop invalidates the frame before the worker sees it.
                assert_ne!(
                    self.session.reading.unwrap().config_generation,
                    self.session.generation
                );
                assert!(!self.session.is_driving());
                continue;
            };
            let result = self.worker.solve(&job, time);
            self.session.finish(
                &job,
                result,
                time.wrapping_add(400),
                300,
                Diagnostics::default(),
                &self.motor,
            );
        }
    }
    fn engaged() -> Self {
        let mut rig = Self::default();
        rig.arm();
        rig.run(54, Pads::Released);
        rig.run(85, Pads::Both);
        assert!(rig.session.is_driving());
        rig
    }

    fn arm_ride(&mut self) {
        let t = self.input.acquired_us.wrapping_add(500);
        let status = self
            .session
            .packet(b"KEEL\x02\x00", t, &self.motor)
            .unwrap();
        let mut request = *b"KEEL\x02\x09\0\0\0\0";
        request[6..10].copy_from_slice(&status[8..12]);
        self.session.packet(&request, t, &self.motor).unwrap();
        self.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    }
}

#[test]
fn handtest_uses_rolling_at_seven_degrees_and_one_meter_per_second_without_timeout() {
    let mut rig = Rig::default();
    rig.arm();
    rig.input.sample.pitch = 7_f32.to_radians();
    rig.input.sample.speed = 0.0;
    rig.run(55, Pads::Released);
    assert!(rig.session.is_armed() && !rig.session.is_driving());
    assert_eq!(rig.session.control.stage(), 2);
    rig.input.sample.pitch = 0.01;
    rig.run(85, Pads::Both);
    assert!(
        rig.session.is_armed() && rig.session.is_driving(),
        "mode={}, stage={}, pitch={}, speed={}",
        rig.session.mode_code(),
        rig.session.control.stage(),
        rig.input.sample.pitch,
        rig.input.sample.speed
    );
    assert_eq!(rig.session.mode_code(), 1);
    assert!(rig.motor.peak.get() <= HANDTEST_AMPS);
    rig.input.sample.speed = 1.0;
    rig.input.sample.pitch = 7_f32.to_radians();
    rig.run(1, Pads::Both);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    rig.input.sample.speed = 0.0;

    rig.run(126, Pads::One);
    assert!(rig.session.is_armed() && !rig.session.is_driving());
    assert_eq!(rig.session.mode_code(), 1);
    assert_eq!(rig.motor.releases.get(), 1);

    let time = rig.input.acquired_us.wrapping_add(30_000_001);
    if let Some(reading) = rig.session.reading.as_mut() {
        reading.frame.acquired_us = time;
    }
    rig.session.watchdog_at(time, &rig.motor);
    assert!(rig.session.is_armed());
    assert_eq!(rig.session.mode_code(), 1);
    rig.session
        .packet(b"KEEL\x02\x03", time, &rig.motor)
        .unwrap();
    assert!(!rig.session.is_armed());
    assert_eq!(rig.session.mode_code(), 0);
}

#[test]
fn one_zone_or_interrupted_contact_never_engages() {
    let mut rig = Rig::default();
    rig.arm();
    rig.run(55, Pads::Released);
    for _ in 0..4 {
        rig.run(200, Pads::One);
        rig.run(74, Pads::Both);
    }
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn hard_stops_revoke_output_and_invalidate_in_flight_decisions() {
    for cause in 0..8 {
        let mut rig = Rig::engaged();
        let s = &mut rig.session;
        let t = rig.input.acquired_us.wrapping_add(500);
        let old = Job {
            frame: rig.input,
            generation: s.generation,
            count: s.count,
            mode: s.armed_mode(),
            settings: s.settings,
            margin: 1.,
            unloaded: false,
            speed: rig.input.sample.speed,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
        };
        match cause {
            0 => s.watchdog_at(t.wrapping_add(10_001), &rig.motor),
            1 => {
                s.packet(b"KEEL\x02\x03", t, &rig.motor).unwrap();
            }
            2 => {
                rig.input.protection = Protection::Blocked;
                rig.run(1, Pads::Both);
            }
            3 => {
                rig.input.sample.pitch = f32::NAN;
                rig.run(1, Pads::Both);
            }
            4 => {
                rig.input.sample.rate = 13.;
                rig.run(1, Pads::Both);
            }
            5 => {
                rig.motor.fail.set(true);
                rig.run(1, Pads::Both);
            }
            6 | 7 => {
                s.lifecycle_stop(Stop::Timing, &rig.motor);
            }
            _ => unreachable!(),
        }
        assert_eq!(rig.motor.releases.get(), 1, "cause={cause}");
        let before = rig.motor.calls.get();
        rig.session.finish(
            &old,
            Decision::Request(1.),
            t,
            100,
            Diagnostics::default(),
            &rig.motor,
        );
        assert_eq!(rig.motor.calls.get(), before);
        assert!(!rig.session.is_driving());
        assert_eq!(rig.session.is_armed(), cause != 1);
        assert_eq!(rig.session.mode_code(), u8::from(cause != 1));
    }
}
fn pitch_rate_imu_sample() -> vescpkg_rs::ImuReadSample {
    use vescpkg_rs::*;
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(1.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

#[test]
fn feedback_and_panel_use_current_in_command_direction() {
    use vescpkg_rs::{DirectionalMotorCurrent, InputVoltage, QCurrent, test_support::FirmwareTest};
    for (raw, directional) in [
        (1.492, -1.492),
        (-1.492, 1.492),
        (1.492, 1.492),
        (0., 9.1),
        (0., f32::NAN),
    ] {
        let fw = FirmwareTest::new()
            .with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)))
            .with_q_axis_current(QCurrent::new(Current::from_amps(raw)))
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(
                directional,
            )));
        fw.set_imu_ready(true);
        fw.set_analog_voltages(0., 0.);
        let package = fw.start_package::<Keel>().unwrap();
        fw.set_clock_ticks(20);
        package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
        let reading = package.with_state_mut(|s| s.reading.unwrap()).unwrap();
        assert_eq!(reading.frame.sample.iq.to_bits(), directional.to_bits());
        if directional.is_finite() && directional.abs() <= 150. {
            let status = package.app_data::<Panel>(b"KEEL\x02\x00").unwrap();
            assert_eq!(&status.reply().unwrap()[40..44], &directional.to_le_bytes());
        } else {
            assert_eq!(
                reading.reject(Motion::Idle),
                Some(keel_core::lifecycle::Stop::Sensor)
            );
        }
        assert!(package.stop());
    }
}

#[test]
fn handtest_keeps_ride_voltage_temperature_fault_and_pad_protection() {
    use vescpkg_rs::{
        FirmwareFault, FirmwareFaultId, InputVoltage, MosfetTemperature, MotorTemperature,
        Temperature, test_support::FirmwareTest,
    };

    let safe =
        || FirmwareTest::new().with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)));
    assert_handtest_input_safety_stop(
        &safe().with_input_voltage(InputVoltage::new(Voltage::from_volts(44.0))),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(
        &safe().with_temperatures(
            MosfetTemperature::new(Temperature::from_degrees_celsius(25.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(86.0)),
        ),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(
        &safe().with_temperatures(
            MosfetTemperature::new(Temperature::from_degrees_celsius(76.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(25.0)),
        ),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(
        &safe().with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet)),
        2.4,
        2.4,
        7,
    );
    assert_handtest_input_safety_stop(&safe(), 4.0, 2.4, 8);
}

fn assert_handtest_input_safety_stop(
    fw: &vescpkg_rs::test_support::FirmwareTest,
    adc1: f32,
    adc2: f32,
    expected_stage: u8,
) {
    fw.set_imu_ready(true);
    fw.set_analog_voltages(adc1, adc2);
    let package = fw.start_package::<Keel>().unwrap();
    fw.set_clock_ticks(20);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    package
        .with_state_mut(|s| {
            s.control = ControlState::Driving {
                mode: ArmedMode::Handtest,
                command: Command {
                    time: 2000,
                    issued: 0.,
                },
            }
        })
        .unwrap();
    fw.set_clock_ticks(40);
    package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
    let state = package
        .with_state_mut(|s| {
            (
                s.is_armed(),
                s.is_driving(),
                s.mode_code(),
                s.control.stage(),
            )
        })
        .unwrap();
    assert_eq!(state, (true, false, 1, expected_stage));
    assert_eq!(fw.motor_release_count(), 1);
    assert!(package.stop());
}

#[test]
fn handtest_current_authorization_does_not_add_a_pad_gate() {
    for (drive, brake, expected) in [(20., 20., 7.), (4., 20., 4.), (20., 3., 3.)] {
        exercise_footpad(drive, brake, expected);
    }
}

fn exercise_footpad(drive: f32, brake: f32, expected: f32) {
    use vescpkg_rs::{
        DirectionalMotorCurrent, InputVoltage, MotorCurrentLimit, test_support::FirmwareTest,
    };
    let fw = FirmwareTest::new()
        .with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(drive)),
            MotorCurrentLimit::new(Current::from_amps(brake)),
        )
        .with_input_voltage(InputVoltage::new(Voltage::from_volts(59.8)))
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::ZERO));
    fw.set_imu_ready(true);
    let package = fw.start_package::<Keel>().unwrap();
    package.app_data::<Panel>(b"KEEL\x02\x03").unwrap();
    let mut worker = Worker::default();
    let mut ticks = 0;
    let mut simulate = |a, b, n| {
        fw.set_analog_voltages(a, b);
        for _ in 0..n {
            ticks += 20;
            fw.set_clock_ticks(ticks);
            package.imu_read::<Sample>(pitch_rate_imu_sample()).unwrap();
            let time = ticks * 100;
            let job = package
                .with_state_mut(|s| worker.take(s, time, &fw.motor()))
                .unwrap()
                .unwrap();
            let decision = worker.solve(&job, time);
            package
                .with_state_mut(|s| {
                    s.finish(
                        &job,
                        decision,
                        time + 200,
                        200,
                        Diagnostics::default(),
                        &fw.motor(),
                    );
                })
                .unwrap();
        }
    };
    for (a, b, direction) in [(2.4, 0., 1.), (0., 2.4, -1.)] {
        fw.set_imu_attitude(
            Angle::from_degrees(0.),
            Angle::from_degrees(-direction),
            Angle::from_degrees(0.),
        );
        simulate(0., 0., 3);
        let status = package.app_data::<Panel>(b"KEEL\x02\x00").unwrap();
        let mut select = *b"KEEL\x02\x04\0\0\0\0";
        select[6..].copy_from_slice(&status.reply().unwrap()[8..12]);
        let selected = package.app_data::<Panel>(&select).unwrap();
        assert_eq!(&selected.reply().unwrap()[5..8], &[1, 1, 1]);
        let issued = fw.current_command_count();
        let releases = fw.motor_release_count();
        simulate(0., 0., 55);
        simulate(a, b, 100);
        assert_eq!(fw.current_command_count(), issued);
        simulate(2.4, 2.4, 90);
        assert!(fw.current_command_count() > issued);
        fw.set_imu_attitude(
            Angle::from_degrees(0.),
            Angle::from_degrees(-5. * direction),
            Angle::from_degrees(0.),
        );
        simulate(2.4, 2.4, 40);
        let issued = fw.commanded_current().current().as_amps();
        assert!((issued.abs() - expected).abs() < 1e-4);
        assert!(issued.abs() <= HANDTEST_AMPS);
        simulate(a, b, 1);
        assert_eq!(fw.motor_release_count(), releases);
        assert!(package.with_state_mut(|s| s.is_driving()).unwrap());
        package.app_data::<Panel>(b"KEEL\x02\x03").unwrap();
    }
    assert!(package.stop());
    assert_eq!(fw.current_command_count(), fw.reset_timeout_count());
}

#[test]
fn arming_needs_a_fresh_board_reply_and_cannot_restart_an_active_session() {
    let mut rig = Rig::default();
    let t = rig.input.acquired_us.wrapping_add(500);
    let mut request = *b"KEEL\x02\x04\0\0\0\0";
    request[6..].copy_from_slice(&t.to_le_bytes());
    assert_eq!(rig.session.packet(&request, t, &rig.motor).unwrap()[5], 0);
    rig.run(400, Pads::Released);
    assert_eq!(
        rig.session
            .packet(&request, rig.input.acquired_us, &rig.motor)
            .unwrap()[5],
        0
    );
    rig.arm();
    rig.run(55, Pads::Released);
    rig.run(80, Pads::Both);
    rig.arm();
    assert!(rig.session.is_armed());
    assert_eq!(rig.session.mode_code(), 1);
    rig.run(1, Pads::One);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert_eq!(rig.session.mode_code(), 1);
}

#[test]
fn stale_or_superseded_solver_output_cannot_reach_the_motor() {
    for superseded in [true, false] {
        let mut rig = Rig::engaged();
        let now = rig.input.acquired_us;
        let job = Job {
            frame: rig.input,
            generation: rig.session.generation,
            count: rig.session.count,
            mode: rig.session.armed_mode(),
            settings: rig.session.settings,
            margin: 1.,
            unloaded: false,
            speed: rig.input.sample.speed,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
        };
        let issued = rig.motor.calls.get();
        if superseded {
            rig.session.count += 1;
        }
        let delay = if superseded { 500 } else { 1600 };
        for _ in 0..3 {
            rig.session.finish(
                &job,
                Decision::Request(1.),
                now.wrapping_add(delay),
                delay,
                Diagnostics::default(),
                &rig.motor,
            );
        }
        assert_eq!(rig.motor.calls.get(), issued);
        assert_eq!(
            rig.motor.releases.get(),
            1,
            "superseded={superseded}, late_faults={}",
            rig.session.late_timing_faults
        );
        assert!(rig.session.is_armed());
        assert_eq!(rig.session.mode_code(), 1);
        assert!(!rig.session.is_driving());
        let report = rig
            .session
            .packet(b"KEEL\x02\x05", now.wrapping_add(delay), &rig.motor)
            .unwrap();
        assert_eq!(report[7], if superseded { 4 } else { 5 });
    }
}

#[test]
fn handtest_output_authorization_matches_ride_with_seven_amp_limit() {
    let mut rig = Rig::default();
    for mode in [ArmedMode::Handtest, ArmedMode::Ride] {
        let mut job = Job {
            frame: rig.input,
            generation: 0,
            count: 0,
            mode: Some(mode),
            settings: rig.session.settings,
            margin: 1.,
            unloaded: false,
            speed: 0.,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
        };
        job.frame.pads = Pads::One;
        job.frame.protection = Protection::Available(Bounds::try_symmetric(10.).unwrap());
        rig.session.control = ControlState::Driving {
            mode,
            command: Command {
                time: 0,
                issued: 1.,
            },
        };
        let JobAccess::Active(active) = rig.session.job_access(&job) else {
            panic!("expected armed job")
        };
        let limit = match mode {
            ArmedMode::Handtest => 7.,
            ArmedMode::Ride => 10.,
        };
        for amps in [
            f32::NEG_INFINITY,
            -11.,
            -10.,
            -8.,
            -7.,
            0.,
            7.,
            8.,
            10.,
            11.,
            f32::INFINITY,
            f32::NAN,
        ] {
            let actual = active
                .authorize(amps)
                .map(|current| current.amps().to_bits());
            let expected = (-limit..=limit)
                .contains(&amps)
                .then(|| amps.to_bits())
                .ok_or(Stop::Limits);
            assert_eq!(actual, expected);
        }
        job.frame.protection = Protection::Blocked;
        job.unloaded = true;
        let JobAccess::Active(active) = rig.session.job_access(&job) else {
            panic!("expected armed job")
        };
        assert!(active.authorize(0.).is_ok());
        assert!(active.authorize(1.).is_err());
        assert!(matches!(
            Session::default().job_access(&job),
            JobAccess::Obsolete
        ));
        job.generation += 1;
        assert!(matches!(rig.session.job_access(&job), JobAccess::Obsolete));
        job.generation -= 1;
        job.mode = None;
        assert!(matches!(rig.session.job_access(&job), JobAccess::Obsolete));
        job.mode = Some(match mode {
            ArmedMode::Handtest => ArmedMode::Ride,
            ArmedMode::Ride => ArmedMode::Handtest,
        });
        assert!(matches!(rig.session.job_access(&job), JobAccess::Obsolete));
    }
}

#[test]
fn ride_stop_before_first_command_resets_rolling_proposals() {
    let mut rig = Rig::default();
    let mut worker = Worker::default();
    rig.session.control = ControlState::waiting(ArmedMode::Ride);
    let mut frame = rig.input;
    let mut decision = Decision::Waiting;
    for _ in 0..55 {
        frame.acquired_us = frame.acquired_us.wrapping_add(2000);
        decision = worker.solve(
            &Job {
                frame,
                generation: rig.session.generation,
                count: 0,
                mode: Some(ArmedMode::Ride),
                settings: rig.session.settings,
                margin: 1.,
                unloaded: false,
                speed: frame.sample.speed,
                duty: 0.,
                motor_c: 25.,
                fet_c: 25.,
            },
            frame.acquired_us,
        );
    }
    frame.pads = Pads::Both;
    for _ in 0..100 {
        frame.acquired_us = frame.acquired_us.wrapping_add(2000);
        decision = worker.solve(
            &Job {
                frame,
                generation: rig.session.generation,
                count: 0,
                mode: Some(ArmedMode::Ride),
                settings: rig.session.settings,
                margin: 1.,
                unloaded: false,
                speed: frame.sample.speed,
                duty: 0.,
                motor_c: 25.,
                fet_c: 25.,
            },
            frame.acquired_us,
        );
        if matches!(decision, Decision::Request(_)) {
            break;
        }
    }
    assert!(matches!(decision, Decision::Request(_)));
    assert!(!rig.session.is_driving());

    rig.session.lifecycle_stop(Stop::Contact, &rig.motor);
    frame.acquired_us = frame.acquired_us.wrapping_add(2000);
    let after_stop = worker.solve(
        &Job {
            frame,
            generation: rig.session.generation,
            count: 0,
            mode: Some(ArmedMode::Ride),
            settings: rig.session.settings,
            margin: 1.,
            unloaded: false,
            speed: frame.sample.speed,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
        },
        frame.acquired_us,
    );
    assert!(!matches!(after_stop, Decision::Request(_)));
    assert_eq!(worker.generation, rig.session.generation);
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn old_panel_requests_cannot_arm_the_higher_limit() {
    let mut rig = Rig::default();
    let t = rig.input.acquired_us.wrapping_add(500);
    for op in [1, 2] {
        rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
        let mut request = *b"KEEL\x02\x00\0\0\0\0";
        request[5] = op;
        request[6..].copy_from_slice(&t.to_le_bytes());
        assert!(rig.session.packet(&request, t, &rig.motor).is_none());
        assert!(!rig.session.is_armed());
    }
}

#[test]
fn ride_arm_uses_fresh_challenge_and_reports_mode_two() {
    let mut rig = Rig::default();
    let t = rig.input.acquired_us.wrapping_add(500);
    let status = rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
    let mut req = *b"KEEL\x02\x09\0\0\0\0";
    req[6..10].copy_from_slice(&status[8..12]);
    let reply = rig.session.packet(&req, t, &rig.motor).unwrap();
    assert_eq!(&reply[..8], b"KEEL\x02\x01\x02\x01");
    assert!(rig.session.is_armed());
    assert_eq!(rig.session.packet(&req, t, &rig.motor).unwrap()[5], 0);
}

#[test]
fn rolling_mode_accepts_speed_above_handtest_cutoff_and_one_zone_carve() {
    let mut rig = Rig::default();
    let t = rig.input.acquired_us.wrapping_add(500);
    let status = rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
    let mut req = *b"KEEL\x02\x09\0\0\0\0";
    req[6..10].copy_from_slice(&status[8..12]);
    rig.session.packet(&req, t, &rig.motor).unwrap();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_armed());
    rig.input.sample.speed = 1.2;
    rig.run(1, Pads::One);
    assert!(
        rig.session.is_armed(),
        "rolling ride must not use handtest speed or both-pad vetoes"
    );
    assert_eq!(rig.session.mode_code(), 2);
}

#[test]
fn config_read_write_is_atomic_and_ram_only() {
    let mut rig = Rig::default();
    let t = rig.input.acquired_us.wrapping_add(500);
    let before = rig.session.packet(b"KEEL\x02\x0a", t, &rig.motor).unwrap();
    assert_eq!(&before[..7], b"KEEL\x02\x0a\x01");
    let mut req = [0; 56];
    req[..6].copy_from_slice(b"KEEL\x02\x0b");
    req[6] = 0;
    let fields = [
        0.1325_f32,
        0.62775,
        177. * 0.453_592_37,
        0.06,
        0.,
        55.,
        35.,
        22.,
        6.,
        45.,
        63.,
    ];
    for (i, v) in fields.into_iter().enumerate() {
        req[8 + i * 4..12 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    req[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let accepted = rig.session.packet(&req, t, &rig.motor).unwrap();
    assert_eq!(accepted[6], 1);
    assert_eq!(&accepted[54..], &[0; 10]);
    let persistence = rig.session.packet(b"KEEL\x02\x0d", t, &rig.motor).unwrap();
    assert_eq!(persistence[7], 1);
    assert_eq!(
        u32::from_le_bytes(persistence[8..12].try_into().unwrap()),
        1
    );
    req[32..36].copy_from_slice(&0_f32.to_le_bytes());
    let rejected = rig.session.packet(&req, t, &rig.motor).unwrap();
    assert_eq!(rejected[6], 0);
    assert_eq!(&rejected[8..54], &accepted[8..54]);
    rig.run(1, Pads::Released);
    rig.arm();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    let t = rig.input.acquired_us.wrapping_add(500);
    let armed = rig.session.packet(b"KEEL\x02\x0a", t, &rig.motor).unwrap();
    assert_eq!(&armed[54..], &[0; 10]);
    let mut write = req;
    write[32..36].copy_from_slice(&40_f32.to_le_bytes());
    let rejected = rig.session.packet(&write, t, &rig.motor).unwrap();
    assert_eq!(rejected[6], 0);
    assert_eq!(&rejected[8..54], &armed[8..54]);
}

#[test]
fn app_data_config_edit_preserves_a_vesc_charge_limit_above_panel_range() {
    let mut rig = Rig::default();
    rig.session.settings = settings::KeelSettings::parse_stored(
        settings::KeelSettings::DEFAULT.board().to_raw(),
        settings::RawElectricalLimits {
            drive_a: 55.0,
            brake_a: 35.0,
            discharge_a: 22.0,
            charge_a: 40.0,
            min_v: 45.0,
            max_v: 66.0,
        },
        0.05,
    )
    .expect("valid VESC Tool settings");
    rig.session.sync_config_image();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (index, value) in [
        0.1325_f32, 0.62775, 80.28585, 0.06, 0.0, 55.0, 35.0, 40.0, 40.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + index * 4..12 + index * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());

    let reply = rig
        .session
        .packet(&request, rig.input.acquired_us, &rig.motor)
        .unwrap();

    assert_eq!(reply[6], 1);
    assert_eq!(
        rig.session.settings.discharge_a().to_bits(),
        40.0_f32.to_bits()
    );
    assert_eq!(
        rig.session.settings.charge_a().to_bits(),
        40.0_f32.to_bits()
    );
}

#[test]
fn invalid_app_data_edit_is_atomic_while_arm_challenge_is_pending() {
    let mut rig = Rig::default();
    rig.session
        .packet(b"KEEL\x02\x00", rig.input.acquired_us, &rig.motor)
        .unwrap();
    assert!(rig.session.challenge_token().is_some());
    let settings_before = rig.session.settings;
    let image_before = *rig.session.vesc_tool_config.as_bytes();
    let generation_before = rig.session.generation;
    let revision_before = rig.session.config_revision;
    let challenge_before = rig.session.challenge_token();
    let timer_before = rig.session.challenge_timer();
    let persistence_before = rig.session.eeprom_persist;

    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 55.0, 35.0, 22.0, 31.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let reply = rig
        .session
        .packet(&request, rig.input.acquired_us, &rig.motor)
        .unwrap();

    assert_eq!(reply[6], 0, "invalid edit must be rejected");
    assert_eq!(rig.session.settings, settings_before);
    assert_eq!(rig.session.vesc_tool_config.as_bytes(), &image_before);
    assert_eq!(rig.session.generation, generation_before);
    assert_eq!(rig.session.config_revision, revision_before);
    assert_eq!(rig.session.challenge_token(), challenge_before);
    assert_eq!(rig.session.challenge_timer(), timer_before);
    assert_eq!(rig.session.eeprom_persist, persistence_before);
}

#[test]
fn accepted_app_data_edit_updates_settings_image_revision_and_persistence_once() {
    let mut rig = Rig::default();
    rig.session
        .packet(b"KEEL\x02\x00", rig.input.acquired_us, &rig.motor)
        .unwrap();
    let generation = rig.session.generation;
    let revision = rig.session.config_revision;
    let persistence_revision = rig.session.eeprom_persist.requested_revision();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 54.0, 35.0, 22.0, 6.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    let reply = rig
        .session
        .packet(&request, rig.input.acquired_us, &rig.motor)
        .unwrap();

    assert_eq!(reply[6], 1);
    assert_eq!(rig.session.generation, generation.wrapping_add(1));
    assert_eq!(rig.session.config_revision, revision.wrapping_add(1));
    assert_eq!(rig.session.challenge_token(), None);
    assert_eq!(rig.session.challenge_timer(), None);
    assert_eq!(rig.session.settings.drive_a().to_bits(), 54.0_f32.to_bits());
    assert_ne!(
        rig.session.vesc_tool_config.as_bytes(),
        config_store::VESC_TOOL_DEFAULT_CONFIG.as_slice()
    );
    assert_eq!(
        rig.session.eeprom_persist.requested_revision(),
        persistence_revision.wrapping_add(1)
    );
    assert_eq!(
        rig.session.eeprom_persist.status(),
        vescpkg_rs::DeferredPersistenceStatus::Pending
    );
}

#[test]
fn app_data_edit_while_driving_is_rejected_without_state_changes() {
    let mut rig = Rig::default();
    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: Command {
            time: rig.input.acquired_us,
            issued: 0.,
        },
    };
    assert!(rig.session.is_armed() && rig.session.is_driving() && rig.session.is_ride());
    assert!(!rig.session.can_edit_or_read_trace());
    rig.session
        .packet(b"KEEL\x02\x00", rig.input.acquired_us, &rig.motor)
        .unwrap();
    let settings_before = rig.session.settings;
    let image_before = *rig.session.vesc_tool_config.as_bytes();
    let generation_before = rig.session.generation;
    let revision_before = rig.session.config_revision;
    let challenge_before = rig.session.challenge_token();
    let timer_before = rig.session.challenge_timer();
    let persistence_before = rig.session.eeprom_persist;
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, value) in [
        0.133_f32, 0.628, 80.0, 0.015, 0.0, 54.0, 35.0, 22.0, 6.0, 45.0, 66.0,
    ]
    .into_iter()
    .enumerate()
    {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());

    let reply = rig
        .session
        .packet(&request, rig.input.acquired_us, &rig.motor)
        .unwrap();
    assert_eq!(reply[6], 0);
    assert_eq!(rig.session.settings, settings_before);
    assert_eq!(rig.session.vesc_tool_config.as_bytes(), &image_before);
    assert_eq!(rig.session.generation, generation_before);
    assert_eq!(rig.session.config_revision, revision_before);
    assert_eq!(rig.session.challenge_token(), challenge_before);
    assert_eq!(rig.session.challenge_timer(), timer_before);
    assert_eq!(rig.session.eeprom_persist, persistence_before);
}

#[test]
fn configuration_persistence_distinguishes_unsaved_and_saved_revisions() {
    let mut session = Session::default();
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Unsaved
    );

    session.saved_config_revision = Some(session.config_revision);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Saved
    );

    session.generation = session.generation.wrapping_add(1);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Saved
    );

    session.config_revision = session.config_revision.wrapping_add(1);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Unsaved
    );
    let _write = session
        .eeprom_persist
        .request((session.settings, session.config_revision), false);
    assert_eq!(
        session.config_persistence_status(),
        ConfigPersistenceStatus::Pending
    );
    let reply = session
        .packet(b"KEEL\x02\x0d", 0, &Recorder::default())
        .expect("persistence status reply");
    assert_eq!(reply[7], ConfigPersistenceStatus::Pending as u8);
    assert_eq!(u32::from_le_bytes(reply[8..12].try_into().unwrap()), 1);
    assert_eq!(reply[12], 1);
    assert_eq!(u32::from_le_bytes(reply[13..17].try_into().unwrap()), 0);
}

#[test]
fn ride_stays_engaged_through_cruise_carving_and_slow_heel_lift() {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_driving());

    rig.input.sample.speed = 0.9;
    rig.run(1, Pads::Both);
    assert!(rig.session.is_driving());
    assert!(rig.session.control.issued().abs() > 7.);
    rig.run(15_050, Pads::Both);
    assert!(
        rig.session.is_armed() && rig.session.is_driving(),
        "Ride has no 30 s timeout"
    );

    rig.run(1, Pads::One);
    assert!(
        rig.session.is_driving(),
        "one-pad carve above heel-lift speed must continue"
    );
    rig.input.sample.speed = 0.1;
    rig.run(126, Pads::One);
    assert_eq!(rig.session.control.stage(), 8);
    assert!(!rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert_eq!(rig.motor.releases.get(), 1);
}

#[test]
fn ride_warning_margin_pushes_back_and_diagnostics_remain_finite() {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    rig.input.sample.speed = 1.;
    rig.run(1, Pads::Both);
    for _ in 0..80 {
        rig.input.acquired_us = rig.input.acquired_us.wrapping_add(2000);
        rig.input.pads = Pads::Both;
        rig.session.publish(
            Reading {
                frame: rig.input,
                adc: [0.; 2],
                volts: 59.,
                erpm: 0.,
                margin: 0.,
                duty: 0.85,
                motor_c: 25.,
                fet_c: 26.,
                unloaded: false,
                config_generation: rig.session.generation,
            },
            rig.input.acquired_us,
            &rig.motor,
        );
        let now = rig.input.acquired_us;
        let job = rig.worker.take(&mut rig.session, now, &rig.motor).unwrap();
        let result = rig.worker.solve(&job, now);
        let diagnostics = rig.worker.diagnostics(&job);
        rig.session
            .finish(&job, result, now + 400, 300, diagnostics, &rig.motor);
    }
    assert!(rig.session.is_armed());
    assert!(rig.session.diagnostics.pushback.abs() > f32::EPSILON);
    let reply = rig
        .session
        .packet(
            b"KEEL\x02\x0c",
            rig.input.acquired_us.wrapping_add(500),
            &rig.motor,
        )
        .unwrap();
    assert_eq!(&reply[6..8], &[2, 4]);
    let values: [f32; 9] = core::array::from_fn(|i| {
        f32::from_le_bytes(reply[12 + i * 4..16 + i * 4].try_into().unwrap())
    });
    assert!(values[0].abs() > f32::EPSILON);
    assert!(values[3].abs() > f32::EPSILON);
    assert!(values[4].abs() <= f32::EPSILON);
    assert!(values[..8].iter().all(|v| v.is_finite()));
}

#[test]
fn ride_fault_stops_release_the_motor() {
    for fault in 0..3 {
        let mut rig = Rig::default();
        rig.arm_ride();
        rig.run(55, Pads::Released);
        rig.run(85, Pads::Both);
        assert!(rig.session.is_driving());
        match fault {
            0 => {
                rig.input.sample.pitch = 0.28;
                rig.run(1, Pads::Both);
                assert_eq!(rig.session.control.stage(), 9);
            }
            1 => {
                rig.input.protection = Protection::Blocked;
                rig.run(1, Pads::Both);
                assert_eq!(rig.session.control.stage(), 7);
            }
            _ => {
                let t = rig.input.acquired_us.wrapping_add(10_001);
                rig.session.watchdog_at(t, &rig.motor);
                assert_eq!(rig.session.control.stage(), 5);
            }
        }
        assert!(!rig.session.is_driving());
        assert!(rig.session.is_armed() && rig.session.is_ride());
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

#[test]
fn handtest_rebuild_and_stop_preserve_custom_board_params() {
    let mut rig = Rig::default();
    let mut request = [0; 56];
    request[..6].copy_from_slice(b"KEEL\x02\x0b");
    let fields = [
        0.1325_f32,
        0.4,
        80.5 * 0.453_592_37,
        0.06,
        0.,
        55.,
        35.,
        22.,
        6.,
        45.,
        63.,
    ];
    for (i, value) in fields.into_iter().enumerate() {
        request[8 + i * 4..12 + i * 4].copy_from_slice(&value.to_le_bytes());
    }
    request[52..54].copy_from_slice(&15_u16.to_le_bytes());
    assert_eq!(
        rig.session
            .packet(&request, rig.input.acquired_us, &rig.motor)
            .unwrap()[6],
        1
    );
    let params = rig.session.settings.board();
    assert!((params.kt_nm_per_a() - 0.4).abs() < 1e-6);
    let mut custom = Handtest::with_params(params);
    let mut standard = Handtest::default();
    let mut frame = rig.input;
    frame.sample.pitch = 0.001;
    frame.protection = Protection::Available(Bounds::try_symmetric(7.).unwrap());
    let mut custom_current = 0.;
    let mut standard_current = 0.;
    for _ in 0..20 {
        custom_current = match custom.preview(frame) {
            Decision::Request(amps) => amps,
            other => panic!("configured Handtest preview failed: {other:?}"),
        };
        standard_current = match standard.preview(frame) {
            Decision::Request(amps) => amps,
            other => panic!("default Handtest preview failed: {other:?}"),
        };
    }
    assert!(
        (custom_current / standard_current - 0.62775 / 0.4).abs() < 0.02,
        "custom={custom_current}, standard={standard_current}"
    );

    frame.protection = Protection::Blocked;
    assert_eq!(custom.preview(frame), Decision::Waiting);
    assert_eq!(standard.preview(frame), Decision::Waiting);
    frame.protection = Protection::Available(Bounds::try_symmetric(7.).unwrap());
    let (mut after_invalid, mut after_invalid_standard) = (0., 0.);
    for _ in 0..20 {
        after_invalid = match custom.preview(frame) {
            Decision::Request(amps) => amps,
            other => panic!("configured Handtest did not recover after invalid preview: {other:?}"),
        };
        after_invalid_standard = match standard.preview(frame) {
            Decision::Request(amps) => amps,
            other => panic!("default Handtest did not recover after invalid preview: {other:?}"),
        };
    }
    assert!((after_invalid / after_invalid_standard - 0.62775 / 0.4).abs() < 0.02);

    frame.acquired_us = frame.acquired_us.wrapping_add(2000);
    assert!(matches!(
        custom.tick(frame, frame.acquired_us + 5000, 0.),
        Decision::Stopped(Stop::Timing)
    ));
    frame.acquired_us = frame.acquired_us.wrapping_add(2000);
    assert!(matches!(
        standard.tick(frame, frame.acquired_us + 5000, 0.),
        Decision::Stopped(Stop::Timing)
    ));
    let (mut after_stop, mut after_stop_standard) = (0., 0.);
    for _ in 0..20 {
        after_stop = match custom.preview(frame) {
            Decision::Request(amps) => amps,
            other => panic!("configured Handtest did not recover after stop: {other:?}"),
        };
        after_stop_standard = match standard.preview(frame) {
            Decision::Request(amps) => amps,
            other => panic!("default Handtest did not recover after stop: {other:?}"),
        };
    }
    assert!((after_stop / after_stop_standard - 0.62775 / 0.4).abs() < 0.02);
}

fn ride_step(rig: &mut Rig, pads: Pads, unloaded: bool, protection: Protection) {
    rig.input.acquired_us = rig.input.acquired_us.wrapping_add(2000);
    rig.input.pads = pads;
    rig.input.protection = protection;
    let time = rig.input.acquired_us;
    rig.session.publish(
        Reading {
            frame: rig.input,
            adc: [0.; 2],
            volts: 59.,
            erpm: 0.,
            margin: 1.,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
            unloaded,
            config_generation: rig.session.generation,
        },
        time,
        &rig.motor,
    );
    let Some(job) = rig.worker.take(&mut rig.session, time, &rig.motor) else {
        return;
    };
    let result = rig.worker.solve(&job, time);
    rig.session.finish(
        &job,
        result,
        time + 400,
        300,
        Diagnostics::default(),
        &rig.motor,
    );
}

#[test]
fn armed_modes_tolerate_brief_unloaded_and_stop_on_sustained_freefall() {
    for ride in [false, true] {
        let mut rig = Rig::default();
        if ride {
            rig.arm_ride();
        } else {
            rig.arm();
        }
        rig.run(55, Pads::Released);
        rig.run(85, Pads::Both);
        assert!(rig.session.is_driving());
        for _ in 0..25 {
            ride_step(&mut rig, Pads::Both, true, Protection::Blocked);
        }
        assert!(rig.session.is_armed() && rig.session.is_driving());
        assert_eq!(rig.session.control.issued().to_bits(), 0.0_f32.to_bits());
        for _ in 0..51 {
            ride_step(&mut rig, Pads::Both, true, Protection::Blocked);
        }
        assert_eq!(rig.session.control.stage(), 7);
        assert!(!rig.session.is_driving());
        assert!(rig.session.is_armed());
        assert_eq!(rig.session.is_ride(), ride);
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

#[test]
fn ride_treats_indeterminate_pads_as_absent_at_speed() {
    let mut rig = Rig::default();
    rig.arm_ride();
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    rig.input.sample.speed = 2.;
    rig.run(1, Pads::Both);
    for _ in 0..126 {
        ride_step(
            &mut rig,
            Pads::Indeterminate,
            false,
            Protection::Available(Bounds::try_symmetric(55.).unwrap()),
        );
    }
    assert_eq!(rig.session.control.stage(), 8);
    assert!(!rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert_eq!(rig.motor.releases.get(), 1);
}

#[test]
fn ride_tolerates_single_transient_timing_glitch_and_stops_on_sustained_loss() {
    let mut rig = Rig::engaged();
    rig.session.control = ControlState::Driving {
        mode: ArmedMode::Ride,
        command: rig.session.control.command().unwrap(),
    };
    let t = rig.input.acquired_us.wrapping_add(2000);
    let reading = Reading {
        frame: rig.input,
        adc: [0.; 2],
        volts: 59.,
        erpm: 0.,
        margin: 1.,
        duty: 0.,
        motor_c: 25.,
        fet_c: 25.,
        unloaded: false,
        config_generation: rig.session.generation,
    };
    rig.session.publish(reading, t, &rig.motor);
    rig.session.publish(reading, t, &rig.motor);
    let _job = rig.worker.take(&mut rig.session, t, &rig.motor).unwrap();
    assert_eq!(rig.session.transient_timing_faults, 1);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert!(rig.session.control.issued().abs() > 0.);
    let calls = rig.motor.calls.get();
    let mut time = t;
    for expected_faults in [2, 3] {
        time = time.wrapping_add(2000);
        rig.session.publish(
            Reading {
                frame: rig.input,
                ..reading
            },
            time,
            &rig.motor,
        );
        rig.session.publish(
            Reading {
                frame: rig.input,
                ..reading
            },
            time,
            &rig.motor,
        );
        let job = rig.worker.take(&mut rig.session, time, &rig.motor);
        assert_eq!(job.is_some(), expected_faults == 2);
        if expected_faults == 2 {
            assert!(rig.session.is_armed());
            assert_eq!(rig.session.transient_timing_faults, 2);
        } else {
            assert!(rig.session.is_armed() && rig.session.is_ride());
        }
    }
    assert_eq!(rig.session.control.stage(), 5);
    assert!(!rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert_eq!(rig.motor.releases.get(), 1);
    assert_eq!(rig.motor.calls.get(), calls);
}

#[test]
fn worker_cannot_relabel_a_pending_preview_as_armed() {
    let mut rig = Rig::default();
    let reading = rig.session.reading.unwrap();
    let now = reading.frame.acquired_us;
    rig.session.publish(reading, now, &rig.motor);
    rig.arm();
    assert!(rig.session.is_armed());
    assert!(rig.worker.take(&mut rig.session, now, &rig.motor).is_none());
    rig.run(1, Pads::Released);
    assert_eq!(rig.session.transient_timing_faults, 0);
    assert_eq!(rig.motor.calls.get(), 0);
}

#[test]
fn idle_decision_releases_the_live_command_once() {
    for decision in [Decision::Waiting, Decision::Ready, Decision::Settling] {
        let mut rig = Rig::engaged();
        let now = rig.input.acquired_us.wrapping_add(500);
        rig.session
            .publish(rig.session.reading.unwrap(), now, &rig.motor);
        let job = rig.worker.take(&mut rig.session, now, &rig.motor).unwrap();
        rig.session
            .finish(&job, decision, now, 0, Diagnostics::default(), &rig.motor);
        assert!(matches!(
            rig.session.control,
            ControlState::ArmedIdle { .. }
        ));
        assert!(rig.session.control.command().is_none());
        rig.session.stop(&rig.motor);
        assert_eq!(rig.motor.releases.get(), 1);
    }
}

#[test]
fn stale_generation_reading_dropped_and_stop_clears_diagnostics() {
    let mut rig = Rig::engaged();
    let count = rig.session.count;
    let mut stale = rig.session.reading.unwrap();
    stale.config_generation = rig.session.generation.wrapping_sub(1);
    rig.session
        .publish(stale, rig.input.acquired_us, &rig.motor);
    assert_eq!(rig.session.count, count);
    rig.session.diagnostics = Diagnostics {
        equilibrium: 1.,
        attitude: 2.,
        pushback: 3.,
        grade: 4.,
        margin: 5.,
        ..Diagnostics::default()
    };
    let job = Job {
        frame: rig.input,
        generation: rig.session.generation.wrapping_sub(1),
        count,
        mode: rig.session.armed_mode(),
        settings: rig.session.settings,
        margin: 1.,
        unloaded: false,
        speed: 0.,
        duty: 0.,
        motor_c: 0.,
        fet_c: 0.,
    };
    rig.session.finish(
        &job,
        Decision::Request(2.),
        rig.input.acquired_us,
        10,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(
        rig.session.diagnostics.pushback.to_bits(),
        3.0_f32.to_bits()
    );
    rig.session.stop(&rig.motor);
    let d = rig.session.diagnostics;
    assert_eq!(
        [d.equilibrium, d.attitude, d.pushback, d.grade, d.margin].map(f32::to_bits),
        [0.0_f32; 5].map(f32::to_bits)
    );
}

#[test]
fn config_write_invalidates_challenge_and_reload_resets_defaults() {
    let mut rig = Rig::default();
    let t = rig.input.acquired_us.wrapping_add(500);
    let status = rig.session.packet(b"KEEL\x02\x00", t, &rig.motor).unwrap();
    let mut write = [0; 56];
    write[..6].copy_from_slice(b"KEEL\x02\x0b");
    for (i, v) in [
        0.1325_f32,
        0.62775,
        80.5 * 0.453_592_37,
        0.06,
        0.,
        54.,
        35.,
        22.,
        6.,
        45.,
        63.,
    ]
    .into_iter()
    .enumerate()
    {
        write[8 + i * 4..12 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    write[52..54].copy_from_slice(&15_u16.to_le_bytes());
    assert_eq!(rig.session.packet(&write, t, &rig.motor).unwrap()[6], 1);
    let mut arm = *b"KEEL\x02\x09\0\0\0\0";
    arm[6..10].copy_from_slice(&status[8..12]);
    assert_eq!(rig.session.packet(&arm, t, &rig.motor).unwrap()[5], 0);
    let reloaded = Session::new().unwrap();
    assert!(reloaded.is_armed() && reloaded.is_ride());
    assert_eq!(
        reloaded.settings.board().radius_m().to_bits(),
        BoardParams::pint().radius_m().to_bits()
    );
    assert_eq!(
        reloaded.settings.board().kt_nm_per_a().to_bits(),
        BoardParams::pint().kt_nm_per_a().to_bits()
    );
}

#[test]
fn ride_boots_armed_never_auto_disarms_and_remounts_after_dismount() {
    let mut rig = Rig {
        session: Session::new().unwrap(),
        ..Rig::default()
    };
    rig.worker = Worker::default();
    rig.input.acquired_us = 30_000_001;
    rig.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    assert!(rig.session.is_armed() && rig.session.is_ride() && !rig.session.is_driving());
    rig.session.watchdog_at(30_000_001, &rig.motor);
    assert!(rig.session.is_armed() && rig.session.is_ride());
    // A held pad at startup cannot satisfy the released then both-pad mount sequence.
    rig.run(160, Pads::Both);
    assert!(!rig.session.is_driving());
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_driving());
    rig.input.sample.speed = 0.1;
    rig.run(126, Pads::One);
    assert_eq!(rig.session.control.stage(), 8);
    assert!(!rig.session.is_driving());
    assert_eq!(rig.motor.releases.get(), 1);
    assert!(rig.session.is_armed() && rig.session.is_ride());
    assert!(rig.session.trace.frozen());
    rig.run(55, Pads::Released);
    rig.run(85, Pads::Both);
    assert!(rig.session.is_driving());
    assert!(rig.session.is_armed() && rig.session.is_ride());
}

#[test]
fn fifteen_s_pack_voltage_ceiling_has_full_charge_margin() {
    let config = settings::KeelSettings::DEFAULT;
    assert_eq!(config.max_v().to_bits(), 66.0_f32.to_bits());
    let limits = keel_core::lifecycle::Envelope::parse(keel_core::lifecycle::RawEnvelope {
        drive_a: config.drive_a(),
        brake_a: config.brake_a(),
        min_v: config.min_v(),
        max_v: config.max_v(),
        max_motor_c: 85.,
        max_fet_c: 75.,
        max_abs_duty: 0.95,
    })
    .unwrap();
    let electrical = |volts| {
        keel_core::lifecycle::Electrical::parse(keel_core::lifecycle::RawElectrical {
            volts,
            motor_c: 25.,
            fet_c: 25.,
            duty: 0.,
            traction: true,
            firmware_fault: false,
        })
        .unwrap()
    };
    let (protection, margin) = limits.rolling_with_params(
        electrical(63.),
        keel_core::lifecycle::Supply::parse(keel_core::lifecycle::RawSupply {
            discharge_a: config.discharge_a(),
            charge_a: config.charge_a(),
            resistance_ohm: config.resistance_ohm(),
        })
        .unwrap(),
        0.,
        config.board(),
    );
    assert!(matches!(protection, Protection::Available(_)));
    assert!((margin - 1.).abs() < f32::EPSILON);
    let (protection, _) = limits.rolling_with_params(
        electrical(66.),
        keel_core::lifecycle::Supply::parse(keel_core::lifecycle::RawSupply {
            discharge_a: config.discharge_a(),
            charge_a: config.charge_a(),
            resistance_ohm: config.resistance_ohm(),
        })
        .unwrap(),
        0.,
        config.board(),
    );
    assert!(matches!(protection, Protection::Blocked));
}

#[test]
fn armed_idle_stop_freezes_trace_with_stop_code() {
    for ride in [false, true] {
        let mut rig = Rig::default();
        if ride {
            rig.arm_ride();
        } else {
            rig.arm();
        }
        rig.run(10, Pads::Released);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.is_ride(), ride);
        assert!(!rig.session.trace.frozen());

        rig.run(1, Pads::Invalid);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.is_ride(), ride);
        assert_eq!(rig.session.control.stage(), 8);
        assert_eq!(rig.motor.releases.get(), 0);
        assert!(rig.session.trace.frozen());

        rig.run(5, Pads::Released);
        let head = rig
            .session
            .packet(
                b"KEEL\x02\x06",
                rig.input.acquired_us.wrapping_add(500),
                &rig.motor,
            )
            .unwrap();
        assert_eq!(&head[6..8], &[1, 8]);
    }
}

#[test]
fn superseded_job_while_driving_stops_immediately_with_superseded_cause() {
    for delay in [500_u32, 2000] {
        let mut rig = Rig::engaged();
        let now = rig.input.acquired_us;
        let job = Job {
            frame: rig.input,
            generation: rig.session.generation,
            count: rig.session.count,
            mode: rig.session.armed_mode(),
            settings: rig.session.settings,
            margin: 1.,
            unloaded: false,
            speed: rig.input.sample.speed,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
        };
        let issued = rig.motor.calls.get();
        rig.session.count = rig.session.count.wrapping_add(1);
        rig.session.finish(
            &job,
            Decision::Request(1.),
            now.wrapping_add(delay),
            delay,
            Diagnostics::default(),
            &rig.motor,
        );
        assert_eq!(rig.motor.calls.get(), issued);
        assert_eq!(rig.motor.releases.get(), 1);
        assert!(rig.session.is_armed() && !rig.session.is_driving());
        assert_eq!(rig.session.control.stage(), 5);
        assert_eq!(rig.session.late_timing_faults, 0);
        assert!(rig.session.trace.frozen());
        let report = rig
            .session
            .packet(b"KEEL\x02\x05", now.wrapping_add(delay), &rig.motor)
            .unwrap();
        assert_eq!(report[7], 4);
    }
}

fn publish_and_take_step(rig: &mut Rig, unloaded: bool) -> (Job, u32) {
    rig.input.acquired_us = rig.input.acquired_us.wrapping_add(2600);
    if unloaded {
        rig.input.protection = Protection::Blocked;
    }
    let time = rig.input.acquired_us;
    rig.session.publish(
        Reading {
            frame: rig.input,
            adc: [0.; 2],
            volts: 59.,
            erpm: 0.,
            margin: 1.,
            duty: 0.,
            motor_c: 25.,
            fet_c: 25.,
            unloaded,
            config_generation: rig.session.generation,
        },
        time,
        &rig.motor,
    );
    let job = rig.worker.take(&mut rig.session, time, &rig.motor).unwrap();
    (job, time)
}

#[test]
fn transiently_late_unloaded_completion_revokes_prior_nonzero_current() {
    let mut rig = Rig::engaged();
    assert!(rig.session.control.issued().abs() > 0.);
    let prior_current = rig.session.control.issued();
    assert!(
        rig.motor
            .last
            .get()
            .is_some_and(|amps| (amps - prior_current).abs() < 1e-6)
    );

    let (held_job, held_time) = publish_and_take_step(&mut rig, false);
    let calls_before_hold = rig.motor.calls.get();
    rig.session.finish(
        &held_job,
        Decision::Request(prior_current + 0.5),
        held_time.wrapping_add(2500),
        2500,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(rig.motor.calls.get(), calls_before_hold);
    assert_eq!(
        rig.session.control.issued().to_bits(),
        prior_current.to_bits()
    );
    assert_eq!(rig.session.late_timing_faults, 1);

    let (unloaded_job, unloaded_time) = publish_and_take_step(&mut rig, true);
    let decision = rig.worker.solve(&unloaded_job, unloaded_time);
    assert!(matches!(
        decision,
        Decision::Request(amps) if amps.to_bits() == 0.0_f32.to_bits()
    ));
    let calls_before_unloaded = rig.motor.calls.get();
    rig.session.finish(
        &unloaded_job,
        decision,
        unloaded_time.wrapping_add(2500),
        2500,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(rig.motor.calls.get(), calls_before_unloaded + 1);
    assert_eq!(
        rig.motor.last.get().map(f32::to_bits),
        Some(0.0_f32.to_bits())
    );
    assert_eq!(rig.session.control.issued().to_bits(), 0.0_f32.to_bits());
    assert_eq!(rig.motor.releases.get(), 0);
    assert!(rig.session.is_armed() && rig.session.is_driving());
    assert_eq!(rig.session.late_timing_faults, 2);

    let (third_job, third_time) = publish_and_take_step(&mut rig, true);
    let third_decision = rig.worker.solve(&third_job, third_time);
    rig.session.finish(
        &third_job,
        third_decision,
        third_time.wrapping_add(2500),
        2500,
        Diagnostics::default(),
        &rig.motor,
    );
    assert_eq!(rig.motor.releases.get(), 1);
    assert!(!rig.session.is_driving());
    assert_eq!(rig.session.control.stage(), 5);
    let report = rig
        .session
        .packet(b"KEEL\x02\x05", third_time.wrapping_add(2500), &rig.motor)
        .unwrap();
    assert_eq!(report[7], 5);
}

mod readiness;
mod trace;
