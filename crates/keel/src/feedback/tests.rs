use super::*;
use vescpkg_rs::{
    Angle, AngularVelocity, Current, FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier,
    FirmwareFault, Ratio, SampleRate, SystemInstant, Temperature, VescSeconds, Voltage,
    test_support::FirmwareTest,
};

struct TelemetrySmoother(FilteredSlew);

impl TelemetrySmoother {
    fn new(config: FilteredSlewConfig, rate: SampleRate) -> Self {
        let mut inner = FilteredSlew::default();
        inner.configure(config, rate);
        Self(inner)
    }

    fn update(&mut self, target: Angle, max_speed: AngularVelocity, elapsed: VescSeconds) {
        self.0
            .update(target, max_speed, FilteredSlewMultiplier::ONE, elapsed);
    }

    fn value(&self) -> Angle {
        self.0.value()
    }
}

fn select(
    feedback: &mut HapticFeedback,
    driving: bool,
    duty: f32,
    volts: f32,
    now: u32,
) -> Option<WarningKind> {
    if !driving {
        feedback.silence(FirmwareTest::new().audio());
        return None;
    }
    feedback.select_warning_full(
        WarningConditions {
            pads: crate::Pads::Both,
            margin: Ratio::clamped(0.5),
            duty: Ratio::clamped(duty),
            motor_temp: Temperature::from_degrees_celsius(25.0),
            fet_temp: Temperature::from_degrees_celsius(25.0),
            battery_voltage: Voltage::from_volts(volts),
            min_voltage: Voltage::from_volts(45.0),
            max_voltage: Voltage::from_volts(66.0),
            current: Current::from_amps(0.0),
            current_limit: Current::from_amps(20.0),
            bms: BmsWarningFlags::none(),
        },
        SystemInstant::from_ticks(now),
    )
}

#[test]
fn fresh_fifteen_cell_pack_is_silent_stationary_and_moving() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(select(&mut feedback, false, 0.0, 63.0, 0), None);
    assert_eq!(select(&mut feedback, true, 0.2, 63.0, 1), None);
}

fn select_full(
    feedback: &mut HapticFeedback,
    current: f32,
    bms: BmsWarningFlags,
) -> Option<WarningKind> {
    feedback.select_warning_full(
        WarningConditions {
            pads: crate::Pads::Both,
            margin: Ratio::clamped(0.5),
            duty: Ratio::clamped(0.2),
            motor_temp: Temperature::from_degrees_celsius(25.0),
            fet_temp: Temperature::from_degrees_celsius(25.0),
            battery_voltage: Voltage::from_volts(63.0),
            min_voltage: Voltage::from_volts(45.0),
            max_voltage: Voltage::from_volts(66.0),
            current: Current::from_amps(current),
            current_limit: Current::from_amps(20.0),
            bms,
        },
        SystemInstant::from_ticks(0),
    )
}

#[test]
fn current_saturation_warns_at_ninety_percent() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(
        select_full(&mut feedback, 18.0, BmsWarningFlags::none()),
        Some(WarningKind::Current)
    );
    let mut feedback = HapticFeedback::new();
    assert_eq!(
        select_full(&mut feedback, 17.9, BmsWarningFlags::none()),
        None
    );
}

#[test]
fn bms_alerts_take_priority_immediately() {
    for bms in [
        BmsWarningFlags {
            high_voltage: true,
            low_voltage: false,
            over_temp: false,
        },
        BmsWarningFlags {
            high_voltage: false,
            low_voltage: true,
            over_temp: false,
        },
        BmsWarningFlags {
            high_voltage: false,
            low_voltage: false,
            over_temp: true,
        },
    ] {
        let mut feedback = HapticFeedback::new();
        assert_eq!(
            select_full(&mut feedback, 0.0, bms),
            Some(WarningKind::Voltage)
        );
    }
}

#[test]
fn worker_timing_has_bounded_nonzero_period() {
    let timing = worker_loop_timing();
    let period = timing.nominal_sleep();
    assert!(!period.is_zero());
    assert!(period <= core::time::Duration::from_millis(2));
}

#[test]
fn telemetry_smoother_moves_monotonically_without_overshoot() {
    let config = FilteredSlewConfig {
        time_constant: VescSeconds::from_seconds(0.1),
        engaging_time_constant: VescSeconds::from_seconds(0.1),
        disengaging_time_constant: VescSeconds::from_seconds(0.1),
        winddown_time_constant: VescSeconds::from_seconds(0.1),
    };
    let mut smoother = TelemetrySmoother::new(config, SampleRate::from_hertz(500.0));
    let target = Angle::from_degrees(20.0);
    let mut previous = smoother.value().as_degrees();
    for _ in 0..500 {
        smoother.update(
            target,
            AngularVelocity::from_degrees_per_second(100.0),
            VescSeconds::from_seconds(0.002),
        );
        let value = smoother.value().as_degrees();
        assert!(value >= previous && value <= 20.0);
        previous = value;
    }
}

#[test]
fn stationary_high_voltage_does_not_arm_timer() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(select(&mut feedback, true, 0.0, 64.6, 10), None);
    assert_eq!(feedback.high_voltage_since, None);
}

#[test]
fn moving_high_voltage_waits_strictly_past_half_second_and_resets_on_drop() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(select(&mut feedback, true, 0.2, 64.6, 10_000), None);
    assert_eq!(select(&mut feedback, true, 0.2, 64.6, 15_000), None);
    assert_eq!(
        select(&mut feedback, true, 0.2, 64.6, 15_001),
        Some(WarningKind::Voltage)
    );
    assert_eq!(select(&mut feedback, true, 0.2, 64.4, 15_002), None);
    assert_eq!(feedback.high_voltage_since, None);
    assert_eq!(select(&mut feedback, true, 0.2, 64.6, 20_000), None);
}

#[test]
fn idle_contact_resets_high_voltage_timer_before_driving_resumes() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(select(&mut feedback, true, 0.2, 64.6, 10_000), None);
    assert!(feedback.high_voltage_since.is_some());

    assert_eq!(select(&mut feedback, false, 0.2, 64.6, 15_001), None);
    assert_eq!(feedback.high_voltage_since, None);

    assert_eq!(select(&mut feedback, true, 0.2, 64.6, 15_002), None);
    assert_eq!(select(&mut feedback, true, 0.2, 64.6, 20_002), None);
    assert_eq!(
        select(&mut feedback, true, 0.2, 64.6, 20_003),
        Some(WarningKind::Voltage)
    );
}

#[test]
fn immediate_high_voltage_warns_on_first_tick() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(
        select(&mut feedback, true, 0.2, 65.5, 0),
        Some(WarningKind::Voltage)
    );
}

#[test]
fn low_voltage_warning_is_immediate() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(
        select(&mut feedback, true, 0.2, 48.0, 0),
        Some(WarningKind::Voltage)
    );
}

#[test]
fn silence_clears_high_voltage_timer() {
    let mut feedback = HapticFeedback::new();
    let _ = select(&mut feedback, true, 0.2, 64.6, 10);
    assert!(feedback.high_voltage_since.is_some());
    feedback.silence(FirmwareTest::new().audio());
    assert_eq!(feedback.high_voltage_since, None);
}

#[test]
fn haptic_warning_selection_covers_duty_and_contact() {
    let mut feedback = HapticFeedback::new();
    assert_eq!(
        feedback.select_warning_full(
            WarningConditions {
                pads: crate::Pads::Both,
                margin: Ratio::clamped(0.5),
                duty: Ratio::clamped(0.81),
                motor_temp: Temperature::from_degrees_celsius(25.0),
                fet_temp: Temperature::from_degrees_celsius(25.0),
                battery_voltage: Voltage::from_volts(55.0),
                min_voltage: Voltage::from_volts(45.0),
                max_voltage: Voltage::from_volts(66.0),
                current: Current::ZERO,
                current_limit: Current::from_amps(20.0),
                bms: BmsWarningFlags::none(),
            },
            SystemInstant::from_ticks(0)
        ),
        Some(WarningKind::Duty)
    );
    assert_eq!(
        feedback.select_warning_full(
            WarningConditions {
                pads: crate::Pads::One,
                margin: Ratio::clamped(0.5),
                duty: Ratio::clamped(0.1),
                motor_temp: Temperature::from_degrees_celsius(25.0),
                fet_temp: Temperature::from_degrees_celsius(25.0),
                battery_voltage: Voltage::from_volts(55.0),
                min_voltage: Voltage::from_volts(45.0),
                max_voltage: Voltage::from_volts(66.0),
                current: Current::ZERO,
                current_limit: Current::from_amps(20.0),
                bms: BmsWarningFlags::none(),
            },
            SystemInstant::from_ticks(1)
        ),
        Some(WarningKind::OneSided)
    );
    feedback.silence(FirmwareTest::new().audio());
    assert!(feedback.high_voltage_since.is_none());
}

#[test]
fn drive_warning_priority_keeps_duty_ahead_of_contact_thermal_and_voltage() {
    let mut feedback = HapticFeedback::new();
    let warning = feedback.select_warning_full(
        WarningConditions {
            pads: crate::Pads::One,
            margin: Ratio::clamped(-1.0),
            duty: Ratio::clamped(0.81),
            motor_temp: Temperature::from_degrees_celsius(85.0),
            fet_temp: Temperature::from_degrees_celsius(75.0),
            battery_voltage: Voltage::from_volts(48.0),
            min_voltage: Voltage::from_volts(45.0),
            max_voltage: Voltage::from_volts(66.0),
            current: Current::ZERO,
            current_limit: Current::from_amps(20.0),
            bms: BmsWarningFlags::none(),
        },
        SystemInstant::from_ticks(0),
    );
    assert_eq!(warning, Some(WarningKind::Duty));
}

#[test]
fn runtime_monitors_track_fault_edges_and_sample_rate() {
    let t0 = SystemInstant::from_ticks(10);
    let mut monitors = RuntimeMonitors::new(t0, SampleRate::from_hertz(500.0));
    monitors.observe_fault(FirmwareFault::Unknown, t0);
    assert_eq!(
        monitors.active_fault_code(),
        vescpkg_rs::FirmwareFaultWireCode::from_wire_code(0)
    );
    assert_eq!(monitors.fault_record_count(), 1);
    monitors.observe_sample(
        SystemInstant::from_ticks(20),
        VescSeconds::from_seconds(0.002),
    );
    assert!((monitors.observed_hz() - 500.0).abs() < 1.0);
}
