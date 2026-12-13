#![forbid(unsafe_code)]

use core::num::NonZeroU32;

use vescpkg_rs::{
    Angle, AngularVelocity, AudioChannel, FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier,
    Firmware, FirmwareFault, FirmwareFaultHistory, Frequency, HapticBeatDuration, HapticPlayback,
    HapticPulsePattern, HapticPulsePlayer, Ratio, SampleRate, SampleRateTracker,
    SampleRateTrackingPolicy, Speed, TimestampTicks, VescSeconds, Voltage, WrappingTimer,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WarningKind {
    Duty,
    Voltage,
    Thermal,
    OneSided,
    Current,
}

#[derive(Clone, Copy)]
#[allow(
    clippy::struct_excessive_bools,
    reason = "independent warning conditions"
)]
pub(crate) struct WarningInput {
    pub driving: bool,
    pub margin: f32,
    pub duty: f32,
    pub one_sided: bool,
    pub motor_c: f32,
    pub fet_c: f32,
    pub volts: f32,
    pub min_v: f32,
    pub max_v: f32,
    pub current_amps: f32,
    pub current_limit_amps: f32,
    pub bms_high_voltage: bool,
    pub bms_low_voltage: bool,
    pub bms_temp: bool,
}

pub(crate) struct HapticFeedback {
    player: HapticPulsePlayer<WarningKind>,
    tone_active: bool,
    hv_timer: Option<WrappingTimer>,
}

impl HapticFeedback {
    pub(crate) const fn new() -> Self {
        Self {
            player: HapticPulsePlayer::new(),
            tone_active: false,
            hv_timer: None,
        }
    }

    pub(crate) fn pattern(kind: WarningKind) -> HapticPulsePattern {
        let (ticks, beats) = match kind {
            WarningKind::Duty => (1_200, 2),
            WarningKind::Voltage => (2_500, 4),
            WarningKind::Thermal => (2_000, 4),
            WarningKind::OneSided => (1_000, 4),
            WarningKind::Current => (1_000, 2),
        };
        HapticPulsePattern::repeating(
            HapticBeatDuration::from_ticks(ticks).unwrap_or_else(|| {
                // All pattern durations above are nonzero constants.
                unreachable!()
            }),
            NonZeroU32::new(beats).unwrap_or_else(|| unreachable!()),
        )
    }

    pub(crate) fn select_warning_full(
        &mut self,
        input: WarningInput,
        now: TimestampTicks,
    ) -> Option<WarningKind> {
        let WarningInput {
            driving,
            margin,
            duty,
            one_sided,
            motor_c,
            fet_c,
            volts,
            min_v,
            max_v,
            current_amps,
            current_limit_amps,
            bms_high_voltage,
            bms_low_voltage,
            bms_temp,
        } = input;
        if bms_high_voltage || bms_low_voltage || bms_temp {
            return Some(WarningKind::Voltage);
        }
        let warning = self.select_warning(
            driving, margin, duty, one_sided, motor_c, fet_c, volts, min_v, max_v, now,
        );
        if driving
            && vescpkg_rs::current_limit_saturation(
                vescpkg_rs::Current::from_amps(current_amps),
                vescpkg_rs::Current::from_amps(current_limit_amps),
            )
            .as_ratio()
                >= 0.90
        {
            Some(WarningKind::Current)
        } else {
            warning
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn select_warning(
        &mut self,
        driving: bool,
        margin: f32,
        duty: f32,
        one_sided: bool,
        motor_c: f32,
        fet_c: f32,
        volts: f32,
        min_v: f32,
        max_v: f32,
        now: TimestampTicks,
    ) -> Option<WarningKind> {
        let low_voltage = volts <= min_v + 3.0;
        let hv_threshold = max_v - 1.5;
        let hv_immediate = max_v - 0.5;
        let high_voltage = if driving && duty.abs() > 0.05 && volts >= hv_threshold {
            let timer = self
                .hv_timer
                .get_or_insert_with(|| WrappingTimer::started_at(now));
            volts >= hv_immediate || timer.older_than(now, VescSeconds::from_seconds(0.5))
        } else {
            self.hv_timer = None;
            false
        };
        let voltage_warning = low_voltage || high_voltage;
        let thermal_warning = motor_c >= 80.0 || fet_c >= 70.0;
        if !driving {
            return None;
        }
        if duty.abs() >= 0.80 {
            Some(WarningKind::Duty)
        } else if one_sided {
            Some(WarningKind::OneSided)
        } else if thermal_warning {
            Some(WarningKind::Thermal)
        } else if voltage_warning {
            Some(WarningKind::Voltage)
        } else if margin <= 0.0 && volts < max_v - 1.0 {
            Some(WarningKind::Duty)
        } else {
            None
        }
    }

    pub(crate) fn update(
        &mut self,
        requested: Option<WarningKind>,
        speed_mps: f32,
        now: TimestampTicks,
        audio: vescpkg_rs::FocAudio,
    ) {
        match self.player.update(requested, now, Self::pattern) {
            HapticPlayback::Play(kind) => {
                let scale = vescpkg_rs::haptic_strength_scale(
                    Speed::from_meters_per_second(speed_mps.abs()),
                    Ratio::clamped(0.35),
                    Speed::from_meters_per_second(8.0),
                    Ratio::clamped(0.5),
                )
                .as_ratio();
                let voltage = Voltage::from_volts(0.35 + scale * 0.75);
                let freq = match kind {
                    WarningKind::Duty => 280.0,
                    WarningKind::OneSided => 340.0,
                    WarningKind::Voltage => 220.0,
                    WarningKind::Thermal => 190.0,
                    WarningKind::Current => 310.0,
                };
                let _ = audio.play_tone(AudioChannel::FIRST, Frequency::from_hertz(freq), voltage);
                self.tone_active = true;
            }
            HapticPlayback::Stop => {
                let _ = audio.stop_tone();
                self.tone_active = false;
            }
            HapticPlayback::Silent if self.tone_active && requested.is_none() => {
                let _ = audio.stop_tone();
                self.tone_active = false;
            }
            HapticPlayback::Silent => {}
        }
    }

    pub(crate) fn silence(&mut self, audio: vescpkg_rs::FocAudio) {
        self.player = HapticPulsePlayer::new();
        self.hv_timer = None;
        if self.tone_active {
            let _ = audio.stop_tone();
            self.tone_active = false;
        }
    }
}

pub(crate) fn worker_loop_timing() -> vescpkg_rs::FixedRateLoopTiming {
    vescpkg_rs::FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(1_000.0))
}

pub(crate) fn next_worker_sleep(
    timing: &mut vescpkg_rs::FixedRateLoopTiming,
    _fw: Firmware,
) -> core::time::Duration {
    (*timing).nominal_sleep()
}

#[allow(dead_code)]
pub(crate) struct TelemetrySmoother(FilteredSlew);

#[allow(dead_code)]
impl TelemetrySmoother {
    pub(crate) fn new(config: FilteredSlewConfig, rate: SampleRate) -> Self {
        let mut inner = FilteredSlew::default();
        inner.configure(config, rate);
        Self(inner)
    }

    pub(crate) fn update(
        &mut self,
        target: Angle,
        max_speed: AngularVelocity,
        elapsed: vescpkg_rs::VescSeconds,
    ) {
        self.0
            .update(target, max_speed, FilteredSlewMultiplier::ONE, elapsed);
    }

    pub(crate) fn value(&self) -> Angle {
        self.0.value()
    }
}

const SAMPLE_POLICY: SampleRateTrackingPolicy = SampleRateTrackingPolicy::new(
    Frequency::from_hertz(2.0),
    NonZeroU32::new(2).unwrap(),
    Ratio::clamped(0.05),
);

pub(crate) struct RuntimeMonitors {
    faults: FirmwareFaultHistory<16>,
    sample_rate: SampleRateTracker,
}

impl RuntimeMonitors {
    pub(crate) fn new(now: TimestampTicks, expected_rate: SampleRate) -> Self {
        let hertz = expected_rate.as_hertz();
        let expected_rate = if !hertz.is_finite() || !(50.0..=5000.0).contains(&hertz) {
            SampleRate::from_hertz(500.0)
        } else {
            expected_rate
        };
        Self {
            faults: FirmwareFaultHistory::default(),
            sample_rate: SampleRateTracker::new(expected_rate, now, SAMPLE_POLICY),
        }
    }

    pub(crate) fn observe_fault(&mut self, fault: FirmwareFault, now: TimestampTicks) {
        self.faults.update(fault, now, false);
    }

    pub(crate) fn observe_sample(&mut self, now: TimestampTicks, dt_s: f32) {
        self.sample_rate.update(VescSeconds::from_seconds(dt_s));
        let _ = self.sample_rate.check(false, now, SAMPLE_POLICY);
    }

    pub(crate) fn active_fault_code(&self) -> u8 {
        self.faults.firmware_fault_code().wire_code()
    }

    pub(crate) fn fault_record_count(&self) -> usize {
        let mut count = 0;
        self.faults
            .for_each_record_since(TimestampTicks::from_ticks(0), |_| {
                count += 1;
                true
            });
        count
    }

    pub(crate) fn observed_hz(&self) -> f32 {
        self.sample_rate.frequency().as_hertz()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        HapticFeedback, RuntimeMonitors, TelemetrySmoother, WarningInput, WarningKind,
        worker_loop_timing,
    };
    use vescpkg_rs::{
        Angle, AngularVelocity, FilteredSlewConfig, FirmwareFault, SampleRate, TimestampTicks,
        VescSeconds, test_support::FirmwareTest,
    };

    fn select(
        feedback: &mut HapticFeedback,
        driving: bool,
        duty: f32,
        volts: f32,
        now: u32,
    ) -> Option<WarningKind> {
        feedback.select_warning(
            driving,
            0.5,
            duty,
            false,
            25.0,
            25.0,
            volts,
            45.0,
            66.0,
            TimestampTicks::from_ticks(now),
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
        bms: [bool; 3],
    ) -> Option<WarningKind> {
        feedback.select_warning_full(
            WarningInput {
                driving: true,
                margin: 0.5,
                duty: 0.2,
                one_sided: false,
                motor_c: 25.0,
                fet_c: 25.0,
                volts: 63.0,
                min_v: 45.0,
                max_v: 66.0,
                current_amps: current,
                current_limit_amps: 20.0,
                bms_high_voltage: bms[0],
                bms_low_voltage: bms[1],
                bms_temp: bms[2],
            },
            TimestampTicks::from_ticks(0),
        )
    }

    #[test]
    fn current_saturation_warns_at_ninety_percent() {
        let mut feedback = HapticFeedback::new();
        assert_eq!(
            select_full(&mut feedback, 18.0, [false; 3]),
            Some(WarningKind::Current)
        );
        let mut feedback = HapticFeedback::new();
        assert_eq!(select_full(&mut feedback, 17.9, [false; 3]), None);
    }

    #[test]
    fn bms_alerts_take_priority_immediately() {
        for bms in [
            [true, false, false],
            [false, true, false],
            [false, false, true],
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
        assert_eq!(feedback.hv_timer, None);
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
        assert_eq!(feedback.hv_timer, None);
        assert_eq!(select(&mut feedback, true, 0.2, 64.6, 20_000), None);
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
        assert!(feedback.hv_timer.is_some());
        feedback.silence(FirmwareTest::new().audio());
        assert_eq!(feedback.hv_timer, None);
    }

    #[test]
    fn haptic_warning_selection_covers_duty_and_contact() {
        let mut feedback = HapticFeedback::new();
        assert_eq!(
            feedback.select_warning(
                true,
                0.5,
                0.81,
                false,
                25.,
                25.,
                55.,
                45.,
                66.,
                TimestampTicks::from_ticks(0)
            ),
            Some(WarningKind::Duty)
        );
        assert_eq!(
            feedback.select_warning(
                true,
                0.5,
                0.1,
                true,
                25.,
                25.,
                55.,
                45.,
                66.,
                TimestampTicks::from_ticks(1)
            ),
            Some(WarningKind::OneSided)
        );
        assert_eq!(
            feedback.select_warning(
                false,
                -1.,
                0.9,
                true,
                90.,
                90.,
                40.,
                45.,
                66.,
                TimestampTicks::from_ticks(2)
            ),
            None
        );
    }

    #[test]
    fn runtime_monitors_track_fault_edges_and_sample_rate() {
        let t0 = TimestampTicks::from_ticks(10);
        let mut monitors = RuntimeMonitors::new(t0, SampleRate::from_hertz(500.0));
        monitors.observe_fault(FirmwareFault::Unknown, t0);
        assert_eq!(monitors.active_fault_code(), 0);
        assert_eq!(monitors.fault_record_count(), 1);
        monitors.observe_sample(TimestampTicks::from_ticks(20), 0.002);
        assert!((monitors.observed_hz() - 500.0).abs() < 1.0);
    }
}
