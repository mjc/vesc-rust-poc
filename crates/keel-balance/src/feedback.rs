#![forbid(unsafe_code)]

use core::num::NonZeroU32;

use vescpkg_rs::{
    AudioChannel, FirmwareFault, FirmwareFaultHistory, Frequency, HapticBeatDuration,
    HapticPlayback, HapticPulsePattern, HapticPulsePlayer, Ratio, SampleRate, SampleRateTracker,
    SampleRateTrackingPolicy, Speed, TimestampTicks, VescSeconds, Voltage,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WarningKind {
    Duty,
    Voltage,
    Thermal,
    OneSided,
}

pub(crate) struct HapticFeedback {
    player: HapticPulsePlayer<WarningKind>,
    tone_active: bool,
}

impl HapticFeedback {
    pub(crate) const fn new() -> Self {
        Self {
            player: HapticPulsePlayer::new(),
            tone_active: false,
        }
    }

    pub(crate) fn pattern(kind: WarningKind) -> HapticPulsePattern {
        let (ticks, beats) = match kind {
            WarningKind::Duty => (1_200, 2),
            WarningKind::Voltage => (2_500, 4),
            WarningKind::Thermal => (2_000, 4),
            WarningKind::OneSided => (1_000, 4),
        };
        HapticPulsePattern::repeating(
            HapticBeatDuration::from_ticks(ticks).unwrap_or_else(|| {
                // All pattern durations above are nonzero constants.
                unreachable!()
            }),
            NonZeroU32::new(beats).unwrap_or_else(|| unreachable!()),
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn select_warning(
        driving: bool,
        margin: f32,
        duty: f32,
        one_sided: bool,
        motor_c: f32,
        fet_c: f32,
        volts: f32,
        min_v: f32,
        max_v: f32,
    ) -> Option<WarningKind> {
        let voltage_warning = volts <= min_v + 3.0 || volts >= max_v - 3.0;
        let thermal_warning = motor_c >= 80.0 || fet_c >= 70.0;
        if !driving
            || !(margin <= 0.0
                || one_sided
                || duty.abs() >= 0.80
                || voltage_warning
                || thermal_warning)
        {
            return None;
        }
        if duty.abs() >= 0.80 {
            Some(WarningKind::Duty)
        } else if one_sided {
            Some(WarningKind::OneSided)
        } else if motor_c >= 80.0 || fet_c >= 70.0 {
            Some(WarningKind::Thermal)
        } else if voltage_warning {
            Some(WarningKind::Voltage)
        } else if margin <= 0.0 {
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
        audio: &vescpkg_rs::FocAudio,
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

    pub(crate) fn silence(&mut self, audio: &vescpkg_rs::FocAudio) {
        self.player = HapticPulsePlayer::new();
        if self.tone_active {
            let _ = audio.stop_tone();
            self.tone_active = false;
        }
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
    pub(crate) fn new(now: TimestampTicks) -> Self {
        Self {
            faults: FirmwareFaultHistory::default(),
            sample_rate: SampleRateTracker::new(SampleRate::from_hertz(500.0), now, SAMPLE_POLICY),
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
    use super::{HapticFeedback, RuntimeMonitors, WarningKind};
    use vescpkg_rs::{FirmwareFault, TimestampTicks};

    #[test]
    fn haptic_warning_selection_covers_duty_voltage_and_contact() {
        assert_eq!(
            HapticFeedback::select_warning(true, 0.5, 0.81, false, 25., 25., 55., 45., 66.),
            Some(WarningKind::Duty)
        );
        assert_eq!(
            HapticFeedback::select_warning(true, 0.5, 0.1, false, 25., 25., 47., 45., 66.),
            Some(WarningKind::Voltage)
        );
        assert_eq!(
            HapticFeedback::select_warning(true, 0.5, 0.1, true, 25., 25., 55., 45., 66.),
            Some(WarningKind::OneSided)
        );
        assert_eq!(
            HapticFeedback::select_warning(false, -1., 0.9, true, 90., 90., 40., 45., 66.),
            None
        );
    }

    #[test]
    fn runtime_monitors_track_fault_edges_and_sample_rate() {
        let t0 = TimestampTicks::from_ticks(10);
        let mut monitors = RuntimeMonitors::new(t0);
        monitors.observe_fault(FirmwareFault::Unknown, t0);
        assert_eq!(monitors.active_fault_code(), 0);
        assert_eq!(monitors.fault_record_count(), 1);
        monitors.observe_sample(TimestampTicks::from_ticks(20), 0.002);
        assert!((monitors.observed_hz() - 500.0).abs() < 1.0);
    }
}
