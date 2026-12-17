#![forbid(unsafe_code)]

use core::num::NonZeroU32;

use vescpkg_rs::{
    AudioChannel, Current, FirmwareFault, FirmwareFaultHistory, Frequency, HapticBeatDuration,
    HapticPlayback, HapticPulsePattern, HapticPulsePlayer, Ratio, SampleRate, SampleRateTracker,
    SampleRateTrackingPolicy, Speed, SystemInstant, Temperature, TickDuration, VescSeconds,
    Voltage,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WarningKind {
    Duty,
    Voltage,
    Thermal,
    OneSided,
    Current,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct BmsWarningFlags {
    pub high_voltage: bool,
    pub low_voltage: bool,
    pub over_temp: bool,
}

impl BmsWarningFlags {
    #[cfg(test)]
    pub(crate) const fn none() -> Self {
        Self {
            high_voltage: false,
            low_voltage: false,
            over_temp: false,
        }
    }

    pub(crate) const fn any(self) -> bool {
        self.high_voltage || self.low_voltage || self.over_temp
    }
}

#[derive(Clone, Copy)]
pub(crate) struct WarningConditions {
    pub pads: crate::Pads,
    pub margin: Ratio,
    pub duty: Ratio,
    pub motor_temp: Temperature,
    pub fet_temp: Temperature,
    pub battery_voltage: Voltage,
    pub min_voltage: Voltage,
    pub max_voltage: Voltage,
    pub current: Current,
    pub current_limit: Current,
    pub bms: BmsWarningFlags,
}

pub(crate) struct HapticFeedback {
    player: HapticPulsePlayer<WarningKind>,
    tone_active: bool,
    high_voltage_since: Option<SystemInstant>,
}

impl HapticFeedback {
    pub(crate) const fn new() -> Self {
        Self {
            player: HapticPulsePlayer::new(),
            tone_active: false,
            high_voltage_since: None,
        }
    }

    // Keep the pattern switch out of the large ARM worker so the stack
    // audit can resolve its jump table relative to the program counter.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn pattern(kind: WarningKind) -> HapticPulsePattern {
        let (ticks, beats) = match kind {
            WarningKind::Duty => (1_200, 2),
            WarningKind::Voltage => (2_500, 4),
            WarningKind::Thermal => (2_000, 4),
            WarningKind::OneSided => (1_000, 4),
            WarningKind::Current => (1_000, 2),
        };
        match (
            HapticBeatDuration::from_ticks(ticks),
            NonZeroU32::new(beats),
        ) {
            (Some(duration), Some(beats)) => HapticPulsePattern::repeating(duration, beats),
            (None, _) | (_, None) => HapticPulsePattern::Continuous,
        }
    }

    pub(crate) fn select_warning_full(
        &mut self,
        input: WarningConditions,
        now: SystemInstant,
    ) -> Option<WarningKind> {
        if input.bms.any() {
            return Some(WarningKind::Voltage);
        }
        let saturation = vescpkg_rs::current_limit_saturation(input.current, input.current_limit);
        let duty = input.duty.as_ratio();
        let volts = input.battery_voltage.as_volts();
        let min_v = input.min_voltage.as_volts();
        let max_v = input.max_voltage.as_volts();
        let low_voltage = volts <= min_v + 3.0;
        let hv_threshold = max_v - 1.5;
        let hv_immediate = max_v - 0.5;
        // Update the timer even when a higher-priority drive warning wins.
        let high_voltage = if duty.abs() > 0.05 && volts >= hv_threshold {
            let since = self.high_voltage_since.get_or_insert(now);
            volts >= hv_immediate
                || now.wrapping_duration_since(*since) > TickDuration::saturating_from_millis(500)
        } else {
            self.high_voltage_since = None;
            false
        };
        let thermal = input.motor_temp.as_degrees_celsius() >= 80.0
            || input.fet_temp.as_degrees_celsius() >= 70.0;
        [
            (saturation.as_ratio() >= 0.90, WarningKind::Current),
            (duty.abs() >= 0.80, WarningKind::Duty),
            (input.pads == crate::Pads::One, WarningKind::OneSided),
            (thermal, WarningKind::Thermal),
            (low_voltage || high_voltage, WarningKind::Voltage),
            (
                input.margin.is_zero() && volts < max_v - 1.0,
                WarningKind::Duty,
            ),
        ]
        .into_iter()
        .find_map(|(active, warning)| active.then_some(warning))
    }

    pub(crate) fn update(
        &mut self,
        requested: Option<WarningKind>,
        speed: Speed,
        now: SystemInstant,
        audio: vescpkg_rs::FocAudio,
    ) {
        match self.player.update(requested, now, Self::pattern) {
            HapticPlayback::Play(kind) => {
                let scale = vescpkg_rs::haptic_strength_scale(
                    speed.abs(),
                    vescpkg_rs::HapticStrengthCurve::DEFAULT,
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
        self.high_voltage_since = None;
        if self.tone_active {
            let _ = audio.stop_tone();
            self.tone_active = false;
        }
    }
}

pub(crate) fn worker_loop_timing() -> vescpkg_rs::FixedRateLoopTiming {
    vescpkg_rs::FixedRateLoopTiming::from_sample_rate(SampleRate::from_hertz(1_000.0))
}

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "the worker retains and reuses this loop timing state"
)]
pub(crate) fn next_worker_sleep(timing: &vescpkg_rs::FixedRateLoopTiming) -> core::time::Duration {
    timing.nominal_sleep()
}

fn sample_policy() -> SampleRateTrackingPolicy {
    SampleRateTrackingPolicy::try_new(
        Frequency::from_hertz(2.0),
        NonZeroU32::MIN.saturating_add(1),
        Ratio::clamped(0.05),
    )
    .unwrap_or(SampleRateTrackingPolicy::DEFAULT)
}

pub(crate) struct RuntimeMonitors {
    faults: FirmwareFaultHistory<16>,
    sample_rate: SampleRateTracker,
}

impl RuntimeMonitors {
    pub(crate) fn new(now: SystemInstant, expected_rate: SampleRate) -> Self {
        let hertz = expected_rate.as_hertz();
        let expected_rate = if !hertz.is_finite() || !(50.0..=5000.0).contains(&hertz) {
            SampleRate::from_hertz(500.0)
        } else {
            expected_rate
        };
        Self {
            faults: FirmwareFaultHistory::default(),
            sample_rate: SampleRateTracker::new(expected_rate, now, sample_policy()),
        }
    }

    pub(crate) fn observe_fault(&mut self, fault: FirmwareFault, now: SystemInstant) {
        self.faults.update(fault, now, false);
    }

    pub(crate) fn observe_sample(&mut self, now: SystemInstant, dt: VescSeconds) {
        self.sample_rate.update(dt);
        let _ = self.sample_rate.check(false, now, sample_policy());
    }

    pub(crate) fn active_fault_code(&self) -> vescpkg_rs::FirmwareFaultWireCode {
        self.faults.firmware_fault_code()
    }

    pub(crate) fn fault_record_count(&self) -> usize {
        let mut count = 0_usize;
        self.faults
            .for_each_record_since(SystemInstant::from_ticks(0), |_| {
                count = count.saturating_add(1);
                true
            });
        count
    }

    pub(crate) fn observed_hz(&self) -> f32 {
        self.sample_rate.frequency().as_hertz()
    }
}

#[cfg(test)]
mod tests;
