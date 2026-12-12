use crate::beeper::FloatOutBoyBeeperAlert;
use crate::protocol::{
    FloatOutBoyDarkRideState, FloatOutBoyRideState, FloatOutBoyRunState, FloatOutBoyStopCondition,
    FloatOutBoyWheelSlipState,
};
use vescpkg_rs::WrappingTimer;
use vescpkg_rs::prelude::{AngleDegrees, Rpm, TimestampTicks, VescSeconds};

// C map: darkride roll hysteresis, READY grace/timeout, active runaway ERPM
// guards, and upright roll guard mirror Refloat
// `src/main.c:331-361,437-442,796-808,994-1002,1048-1063`.
const ACTIVATE_ROLL: AngleDegrees = AngleDegrees::from_degrees(150.0);
const CLEAR_ROLL: AngleDegrees = AngleDegrees::from_degrees(120.0);
const READY_TIMEOUT_SECONDS: u32 = 10;
const READY_ROLL_GRACE_SECONDS: u32 = 1;
const UPSIDE_DOWN_ROLL: AngleDegrees = AngleDegrees::from_degrees(180.0);
const TIMED_HIGH_ERPM: Rpm = Rpm::from_revolutions_per_minute(1_000.0);
const TIMED_HIGH_DELAY: VescSeconds = VescSeconds::from_seconds(0.1);
const HIGH_ERPM: Rpm = Rpm::from_revolutions_per_minute(2_000.0);
const WHEELSLIP_GRACE: VescSeconds = VescSeconds::from_seconds(1.0);
const WHEELSLIP_DELAY: VescSeconds = VescSeconds::from_seconds(0.03);
const LOW_ERPM: Rpm = Rpm::from_revolutions_per_minute(300.0);
const LOW_DELAY: VescSeconds = VescSeconds::from_seconds(0.5);
const UPRIGHT_ROLL_LOWER: AngleDegrees = AngleDegrees::from_degrees(100.0);
const UPRIGHT_ROLL_UPPER: AngleDegrees = AngleDegrees::from_degrees(135.0);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct DarkRide {
    enabled: bool,
    started: bool,
    fault_ticks: WrappingTimer,
}

impl DarkRide {
    /// Update darkride activation from roll hysteresis and the 10 s READY timeout.
    pub(super) fn refresh_state(
        &mut self,
        mut ride_state: FloatOutBoyRideState,
        run_state: FloatOutBoyRunState,
        feature_enabled: bool,
        roll_abs: AngleDegrees,
        disengage_ticks: WrappingTimer,
        now: TimestampTicks,
    ) -> (FloatOutBoyRideState, Option<FloatOutBoyBeeperAlert>) {
        if feature_enabled {
            match ride_state.darkride() {
                FloatOutBoyDarkRideState::Active if roll_abs < CLEAR_ROLL => {
                    ride_state = ride_state.with_darkride(FloatOutBoyDarkRideState::Upright);
                }
                FloatOutBoyDarkRideState::Upright if self.enabled && roll_abs > ACTIVATE_ROLL => {
                    ride_state = ride_state.with_darkride(FloatOutBoyDarkRideState::Active);
                    self.started = false;
                }
                FloatOutBoyDarkRideState::Active | FloatOutBoyDarkRideState::Upright => {}
            }
        }

        let reset_after_disengage = run_state == FloatOutBoyRunState::Ready
            && disengage_ticks.older_than_secs(now, READY_TIMEOUT_SECONDS);
        if !reset_after_disengage {
            return (ride_state, None);
        }

        // Remove post-flip darkride grace after evaluating the roll transition so
        // an expired READY board cannot re-activate on the same tick.
        let alert = ride_state
            .darkride()
            .is_active()
            .then_some(FloatOutBoyBeeperAlert::Long(1));
        self.enabled = false;
        (
            ride_state.with_darkride(FloatOutBoyDarkRideState::Upright),
            alert,
        )
    }

    /// Return whether READY may engage while inverted, honoring IMU settling,
    /// the 1 s post-disengage grace rules, and the upside-down roll window after 1 s.
    #[expect(
        clippy::too_many_arguments,
        reason = "ready engagement gate takes independent runtime thresholds"
    )]
    pub(super) fn can_engage_ready(
        ride_state: FloatOutBoyRideState,
        imu_settled: bool,
        balance_pitch_abs: AngleDegrees,
        pitch_tolerance: AngleDegrees,
        roll_abs: AngleDegrees,
        roll_tolerance: AngleDegrees,
        disengage_ticks: WrappingTimer,
        now: TimestampTicks,
    ) -> bool {
        if !ride_state.darkride().is_active()
            || !imu_settled
            || balance_pitch_abs.partial_cmp(&pitch_tolerance) != Some(core::cmp::Ordering::Less)
        {
            return false;
        }
        let grace_blocked = match ride_state.stop_condition() {
            FloatOutBoyStopCondition::ReverseStop | FloatOutBoyStopCondition::ImuTimeout => true,
            FloatOutBoyStopCondition::None
            | FloatOutBoyStopCondition::Pitch
            | FloatOutBoyStopCondition::Roll
            | FloatOutBoyStopCondition::SwitchHalf
            | FloatOutBoyStopCondition::SwitchFull
            | FloatOutBoyStopCondition::QuickStop => false,
        };
        if disengage_ticks.older_than_secs(now, READY_ROLL_GRACE_SECONDS) {
            (roll_abs - UPSIDE_DOWN_ROLL).abs() < roll_tolerance
        } else {
            !grace_blocked
        }
    }

    /// Evaluate active-darkride runaway ERPM and footpad-engagement faults,
    /// updating the shared switch and roll timers with Refloat continuity.
    pub(super) fn evaluate_active_fault(
        self,
        motor_erpm: Rpm,
        wheelslip: FloatOutBoyWheelSlipState,
        can_engage: bool,
        now: TimestampTicks,
        fault_switch_ticks: &mut WrappingTimer,
        fault_angle_roll_ticks: &mut WrappingTimer,
    ) -> Option<FloatOutBoyStopCondition> {
        if motor_erpm > TIMED_HIGH_ERPM {
            let wheelslip_runaway = wheelslip == FloatOutBoyWheelSlipState::Detected
                && self.fault_ticks.older_than(now, WHEELSLIP_GRACE)
                && fault_switch_ticks.older_than(now, WHEELSLIP_DELAY);
            if fault_switch_ticks.older_than(now, TIMED_HIGH_DELAY)
                || motor_erpm > HIGH_ERPM
                || wheelslip_runaway
            {
                return Some(FloatOutBoyStopCondition::ReverseStop);
            }
        } else {
            fault_switch_ticks.restart(now);
            if motor_erpm > LOW_ERPM {
                if fault_angle_roll_ticks.older_than(now, LOW_DELAY) {
                    return Some(FloatOutBoyStopCondition::ReverseStop);
                }
            } else {
                fault_angle_roll_ticks.restart(now);
            }
        }
        if can_engage {
            return Some(FloatOutBoyStopCondition::SwitchHalf);
        }
        None
    }

    /// Record a fault-free RUNNING tick so darkride can activate on future flips
    /// and start its 1 s wheelslip grace on the first active RUNNING tick.
    pub(super) fn note_running_tick(
        &mut self,
        darkride: FloatOutBoyDarkRideState,
        now: TimestampTicks,
    ) {
        self.enabled = true;
        if darkride.is_active() && !self.started {
            self.started = true;
            self.fault_ticks.restart(now);
        }
    }

    /// Return whether an upright RUNNING tick falls inside the darkride roll-fault band.
    pub(super) fn upright_roll_fault(feature_enabled: bool, roll_abs: AngleDegrees) -> bool {
        feature_enabled && roll_abs > UPRIGHT_ROLL_LOWER && roll_abs < UPRIGHT_ROLL_UPPER
    }

    #[cfg(test)]
    pub(super) fn enable_for_test(&mut self) {
        self.enabled = true;
    }

    #[cfg(test)]
    pub(super) fn start_fault_timer_for_test(&mut self, started_at: TimestampTicks) {
        self.started = true;
        self.fault_ticks.restart(started_at);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upright_roll_fault_requires_enabled_feature_and_strict_band() {
        assert!(!DarkRide::upright_roll_fault(
            false,
            AngleDegrees::from_degrees(115.0)
        ));
        assert!(!DarkRide::upright_roll_fault(
            true,
            AngleDegrees::from_degrees(100.0)
        ));
        assert!(DarkRide::upright_roll_fault(
            true,
            AngleDegrees::from_degrees(100.1)
        ));
        assert!(DarkRide::upright_roll_fault(
            true,
            AngleDegrees::from_degrees(134.9)
        ));
        assert!(!DarkRide::upright_roll_fault(
            true,
            AngleDegrees::from_degrees(135.0)
        ));
    }

    #[test]
    fn evaluate_active_fault_enforces_erpm_boundaries() {
        let timer = |ticks: u32| WrappingTimer::started_at(TimestampTicks::from_ticks(ticks));
        let eval = |darkride: DarkRide,
                    rpm: f32,
                    ticks: u32,
                    switch_ticks: &mut WrappingTimer,
                    roll_ticks: &mut WrappingTimer| {
            darkride.evaluate_active_fault(
                Rpm::from_revolutions_per_minute(rpm),
                FloatOutBoyWheelSlipState::None,
                false,
                TimestampTicks::from_ticks(ticks),
                switch_ticks,
                roll_ticks,
            )
        };

        let mut switch_ticks = timer(0);
        let mut roll_ticks = timer(0);
        let darkride = DarkRide::default();
        assert_eq!(
            eval(darkride, 300.0, 5_001, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(roll_ticks, timer(5_001));
        assert_eq!(
            eval(darkride, 300.1, 10_001, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(
            eval(darkride, 300.1, 10_002, &mut switch_ticks, &mut roll_ticks),
            Some(FloatOutBoyStopCondition::ReverseStop)
        );

        let mut switch_ticks = timer(0);
        let mut roll_ticks = timer(0);
        assert_eq!(
            eval(darkride, 1_000.0, 1_001, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(switch_ticks, timer(1_001));

        let mut switch_ticks = timer(0);
        let mut roll_ticks = timer(0);
        assert_eq!(
            eval(darkride, 1_000.1, 1_000, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(
            eval(darkride, 1_000.1, 1_001, &mut switch_ticks, &mut roll_ticks),
            Some(FloatOutBoyStopCondition::ReverseStop)
        );

        let mut switch_ticks = timer(0);
        assert_eq!(
            eval(darkride, 2_000.0, 0, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(
            eval(darkride, 2_000.1, 0, &mut switch_ticks, &mut roll_ticks),
            Some(FloatOutBoyStopCondition::ReverseStop)
        );
    }

    #[test]
    fn evaluate_active_fault_enforces_wheelslip_grace_and_delay_boundaries() {
        let timer = |ticks: u32| WrappingTimer::started_at(TimestampTicks::from_ticks(ticks));
        let eval = |darkride: &DarkRide,
                    ticks: u32,
                    switch_ticks: &mut WrappingTimer,
                    roll_ticks: &mut WrappingTimer| {
            darkride.evaluate_active_fault(
                Rpm::from_revolutions_per_minute(1_000.1),
                FloatOutBoyWheelSlipState::Detected,
                false,
                TimestampTicks::from_ticks(ticks),
                switch_ticks,
                roll_ticks,
            )
        };
        let mut graced = DarkRide::default();
        graced.start_fault_timer_for_test(TimestampTicks::from_ticks(0));
        let mut roll_ticks = timer(0);

        // Isolate WHEELSLIP_GRACE (1.0 s): switch_ticks already past WHEELSLIP_DELAY (300 ticks).
        let mut switch_ticks = timer(9_699);
        assert_eq!(
            eval(&graced, 10_000, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(
            eval(&graced, 10_001, &mut switch_ticks, &mut roll_ticks),
            Some(FloatOutBoyStopCondition::ReverseStop)
        );

        // Isolate WHEELSLIP_DELAY (0.03 s): fault_ticks already past 1.0 s grace.
        let mut switch_ticks = timer(10_700);
        assert_eq!(
            eval(&graced, 11_000, &mut switch_ticks, &mut roll_ticks),
            None
        );
        assert_eq!(
            eval(&graced, 11_001, &mut switch_ticks, &mut roll_ticks),
            Some(FloatOutBoyStopCondition::ReverseStop)
        );
    }
}
