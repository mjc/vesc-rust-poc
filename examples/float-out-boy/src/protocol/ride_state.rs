//! Ride-state compatibility mapping owned by Float Out Boy.
//!
//! Source map: compact all-data uses `state_compat`/`sat_compat` at
//! `third_party/float-out-boy/src/main.c:1279-1285` and
//! `third_party/float-out-boy/src/main.c:1333-1341`; realtime data packs the typed
//! state directly at `third_party/float-out-boy/src/main.c:1934-1939`.

use super::{
    FloatOutBoyChargingState, FloatOutBoyDarkRideState, FloatOutBoyMode, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};

/// Float Out Boy ride state as typed package-domain values.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyRideState {
    run_state: FloatOutBoyRunState,
    mode_state: FloatOutBoyRideModeState,
    setpoint_adjustment: FloatOutBoySetpointAdjustment,
    stop_condition: FloatOutBoyStopCondition,
    wheelslip: FloatOutBoyWheelSlipState,
    darkride: FloatOutBoyDarkRideState,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FloatOutBoyRideModeState {
    NotCharging(FloatOutBoyMode),
    Charging(FloatOutBoyMode),
}

impl Default for FloatOutBoyRideModeState {
    fn default() -> Self {
        Self::NotCharging(FloatOutBoyMode::default())
    }
}

impl FloatOutBoyRideModeState {
    const fn mode(self) -> FloatOutBoyMode {
        match self {
            Self::NotCharging(mode) | Self::Charging(mode) => mode,
        }
    }

    const fn charging(self) -> FloatOutBoyChargingState {
        match self {
            Self::NotCharging(_) => FloatOutBoyChargingState::NotCharging,
            Self::Charging(_) => FloatOutBoyChargingState::Charging,
        }
    }

    const fn with_mode(self, mode: FloatOutBoyMode) -> Self {
        match self {
            Self::NotCharging(_) => Self::NotCharging(mode),
            Self::Charging(_) => Self::Charging(mode),
        }
    }

    const fn with_charging(self, charging: FloatOutBoyChargingState) -> Self {
        match charging {
            FloatOutBoyChargingState::NotCharging => Self::NotCharging(self.mode()),
            FloatOutBoyChargingState::Charging => Self::Charging(self.mode()),
        }
    }
}

impl FloatOutBoyRideState {
    /// Build a Float Out Boy ride state from required enum-shaped state.
    #[must_use]
    pub const fn new(
        run_state: FloatOutBoyRunState,
        mode: FloatOutBoyMode,
        setpoint_adjustment: FloatOutBoySetpointAdjustment,
        stop_condition: FloatOutBoyStopCondition,
    ) -> Self {
        Self {
            run_state,
            mode_state: FloatOutBoyRideModeState::NotCharging(mode),
            setpoint_adjustment,
            stop_condition,
            wheelslip: FloatOutBoyWheelSlipState::None,
            darkride: FloatOutBoyDarkRideState::Upright,
        }
    }

    vescpkg_rs::const_field_builders! {
        /// Return this state with the requested top-level run state.
        pub fn with_run_state(run_state: FloatOutBoyRunState) => run_state;
        /// Return this state with the requested wheel-slip state.
        pub fn with_wheelslip(wheelslip: FloatOutBoyWheelSlipState) => wheelslip;
        /// Return this state with the requested darkride/upside-down state.
        pub fn with_darkride(darkride: FloatOutBoyDarkRideState) => darkride;
        /// Return this state with the requested setpoint adjustment.
        pub fn with_setpoint_adjustment(setpoint_adjustment: FloatOutBoySetpointAdjustment) => setpoint_adjustment;
        /// Return this state with the requested stop condition.
        pub fn with_stop_condition(stop_condition: FloatOutBoyStopCondition) => stop_condition;
    }

    vescpkg_rs::const_field_getters! {
        /// Return the top-level run state.
        ///
        /// Mirrors upstream `d->state.state`, read by `set_cfg` at
        /// `third_party/float-out-boy/src/main.c:2369-2372`.
        pub fn run_state -> FloatOutBoyRunState = run_state;
        /// Return the setpoint adjustment/pushback state.
        pub fn setpoint_adjustment -> FloatOutBoySetpointAdjustment = setpoint_adjustment;
        /// Return the stop condition.
        pub fn stop_condition -> FloatOutBoyStopCondition = stop_condition;
        /// Return the wheel-slip state.
        pub fn wheelslip -> FloatOutBoyWheelSlipState = wheelslip;
        /// Return the darkride/upside-down state.
        pub fn darkride -> FloatOutBoyDarkRideState = darkride;
    }

    /// Return this state with the requested runtime mode.
    #[must_use]
    pub const fn with_mode(mut self, mode: FloatOutBoyMode) -> Self {
        self.mode_state = self.mode_state.with_mode(mode);
        self
    }

    /// Return this state with the requested charging state.
    #[must_use]
    pub const fn with_charging(mut self, charging: FloatOutBoyChargingState) -> Self {
        self.mode_state = self.mode_state.with_charging(charging);
        self
    }

    /// Return the runtime mode.
    #[must_use]
    pub const fn mode(self) -> FloatOutBoyMode {
        self.mode_state.mode()
    }

    /// Return the charging state.
    #[must_use]
    pub const fn charging(self) -> FloatOutBoyChargingState {
        self.mode_state.charging()
    }

    /// Return the Float Out Boy app-data Float State compatibility value.
    #[must_use]
    pub const fn float_state_compat(self) -> u8 {
        match self.charging() {
            FloatOutBoyChargingState::Charging => return 14,
            FloatOutBoyChargingState::NotCharging => {}
        }

        match self.run_state {
            FloatOutBoyRunState::Disabled => 15,
            FloatOutBoyRunState::Startup => 0,
            FloatOutBoyRunState::Ready => self.ready_float_state_compat(),
            FloatOutBoyRunState::Running => self.running_float_state_compat(),
        }
    }

    /// Return the Float Out Boy app-data setpoint-adjustment compatibility value.
    #[must_use]
    pub const fn setpoint_adjustment_compat(self) -> u8 {
        match self.setpoint_adjustment {
            FloatOutBoySetpointAdjustment::Centering => 0,
            FloatOutBoySetpointAdjustment::ReverseStop => 1,
            FloatOutBoySetpointAdjustment::None => 2,
            FloatOutBoySetpointAdjustment::PushbackDuty => 3,
            FloatOutBoySetpointAdjustment::PushbackHighVoltage => 4,
            FloatOutBoySetpointAdjustment::PushbackLowVoltage => 5,
            FloatOutBoySetpointAdjustment::PushbackTemperature => 6,
            FloatOutBoySetpointAdjustment::PushbackSpeed => 7,
            FloatOutBoySetpointAdjustment::PushbackError => 8,
        }
    }

    const fn ready_float_state_compat(self) -> u8 {
        match self.stop_condition {
            FloatOutBoyStopCondition::Pitch => 6,
            FloatOutBoyStopCondition::Roll => 7,
            FloatOutBoyStopCondition::SwitchHalf => 8,
            FloatOutBoyStopCondition::SwitchFull => 9,
            FloatOutBoyStopCondition::ReverseStop => 12,
            FloatOutBoyStopCondition::QuickStop => 13,
            // FAULT_STARTUP (and ImuTimeout, which has no Float package equivalent)
            FloatOutBoyStopCondition::None | FloatOutBoyStopCondition::ImuTimeout => 11,
        }
    }

    const fn running_float_state_compat(self) -> u8 {
        if self.setpoint_adjustment.is_float_state_tiltback() {
            2
        } else {
            match (self.wheelslip, self.darkride, self.mode()) {
                (FloatOutBoyWheelSlipState::Detected, _, _) => 3,
                (_, FloatOutBoyDarkRideState::Active, _) => 4,
                (_, _, FloatOutBoyMode::Flywheel) => 5,
                _ => 1,
            }
        }
    }
}
