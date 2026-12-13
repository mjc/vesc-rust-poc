//! Host-only replay of Float Out Boy's RUNNING balance-current loop.

use crate::{
    balance::{LoopInput, LoopState},
    config::FloatOutBoyConfigImage,
    motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT,
};
use vescpkg_rs::{
    AppContext, AppFailure, ConfigurableApp, DirectionalCurrentLimits, MotorCurrent,
    MotorCurrentLimit, Settings, TotalMotorCurrent, VescApp,
    prelude::{Angle, AngularVelocity, Current, VescSeconds},
};

const OUTPUT_CURRENT_TARGET: u16 = 1;
const OUTPUT_CURRENT_FILTERED: u16 = 2;
const OUTPUT_INTEGRAL_TORQUE: u16 = 3;
const EVENT_SAMPLE_MISSING: u16 = 1;
const EVENT_SIMULATED_FAILURE: u16 = 2;
const STEP_PERIOD_MS: u64 = 2;
const SIMULATED_CURRENT_LIMIT_AMPS: f32 = 40.0;

/// Host adapter that advances Float Out Boy's production balance-loop state.
///
/// It uses the checked-in default config image, a 40 A bidirectional current
/// limit, a zero board setpoint, and zero pitch rate unless input data provides
/// a pitch sample. It only records the controller's requested values; it has
/// no firmware motor handle or command path.
pub(crate) struct FloatOutBoySimulatorApp {
    settings: Settings<FloatOutBoyConfigImage>,
    state: LoopState,
    previous_timestamp_ms: Option<u64>,
    previous_input: Option<LoopInput>,
    previous_pitch: Option<Angle>,
}

impl VescApp for FloatOutBoySimulatorApp {
    const UPDATE_INTERVAL_MS: u16 = 100;
    const USES_TYPED_CONTEXT: bool = true;

    fn start() -> Self {
        Self {
            settings: Settings::default(),
            state: LoopState::default(),
            previous_timestamp_ms: None,
            previous_input: None,
            previous_pitch: None,
        }
    }

    #[expect(
        clippy::too_many_lines,
        reason = "the simulator update is a single bounded control-step adapter"
    )]
    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        if let Some(failure) = context.failure() {
            self.previous_input = None;
            self.previous_timestamp_ms = None;
            self.previous_pitch = None;
            context.outputs().notify_named(
                EVENT_SIMULATED_FAILURE,
                "simulated_failure",
                app_failure_code(failure),
            );
            return;
        }
        let Some(pitch) = context
            .imu()
            .pitch()
            .or_else(|| context.inputs().pitch_radians.map(Angle::from_radians))
        else {
            self.previous_input = None;
            self.previous_timestamp_ms = None;
            self.previous_pitch = None;
            context
                .outputs()
                .notify_named(EVENT_SAMPLE_MISSING, "sample_missing", 0.0);
            return;
        };
        let Some(erpm) = context.motor().electrical_speed() else {
            self.previous_input = None;
            self.previous_timestamp_ms = None;
            self.previous_pitch = None;
            context
                .outputs()
                .notify_named(EVENT_SAMPLE_MISSING, "sample_missing", 1.0);
            return;
        };
        let clock = context.clock();
        let timestamp_ms = u64::try_from(clock.elapsed.as_millis()).unwrap_or(u64::MAX);
        let pitch_rate = context
            .imu()
            .gyro()
            .map(vescpkg_rs::ImuAngularRate::pitch)
            .or_else(|| {
                self.previous_pitch.and_then(|previous| {
                    let elapsed = clock.delta.as_secs_f32();
                    (elapsed > 0.0).then(|| {
                        AngularVelocity::from_radians_per_second(
                            (pitch.as_radians() - previous.as_radians()) / elapsed,
                        )
                    })
                })
            })
            .unwrap_or(AngularVelocity::ZERO);
        let limits = DirectionalCurrentLimits::new(
            MotorCurrentLimit::new(Current::from_amps(SIMULATED_CURRENT_LIMIT_AMPS)),
            MotorCurrentLimit::new(Current::from_amps(SIMULATED_CURRENT_LIMIT_AMPS)),
        );
        let input = LoopInput {
            setpoint: Angle::from_radians(0.0),
            brake_tilt_setpoint: Angle::from_radians(0.0),
            balance_pitch: pitch,
            raw_pitch: pitch,
            pitch_rate,
            motor_erpm: erpm,
            motor_current: measured_current(context.motor().current()),
            motor_current_limits: limits,
            mode: crate::FloatOutBoyMode::Normal,
            motor_torque_constant: REFLOAT_COMPAT_TORQUE_CONSTANT,
        };
        let elapsed_ms = self
            .previous_timestamp_ms
            .map_or(STEP_PERIOD_MS, |previous| {
                timestamp_ms.saturating_sub(previous)
            });
        let mut remaining_ms = elapsed_ms;
        if let Some(previous_input) = self.previous_input {
            while remaining_ms > STEP_PERIOD_MS {
                self.advance_step(previous_input, STEP_PERIOD_MS);
                remaining_ms = remaining_ms.saturating_sub(STEP_PERIOD_MS);
            }
        }
        let step_ms = if remaining_ms == 0 {
            STEP_PERIOD_MS
        } else {
            remaining_ms
        };
        let (target_current, filtered_current) = self.advance_step(input, step_ms);
        self.previous_timestamp_ms = Some(timestamp_ms);
        self.previous_input = Some(input);
        self.previous_pitch = Some(pitch);
        context.outputs().publish_named(
            OUTPUT_CURRENT_TARGET,
            "target_current_a",
            target_current.current().as_amps(),
        );
        context.outputs().publish_named(
            OUTPUT_CURRENT_FILTERED,
            "filtered_current_a",
            filtered_current.current().as_amps(),
        );
        context.outputs().publish_named(
            OUTPUT_INTEGRAL_TORQUE,
            "integral_torque_nm",
            self.state.pid.integral_torque.as_newton_meters(),
        );
    }
}

impl ConfigurableApp for FloatOutBoySimulatorApp {
    type Config = FloatOutBoyConfigImage;

    fn settings(&self) -> &Settings<Self::Config> {
        &self.settings
    }
    fn settings_mut(&mut self) -> &mut Settings<Self::Config> {
        &mut self.settings
    }
}

fn app_failure_code(failure: AppFailure) -> f32 {
    match failure {
        AppFailure::SensorUnavailable => 0.0,
        AppFailure::ControllerCommunication => 1.0,
        AppFailure::SettingsStorage => 2.0,
    }
}

impl FloatOutBoySimulatorApp {
    fn advance_step(&mut self, input: LoopInput, elapsed_ms: u64) -> (MotorCurrent, MotorCurrent) {
        let elapsed = elapsed_from_ms(elapsed_ms);
        let output = self.state.advance_balance_loop_elapsed(
            self.settings.balance_loop_config(),
            input,
            elapsed,
        );
        self.state = output.state;
        let filtered = self.state.smooth_current(output.target_current, elapsed);
        (output.target_current, filtered)
    }
}

fn elapsed_from_ms(elapsed_ms: u64) -> VescSeconds {
    if elapsed_ms == STEP_PERIOD_MS {
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD
    } else {
        let millis = u16::try_from(elapsed_ms).unwrap_or(u16::MAX);
        VescSeconds::from_seconds(f32::from(millis) / 1_000.0)
    }
}

fn measured_current(current: Option<TotalMotorCurrent>) -> MotorCurrent {
    current.map_or(MotorCurrent::ZERO, |current| {
        MotorCurrent::new(Current::from_amps(current.current().as_amps()))
    })
}

#[cfg(test)]
mod tests;
