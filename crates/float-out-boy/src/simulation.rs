//! Host-only replay of Float Out Boy's RUNNING balance-current loop.

use crate::{
    balance::{LoopConfig, LoopInput, LoopState},
    config::FloatOutBoyConfigImage,
    motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT,
};
use vescpkg_rs::{
    AppContext, AppEvent, AppFailure, AppReadings, AppTelemetry, DirectionalCurrentLimits,
    MotorCurrent, MotorCurrentLimit, VescApp,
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
pub struct FloatOutBoySimulatorApp {
    config: LoopConfig,
    state: LoopState,
    previous_timestamp_ms: Option<u64>,
    previous_input: Option<LoopInput>,
}

impl VescApp for FloatOutBoySimulatorApp {
    const UPDATE_INTERVAL_MS: u16 = 100;
    const USES_TYPED_CONTEXT: bool = true;

    fn start() -> Self {
        Self {
            config: FloatOutBoyConfigImage::defaults().balance_loop_config(),
            state: LoopState::default(),
            previous_timestamp_ms: None,
            previous_input: None,
        }
    }

    fn update_with_context(&mut self, context: &mut AppContext<'_>) {
        if let Some(failure) = context.failure() {
            self.previous_input = None;
            self.previous_timestamp_ms = None;
            context.outputs().emit_event(AppEvent {
                code: EVENT_SIMULATED_FAILURE,
                value: app_failure_code(failure),
            });
            return;
        }
        let inputs = context.inputs();
        let Some(pitch_radians) = inputs.pitch_radians else {
            self.previous_input = None;
            self.previous_timestamp_ms = None;
            context.outputs().emit_event(AppEvent {
                code: EVENT_SAMPLE_MISSING,
                value: 0.0,
            });
            return;
        };
        let Some(erpm) = context.readings().electrical_speed else {
            self.previous_input = None;
            self.previous_timestamp_ms = None;
            context.outputs().emit_event(AppEvent {
                code: EVENT_SAMPLE_MISSING,
                value: 1.0,
            });
            return;
        };
        let timestamp_ms = u64::try_from(context.clock().elapsed.as_millis()).unwrap_or(u64::MAX);
        let pitch = Angle::from_radians(pitch_radians);
        let limits = DirectionalCurrentLimits::new(
            MotorCurrentLimit::new(Current::from_amps(SIMULATED_CURRENT_LIMIT_AMPS)),
            MotorCurrentLimit::new(Current::from_amps(SIMULATED_CURRENT_LIMIT_AMPS)),
        );
        let input = LoopInput {
            setpoint: Angle::from_radians(0.0),
            brake_tilt_setpoint: Angle::from_radians(0.0),
            balance_pitch: pitch,
            raw_pitch: pitch,
            pitch_rate: AngularVelocity::from_radians_per_second(0.0),
            motor_erpm: erpm,
            motor_current: measured_current(context.readings()),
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
        context.outputs().record_telemetry(AppTelemetry {
            key: OUTPUT_CURRENT_TARGET,
            value: target_current.current().as_amps(),
        });
        context.outputs().record_telemetry(AppTelemetry {
            key: OUTPUT_CURRENT_FILTERED,
            value: filtered_current.current().as_amps(),
        });
        context.outputs().record_telemetry(AppTelemetry {
            key: OUTPUT_INTEGRAL_TORQUE,
            value: self.state.pid.integral_torque.as_newton_meters(),
        });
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
        let output = self
            .state
            .advance_balance_loop_elapsed(self.config, input, elapsed);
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

fn measured_current(readings: AppReadings) -> MotorCurrent {
    readings
        .motor_current
        .map_or(MotorCurrent::ZERO, |current| {
            MotorCurrent::new(Current::from_amps(current.current().as_amps()))
        })
}

#[cfg(test)]
mod tests;
