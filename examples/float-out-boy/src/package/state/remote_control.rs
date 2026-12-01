use crate::motor_torque::{MotorTorque, MotorTorqueConstant};
use vescpkg_rs::prelude::{
    AngleDegrees, AngularVelocity, MotorCurrent, Ratio, SYSTEM_TICK_RATE_HZ, SampleRate,
    SignedRatio, Speed, TimestampTicks, VescSeconds,
};
use vescpkg_rs::{
    FirmwareInputs, SmoothSetpoint, SmoothSetpointConfig, SmoothSetpointDirection,
    SmoothSetpointMultiplier, TimerInstant,
};

const REMOTE_INPUT_TIMEOUT: VescSeconds = VescSeconds::from_seconds(0.5);
const PPM_AGE_TRUNCATION: VescSeconds = VescSeconds::from_seconds(0.001);
const FRESHNESS_ROUNDING_MARGIN_SECONDS: f32 = 0.000_000_1;
const REMOTE_MOVE_IDLE_TIMEOUT: VescSeconds = VescSeconds::from_seconds(1.0);
const REMOTE_COMMAND_MOVE_GRACE: VescSeconds = VescSeconds::from_seconds(2.0);
const REMOTE_COMMAND_DEFAULT_MOVE_SPEED: Speed = Speed::from_kilometers_per_hour(5.0);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum ControllerInputSource {
    Disabled,
    Remote,
    Ppm,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct ControllerInputSnapshot {
    pub(super) source: ControllerInputSource,
    pub(super) raw: Option<SignedRatio>,
    pub(super) age_at_sample: Option<VescSeconds>,
    pub(in crate::package) sampled_at: TimerInstant,
}

impl ControllerInputSnapshot {
    pub(in crate::package) fn sample(
        source: ControllerInputSource,
        inputs: FirmwareInputs,
        sampled_at: impl FnMut() -> TimerInstant,
    ) -> Self {
        Self::sample_with(
            source,
            || match source {
                ControllerInputSource::Disabled => None,
                ControllerInputSource::Remote => inputs
                    .remote()
                    .ok()
                    .map(|remote| (remote.joystick_y().ratio(), remote.age().duration())),
                ControllerInputSource::Ppm => inputs
                    .ppm()
                    .ok()
                    .map(|ppm| (ppm.value().ratio(), ppm.age().duration())),
            },
            sampled_at,
        )
    }

    pub(super) fn sample_with(
        source: ControllerInputSource,
        mut read_input: impl FnMut() -> Option<(SignedRatio, VescSeconds)>,
        mut sampled_at: impl FnMut() -> TimerInstant,
    ) -> Self {
        // Anchor before the firmware age read. At long uptimes the system
        // timestamp may be derived from f32 seconds and stay unchanged over
        // multiple 10 kHz ticks; the high-resolution timer tracks that delay.
        let sampled_at = sampled_at();
        let observed = if source == ControllerInputSource::Disabled {
            None
        } else {
            read_input().filter(|(_, age)| *age < REMOTE_INPUT_TIMEOUT)
        };

        Self {
            source,
            raw: observed.map(|(raw, _)| raw),
            age_at_sample: observed.map(|(_, age)| age),
            sampled_at,
        }
    }

    pub(super) fn raw_at(self, elapsed_since_sample: VescSeconds) -> Option<SignedRatio> {
        let (raw, age) = self.raw.zip(self.age_at_sample)?;
        let tick_rate = f32::from(u16::try_from(SYSTEM_TICK_RATE_HZ).unwrap_or(u16::MAX));
        let age_ticks =
            crate::protocol::saturating_trunc_f32_to_u32(age.as_seconds() * tick_rate + 0.5);
        let timeout_ticks = crate::protocol::saturating_trunc_f32_to_u32(
            REMOTE_INPUT_TIMEOUT.as_seconds() * tick_rate + 0.5,
        );
        // `servodec_get_time_since_update()` reports whole milliseconds, so
        // the actual PPM age can approach one millisecond beyond its value.
        let age_uncertainty_ticks = if self.source == ControllerInputSource::Ppm {
            crate::protocol::saturating_trunc_f32_to_u32(
                PPM_AGE_TRUNCATION.as_seconds() * tick_rate + 0.5,
            )
        } else {
            0
        };
        let remaining_ticks = timeout_ticks
            .saturating_sub(age_ticks)
            .saturating_sub(age_uncertainty_ticks);
        // Firmware reports age as f32 seconds. Keep a small margin above the
        // strict cutoff so representation error cannot preserve an input at
        // exactly 0.5 s. This is 1/1000 of one 10 kHz system tick.
        let remaining_ticks = f32::from(u16::try_from(remaining_ticks).unwrap_or(u16::MAX));
        (elapsed_since_sample.as_seconds() + FRESHNESS_ROUNDING_MARGIN_SECONDS
            < remaining_ticks / tick_rate)
            .then_some(raw)
    }
}

fn parse_remote_command(byte: u8) -> Option<SignedRatio> {
    let value = i8::from_ne_bytes([byte]);
    (value != i8::MIN).then(|| SignedRatio::clamped(f32::from(value) / 127.0))
}

fn remote_move_target(input: SignedRatio, maximum: Speed) -> Speed {
    Speed::from_kilometers_per_hour(input.as_ratio() * maximum.as_kilometers_per_hour())
}

const REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS: f32 = 10.0;

fn advance_remote_move_integral(
    integral: &mut MotorTorque,
    speed_error_kph: f32,
    elapsed: VescSeconds,
) {
    *integral = MotorTorque::from_newton_meters(
        (integral.as_newton_meters() + speed_error_kph * elapsed.as_seconds()).clamp(
            -REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS,
            REMOTE_MOVE_INTEGRAL_LIMIT_NEWTON_METERS,
        ),
    );
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct PhysicalRemoteInput {
    pub(super) raw: Option<SignedRatio>,
    pub(super) now: TimestampTicks,
    pub(super) disengage_epoch: TimestampTicks,
    pub(super) deadband: Ratio,
    pub(super) inverted: bool,
    pub(super) maximum_move_speed: Speed,
    pub(super) move_grace: VescSeconds,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct RemoteControlState {
    input: SignedRatio,
    tilt_setpoint: SmoothSetpoint,
    command_epoch: Option<TimestampTicks>,
    move_target: Option<Speed>,
    move_integral: MotorTorque,
    move_idle_epoch: Option<TimestampTicks>,
}

fn move_grace_elapsed(now: TimestampTicks, disengage_epoch: TimestampTicks) -> bool {
    let elapsed = now.wrapping_duration_since(disengage_epoch).as_ticks();
    i32::from_ne_bytes(elapsed.to_ne_bytes()) >= 0
        && vescpkg_rs::timer_older(now, disengage_epoch, REMOTE_COMMAND_MOVE_GRACE)
}

fn remote_command_owns_input(now: TimestampTicks, command_epoch: TimestampTicks) -> bool {
    let elapsed = now.wrapping_duration_since(command_epoch).as_ticks();
    i32::from_ne_bytes(elapsed.to_ne_bytes()) < 0
        || !vescpkg_rs::timer_older(now, command_epoch, REMOTE_INPUT_TIMEOUT)
}

impl RemoteControlState {
    #[cfg(test)]
    pub(super) fn set_input(&mut self, input: SignedRatio) {
        self.input = input;
    }

    pub(super) fn reset_runtime_vars(&mut self) {
        self.tilt_setpoint.reset();
        self.move_target = None;
        self.move_integral = MotorTorque::ZERO;
        self.move_idle_epoch = None;
    }

    pub(super) fn handle_command(
        &mut self,
        now: TimestampTicks,
        disengage_epoch: TimestampTicks,
        maximum_move_speed: Speed,
        payload: &[u8],
    ) -> bool {
        let Some(input) = payload.first().copied().and_then(parse_remote_command) else {
            return !payload.is_empty();
        };

        self.input = input;
        if move_grace_elapsed(now, disengage_epoch) {
            let maximum = if maximum_move_speed > Speed::ZERO {
                maximum_move_speed
            } else {
                REMOTE_COMMAND_DEFAULT_MOVE_SPEED
            };
            self.move_target = Some(remote_move_target(input, maximum));
        }
        self.command_epoch = Some(now);
        true
    }

    pub(super) fn refresh_physical_input(&mut self, sample: PhysicalRemoteInput) {
        let PhysicalRemoteInput {
            raw: raw_input,
            now,
            disengage_epoch,
            deadband,
            inverted,
            maximum_move_speed,
            move_grace,
        } = sample;
        if self
            .command_epoch
            .is_some_and(|epoch| remote_command_owns_input(now, epoch))
        {
            return;
        }
        self.command_epoch = None;

        let Some(raw_input) = raw_input else {
            self.input = SignedRatio::from_ratio_const(0.0);
            self.move_target = None;
            return;
        };
        let deadband = deadband.as_ratio();
        let raw = raw_input.as_ratio();
        let normalized = if raw.abs() < deadband {
            0.0
        } else {
            raw.signum() * (raw.abs() - deadband) / (1.0 - deadband)
        };
        let move_input = SignedRatio::clamped(normalized);
        if normalized == 0.0 {
            self.move_target = self
                .move_idle_epoch
                .filter(|epoch| !vescpkg_rs::timer_older(now, *epoch, REMOTE_MOVE_IDLE_TIMEOUT))
                .map(|_| Speed::ZERO);
        } else if maximum_move_speed > Speed::ZERO
            && vescpkg_rs::timer_older(now, disengage_epoch, move_grace)
        {
            self.move_target = Some(remote_move_target(move_input, maximum_move_speed));
            self.move_idle_epoch = Some(now);
        }
        self.input = SignedRatio::clamped(if inverted { -normalized } else { normalized });
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn configure_input_tilt(
        &mut self,
        filter_time_constant: VescSeconds,
        sample_rate: SampleRate,
    ) {
        let speed_time_constant =
            VescSeconds::from_seconds(filter_time_constant.as_seconds() * 0.25);
        self.tilt_setpoint.configure(
            SmoothSetpointConfig::symmetric(
                filter_time_constant,
                speed_time_constant,
                speed_time_constant,
                VescSeconds::from_seconds(0.2),
                AngularVelocity::from_degrees_per_second(100.0),
                AngularVelocity::from_degrees_per_second(100.0),
            ),
            sample_rate,
        );
    }

    #[cfg(test)]
    pub(super) fn update_input_tilt(
        &mut self,
        angle_limit: AngleDegrees,
        filter_time_constant: VescSeconds,
        sample_rate: SampleRate,
        darkride: bool,
    ) -> AngleDegrees {
        self.configure_input_tilt(filter_time_constant, sample_rate);
        sample_rate
            .sample_period()
            .map_or(self.tilt_setpoint.value(), |period| {
                self.update_input_tilt_elapsed(angle_limit, period, darkride)
            })
    }

    pub(super) fn update_input_tilt_elapsed(
        &mut self,
        angle_limit: AngleDegrees,
        elapsed: VescSeconds,
        darkride: bool,
    ) -> AngleDegrees {
        if elapsed.as_sample_rate().is_none() {
            return self.tilt_setpoint.value();
        }
        let upright_target = angle_limit * self.input.as_ratio();
        let target = if darkride {
            -upright_target
        } else {
            upright_target
        };
        self.tilt_setpoint.update(
            target,
            SmoothSetpointDirection::Forward,
            SmoothSetpointMultiplier::ONE,
            elapsed,
        );
        self.tilt_setpoint.value()
    }

    pub(super) const fn input(self) -> SignedRatio {
        self.input
    }

    #[cfg(test)]
    pub(super) fn move_target_for_test(self) -> Option<Speed> {
        self.move_target
    }

    #[cfg(test)]
    pub(super) fn set_move_target_for_test(&mut self, target: Option<Speed>) {
        self.move_target = target;
    }

    pub(super) fn request_ready_current(
        &mut self,
        vehicle_speed: Speed,
        elapsed: VescSeconds,
        torque_constant: MotorTorqueConstant,
    ) -> Option<MotorCurrent> {
        let Some(target) = self.move_target else {
            self.move_integral = MotorTorque::ZERO;
            return None;
        };
        let error = target.as_kilometers_per_hour() - vehicle_speed.as_kilometers_per_hour();
        advance_remote_move_integral(&mut self.move_integral, error, elapsed);
        Some(
            torque_constant.motor_current_from_torque(MotorTorque::from_newton_meters(
                (1.2 * error + self.move_integral.as_newton_meters()).clamp(-10.0, 10.0),
            )),
        )
    }
}

#[cfg(test)]
#[path = "remote_control/tests.rs"]
mod tests;
