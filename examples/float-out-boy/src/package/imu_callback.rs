use super::FloatOutBoyPackageState;
use vescpkg_rs::prelude::{AngleRadians, TimestampTicks, VescSeconds};
use vescpkg_rs::{Imu, ImuReadSample, MotorOutput, TimerInstant};

struct FloatOutBoyImuRead;

struct ImuCallbackInputs {
    sampled_at: TimerInstant,
    imu_ready: bool,
    pitch: AngleRadians,
    roll: AngleRadians,
}

impl ImuCallbackInputs {
    fn sample(imu: &impl Imu, clock: vescpkg_rs::FirmwareClock) -> Self {
        Self {
            sampled_at: clock.timer_now(),
            imu_ready: imu.is_ready(),
            pitch: imu.pitch(),
            roll: imu.roll(),
        }
    }
}

fn commit_imu_callback_sample(
    state: &mut FloatOutBoyPackageState,
    inputs: &ImuCallbackInputs,
    sample: ImuReadSample,
    entered_at: TimerInstant,
    now: TimestampTicks,
    sample_age: VescSeconds,
    motor: &impl MotorOutput,
) {
    state.update_imu_latency(inputs.imu_ready, entered_at, sample.period().duration());
    if FloatOutBoyPackageState::accept_imu_callback_sample(sample_age) {
        state.handle_imu_control_sample_with_inputs(sample, inputs.pitch, inputs.roll, motor, now);
    }
}

impl vescpkg_rs::ImuReadHandler for FloatOutBoyImuRead {
    type State = FloatOutBoyPackageState;

    fn read(
        context: &mut vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
        sample: ImuReadSample,
    ) {
        let firmware = context.firmware();
        let clock = firmware.clock();
        let inputs = ImuCallbackInputs::sample(firmware.imu(), clock);
        let motor = firmware.motor();
        context.with_state(|state| {
            let entered_at = clock.timer_now();
            let now = clock.now();
            let sample_age = clock.timer_elapsed_since(inputs.sampled_at);
            commit_imu_callback_sample(state, &inputs, sample, entered_at, now, sample_age, motor);
        });
    }
}

vescpkg_rs::firmware_imu_read_callback!(FloatOutBoyImuRead);

#[cfg(test)]
pub(super) fn float_out_boy_imu_callback_with_state(
    state: &mut FloatOutBoyPackageState,
    sample: ImuReadSample,
) {
    let firmware =
        vescpkg_rs::test_support::with_firmware_effects(vescpkg_rs::FirmwareEffects::firmware);
    let clock = firmware.clock();
    let inputs = ImuCallbackInputs::sample(firmware.imu(), clock);
    commit_imu_callback_sample(
        state,
        &inputs,
        sample,
        clock.timer_now(),
        clock.now(),
        clock.timer_elapsed_since(inputs.sampled_at),
        firmware.motor(),
    );
}

/// Register Float Out Boy's concrete IMU read handler.
///
/// Upstream registers `imu_ref_callback` at `third_party/float-out-boy/src/main.c:2454`; that callback
/// maintains the balance filter used by `imu_update` at `third_party/float-out-boy/src/imu.c:35-41`.
pub fn register_float_out_boy_imu_callback(
    start: &mut vescpkg_rs::PackageStart,
) -> Result<(), vescpkg_rs::PackageStartError> {
    start.register_imu_read_callback::<FloatOutBoyImuRead>()
}

#[cfg(test)]
mod tests;
