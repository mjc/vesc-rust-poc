use super::FloatOutBoyPackageState;
use vescpkg_rs::prelude::{Angle, TimestampTicks, VescSeconds};
use vescpkg_rs::{Imu, ImuReadSample, MotorOutput, TimerInstant};

struct FloatOutBoyImuRead;

struct ImuCallbackInputs {
    acquired: TimestampTicks,
    sampled_at: TimerInstant,
    imu_ready: bool,
    pitch: Angle,
    roll: Angle,
}

impl ImuCallbackInputs {
    fn sample(imu: &impl Imu, clock: vescpkg_rs::FirmwareClock) -> Self {
        Self {
            acquired: clock.now(),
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
    state.update_imu_latency(inputs.imu_ready, entered_at, sample.period());
    if !inputs.imu_ready || !(0.0..=0.015).contains(&sample_age.as_seconds()) {
        state.reject_stale_trail_imu();
    }
    if FloatOutBoyPackageState::accept_imu_callback_sample(sample_age) {
        state.handle_timed_imu_control_sample(
            sample,
            inputs.pitch,
            inputs.roll,
            motor,
            now,
            inputs.acquired,
        );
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
        let imu = firmware.imu();
        let inputs = ImuCallbackInputs::sample(&imu, clock);
        let motor = firmware.motor();
        context.with_state_mut(|state| {
            let entered_at = clock.timer_now();
            let now = clock.now();
            let sample_age = clock.timer_elapsed_since(inputs.sampled_at);
            commit_imu_callback_sample(state, &inputs, sample, entered_at, now, sample_age, &motor);
        });
    }
}

vescpkg_rs::firmware_imu_read_callback!(FloatOutBoyImuRead);

#[cfg(test)]
pub(super) fn float_out_boy_imu_callback_with_state(
    state: &mut FloatOutBoyPackageState,
    sample: ImuReadSample,
) {
    let mut ctx = vescpkg_rs::test_support::TestCallbackContext::new(state);
    let _ = ctx.imu_read::<FloatOutBoyImuRead>(sample);
}

/// Register Float Out Boy's concrete IMU read handler.
///
/// Upstream registers `imu_ref_callback` at `third_party/float-out-boy/src/main.c:2454`; that callback
/// maintains the balance filter used by `imu_update` at `third_party/float-out-boy/src/imu.c:35-41`.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn register_float_out_boy_imu_callback(
    start: &mut vescpkg_rs::StatefulPackageStart<'_, FloatOutBoyPackageState>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    start.register_imu_read_callback::<FloatOutBoyImuRead>()
}

#[cfg(test)]
mod tests;
