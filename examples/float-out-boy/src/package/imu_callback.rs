use super::FloatOutBoyPackageState;
use vescpkg_rs::prelude::AngleRadians;
use vescpkg_rs::{Imu, ImuReadSample, TimerInstant};

struct FloatOutBoyImuRead;

struct ImuCallbackInputs {
    imu_ready: bool,
    timer_now: TimerInstant,
    pitch: AngleRadians,
    roll: AngleRadians,
}

impl ImuCallbackInputs {
    fn sample(imu: &impl Imu, clock: vescpkg_rs::FirmwareClock) -> Self {
        Self {
            imu_ready: imu.is_ready(),
            timer_now: clock.timer_now(),
            pitch: imu.pitch(),
            roll: imu.roll(),
        }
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
            let now = clock.now();
            state.update_imu_latency(
                inputs.imu_ready,
                inputs.timer_now,
                sample.period().duration(),
            );
            state.handle_imu_control_sample_with_inputs(
                sample,
                inputs.pitch,
                inputs.roll,
                motor,
                now,
            );
        });
    }
}

vescpkg_rs::firmware_imu_read_callback!(FloatOutBoyImuRead);

#[cfg(test)]
pub(super) fn float_out_boy_imu_callback_with_state(
    state: &mut FloatOutBoyPackageState,
    sample: ImuReadSample,
) {
    let firmware = vescpkg_rs::Firmware::new();
    let clock = firmware.clock();
    let inputs = ImuCallbackInputs::sample(firmware.imu(), clock);
    state.update_imu_latency(
        inputs.imu_ready,
        inputs.timer_now,
        sample.period().duration(),
    );
    state.handle_imu_control_sample_with_inputs(
        sample,
        inputs.pitch,
        inputs.roll,
        firmware.motor(),
        clock.now(),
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
