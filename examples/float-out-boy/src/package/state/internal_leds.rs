use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedPin, FloatOutBoyLedRenderer,
    FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
};
use vescpkg_rs::{MotorTelemetry, TimestampTicks};

use super::FloatOutBoyPackageState;

mod driver;
#[cfg_attr(
    target_arch = "arm",
    expect(
        unsafe_code,
        reason = "the ARM-only adapter owns the source-mapped STM32 timer, DMA, and pad MMIO boundary"
    )
)]
mod hardware;

use driver::FloatOutBoyInternalLedDriver;
use vescpkg_rs::WrappingTimer;
use vescpkg_rs::prelude::VescSeconds;

const CONFIRMATION_COOLDOWN: VescSeconds = VescSeconds::from_seconds(0.8);
// Half the wrapping u32 tick span so out-of-order timestamps cannot masquerade as elapsed time.
const MAX_FORWARD_CONFIRMATION_TICKS: u32 = 0x7FFF_FFFF;

#[cfg(not(target_arch = "arm"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct InlineAllocation<T>(T);

#[cfg(not(target_arch = "arm"))]
impl<T> core::ops::Deref for InlineAllocation<T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

#[cfg(not(target_arch = "arm"))]
impl<T> core::ops::DerefMut for InlineAllocation<T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

#[cfg(target_arch = "arm")]
pub(super) type RuntimeAllocation = vescpkg_rs::FallibleBox<FloatOutBoyInternalLedRuntime>;
#[cfg(not(target_arch = "arm"))]
pub(super) type RuntimeAllocation = InlineAllocation<FloatOutBoyInternalLedRuntime>;

#[derive(Clone, Copy)]
enum LedRefresh {
    Unchanged,
    Replace(Option<(FloatOutBoyHardwareLedsConfig, FloatOutBoyLedsConfig)>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ConfirmationCooldown {
    Ready,
    Active(WrappingTimer),
}

impl ConfirmationCooldown {
    fn from_pending(pending: Option<TimestampTicks>, now: TimestampTicks) -> Self {
        let mut cooldown = match pending {
            None => Self::Ready,
            Some(timestamp) => Self::Active(WrappingTimer::started_at(timestamp)),
        };
        cooldown.expire(now);
        cooldown
    }

    fn can_trigger(self, now: TimestampTicks) -> bool {
        match self {
            Self::Ready => true,
            Self::Active(timer) => {
                timer.older_than(now, CONFIRMATION_COOLDOWN)
                    && timer.elapsed(now).as_ticks() <= MAX_FORWARD_CONFIRMATION_TICKS
            }
        }
    }

    fn expire(&mut self, now: TimestampTicks) {
        if self.can_trigger(now) {
            *self = Self::Ready;
        }
    }
}

#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub(super) struct FloatOutBoyInternalLedRuntime {
    renderer: FloatOutBoyLedRenderer,
    hardware: FloatOutBoyHardwareLedsConfig,
    config: FloatOutBoyLedsConfig,
    driver: FloatOutBoyInternalLedDriver,
    confirmation_cooldown: ConfirmationCooldown,
}

impl FloatOutBoyInternalLedRuntime {
    fn start_confirmation(&mut self, timestamp: TimestampTicks) {
        if self.confirmation_cooldown.can_trigger(timestamp) {
            self.confirmation_cooldown =
                ConfirmationCooldown::Active(WrappingTimer::started_at(timestamp));
            self.renderer
                .force_confirmation(timestamp.as_vesc_seconds().as_seconds());
        }
    }
}

impl FloatOutBoyPackageState {
    fn internal_leds_ref(&self) -> Option<&FloatOutBoyInternalLedRuntime> {
        self.internal_leds.as_deref()
    }

    fn internal_leds_mut(&mut self) -> Option<&mut FloatOutBoyInternalLedRuntime> {
        self.internal_leds.as_deref_mut()
    }

    pub(super) fn internal_leds_match_hardware(
        &self,
        hardware: FloatOutBoyHardwareLedsConfig,
    ) -> bool {
        self.internal_led_tick.is_none()
            && !self.internal_led_refresh_pending
            && self.internal_leds_ref().is_some_and(|runtime| {
                runtime.driver.is_operational() && runtime.hardware == hardware
            })
    }

    pub(super) fn request_internal_led_refresh(&mut self) {
        self.internal_led_refresh_pending = true;
        self.reset_internal_led_confirmation_cooldown_for_refresh();
    }

    fn reset_internal_led_confirmation_cooldown_for_refresh(&mut self) {
        self.internal_led_confirmation_cooldown = Some(
            self.internal_led_confirmation_pending
                .map_or(ConfirmationCooldown::Ready, |timestamp| {
                    ConfirmationCooldown::Active(WrappingTimer::started_at(timestamp))
                }),
        );
    }

    #[cfg(test)]
    pub(crate) fn apply_pending_internal_led_refresh(&mut self) {
        if !core::mem::take(&mut self.internal_led_refresh_pending) {
            return;
        }
        if !self.destroy_internal_leds() {
            self.internal_led_refresh_pending = true;
            return;
        }
        if let Some((hardware, config)) = self.effective_led_config() {
            self.refresh_internal_leds_from_config(hardware, config);
        }
        if let Some(timestamp) = self.internal_led_confirmation_pending.take() {
            self.start_internal_led_confirmation(timestamp);
        }
    }

    pub(crate) fn start_internal_led_confirmation(&mut self, system_time_ticks: TimestampTicks) {
        if self.internal_led_refresh_pending {
            let cooldown_elapsed = self
                .internal_led_confirmation_cooldown
                .is_none_or(|cooldown| cooldown.can_trigger(system_time_ticks));
            if cooldown_elapsed {
                self.internal_led_confirmation_pending = Some(system_time_ticks);
                self.internal_led_confirmation_cooldown = Some(ConfirmationCooldown::Active(
                    WrappingTimer::started_at(system_time_ticks),
                ));
            }
            return;
        }
        if self.internal_led_tick.is_some() {
            match &mut self.internal_led_confirmation_cooldown {
                Some(cooldown) => {
                    if cooldown.can_trigger(system_time_ticks) {
                        self.internal_led_confirmation_pending = Some(system_time_ticks);
                        *cooldown = ConfirmationCooldown::Active(WrappingTimer::started_at(
                            system_time_ticks,
                        ));
                    }
                }
                None => {
                    self.internal_led_confirmation_pending
                        .get_or_insert(system_time_ticks);
                }
            }
            return;
        }
        if let Some(runtime) = self.internal_leds_mut() {
            runtime.start_confirmation(system_time_ticks);
        }
    }

    /// Replace the pure internal LED runtime during setup or reconfiguration.
    #[cfg_attr(target_arch = "arm", inline(never))]
    #[cfg(test)]
    pub(crate) fn configure_internal_leds(
        &mut self,
        hardware: FloatOutBoyHardwareLedsConfig,
        config: FloatOutBoyLedsConfig,
    ) {
        self.internal_leds = configure_runtime(hardware, config);
        self.internal_led_tick = None;
    }

    #[cfg(test)]
    pub(super) fn refresh_internal_leds_from_config(
        &mut self,
        hardware: FloatOutBoyHardwareLedsConfig,
        config: FloatOutBoyLedsConfig,
    ) {
        if hardware.mode.uses_internal_leds() {
            self.configure_internal_leds(hardware, config);
        }
    }

    pub(crate) fn prepare_internal_led_tick(
        &mut self,
        system_time_ticks: TimestampTicks,
    ) -> FloatOutBoyInternalLedTick {
        if let Some(runtime) = self.internal_leds_mut() {
            runtime.confirmation_cooldown.expire(system_time_ticks);
        }
        let refresh = if core::mem::take(&mut self.internal_led_refresh_pending) {
            LedRefresh::Replace(self.effective_led_config())
        } else {
            LedRefresh::Unchanged
        };
        let runtime = self.internal_leds.take();
        let runtime_operational = runtime
            .as_deref()
            .is_some_and(|runtime| runtime.driver.is_operational());
        self.internal_led_tick = Some(runtime_operational);
        let mut confirmation = self.internal_led_confirmation_pending.take();
        self.internal_led_confirmation_cooldown = if let LedRefresh::Replace(_) = refresh {
            let cooldown = ConfirmationCooldown::from_pending(confirmation, system_time_ticks);
            if cooldown == ConfirmationCooldown::Ready {
                confirmation = None;
            }
            Some(cooldown)
        } else {
            runtime
                .as_deref()
                .map(|runtime| runtime.confirmation_cooldown)
        };
        let (motor_saturation, battery_saturation) = self.current_saturations();
        FloatOutBoyInternalLedTick {
            runtime,
            refresh,
            confirmation,
            prepared_at: system_time_ticks,
            ride_state: self.all_data_payloads.ride_state(),
            footpad: self.all_data_payloads.footpad().state(),
            pitch: self.all_data_payloads.pitch(),
            duty_cycle: self.all_data_payloads.duty_cycle().ratio().as_ratio(),
            motor_saturation,
            battery_saturation,
            retry_refresh: false,
            #[cfg(test)]
            drop_probe: None,
        }
    }

    pub(crate) fn finish_internal_led_tick(&mut self, mut tick: FloatOutBoyInternalLedTick) {
        let prepared_at = tick.prepared_at;
        self.internal_leds = tick.runtime.take();
        self.internal_led_tick = None;
        self.internal_led_confirmation_cooldown = None;
        if let Some(config) = self.internal_led_config_pending.take()
            && let Some(runtime) = self.internal_leds_mut()
        {
            runtime.config = config;
            runtime.renderer.sync_bar_configs(&config);
        }
        self.internal_led_refresh_pending |= tick.retry_refresh;
        if tick.retry_refresh
            && let Some(confirmation) = tick.confirmation.take()
        {
            self.internal_led_confirmation_pending
                .get_or_insert(confirmation);
        }
        if self.internal_led_refresh_pending {
            self.internal_led_confirmation_cooldown = Some(ConfirmationCooldown::from_pending(
                self.internal_led_confirmation_pending,
                prepared_at,
            ));
        }
        if !self.internal_led_refresh_pending
            && let Some(timestamp) = self.internal_led_confirmation_pending.take()
        {
            self.start_internal_led_confirmation(timestamp);
        }
    }

    pub(super) fn update_internal_led_config(&mut self, config: FloatOutBoyLedsConfig) {
        if let Some(runtime) = self.internal_leds_mut() {
            runtime.config = config;
            runtime.renderer.sync_bar_configs(&config);
        } else if self.internal_led_tick.is_some() {
            self.internal_led_config_pending = Some(config);
        }
    }

    pub(crate) fn destroy_internal_leds(&mut self) -> bool {
        self.destroy_internal_leds_with(hardware::teardown)
    }

    pub(crate) fn destroy_internal_leds_with(
        &mut self,
        teardown: impl FnOnce(FloatOutBoyLedPin) -> bool,
    ) -> bool {
        let destroyed = self
            .internal_leds_mut()
            .is_none_or(|runtime| runtime.driver.destroy(teardown));

        if destroyed {
            self.internal_leds = None;
            self.internal_led_tick = None;
            self.internal_led_confirmation_cooldown = None;
        }
        destroyed
    }

    #[cfg(test)]
    pub(crate) fn internal_leds_operational(&self) -> bool {
        self.internal_led_tick == Some(true)
            || self
                .internal_leds_ref()
                .is_some_and(|runtime| runtime.driver.is_operational())
    }

    #[cfg(test)]
    fn internal_led_config_for_test(&self) -> Option<FloatOutBoyLedsConfig> {
        self.internal_leds_ref().map(|runtime| runtime.config)
    }

    #[cfg(test)]
    pub(crate) fn internal_led_renderer_for_test(&self) -> Option<FloatOutBoyLedRenderer> {
        self.internal_leds_ref().map(|runtime| runtime.renderer)
    }

    #[cfg(test)]
    pub(crate) fn internal_led_confirmation_start_for_test(&self) -> Option<f32> {
        self.internal_leds_ref()
            .map(|runtime| runtime.renderer.confirmation_start)
            .or_else(|| {
                self.internal_led_confirmation_pending
                    .map(|timestamp| timestamp.as_vesc_seconds().as_seconds())
            })
    }
}

#[cfg(test)]
mod tests;

pub(crate) struct FloatOutBoyInternalLedTick {
    runtime: Option<RuntimeAllocation>,
    refresh: LedRefresh,
    confirmation: Option<TimestampTicks>,
    prepared_at: TimestampTicks,
    ride_state: crate::protocol::FloatOutBoyRideState,
    footpad: crate::protocol::FloatOutBoyFootpadState,
    pitch: vescpkg_rs::prelude::AngleRadians,
    duty_cycle: f32,
    motor_saturation: vescpkg_rs::Ratio,
    battery_saturation: vescpkg_rs::Ratio,
    retry_refresh: bool,
    #[cfg(test)]
    drop_probe: Option<std::rc::Rc<core::cell::Cell<bool>>>,
}

impl FloatOutBoyInternalLedTick {
    pub(crate) fn retain_dma_owner(self) {
        let _retained = core::mem::ManuallyDrop::new(self);
    }

    pub(crate) fn teardown_or_retain_dma_owner(self) {
        let _retained = self.teardown_or_retain_dma_owner_with(|runtime| {
            runtime.driver.destroy(hardware::teardown)
        });
    }

    fn teardown_or_retain_dma_owner_with(
        mut self,
        teardown: impl FnOnce(&mut FloatOutBoyInternalLedRuntime) -> bool,
    ) -> bool {
        let teardown_succeeded = self.runtime.as_deref_mut().is_none_or(teardown);
        if teardown_succeeded {
            false
        } else {
            self.retain_dma_owner();
            true
        }
    }

    /// Apply the detached LED lifecycle and frame after releasing shared state.
    pub(crate) fn run(
        &mut self,
        telemetry: &impl MotorTelemetry,
        current_time: f32,
        paint: impl FnOnce(&FloatOutBoyLedRenderer),
    ) {
        self.run_with_teardown(
            telemetry,
            current_time,
            |runtime| runtime.driver.destroy(hardware::teardown),
            paint,
        );
    }

    fn run_with_teardown(
        &mut self,
        telemetry: &impl MotorTelemetry,
        current_time: f32,
        teardown: impl FnOnce(&mut FloatOutBoyInternalLedRuntime) -> bool,
        paint: impl FnOnce(&FloatOutBoyLedRenderer),
    ) {
        let refresh = core::mem::replace(&mut self.refresh, LedRefresh::Unchanged);
        if let LedRefresh::Replace(configuration) = refresh {
            let teardown_succeeded = self.runtime.as_deref_mut().is_none_or(teardown);
            if teardown_succeeded {
                self.runtime = None;
                if let Some((hardware, config)) = configuration {
                    self.runtime = configure_runtime(hardware, config);
                }
            } else {
                self.retry_refresh = true;
            }
        }

        if let Some(runtime) = self.runtime.as_deref_mut() {
            if !self.retry_refresh
                && let Some(timestamp) = self.confirmation.take()
            {
                runtime.start_confirmation(timestamp);
            }
            let ride_state = self.ride_state;
            let frame = FloatOutBoyLedUpdate {
                run_state: ride_state.run_state(),
                mode: ride_state.mode(),
                travel_direction: if ride_state.darkride().is_active() {
                    FloatOutBoyLedTravelDirection::Reversed
                } else {
                    FloatOutBoyLedTravelDirection::Normal
                },
                footpad: self.footpad,
                pitch_degrees: crate::protocol::degrees(self.pitch),
                distance: telemetry.signed_trip_distance().distance().as_meters(),
                battery_level: telemetry.battery_level().as_fraction(),
                duty_cycle: self.duty_cycle,
                motor_current_saturation: self.motor_saturation.as_ratio(),
                battery_current_saturation: self.battery_saturation.as_ratio(),
                moving: telemetry
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute()
                    .abs()
                    > 100.0,
            };
            if runtime
                .renderer
                .update_ref(&runtime.config, &frame, current_time)
                && runtime
                    .driver
                    .paint(&runtime.renderer, hardware::quiesce, hardware::restart)
            {
                paint(&runtime.renderer);
            }
        }
    }
}

#[cfg(test)]
impl Drop for FloatOutBoyInternalLedTick {
    fn drop(&mut self) {
        if let Some(dropped) = &self.drop_probe {
            dropped.set(true);
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn configure_runtime(
    hardware: FloatOutBoyHardwareLedsConfig,
    config: FloatOutBoyLedsConfig,
) -> Option<RuntimeAllocation> {
    if !hardware.mode.uses_internal_leds() {
        return None;
    }
    let runtime = FloatOutBoyInternalLedRuntime {
        renderer: FloatOutBoyLedRenderer::new(hardware, config, 0.0),
        hardware,
        config,
        driver: FloatOutBoyInternalLedDriver::new(hardware),
        confirmation_cooldown: ConfirmationCooldown::Ready,
    };
    #[cfg(target_arch = "arm")]
    let Ok(mut runtime) = vescpkg_rs::FallibleBox::try_new(runtime) else {
        return None;
    };
    #[cfg(not(target_arch = "arm"))]
    let mut runtime = InlineAllocation(runtime);
    if !runtime.driver.setup(hardware::setup, |pin| {
        let _ = hardware::teardown(pin);
    }) {
        return None;
    }
    Some(runtime)
}
