use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedRenderer, FloatOutBoyLedTravelDirection,
    FloatOutBoyLedUpdate, FloatOutBoyLedsConfig,
};
use vescpkg_rs::{MotorTelemetry, SystemInstant, TickDuration};

use super::FloatOutBoyPackageState;

mod driver;
#[cfg(not(target_arch = "arm"))]
mod hardware;

use driver::FloatOutBoyInternalLedDriver;

const CONFIRMATION_COOLDOWN: TickDuration = TickDuration::saturating_from_millis(800);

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
    Replace {
        configuration: Option<(FloatOutBoyHardwareLedsConfig, FloatOutBoyLedsConfig)>,
        confirmation: Option<SystemInstant>,
    },
    Retry(Option<SystemInstant>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ConfirmationCooldown {
    Ready,
    Active(SystemInstant),
}

impl ConfirmationCooldown {
    fn can_trigger(self, now: SystemInstant) -> bool {
        match self {
            Self::Ready => true,
            Self::Active(timer) => now
                .checked_duration_since(timer)
                .is_some_and(|elapsed| elapsed > CONFIRMATION_COOLDOWN),
        }
    }

    fn expire(&mut self, now: SystemInstant) {
        if self.can_trigger(now) {
            *self = Self::Ready;
        }
    }
}

#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub(super) struct FloatOutBoyInternalLedRuntime {
    renderer: FloatOutBoyLedRenderer,
    config: FloatOutBoyLedsConfig,
    driver: FloatOutBoyInternalLedDriver,
    confirmation_cooldown: ConfirmationCooldown,
}

impl FloatOutBoyInternalLedRuntime {
    fn start_confirmation(&mut self, timestamp: SystemInstant) {
        if self.confirmation_cooldown.can_trigger(timestamp) {
            self.confirmation_cooldown = ConfirmationCooldown::Active(timestamp);
            self.renderer
                .force_confirmation(timestamp.since_wrap().as_vesc_seconds().as_seconds());
        }
    }
}

#[derive(Debug, Default)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub(super) struct InternalLedRuntime {
    // Keep the DMA owner and config storage out of the lifecycle transitions.
    runtime: Option<RuntimeAllocation>,
    pending_config: Option<FloatOutBoyLedsConfig>,
    phase: LedPhase,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum LedPhase {
    #[default]
    Idle,
    PendingRefresh(Option<SystemInstant>),
    InFlightTick {
        status: DriverStatus,
        requests: TickRequests,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DriverStatus {
    Offline,
    Operational,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TickRequests {
    Unchanged(ConfirmationCooldown),
    Confirm(SystemInstant),
    Refresh(Option<SystemInstant>),
}

impl TickRequests {
    fn confirmation(self) -> Option<SystemInstant> {
        match self {
            Self::Unchanged(_) => None,
            Self::Confirm(timestamp) => Some(timestamp),
            Self::Refresh(pending) => pending,
        }
    }

    fn request_confirmation(&mut self, now: SystemInstant) {
        let cooldown = match self {
            Self::Unchanged(cooldown) => *cooldown,
            Self::Confirm(timestamp) => ConfirmationCooldown::Active(*timestamp),
            Self::Refresh(pending) => {
                queue_confirmation(pending, now);
                return;
            }
        };
        if cooldown.can_trigger(now) {
            *self = Self::Confirm(now);
        }
    }
}

fn queue_confirmation(pending: &mut Option<SystemInstant>, now: SystemInstant) {
    if pending.is_none_or(|timestamp| ConfirmationCooldown::Active(timestamp).can_trigger(now)) {
        *pending = Some(now);
    }
}

impl FloatOutBoyPackageState {
    pub(super) fn request_internal_led_refresh(&mut self) {
        match &mut self.internal_leds.phase {
            phase @ LedPhase::Idle => *phase = LedPhase::PendingRefresh(None),
            LedPhase::PendingRefresh(_) => {}
            LedPhase::InFlightTick { requests, .. } => {
                *requests = TickRequests::Refresh(requests.confirmation());
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn apply_pending_internal_led_refresh(&mut self) {
        let LedPhase::PendingRefresh(confirmation) = self.internal_leds.phase else {
            return;
        };
        if !self.destroy_internal_leds() {
            return;
        }
        self.internal_leds.phase = LedPhase::Idle;
        if let Some((hardware, config)) = self.effective_led_config() {
            self.refresh_internal_leds_from_config(hardware, config);
        }
        if let Some(timestamp) = confirmation {
            self.start_internal_led_confirmation(timestamp);
        }
    }

    pub(crate) fn start_internal_led_confirmation(&mut self, system_time_ticks: SystemInstant) {
        match &mut self.internal_leds.phase {
            LedPhase::Idle => {
                if let Some(runtime) = self.internal_leds.runtime.as_deref_mut() {
                    runtime.start_confirmation(system_time_ticks);
                }
            }
            LedPhase::PendingRefresh(pending) => {
                queue_confirmation(pending, system_time_ticks);
            }
            LedPhase::InFlightTick { requests, .. } => {
                requests.request_confirmation(system_time_ticks);
            }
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
        self.internal_leds.runtime = configure_runtime(hardware, config);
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
        system_time_ticks: SystemInstant,
    ) -> FloatOutBoyInternalLedTick {
        let mut runtime = self.internal_leds.runtime.take();
        let status = if runtime
            .as_deref()
            .is_some_and(|runtime| runtime.driver.is_operational())
        {
            DriverStatus::Operational
        } else {
            DriverStatus::Offline
        };
        let (refresh, cooldown) = match self.internal_leds.phase {
            LedPhase::PendingRefresh(pending) => {
                let confirmation = pending.filter(|&timestamp| {
                    !ConfirmationCooldown::Active(timestamp).can_trigger(system_time_ticks)
                });
                let cooldown =
                    confirmation.map_or(ConfirmationCooldown::Ready, ConfirmationCooldown::Active);
                (
                    LedRefresh::Replace {
                        configuration: self.effective_led_config(),
                        confirmation,
                    },
                    cooldown,
                )
            }
            LedPhase::Idle | LedPhase::InFlightTick { .. } => {
                let cooldown =
                    runtime
                        .as_deref_mut()
                        .map_or(ConfirmationCooldown::Ready, |runtime| {
                            runtime.confirmation_cooldown.expire(system_time_ticks);
                            runtime.confirmation_cooldown
                        });
                (LedRefresh::Unchanged, cooldown)
            }
        };
        self.internal_leds.phase = LedPhase::InFlightTick {
            status,
            requests: TickRequests::Unchanged(cooldown),
        };
        let (motor_saturation, battery_saturation) = self.current_saturations();
        FloatOutBoyInternalLedTick {
            runtime,
            refresh,
            ride_state: self.all_data_payloads.ride_state(),
            footpad: self.all_data_payloads.footpad().state(),
            pitch: self.all_data_payloads.pitch(),
            duty_cycle: self.all_data_payloads.duty_cycle().ratio().as_ratio(),
            motor_saturation,
            battery_saturation,
            #[cfg(test)]
            drop_probe: None,
        }
    }

    pub(crate) fn finish_internal_led_tick(&mut self, mut tick: FloatOutBoyInternalLedTick) {
        self.internal_leds.runtime = tick.runtime.take();
        if let Some(config) = self.internal_leds.pending_config.take()
            && let Some(runtime) = self.internal_leds.runtime.as_deref_mut()
        {
            runtime.config = config;
        }
        let LedPhase::InFlightTick { requests, .. } = self.internal_leds.phase else {
            return;
        };
        self.internal_leds.phase = LedPhase::Idle;
        if let LedRefresh::Retry(confirmation) = tick.refresh {
            self.internal_leds.phase =
                LedPhase::PendingRefresh(requests.confirmation().or(confirmation));
            return;
        }
        match requests {
            TickRequests::Unchanged(_) => {}
            TickRequests::Confirm(timestamp) => self.start_internal_led_confirmation(timestamp),
            TickRequests::Refresh(pending) => {
                self.internal_leds.phase = LedPhase::PendingRefresh(pending);
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn update_internal_led_config(&mut self, config: &FloatOutBoyLedsConfig) {
        if let LedPhase::InFlightTick { .. } = self.internal_leds.phase {
            self.internal_leds.pending_config = Some(*config);
        } else if let Some(runtime) = self.internal_leds.runtime.as_deref_mut() {
            runtime.config = *config;
        }
    }

    pub(crate) fn destroy_internal_leds(&mut self) -> bool {
        self.try_close_internal_leds(FloatOutBoyInternalLedDriver::close)
    }

    #[cfg(test)]
    pub(crate) fn destroy_internal_leds_with(
        &mut self,
        teardown: impl FnOnce(crate::leds::FloatOutBoyLedPin) -> bool,
    ) -> bool {
        self.try_close_internal_leds(|driver| driver.destroy(teardown))
    }

    fn try_close_internal_leds(
        &mut self,
        close: impl FnOnce(&mut FloatOutBoyInternalLedDriver) -> bool,
    ) -> bool {
        let destroyed = self
            .internal_leds
            .runtime
            .as_deref_mut()
            .is_none_or(|runtime| close(&mut runtime.driver));
        if destroyed {
            self.internal_leds.runtime = None;
        }
        destroyed
    }

    pub(crate) fn internal_leds_operational(&self) -> bool {
        match self.internal_leds.phase {
            LedPhase::InFlightTick { status, .. } => status == DriverStatus::Operational,
            LedPhase::Idle | LedPhase::PendingRefresh(_) => self
                .internal_leds
                .runtime
                .as_deref()
                .is_some_and(|runtime| runtime.driver.is_operational()),
        }
    }

    #[cfg(test)]
    pub(super) fn internal_led_refresh_pending_for_test(&self) -> bool {
        matches!(
            self.internal_leds.phase,
            LedPhase::PendingRefresh(_)
                | LedPhase::InFlightTick {
                    requests: TickRequests::Refresh(_),
                    ..
                }
        )
    }

    #[cfg(test)]
    fn pending_internal_led_confirmation_for_test(&self) -> Option<SystemInstant> {
        match self.internal_leds.phase {
            LedPhase::Idle => None,
            LedPhase::PendingRefresh(pending) => pending,
            LedPhase::InFlightTick { requests, .. } => requests.confirmation(),
        }
    }

    #[cfg(test)]
    pub(super) fn has_internal_led_runtime_for_test(&self) -> bool {
        self.internal_leds.runtime.is_some()
    }

    #[cfg(test)]
    fn internal_led_config_for_test(&self) -> Option<FloatOutBoyLedsConfig> {
        self.internal_leds
            .runtime
            .as_deref()
            .map(|runtime| runtime.config)
    }

    #[cfg(test)]
    pub(crate) fn internal_led_renderer_for_test(&self) -> Option<FloatOutBoyLedRenderer> {
        self.internal_leds
            .runtime
            .as_deref()
            .map(|runtime| runtime.renderer)
    }

    #[cfg(test)]
    pub(crate) fn internal_led_confirmation_start_for_test(&self) -> Option<f32> {
        self.internal_leds
            .runtime
            .as_deref()
            .map(|runtime| runtime.renderer.confirmation_start)
            .or_else(|| {
                self.pending_internal_led_confirmation_for_test()
                    .map(|timestamp| timestamp.since_wrap().as_vesc_seconds().as_seconds())
            })
    }
}

#[cfg(test)]
mod tests;

pub(crate) struct FloatOutBoyInternalLedTick {
    runtime: Option<RuntimeAllocation>,
    refresh: LedRefresh,
    ride_state: crate::protocol::FloatOutBoyRideState,
    footpad: crate::protocol::FloatOutBoyFootpadState,
    pitch: vescpkg_rs::Angle,
    duty_cycle: f32,
    motor_saturation: f32,
    battery_saturation: f32,
    #[cfg(test)]
    drop_probe: Option<std::rc::Rc<core::cell::Cell<bool>>>,
}

impl FloatOutBoyInternalLedTick {
    #[cfg(test)]
    pub(crate) fn retain_dma_owner(self) {
        let _retained = core::mem::ManuallyDrop::new(self);
    }

    #[cfg(test)]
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
            |runtime| runtime.driver.close(),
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
        if let LedRefresh::Replace {
            configuration,
            confirmation,
        } = self.refresh
        {
            if self.runtime.as_deref_mut().is_none_or(teardown) {
                self.refresh = LedRefresh::Unchanged;
                self.runtime = None;
                if let Some((hardware, config)) = configuration {
                    self.runtime = configure_runtime(hardware, config);
                }
                if let Some(runtime) = self.runtime.as_deref_mut()
                    && let Some(timestamp) = confirmation
                {
                    runtime.start_confirmation(timestamp);
                }
            } else {
                self.refresh = LedRefresh::Retry(confirmation);
            }
        }

        if let Some(runtime) = self.runtime.as_deref_mut() {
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
                motor_current_saturation: self.motor_saturation,
                battery_current_saturation: self.battery_saturation,
                moving: telemetry
                    .electrical_speed()
                    .rpm()
                    .as_revolutions_per_minute()
                    .abs()
                    > 10.0,
            };
            if runtime
                .renderer
                .update_ref(&runtime.config, &frame, current_time)
                && runtime.driver.render(&runtime.renderer)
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
    if !runtime.driver.open() {
        return None;
    }
    Some(runtime)
}
