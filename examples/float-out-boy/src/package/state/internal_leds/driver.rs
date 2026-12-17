use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedRenderer,
    FloatOutBoyLedStripConfig, FloatOutBoyLedStripFrame,
};
#[cfg(not(target_arch = "arm"))]
use crate::leds::{FloatOutBoyLedPin, FloatOutBoyLedPinConfig};
#[cfg(target_arch = "arm")]
use vescpkg_rs::stm32::ws2812::Ws2812Strip;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FloatOutBoyLedStripRole {
    Status,
    Front,
    Rear,
}

fn for_each_ordered_strip(
    hardware: FloatOutBoyHardwareLedsConfig,
    mut visit: impl FnMut(FloatOutBoyLedStripRole, FloatOutBoyLedStripConfig) -> bool,
) -> bool {
    use crate::leds::FloatOutBoyLedStripOrder::{First, Second, Third};

    for order in [First, Second, Third] {
        for (role, strip) in [
            (FloatOutBoyLedStripRole::Status, hardware.status),
            (FloatOutBoyLedStripRole::Front, hardware.front),
            (FloatOutBoyLedStripRole::Rear, hardware.rear),
        ] {
            if strip.order == order && strip.count > 0 {
                if !visit(role, strip) {
                    return false;
                }
                break;
            }
        }
    }
    true
}

const MAX_STRIP_PIXELS: usize = 30;
const MAX_PULSES: usize = MAX_STRIP_PIXELS * 3 * 32 + 1;

#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub(super) struct FloatOutBoyInternalLedDriver {
    hardware: FloatOutBoyHardwareLedsConfig,
    #[cfg(target_arch = "arm")]
    strip: Option<Ws2812Strip<MAX_PULSES>>,
    #[cfg(not(target_arch = "arm"))]
    buffer: vescpkg_rs::stm32::ws2812::Ws2812DmaBuffer<MAX_PULSES>,
}

impl FloatOutBoyInternalLedDriver {
    pub(super) const fn new(hardware: FloatOutBoyHardwareLedsConfig) -> Self {
        Self {
            hardware,
            #[cfg(target_arch = "arm")]
            strip: None,
            #[cfg(not(target_arch = "arm"))]
            buffer: vescpkg_rs::stm32::ws2812::Ws2812DmaBuffer::new(),
        }
    }

    fn required_pulse_count(&self) -> Option<usize> {
        if !self.hardware.mode.uses_internal_leds() {
            return None;
        }
        let mut bits = 0_usize;
        let valid = for_each_ordered_strip(self.hardware, |_, strip| {
            if usize::from(strip.count) > MAX_STRIP_PIXELS {
                return false;
            }
            let Some(strip_bits) =
                usize::from(strip.count).checked_mul(bits_per_pixel(strip.color_order))
            else {
                return false;
            };
            let Some(total_bits) = bits.checked_add(strip_bits) else {
                return false;
            };
            bits = total_bits;
            true
        });
        if !valid {
            return None;
        }
        (bits > 0).then(|| bits.saturating_add(1))
    }
}

#[cfg(target_arch = "arm")]
impl FloatOutBoyInternalLedDriver {
    pub(super) fn open(&mut self) -> bool {
        let Some(pin) = self.hardware.pin.ws2812_pin() else {
            return false;
        };
        let Some(count) = self.required_pulse_count() else {
            return false;
        };
        let Ok(strip) = Ws2812Strip::try_open(pin, self.hardware.pin_config.into(), count) else {
            return false;
        };
        self.strip = Some(strip);
        true
    }

    pub(super) fn is_operational(&self) -> bool {
        self.strip.as_ref().is_some_and(Ws2812Strip::is_operational)
    }

    pub(super) fn render(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        let hardware = self.hardware;
        self.strip.as_mut().is_some_and(|strip| {
            strip
                .paint(|pulses| encode(hardware, renderer, pulses))
                .is_ok()
        })
    }

    pub(super) fn close(&mut self) -> bool {
        if let Some(strip) = self.strip.take()
            && let Err(retained) = strip.close()
        {
            self.strip = Some(retained);
            return false;
        }
        true
    }
}

#[cfg(not(target_arch = "arm"))]
impl FloatOutBoyInternalLedDriver {
    pub(super) fn setup(
        &mut self,
        setup: impl FnOnce(FloatOutBoyLedPin, FloatOutBoyLedPinConfig, &mut [u16]) -> bool,
        rollback: impl FnOnce(FloatOutBoyLedPin),
    ) -> bool {
        let Some(pulse_count) = self.required_pulse_count() else {
            return false;
        };
        let hardware = self.hardware;
        self.buffer.setup(
            pulse_count,
            |pulses| setup(hardware.pin, hardware.pin_config, pulses),
            || rollback(hardware.pin),
        )
    }

    pub(super) const fn is_operational(&self) -> bool {
        self.buffer.is_operational()
    }

    pub(super) fn paint(
        &mut self,
        renderer: &FloatOutBoyLedRenderer,
        quiesce: impl FnOnce(FloatOutBoyLedPin) -> bool,
        restart: impl FnOnce(FloatOutBoyLedPin, &[u16]) -> bool,
    ) -> bool {
        let hardware = self.hardware;
        self.buffer.update(
            |pulses| encode(hardware, renderer, pulses),
            || quiesce(hardware.pin),
            |pulses| restart(hardware.pin, pulses),
        )
    }

    pub(super) fn destroy(&mut self, teardown: impl FnOnce(FloatOutBoyLedPin) -> bool) -> bool {
        self.buffer.teardown(|| teardown(self.hardware.pin))
    }

    #[cfg(test)]
    fn pulses(&self) -> &[u16] {
        self.buffer.pulses_for_test()
    }
}

fn encode(
    hardware: FloatOutBoyHardwareLedsConfig,
    renderer: &FloatOutBoyLedRenderer,
    pulses: &mut [u16],
) -> bool {
    let mut pulse_index = 0;
    for_each_ordered_strip(hardware, |role, strip| {
        let frame = frame_for(renderer, role);
        for pixel_index in 0..usize::from(strip.count) {
            let Some(pixel) = frame.physical_pixel(pixel_index) else {
                return false;
            };
            let (channels, channel_count) = pixel.physical_channels(strip.color_order);
            for channel in channels.into_iter().take(channel_count) {
                for pulse in vescpkg_rs::stm32::ws2812::encode_byte(channel) {
                    let Some(slot) = pulses.get_mut(pulse_index) else {
                        return false;
                    };
                    *slot = pulse;
                    pulse_index = pulse_index.saturating_add(1);
                }
            }
        }
        true
    }) && pulse_index == pulses.len()
}

fn frame_for(
    renderer: &FloatOutBoyLedRenderer,
    role: FloatOutBoyLedStripRole,
) -> &FloatOutBoyLedStripFrame {
    match role {
        FloatOutBoyLedStripRole::Status => &renderer.status,
        FloatOutBoyLedStripRole::Front => &renderer.front,
        FloatOutBoyLedStripRole::Rear => &renderer.rear,
    }
}

const fn bits_per_pixel(order: FloatOutBoyLedColorOrder) -> usize {
    match order {
        FloatOutBoyLedColorOrder::Grb | FloatOutBoyLedColorOrder::Rgb => 24,
        FloatOutBoyLedColorOrder::Grbw | FloatOutBoyLedColorOrder::Wrgb => 32,
    }
}

#[cfg(test)]
mod tests;
