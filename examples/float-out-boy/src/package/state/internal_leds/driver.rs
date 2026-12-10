use crate::leds::{
    FloatOutBoyHardwareLedsConfig, FloatOutBoyLedColorOrder, FloatOutBoyLedRenderer,
    FloatOutBoyLedStripConfig, FloatOutBoyLedStripFrame,
};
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
pub(super) struct FloatOutBoyInternalLedDriver {
    hardware: FloatOutBoyHardwareLedsConfig,
    strip: Option<Ws2812Strip<MAX_PULSES>>,
}

impl FloatOutBoyInternalLedDriver {
    pub(super) fn try_open(hardware: FloatOutBoyHardwareLedsConfig) -> Option<Self> {
        let pulse_count = required_pulse_count(hardware)?;
        let pin = hardware.pin.ws2812_pin()?;
        let strip = Ws2812Strip::try_open(pin, hardware.pin_config.into(), pulse_count).ok()?;
        Some(Self {
            hardware,
            strip: Some(strip),
        })
    }

    pub(super) const fn is_operational(&self) -> bool {
        match &self.strip {
            Some(strip) => strip.is_operational(),
            None => false,
        }
    }

    pub(super) fn paint(&mut self, renderer: &FloatOutBoyLedRenderer) -> bool {
        let hardware = self.hardware;
        self.strip.as_mut().is_some_and(|strip| {
            strip
                .paint(|pulses| encode(hardware, renderer, pulses))
                .is_ok()
        })
    }

    pub(super) fn destroy(&mut self) -> bool {
        let Some(strip) = self.strip.take() else {
            return true;
        };
        match strip.close() {
            Ok(()) => true,
            Err(strip) => {
                self.strip = Some(strip);
                false
            }
        }
    }

    #[cfg(test)]
    fn pulses(&self) -> &[u16] {
        self.strip
            .as_ref()
            .map_or(&[], Ws2812Strip::pulses_for_test)
    }
}

fn required_pulse_count(hardware: FloatOutBoyHardwareLedsConfig) -> Option<usize> {
    if !hardware.mode.uses_internal_leds() {
        return None;
    }
    let mut bits = 0_usize;
    let valid = for_each_ordered_strip(hardware, |_, strip| {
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

fn encode(
    hardware: FloatOutBoyHardwareLedsConfig,
    renderer: &FloatOutBoyLedRenderer,
    pulses: &mut [u16],
) -> bool {
    let mut pulse_index = 0_usize;
    for_each_ordered_strip(hardware, |role, strip| {
        let frame = frame_for(renderer, role);
        for pixel_index in 0..usize::from(strip.count) {
            let Some(pixel) = frame.physical_pixel(pixel_index) else {
                return false;
            };
            let (channels, channel_count) = pixel.physical_channels(strip.color_order);
            for channel in channels.into_iter().take(channel_count) {
                let next_index = pulse_index.saturating_add(8);
                let Some(dst) = pulses.get_mut(pulse_index..next_index) else {
                    return false;
                };
                dst.copy_from_slice(&vescpkg_rs::stm32::ws2812::encode_byte(channel));
                pulse_index = next_index;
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
