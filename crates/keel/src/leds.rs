#![forbid(unsafe_code)]

use vescpkg_rs::stm32::ws2812::{OutputDrive, OutputPin, Ws2812Strip, encode_byte};

pub(crate) const LED_COUNT: usize = 10;
const DATA_PULSES: usize = LED_COUNT * 24;
const MAX_PULSES: usize = DATA_PULSES + 1;

#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(
    clippy::struct_excessive_bools,
    reason = "independent LED status flags"
)]
pub(crate) struct StatusLedSnapshot {
    pub(crate) armed: bool,
    pub(crate) driving: bool,
    pub(crate) ride_mode: bool,
    pub(crate) warning: bool,
    pub(crate) fault: bool,
    pub(crate) pad_left: bool,
    pub(crate) pad_right: bool,
    pub(crate) battery_fraction: f32,
}

const OFF: [u8; 3] = [0, 0, 0];

pub(crate) fn encode_status_bar(snapshot: StatusLedSnapshot, out: &mut [[u8; 3]; LED_COUNT]) {
    out.fill(OFF);
    if snapshot.fault {
        out.fill([255, 0, 0]);
        return;
    }
    if snapshot.warning && snapshot.driving {
        out.fill([255, 72, 0]);
        return;
    }

    let fraction = if snapshot.battery_fraction.is_finite() {
        crate::clamp_f32(snapshot.battery_fraction, 0.0, 1.0)
    } else {
        0.0
    };
    let scaled = fraction * f32::from(u8::try_from(LED_COUNT).unwrap_or(u8::MAX));
    let lit = if scaled == 0.0 {
        0
    } else {
        (vesc_protocol::buffer::saturating_trunc_f32_to_u32(scaled) as usize + 1).min(LED_COUNT)
    };
    let soc_color = if fraction >= 0.5 {
        [0, 180, 0]
    } else if fraction >= 0.2 {
        [220, 150, 0]
    } else {
        [220, 0, 0]
    };

    if snapshot.armed && !snapshot.driving {
        let half = LED_COUNT / 2;
        for (index, pixel) in out.iter_mut().enumerate() {
            let engaged = if index < half {
                snapshot.pad_left
            } else {
                snapshot.pad_right
            };
            if engaged {
                *pixel = if index < half {
                    [0, 90, 255]
                } else {
                    [0, 220, 200]
                };
            } else if index >= half.saturating_sub(lit / 2) && index < half + lit.div_ceil(2) {
                *pixel = soc_color;
            }
        }
    } else if snapshot.driving {
        // Low-current mint indicator; ride mode slightly shifts the hue.
        let color = if snapshot.ride_mode {
            [42, 89, 65]
        } else {
            [48, 80, 64]
        };
        out.fill(color);
    } else {
        for pixel in out.iter_mut().take(lit) {
            *pixel = match soc_color {
                [r, g, b] => [r / 4, g / 4, b / 4],
            };
        }
    }
}

pub(crate) struct StatusLeds {
    strip: Option<Ws2812Strip<MAX_PULSES>>,
}

impl StatusLeds {
    pub(crate) const fn new() -> Self {
        Self { strip: None }
    }

    pub(crate) fn open(&mut self, fw: vescpkg_rs::Firmware, pin: OutputPin) -> bool {
        if self.strip.is_some() {
            return true;
        }
        match Ws2812Strip::try_open(pin, OutputDrive::PushPull, MAX_PULSES) {
            Ok(strip) => {
                let _ = fw;
                self.strip = Some(strip);
                true
            }
            Err(_) => false,
        }
    }

    pub(crate) fn paint(&mut self, snapshot: StatusLedSnapshot) -> bool {
        let Some(strip) = self.strip.as_mut() else {
            return false;
        };
        strip
            .paint(|pulses| encode_pulses(snapshot, pulses))
            .is_ok()
    }

    pub(crate) fn close(&mut self) {
        if let Some(strip) = self.strip.take()
            && let Err(strip) = strip.close()
        {
            self.strip = Some(strip);
        }
    }
}

fn encode_pulses(snapshot: StatusLedSnapshot, pulses: &mut [u16]) -> bool {
    if pulses.len() != DATA_PULSES {
        return false;
    }
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar(snapshot, &mut pixels);
    let mut offset = 0;
    for [red, green, blue] in pixels {
        // WS2812 uses GRB channel order, most significant bit first.
        for channel in [green, red, blue] {
            for pulse in encode_byte(channel) {
                let Some(slot) = pulses.get_mut(offset) else {
                    return false;
                };
                *slot = pulse;
                offset += 1;
            }
        }
    }
    offset == pulses.len()
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::stm32::ws2812::{ONE_PULSE, ZERO_PULSE};

    const fn snapshot() -> StatusLedSnapshot {
        StatusLedSnapshot {
            armed: false,
            driving: false,
            ride_mode: false,
            warning: false,
            fault: false,
            pad_left: false,
            pad_right: false,
            battery_fraction: 0.5,
        }
    }

    #[test]
    fn status_colors_cover_priority_and_modes() {
        let mut pixels = [[0; 3]; LED_COUNT];
        encode_status_bar(
            StatusLedSnapshot {
                fault: true,
                ..snapshot()
            },
            &mut pixels,
        );
        assert_eq!(pixels, [[255, 0, 0]; LED_COUNT]);

        encode_status_bar(
            StatusLedSnapshot {
                warning: true,
                driving: true,
                ..snapshot()
            },
            &mut pixels,
        );
        assert_eq!(pixels, [[255, 72, 0]; LED_COUNT]);

        encode_status_bar(
            StatusLedSnapshot {
                battery_fraction: 0.3,
                ..snapshot()
            },
            &mut pixels,
        );
        assert_eq!(pixels[0], [55, 37, 0]);
        assert_eq!(pixels[3], [55, 37, 0]);
        assert_eq!(pixels[4], OFF);

        encode_status_bar(
            StatusLedSnapshot {
                armed: true,
                pad_left: true,
                ..snapshot()
            },
            &mut pixels,
        );
        assert!(pixels[..5].iter().all(|pixel| *pixel == [0, 90, 255]));
        encode_status_bar(
            StatusLedSnapshot {
                armed: true,
                pad_right: true,
                ..snapshot()
            },
            &mut pixels,
        );
        assert!(pixels[5..].iter().all(|pixel| *pixel == [0, 220, 200]));
        encode_status_bar(
            StatusLedSnapshot {
                armed: true,
                pad_left: true,
                pad_right: true,
                ..snapshot()
            },
            &mut pixels,
        );
        assert_eq!(pixels[0], [0, 90, 255]);
        assert_eq!(pixels[9], [0, 220, 200]);

        encode_status_bar(
            StatusLedSnapshot {
                driving: true,
                ..snapshot()
            },
            &mut pixels,
        );
        assert!(
            pixels
                .iter()
                .all(|pixel| pixel[0] <= 89 && pixel[1] <= 89 && pixel[2] <= 89)
        );
        assert_eq!(pixels, [[48, 80, 64]; LED_COUNT]);
    }

    #[test]
    fn pulse_encoding_uses_expected_length_and_timings() {
        let mut pulses = [0; DATA_PULSES];
        let snapshot = StatusLedSnapshot {
            fault: true,
            ..snapshot()
        };
        assert!(encode_pulses(snapshot, &mut pulses));
        assert_eq!(pulses.len(), LED_COUNT * 24);
        assert_eq!(ZERO_PULSE, 31);
        assert_eq!(ONE_PULSE, 72);
        const { assert!(ONE_PULSE > ZERO_PULSE * 2) };
        assert_eq!(&pulses[..8], &encode_byte(0)); // first GRB channel is green
        assert_eq!(&pulses[8..16], &encode_byte(255));
    }

    #[test]
    fn starts_closed_and_paint_is_a_noop() {
        let mut leds = StatusLeds::new();
        assert!(leds.strip.is_none());
        assert!(!leds.paint(snapshot()));
        leds.close();
        assert!(leds.strip.is_none());
    }
}
