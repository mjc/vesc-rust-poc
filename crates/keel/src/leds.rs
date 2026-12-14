#![forbid(unsafe_code)]

use vescpkg_rs::stm32::ws2812::{OutputDrive, OutputPin, Ws2812Strip, encode_byte};

pub(crate) const LED_COUNT: usize = 10;
const DATA_PULSES: usize = LED_COUNT * 24;
const MAX_PULSES: usize = DATA_PULSES + 1;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LedActivity {
    Disarmed,
    ArmedIdle { pad_left: bool, pad_right: bool },
    Driving { ride_mode: bool, warning: bool },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct StatusLedSnapshot {
    pub(crate) activity: LedActivity,
    pub(crate) fault: bool,
    pub(crate) battery_fraction: f32,
}

const OFF: [u8; 3] = [0, 0, 0];

pub(crate) fn encode_status_bar(snapshot: StatusLedSnapshot, out: &mut [[u8; 3]; LED_COUNT]) {
    out.fill(OFF);
    if snapshot.fault {
        out.fill([255, 0, 0]);
        return;
    }
    match snapshot.activity {
        LedActivity::Disarmed => {
            let (lit, soc_color) = battery_soc_pixels(snapshot.battery_fraction);
            for pixel in out.iter_mut().take(lit) {
                *pixel = match soc_color {
                    [r, g, b] => [r / 4, g / 4, b / 4],
                };
            }
        }
        LedActivity::ArmedIdle {
            pad_left,
            pad_right,
        } => {
            let (lit, soc_color) = battery_soc_pixels(snapshot.battery_fraction);
            let half = LED_COUNT / 2;
            for (index, pixel) in out.iter_mut().enumerate() {
                let engaged = if index < half { pad_left } else { pad_right };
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
        }
        LedActivity::Driving { warning: true, .. } => out.fill([255, 72, 0]),
        LedActivity::Driving {
            warning: false,
            ride_mode,
        } => {
            // Low-current mint indicator; ride mode slightly shifts the hue.
            out.fill(if ride_mode {
                [42, 89, 65]
            } else {
                [48, 80, 64]
            });
        }
    }
}

fn battery_soc_pixels(battery_fraction: f32) -> (usize, [u8; 3]) {
    let fraction = if battery_fraction.is_finite() {
        crate::clamp_f32(battery_fraction, 0.0, 1.0)
    } else {
        0.0
    };
    let scaled = fraction * f32::from(u8::try_from(LED_COUNT).unwrap_or(u8::MAX));
    let lit = if scaled == 0.0 {
        0
    } else {
        (vesc_protocol::buffer::saturating_trunc_f32_to_u32(scaled) as usize + 1).min(LED_COUNT)
    };
    let color = if fraction >= 0.5 {
        [0, 180, 0]
    } else if fraction >= 0.2 {
        [220, 150, 0]
    } else {
        [220, 0, 0]
    };
    (lit, color)
}

pub(crate) struct StatusLeds {
    strip: StripState,
}

enum StripState {
    Closed,
    Open(Ws2812Strip<MAX_PULSES>),
    CloseFailed(Ws2812Strip<MAX_PULSES>),
}

impl StatusLeds {
    pub(crate) const fn new() -> Self {
        Self {
            strip: StripState::Closed,
        }
    }

    pub(crate) fn open(&mut self, fw: vescpkg_rs::Firmware, pin: OutputPin) -> bool {
        match &self.strip {
            StripState::Open(_) => return true,
            StripState::CloseFailed(_) => {
                let StripState::CloseFailed(strip) =
                    core::mem::replace(&mut self.strip, StripState::Closed)
                else {
                    return false;
                };
                match strip.close() {
                    Ok(()) => {}
                    Err(strip) => {
                        self.strip = StripState::CloseFailed(strip);
                        return false;
                    }
                }
            }
            StripState::Closed => {}
        }
        match Ws2812Strip::try_open(pin, OutputDrive::PushPull, MAX_PULSES) {
            Ok(strip) => {
                let _ = fw;
                self.strip = StripState::Open(strip);
                true
            }
            Err(_) => false,
        }
    }

    pub(crate) fn paint(&mut self, snapshot: StatusLedSnapshot) -> bool {
        let StripState::Open(strip) = &mut self.strip else {
            return false;
        };
        strip
            .paint(|pulses| encode_pulses(snapshot, pulses))
            .is_ok()
    }

    pub(crate) fn close(&mut self) {
        let state = core::mem::replace(&mut self.strip, StripState::Closed);
        match state {
            StripState::Closed => {}
            StripState::Open(strip) | StripState::CloseFailed(strip) => {
                self.strip = match strip.close() {
                    Ok(()) => StripState::Closed,
                    Err(strip) => StripState::CloseFailed(strip),
                };
            }
        }
    }
}

fn encode_pulses(snapshot: StatusLedSnapshot, pulses: &mut [u16]) -> bool {
    if pulses.len() != DATA_PULSES {
        return false;
    }
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar(snapshot, &mut pixels);
    // WS2812 uses GRB channel order, most significant bit first.
    let mut encoded = pixels
        .into_iter()
        .flat_map(|[red, green, blue]| [green, red, blue])
        .flat_map(encode_byte)
        .zip(pulses.iter_mut());
    for (pulse, slot) in &mut encoded {
        *slot = pulse;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use vescpkg_rs::stm32::ws2812::{ONE_PULSE, ZERO_PULSE};

    const fn snapshot() -> StatusLedSnapshot {
        StatusLedSnapshot {
            activity: LedActivity::Disarmed,
            fault: false,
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
                activity: LedActivity::Driving {
                    ride_mode: false,
                    warning: true,
                },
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
                activity: LedActivity::ArmedIdle {
                    pad_left: true,
                    pad_right: false,
                },
                ..snapshot()
            },
            &mut pixels,
        );
        assert!(pixels[..5].iter().all(|pixel| *pixel == [0, 90, 255]));
        encode_status_bar(
            StatusLedSnapshot {
                activity: LedActivity::ArmedIdle {
                    pad_left: false,
                    pad_right: true,
                },
                ..snapshot()
            },
            &mut pixels,
        );
        assert!(pixels[5..].iter().all(|pixel| *pixel == [0, 220, 200]));
        encode_status_bar(
            StatusLedSnapshot {
                activity: LedActivity::ArmedIdle {
                    pad_left: true,
                    pad_right: true,
                },
                ..snapshot()
            },
            &mut pixels,
        );
        assert_eq!(pixels[0], [0, 90, 255]);
        assert_eq!(pixels[9], [0, 220, 200]);

        encode_status_bar(
            StatusLedSnapshot {
                activity: LedActivity::Driving {
                    ride_mode: false,
                    warning: false,
                },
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
        let mut pulses = [0_u16; DATA_PULSES];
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

        let mut short_pulses = [0_u16; DATA_PULSES - 1];
        assert!(!encode_pulses(snapshot, &mut short_pulses));
        let mut oversized_pulses = [0_u16; MAX_PULSES];
        assert!(!encode_pulses(snapshot, &mut oversized_pulses));
    }

    #[test]
    fn starts_closed_and_paint_is_a_noop() {
        let mut leds = StatusLeds::new();
        assert!(matches!(leds.strip, StripState::Closed));
        assert!(!leds.paint(snapshot()));
        leds.close();
        assert!(matches!(leds.strip, StripState::Closed));
    }

    #[test]
    fn driving_ride_mode_keeps_its_existing_color() {
        let mut pixels = [[0; 3]; LED_COUNT];
        encode_status_bar(
            StatusLedSnapshot {
                activity: LedActivity::Driving {
                    ride_mode: true,
                    warning: false,
                },
                ..snapshot()
            },
            &mut pixels,
        );
        assert_eq!(pixels, [[42, 89, 65]; LED_COUNT]);
    }
}
