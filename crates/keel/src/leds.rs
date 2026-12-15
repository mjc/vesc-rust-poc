#![forbid(unsafe_code)]

use vescpkg_rs::Ratio;
use vescpkg_rs::stm32::ws2812::{OutputDrive, OutputPin, Ws2812Strip, encode_byte};

pub(crate) const LED_COUNT: usize = 10;
const DATA_PULSES: usize = LED_COUNT.saturating_mul(24);
const MAX_PULSES: usize = DATA_PULSES.saturating_add(1);

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LedActivity {
    Disarmed,
    ArmedIdle {
        pad_left: bool,
        pad_right: bool,
    },
    Driving {
        ride_mode: bool,
        warning: bool,
        pad_left: bool,
        pad_right: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct StatusLedSnapshot {
    pub(crate) activity: LedActivity,
    pub(crate) fault: bool,
    pub(crate) battery_fraction: Ratio,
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
                let [r, g, b] = soc_color;
                *pixel = [r / 4, g / 4, b / 4];
            }
        }
        LedActivity::ArmedIdle { .. } => {
            let (lit, soc_color) = battery_soc_pixels(snapshot.battery_fraction);
            let half = LED_COUNT / 2;
            for (index, pixel) in out.iter_mut().enumerate() {
                if index >= half.saturating_sub(lit / 2)
                    && index < half.saturating_add(lit.div_ceil(2))
                {
                    *pixel = soc_color;
                }
            }
        }
        LedActivity::Driving { warning: true, .. } => out.fill([255, 72, 0]),
        LedActivity::Driving {
            warning: false,
            ride_mode,
            ..
        } => {
            // Low-current mint indicator; ride mode slightly shifts the hue.
            out.fill(if ride_mode {
                [42, 89, 65]
            } else {
                [48, 80, 64]
            });
        }
    }
    let active_pads = match snapshot.activity {
        LedActivity::ArmedIdle {
            pad_left,
            pad_right,
        }
        | LedActivity::Driving {
            ride_mode: true,
            warning: false,
            pad_left,
            pad_right,
        } => Some((pad_left, pad_right)),
        LedActivity::Disarmed | LedActivity::Driving { .. } => None,
    };
    if let Some((pad_left, pad_right)) = active_pads {
        paint_pad_zones(out, pad_left, pad_right);
    }
}

fn paint_pad_zones(out: &mut [[u8; 3]; LED_COUNT], pad_left: bool, pad_right: bool) {
    for (index, pixel) in out.iter_mut().enumerate() {
        let active = if index < LED_COUNT / 2 {
            pad_left
        } else {
            pad_right
        };
        if active {
            *pixel = [0, 192, 255];
        }
    }
}

fn battery_soc_pixels(battery_fraction: Ratio) -> (usize, [u8; 3]) {
    let fraction = battery_fraction.as_ratio();
    let lit = if battery_fraction.is_zero() {
        0
    } else {
        let scaled = fraction * f32::from(u8::try_from(LED_COUNT).unwrap_or(u8::MAX));
        usize::try_from(vesc_protocol::buffer::saturating_trunc_f32_to_u32(scaled))
            .unwrap_or(LED_COUNT)
            .saturating_add(1)
            .min(LED_COUNT)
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
mod tests;
