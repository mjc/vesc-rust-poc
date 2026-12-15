#![forbid(unsafe_code)]

use vescpkg_rs::Ratio;
use vescpkg_rs::stm32::ws2812::{OutputDrive, OutputPin, Ws2812Strip, encode_byte};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum FootpadState {
    #[default]
    None = 0,
    Left = 1,
    Right = 2,
    Both = 3,
}

impl FootpadState {
    pub(crate) fn from_adc(adc: [vescpkg_rs::Voltage; 2]) -> Self {
        let left = adc[0] > vescpkg_rs::Voltage::from_volts(2.0);
        let right = adc[1] > vescpkg_rs::Voltage::from_volts(2.0);
        match (left, right) {
            (false, false) => Self::None,
            (true, false) => Self::Left,
            (false, true) => Self::Right,
            (true, true) => Self::Both,
        }
    }

    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Left => 1,
            Self::Right => 2,
            Self::Both => 3,
        }
    }
}

pub(crate) const LED_COUNT: usize = 10;
pub(crate) const STATUS_BRIGHTNESS_PERCENT: u8 = 20;
const DATA_PULSES: usize = LED_COUNT.saturating_mul(24);
const MAX_PULSES: usize = DATA_PULSES.saturating_add(1);

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LedActivity {
    Disarmed {
        footpads: FootpadState,
    },
    ArmedIdle {
        footpads: FootpadState,
    },
    Driving {
        ride_mode: bool,
        warning: bool,
        footpads: FootpadState,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct StatusLedSnapshot {
    pub(crate) activity: LedActivity,
    pub(crate) fault: bool,
    pub(crate) battery_fraction: Ratio,
}

const OFF: [u8; 3] = [0, 0, 0];
const FOOTPAD_COLOR: [u8; 3] = [0, 192, 255];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct FootpadFade {
    left: f32,
    right: f32,
    last_update: Option<vescpkg_rs::SystemInstant>,
}

impl FootpadFade {
    fn update(&mut self, activity: LedActivity, fault: bool, now: vescpkg_rs::SystemInstant) {
        if fault {
            self.left = 0.0;
            self.right = 0.0;
            self.last_update = Some(now);
            return;
        }
        let dt = self
            .last_update
            .and_then(|previous| now.checked_duration_since(previous))
            .map_or(0.0, |duration| duration.as_vesc_seconds().as_seconds());
        self.last_update = Some(now);
        let targets = footpad_targets(activity);
        self.left = rate_limit(self.left, if targets.0 { 1.0 } else { 0.0 }, dt);
        self.right = rate_limit(self.right, if targets.1 { 1.0 } else { 0.0 }, dt);
    }
}

fn footpad_targets(activity: LedActivity) -> (bool, bool) {
    let state = match activity {
        LedActivity::Disarmed { footpads } | LedActivity::ArmedIdle { footpads } => footpads,
        LedActivity::Driving {
            ride_mode: true,
            footpads,
            warning: false,
        } if matches!(footpads, FootpadState::Left | FootpadState::Right) => footpads,
        LedActivity::Driving { .. } => FootpadState::None,
    };
    (
        state.bits() & FootpadState::Left.bits() != 0,
        state.bits() & FootpadState::Right.bits() != 0,
    )
}

fn rate_limit(current: f32, target: f32, elapsed_seconds: f32) -> f32 {
    let max_change = (elapsed_seconds * 10.0).max(0.0);
    if target > current {
        (current + max_change).min(target)
    } else {
        (current - max_change).max(target)
    }
}

#[cfg(test)]
pub(crate) fn encode_status_bar(snapshot: StatusLedSnapshot, out: &mut [[u8; 3]; LED_COUNT]) {
    let (left, right) = if snapshot.fault {
        (false, false)
    } else {
        footpad_targets(snapshot.activity)
    };
    let levels = (if left { 1.0 } else { 0.0 }, if right { 1.0 } else { 0.0 });
    encode_status_bar_with_levels(snapshot, levels, out);
}

fn encode_status_bar_with_levels(
    snapshot: StatusLedSnapshot,
    sensor_levels: (f32, f32),
    out: &mut [[u8; 3]; LED_COUNT],
) {
    out.fill(OFF);
    if snapshot.fault {
        out.fill([255, 0, 0]);
        return;
    }
    match snapshot.activity {
        LedActivity::Disarmed { .. } => {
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
    let overlay_allowed = matches!(
        snapshot.activity,
        LedActivity::Disarmed { .. }
            | LedActivity::ArmedIdle { .. }
            | LedActivity::Driving { warning: false, .. }
    );
    if !snapshot.fault && overlay_allowed && (sensor_levels.0 > 0.0 || sensor_levels.1 > 0.0) {
        let blend = sensor_levels.0.max(sensor_levels.1);
        for (index, pixel) in out.iter_mut().enumerate() {
            let (level, inner) = if index < LED_COUNT / 2 {
                (sensor_levels.0, index == LED_COUNT / 2 - 1)
            } else {
                (sensor_levels.1, index == LED_COUNT / 2)
            };
            let brightness = f32::from(STATUS_BRIGHTNESS_PERCENT) / 100.0
                * level
                * if inner { 0.6 } else { 1.0 };
            let overlay = scale_color(FOOTPAD_COLOR, brightness);
            *pixel = blend_color(*pixel, overlay, blend);
        }
    }
}

fn scale_color(color: [u8; 3], brightness: f32) -> [u8; 3] {
    color.map(|channel| {
        let scaled = f32::from(channel) * brightness + 0.5;
        vesc_protocol::buffer::saturating_trunc_f32_to_u8(scaled)
    })
}

fn blend_color(base: [u8; 3], overlay: [u8; 3], blend: f32) -> [u8; 3] {
    let [base_red, base_green, base_blue] = base;
    let [overlay_red, overlay_green, overlay_blue] = overlay;
    [
        blend_channel(base_red, overlay_red, blend),
        blend_channel(base_green, overlay_green, blend),
        blend_channel(base_blue, overlay_blue, blend),
    ]
}

fn blend_channel(base: u8, overlay: u8, blend: f32) -> u8 {
    let base = f32::from(base);
    let overlay = f32::from(overlay);
    vesc_protocol::buffer::saturating_trunc_f32_to_u8(overlay * blend + base * (1.0 - blend))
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
    footpad_fade: FootpadFade,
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
            footpad_fade: FootpadFade {
                left: 0.0,
                right: 0.0,
                last_update: None,
            },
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

    pub(crate) fn paint(
        &mut self,
        snapshot: StatusLedSnapshot,
        now: vescpkg_rs::SystemInstant,
    ) -> bool {
        self.footpad_fade
            .update(snapshot.activity, snapshot.fault, now);
        let StripState::Open(strip) = &mut self.strip else {
            return false;
        };
        strip
            .paint(|pulses| encode_pulses_with_levels(snapshot, self.footpad_fade.levels(), pulses))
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

impl FootpadFade {
    const fn levels(self) -> (f32, f32) {
        (self.left, self.right)
    }
}

#[cfg(test)]
fn encode_pulses(snapshot: StatusLedSnapshot, pulses: &mut [u16]) -> bool {
    let (left, right) = if snapshot.fault {
        (false, false)
    } else {
        footpad_targets(snapshot.activity)
    };
    let levels = (if left { 1.0 } else { 0.0 }, if right { 1.0 } else { 0.0 });
    encode_pulses_with_levels(snapshot, levels, pulses)
}

fn encode_pulses_with_levels(
    snapshot: StatusLedSnapshot,
    levels: (f32, f32),
    pulses: &mut [u16],
) -> bool {
    if pulses.len() != DATA_PULSES {
        return false;
    }
    let mut pixels = [[0; 3]; LED_COUNT];
    encode_status_bar_with_levels(snapshot, levels, &mut pixels);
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
