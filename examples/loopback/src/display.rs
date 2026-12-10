//! Usage-shaped GPIO wiring for a small display-style bus.
//!
//! The framebuffer and line rasterizer follow VESC's official
//! [`c_libs/examples/ssd1306`](https://github.com/vedderb/vesc_pkg/blob/ddf1e162d5b7d01d848263af317cc7f8f14c0d14/c_libs/examples/ssd1306/code.c)
//! example; the leased GPIO bus demonstrates the safe package-side ownership shape.

use vescpkg_rs::{
    DigitalGpioLease, DigitalOutputLevel, DigitalPin, Gpio, GpioError, GpioMode, Output,
};

/// Width of the SSD1306-compatible framebuffer used by the official example.
pub const SSD1306_WIDTH: usize = 128;
/// Height of the SSD1306-compatible framebuffer used by the official example.
pub const SSD1306_HEIGHT: usize = 64;
/// Serialized framebuffer size, including the one-byte command prefix used by VESC.
pub const SSD1306_FRAME_BYTES: usize = 1 + (SSD1306_WIDTH * SSD1306_HEIGHT / 8);

/// A bounded, allocation-free SSD1306 framebuffer.
///
/// The layout matches the official VESC SSD1306 example: byte zero is the
/// command prefix and the remaining bytes are page-organized display data.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ssd1306Frame {
    bytes: [u8; SSD1306_FRAME_BYTES],
}

impl Default for Ssd1306Frame {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd1306Frame {
    /// Construct an empty framebuffer with the VESC command prefix initialized.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bytes: [0; SSD1306_FRAME_BYTES],
        }
    }

    /// Clear all pixels while retaining the command prefix byte.
    pub fn clear(&mut self) {
        self.bytes[1..].fill(0);
    }

    /// Return the serialized frame suitable for a transport callback.
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; SSD1306_FRAME_BYTES] {
        &self.bytes
    }

    /// Set one pixel when it lies within the 128×64 display bounds.
    pub fn set_pixel(&mut self, x: i16, y: i16) {
        let (Ok(x), Ok(y)) = (usize::try_from(x), usize::try_from(y)) else {
            return;
        };
        if x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT {
            return;
        }
        let byte = 1_usize
            .saturating_add(x)
            .saturating_add((y / 8).saturating_mul(SSD1306_WIDTH));
        let Ok(shift) = u32::try_from(y % 8) else {
            return;
        };
        let Some(mask) = 1_u8.checked_shl(shift) else {
            return;
        };
        if let Some(slot) = self.bytes.get_mut(byte) {
            *slot |= mask;
        }
    }

    /// Draw a clipped line using the same integer algorithm as the official example.
    pub fn draw_line(&mut self, start: (i16, i16), end: (i16, i16)) {
        let (mut x0, mut y0) = (i32::from(start.0), i32::from(start.1));
        let (x1, y1) = (i32::from(end.0), i32::from(end.1));
        let dx = x1.saturating_sub(x0).saturating_abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let dy = y1.saturating_sub(y0).saturating_abs().saturating_neg();
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut error = dx.saturating_add(dy);

        loop {
            if let (Ok(x), Ok(y)) = (i16::try_from(x0), i16::try_from(y0)) {
                self.set_pixel(x, y);
            }
            if x0 == x1 && y0 == y1 {
                break;
            }
            let doubled = error.saturating_mul(2);
            if doubled >= dy {
                if x0 == x1 {
                    break;
                }
                error = error.saturating_add(dy);
                x0 = x0.saturating_add(sx);
            }
            if doubled <= dx {
                if y0 == y1 {
                    break;
                }
                error = error.saturating_add(dx);
                y0 = y0.saturating_add(sy);
            }
        }
    }
}

/// A two-wire, exclusive display bus backed by package GPIO leases.
pub struct DisplayBus<'a> {
    data: DigitalGpioLease<'a, Output>,
    clock: DigitalGpioLease<'a, Output>,
}

/// Acquire the two package-owned pins used by the display probe.
///
/// The example deliberately uses named VESC pins rather than raw enum values;
/// a product package should choose pins that match its board wiring.
///
/// # Errors
///
/// Returns the firmware GPIO error when either pin cannot be acquired or
/// configured.
pub fn open_display_bus(gpio: &Gpio) -> Result<DisplayBus<'_>, GpioError> {
    let data = gpio
        .acquire_digital(DigitalPin::HW_1)?
        .into_output(GpioMode::OpenDrainPullUp)?;
    let clock = gpio
        .acquire_digital(DigitalPin::HW_2)?
        .into_output(GpioMode::OpenDrainPullUp)?;
    Ok(DisplayBus { data, clock })
}

impl DisplayBus<'_> {
    /// Release the bus lines to their idle-high state.
    ///
    /// # Errors
    ///
    /// Returns the firmware GPIO error when either level cannot be written.
    pub fn idle(&mut self) -> Result<(), GpioError> {
        self.data.write(DigitalOutputLevel::High)?;
        self.clock.write(DigitalOutputLevel::High)
    }

    /// Emit one clock pulse for a display command byte.
    ///
    /// # Errors
    ///
    /// Returns the firmware GPIO error when either clock level cannot be written.
    pub fn pulse_clock(&mut self) -> Result<(), GpioError> {
        self.clock.write(DigitalOutputLevel::Low)?;
        self.clock.write(DigitalOutputLevel::High)
    }
}

#[cfg(all(test, feature = "test-support"))]
mod tests {
    use super::{SSD1306_FRAME_BYTES, Ssd1306Frame, open_display_bus};

    #[test]
    fn ssd1306_frame_matches_official_page_layout() {
        let mut frame = Ssd1306Frame::new();
        frame.set_pixel(0, 0);
        frame.set_pixel(127, 63);

        assert_eq!(frame.as_bytes()[0], 0);
        assert_eq!(frame.as_bytes()[1], 1);
        assert_eq!(frame.as_bytes()[1 + 127 + 7 * 128], 0x80);
        assert_eq!(frame.as_bytes().len(), SSD1306_FRAME_BYTES);
    }

    #[test]
    fn ssd1306_frame_clips_and_draws_lines_without_allocation() {
        let mut frame = Ssd1306Frame::new();
        frame.draw_line((-2, 0), (2, 0));

        assert_eq!(frame.as_bytes()[1], 1);
        assert_eq!(frame.as_bytes()[3], 1);
        frame.clear();
        assert!(frame.as_bytes()[1..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn display_bus_uses_exclusive_gpio_leases() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let gpio = firmware.gpio();
        let mut bus = open_display_bus(&gpio).expect("display bus leases");
        bus.idle().expect("idle levels");
        bus.pulse_clock().expect("clock pulse");
        drop(bus);
        open_display_bus(&gpio).expect("leases released on drop");
    }
}
