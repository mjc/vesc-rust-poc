//! Typed raw protocol byte wrapper for custom-config scaling.

/// One protocol byte kept typed while mapping wire values into semantic units.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct WireByte(u8);

impl WireByte {
    /// Wrap one byte received from a validated protocol payload.
    #[must_use]
    pub const fn new(value: u8) -> Self {
        Self(value)
    }

    /// Return the validated protocol byte.
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self.0
    }

    /// Keep the low four bits of one protocol byte.
    #[must_use]
    pub const fn low_nibble(value: u8) -> Self {
        Self::new(value & 0x0f)
    }

    /// Keep the high four bits of one protocol byte.
    #[must_use]
    pub const fn high_nibble(value: u8) -> Self {
        Self::new(value >> 4)
    }

    /// Split one protocol byte into its low and high nibbles.
    #[must_use]
    pub const fn nibbles(value: u8) -> (Self, Self) {
        (Self::low_nibble(value), Self::high_nibble(value))
    }

    /// Apply a wire scale and offset directly through a semantic constructor.
    pub fn scaled<T>(self, scale: f32, offset: f32, constructor: fn(f32) -> T) -> T {
        constructor(f32::from(self.0) * scale + offset)
    }

    /// Use a semantic default for zero, or scale this nonzero protocol byte.
    pub fn scaled_or<T>(self, default: T, scale: f32, constructor: fn(f32) -> T) -> T {
        if self.0 == 0 {
            default
        } else {
            self.scaled(scale, 0.0, constructor)
        }
    }

    /// Apply a rational wire scale in protocol operation order.
    ///
    /// A zero or non-finite denominator produces the constructor's zero value
    /// instead of attempting an invalid embedded calculation.
    pub fn scaled_ratio<T>(
        self,
        numerator: f32,
        denominator: f32,
        offset: f32,
        constructor: fn(f32) -> T,
    ) -> T {
        if denominator.is_finite() && denominator != 0.0 {
            constructor((f32::from(self.0) * numerator) / denominator + offset)
        } else {
            constructor(0.0)
        }
    }

    /// Divide this byte by a wire scale, add an offset, and construct a semantic value.
    pub fn divided<T>(self, denominator: f32, offset: f32, constructor: fn(f32) -> T) -> T {
        self.scaled_ratio(1.0, denominator, offset, constructor)
    }
}

impl From<u8> for WireByte {
    fn from(value: u8) -> Self {
        Self::new(value)
    }
}
