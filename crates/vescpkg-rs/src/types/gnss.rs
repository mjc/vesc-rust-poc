//! GNSS-domain semantic wrappers.

/// Horizontal dilution of precision reported by GNSS.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct GnssHdop(f32);

impl GnssHdop {
    /// Wrap the unitless HDOP value reported by firmware.
    #[must_use]
    pub const fn from_unitless(value: f32) -> Self {
        Self(value)
    }

    /// Return the unitless HDOP value for explicit firmware/API boundaries.
    #[must_use]
    pub const fn as_unitless(self) -> f32 {
        self.0
    }
}
