/// Semantic value encoded as a scaled integer field in VESC wire messages.
pub trait CustomConfigScaledValue: Sized {
    /// Decode a scaled wire value into this semantic type, rejecting invalid values.
    fn decode_scaled(value: f32) -> Option<Self>;

    /// Return the unscaled scalar before multiplying by the field scale factor.
    fn encode_scaled(self) -> f32;
}

impl CustomConfigScaledValue for f32 {
    #[inline]
    fn decode_scaled(value: f32) -> Option<Self> {
        Some(value)
    }

    #[inline]
    fn encode_scaled(self) -> f32 {
        self
    }
}

/// Project an `Option<T>` or `Result<T, E>` decode output into `Option<T>`.
pub trait IntoOption<T> {
    /// Convert this fallible decode result into `Option<T>`.
    fn into_option(self) -> Option<T>;
}

impl<T> IntoOption<T> for Option<T> {
    #[inline]
    fn into_option(self) -> Option<T> {
        self
    }
}

impl<T, E> IntoOption<T> for Result<T, E> {
    #[inline]
    fn into_option(self) -> Option<T> {
        self.ok()
    }
}

/// Normalize a fallible decode output into `Option<T>`.
#[inline]
pub fn into_option<T, R: IntoOption<T>>(value: R) -> Option<T> {
    value.into_option()
}

/// Decode a four-byte VESC float32-auto representation.
#[must_use]
#[inline]
pub fn decode_float32_auto(bytes: [u8; 4]) -> f32 {
    crate::buffer::read_float32_auto(&bytes, &mut 0).unwrap_or(0.0)
}

/// Convert `f32` to a saturating, nearest-integer `u16` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    reason = "bounded f32-to-u16 rounding saturates before narrowing"
)]
pub fn saturating_round_f32_to_u16(value: f32) -> u16 {
    if value.is_nan() || value <= 0.0_f32 {
        return 0;
    }
    if value >= 65_535.5_f32 {
        return u16::MAX;
    }
    let truncated = value as u32;
    let rounded = if value - (truncated as f32) >= 0.5_f32 {
        truncated.saturating_add(1)
    } else {
        truncated
    };
    rounded.min(u32::from(u16::MAX)) as u16
}

/// Convert `f32` to a saturating, nearest-integer `u8` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    reason = "bounded f32-to-u8 rounding saturates before narrowing"
)]
pub fn saturating_round_f32_to_u8(value: f32) -> u8 {
    if value.is_nan() || value <= 0.0_f32 {
        return 0;
    }
    if value >= 255.5_f32 {
        return u8::MAX;
    }
    let truncated = value as u32;
    let rounded = if value - (truncated as f32) >= 0.5_f32 {
        truncated.saturating_add(1)
    } else {
        truncated
    };
    rounded.min(u32::from(u8::MAX)) as u8
}

/// Convert `f32` to a saturating, nearest-integer `i8` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "bounded f32-to-i8 rounding saturates before narrowing"
)]
pub fn saturating_round_f32_to_i8(value: f32) -> i8 {
    if value.is_nan() {
        return 0;
    }
    if value >= 127.5_f32 {
        return i8::MAX;
    }
    if value <= -127.5_f32 {
        return i8::MIN;
    }
    let truncated = value as i32;
    let frac = value - (truncated as f32);
    let rounded = if frac >= 0.5_f32 {
        truncated.saturating_add(1)
    } else if frac <= -0.5_f32 {
        truncated.saturating_sub(1)
    } else {
        truncated
    };
    rounded as i8
}

/// Convert `f32` to a saturating, nearest-integer `i32` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "f32-to-i32 conversion saturates before returning"
)]
pub fn saturating_round_f32_to_i32(value: f32) -> i32 {
    if value.is_nan() {
        return 0;
    }
    if value.abs() < 8_388_608.0_f32 {
        let truncated = value as i32;
        let frac = value - (truncated as f32);
        if frac >= 0.5_f32 {
            truncated.saturating_add(1)
        } else if frac <= -0.5_f32 {
            truncated.saturating_sub(1)
        } else {
            truncated
        }
    } else {
        value as i32
    }
}

/// Convert `f32` to a saturating, nearest-integer `u32` (ties away from zero).
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    reason = "f32-to-u32 conversion saturates before returning"
)]
pub fn saturating_round_f32_to_u32(value: f32) -> u32 {
    if value.is_nan() || value <= 0.0_f32 {
        return 0;
    }
    if value < 8_388_608.0_f32 {
        let truncated = value as u32;
        if value - (truncated as f32) >= 0.5_f32 {
            truncated.saturating_add(1)
        } else {
            truncated
        }
    } else {
        value as u32
    }
}

/// Convert `i32` to `f32` for scaled 32-bit VESC wire decoding.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_precision_loss,
    reason = "wire scaling converts 32-bit signed integers into f32"
)]
pub const fn i32_to_f32(value: i32) -> f32 {
    value as f32
}

/// Convert `u32` to `f32` for scaled 32-bit VESC wire decoding.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_precision_loss,
    reason = "wire scaling converts 32-bit unsigned integers into f32"
)]
pub const fn u32_to_f32(value: u32) -> f32 {
    value as f32
}
