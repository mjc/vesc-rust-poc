/// Convert a float to VESC's automatic 32-bit wire representation.
#[must_use]
pub const fn float32_auto_bits(value: f32) -> u32 {
    let value = if value.abs() < 1.5e-38 { 0.0 } else { value };
    value.to_bits()
}

/// Convert a float to VESC's automatic 16-bit wire representation.
#[must_use]
pub fn float16_auto_bits(value: f32) -> u16 {
    let bits = value.to_bits().wrapping_add(0x0000_1000);
    let exponent = (bits & 0x7f80_0000) >> 23;
    let mantissa = bits & 0x007f_ffff;
    let normalized = if exponent > 112 {
        ((exponent.saturating_sub(112) << 10) & 0x7c00) | (mantissa >> 13)
    } else {
        0
    };
    let denormalized = if exponent < 113 && exponent > 101 {
        (0x007f_f000_u32
            .saturating_add(mantissa)
            .wrapping_shr(125_u32.saturating_sub(exponent))
            .saturating_add(1))
            >> 1
    } else {
        0
    };
    let saturated = if exponent > 143 { 0x7fff } else { 0 };
    let encoded = ((bits & 0x8000_0000) >> 16) | normalized | denormalized | saturated;
    u16::try_from(encoded).unwrap_or(u16::MAX)
}

/// Convert a float using Rust's truncating, saturating unsigned semantics.
#[must_use]
#[inline]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "f32 as u32 lowers to a single saturating hardware VCVT.U32.F32 on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_u32(value: f32) -> u32 {
    value as u32
}

/// Convert a float to a saturating, truncating byte.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "f32 as u32 + min(255) lowers to VCVT.U32.F32 + USAT on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_u8(value: f32) -> u8 {
    (value as u32).min(u32::from(u8::MAX)) as u8
}

/// Convert a float to a saturating, truncating signed 16-bit integer.
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    reason = "f32 as i32 + clamp lowers to VCVT.S32.F32 + SSAT on thumbv7em-eabihf"
)]
pub fn saturating_trunc_f32_to_i16(value: f32) -> i16 {
    let clamped = value as i32;
    if clamped > i32::from(i16::MAX) {
        i16::MAX
    } else if clamped < i32::from(i16::MIN) {
        i16::MIN
    } else {
        clamped as i16
    }
}

/// Convert a float to a saturating, nearest-integer signed 16-bit integer
/// (ties away from zero).
#[must_use]
#[cfg_attr(target_arch = "arm", inline(never))]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "f32 as i32 lowers to hardware VCVT.S32.F32 on thumbv7em-eabihf"
)]
pub fn saturating_round_f32_to_i16(value: f32) -> i16 {
    if value >= 32_767.5 {
        return i16::MAX;
    }
    if value <= -32_767.5 {
        return i16::MIN;
    }
    let truncated = value as i32;
    let frac = value - (truncated as f32);
    let rounded = if frac >= 0.5 {
        truncated.saturating_add(1)
    } else if frac <= -0.5 {
        truncated.saturating_sub(1)
    } else {
        truncated
    };
    rounded as i16
}

/// Keep the low 32 bits of a wrapping integer conversion.
#[must_use]
pub const fn truncating_u64_to_u32(value: u64) -> u32 {
    let [b0, b1, b2, b3, ..] = value.to_le_bytes();
    u32::from_le_bytes([b0, b1, b2, b3])
}
