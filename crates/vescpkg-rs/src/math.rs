//! Float math entrypoints for native package code.
//!
//! Rust `libm` keeps package math position-independent on both firmware and host.

/// Computes arcsine for a single-precision input.
#[must_use]
pub fn asin(x: f32) -> f32 {
    let ax = x.abs();
    if x.is_nan() || ax > 1.0 {
        return f32::NAN;
    }
    let z = if ax <= 0.5 { ax * ax } else { 0.5 * (1.0 - ax) };
    let p = ((((4.216_32e-2 * z + 2.418_131e-2) * z + 4.547_002_6e-2) * z + 7.495_300_3e-2) * z)
        + 1.666_675_2e-1;
    let y = if ax <= 0.5 {
        ax + ax * z * p
    } else {
        let s = sqrt(z);
        core::f32::consts::FRAC_PI_2 - 2.0 * (s + s * z * p)
    };
    y.copysign(x)
}

/// Computes the quadrant-preserving arctangent for single-precision inputs.
#[must_use]
pub fn atan2(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}

/// Computes cosine for a single-precision input.
#[must_use]
pub fn cos(x: f32) -> f32 {
    libm::cosf(x)
}

/// Rounds a single-precision input down toward negative infinity.
#[must_use]
pub fn floor(x: f32) -> f32 {
    libm::floorf(x)
}

/// Raises one single-precision value to a single-precision power.
#[must_use]
pub fn pow(base: f32, exponent: f32) -> f32 {
    libm::powf(base, exponent)
}

/// Computes the floating-point remainder after truncated division (`fmodf`) for
/// single-precision inputs.
///
/// This matches C `fmodf` / `libm::fmodf` (quotient truncated toward zero; result
/// carries the sign of `x`), not IEEE 754 `remainderf` (round-to-nearest quotient).
#[must_use]
pub fn fmod(x: f32, modulus: f32) -> f32 {
    let sx = x.to_bits() & 0x8000_0000;
    let ax = x.to_bits() & 0x7fff_ffff;
    let ay = modulus.to_bits() & 0x7fff_ffff;
    if ay == 0 || ax >= 0x7f80_0000 || ay > 0x7f80_0000 {
        return f32::NAN;
    }
    if ax <= ay {
        if ax == ay {
            return f32::from_bits(sx);
        }
        return x;
    }
    let (num, ex) = significand_exponent(ax);
    let (div, ey) = significand_exponent(ay);
    let rem = reduce_significand(num, ex - ey, div);
    if rem == 0 {
        return f32::from_bits(sx);
    }
    let shift = ey.min(23 - rem.ilog2());
    let bits = (rem << shift) + ((ey - shift) << 23);
    f32::from_bits(sx + bits)
}

/// Computes the IEEE 754 floating-point remainder using a nearest-integer quotient.
#[must_use]
pub fn remainder(x: f32, modulus: f32) -> f32 {
    libm::remainderf(x, modulus)
}

fn significand_exponent(bits: u32) -> (u32, u32) {
    let adjusted = bits.saturating_sub(0x0080_0000);
    (bits - (adjusted & 0x7f80_0000), adjusted >> 23)
}

fn reduce_significand(mut value: u32, exponent: u32, divisor: u32) -> u32 {
    if value >= divisor.saturating_mul(2) {
        value = value.checked_rem(divisor).unwrap_or_default();
    }
    for _ in 0..exponent {
        value = value.checked_sub(divisor).unwrap_or(value);
        value <<= 1;
    }
    value.checked_sub(divisor).unwrap_or(value)
}

/// Rounds a single-precision input halfway away from zero.
#[must_use]
pub fn round(x: f32) -> f32 {
    libm::roundf(x)
}

/// Computes sine for a single-precision input.
#[must_use]
pub fn sin(x: f32) -> f32 {
    libm::sinf(x)
}

/// Computes base-e exponential for a single-precision input.
#[must_use]
pub fn exp(x: f32) -> f32 {
    libm::expf(x)
}

/// Computes hyperbolic tangent for a single-precision input.
#[must_use]
pub fn tanh(x: f32) -> f32 {
    libm::tanhf(x)
}

/// Computes tangent for a single-precision input.
#[must_use]
pub fn tan(x: f32) -> f32 {
    libm::tanf(x)
}

#[cfg(all(
    target_arch = "arm",
    target_abi = "eabihf",
    not(target_feature = "vfp2")
))]
#[unsafe(naked)]
extern "C" fn vsqrt_f32(_x: f32) -> f32 {
    // SAFETY: `thumbv7em-none-eabihf` uses the `aapcs-vfp` ABI, passing and
    // returning `f32` in `s0`. Using `naked_asm!` keeps the value in `s0`
    // without a GPR<->FPU `vmov` bounce while staying compatible with Rust
    // toolchains (MSRV 1.89..1.96) where `inout(sreg)` requires `vfp2`.
    core::arch::naked_asm!(".fpu fpv4-sp-d16", "vsqrt.f32 s0, s0", "bx lr");
}

/// Computes square root for a single-precision input.
#[inline]
#[must_use]
pub fn sqrt(x: f32) -> f32 {
    #[cfg(all(target_arch = "arm", target_abi = "eabihf", target_feature = "vfp2"))]
    {
        let mut value = x;
        // SAFETY: `vsqrt.f32` reads and writes only the supplied single-precision FPU register.
        unsafe {
            core::arch::asm!(
                "vsqrt.f32 {0}, {0}",
                inout(sreg) value,
                options(pure, nomem, nostack, preserves_flags),
            );
        }
        value
    }
    #[cfg(all(
        target_arch = "arm",
        target_abi = "eabihf",
        not(target_feature = "vfp2")
    ))]
    {
        vsqrt_f32(x)
    }
    #[cfg(not(all(target_arch = "arm", target_abi = "eabihf")))]
    libm::sqrtf(x)
}

#[cfg(test)]
mod tests {
    use super::{asin, cos, exp, floor, fmod, pow, round, sin, sqrt, tan, tanh};

    fn approx_eq(left: f32, right: f32) {
        assert!(
            (left - right).abs() <= 1.0e-6,
            "left={left:?} right={right:?}"
        );
    }

    #[test]
    fn sinf_matches_host_libm_for_representative_angles() {
        for value in [
            0.0,
            core::f32::consts::FRAC_PI_6,
            core::f32::consts::FRAC_PI_4,
            core::f32::consts::FRAC_PI_2,
            -core::f32::consts::FRAC_PI_3,
            1.75,
        ] {
            approx_eq(sin(value), libm::sinf(value));
        }
    }

    #[test]
    fn cosf_matches_host_libm_for_representative_angles() {
        for value in [
            0.0,
            core::f32::consts::FRAC_PI_6,
            core::f32::consts::FRAC_PI_4,
            core::f32::consts::FRAC_PI_2,
            -core::f32::consts::FRAC_PI_3,
            1.75,
        ] {
            approx_eq(cos(value), libm::cosf(value));
        }
    }

    #[test]
    fn animation_math_matches_host_libm_at_boundaries() {
        for value in [-2.5, -1.0, -0.5, 0.0, 0.5, 1.0, 2.5] {
            assert_eq!(round(value), libm::roundf(value));
            assert_eq!(floor(value), libm::floorf(value));
            assert_eq!(fmod(value, 2.0), libm::fmodf(value, 2.0));
        }
        assert_eq!(pow(0.5, 3.2), libm::powf(0.5, 3.2));
    }

    #[test]
    fn tanf_matches_host_libm_for_representative_angles() {
        for value in [0.0, core::f32::consts::FRAC_PI_6, -0.5, 0.75] {
            approx_eq(tan(value), libm::tanf(value));
        }
    }

    #[test]
    fn asinf_matches_host_libm_for_boundary_inputs() {
        for value in [-1.0, -0.5, 0.0, 0.5, 1.0] {
            approx_eq(asin(value), libm::asinf(value));
        }
    }

    #[test]
    fn sqrtf_matches_host_libm_for_positive_inputs() {
        for value in [0.0, 0.5, 1.0, 2.0, 9.0, 123.456] {
            approx_eq(sqrt(value), libm::sqrtf(value));
        }
    }

    #[test]
    fn trig_wrappers_preserve_expected_symmetry() {
        for value in [
            core::f32::consts::FRAC_PI_8,
            core::f32::consts::FRAC_PI_6,
            core::f32::consts::FRAC_PI_4,
        ] {
            approx_eq(sin(-value), -sin(value));
            approx_eq(cos(-value), cos(value));
        }
    }

    #[test]
    fn asinf_preserves_boundary_signs() {
        assert!(asin(-1.0).is_sign_negative());
        approx_eq(asin(0.0), 0.0);
        assert!(asin(1.0).is_sign_positive());
    }

    #[test]
    fn asinf_dense_sweep_stays_within_one_micro_radian() {
        for index in 0..=20_000_u32 {
            let value =
                -1.0 + 2.0 * (f32::from(u16::try_from(index).unwrap_or_default()) / 20_000.0);
            assert!((asin(value) - libm::asinf(value)).abs() < 1.0e-6);
        }
        assert!(asin(f32::NAN).is_nan());
        assert!(asin(1.000_001).is_nan());
        assert!(asin(-1.000_001).is_nan());
    }

    #[test]
    fn fmodf_matches_libm_bit_for_bit_at_ieee_boundaries() {
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            7.0,
            -7.0,
            f32::MIN_POSITIVE,
            f32::from_bits(1),
            f32::from_bits(2),
            f32::from_bits(0x007f_ffff),
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ];
        let moduli = [
            0.0,
            -0.0,
            0.5,
            -3.0,
            f32::MIN_POSITIVE,
            f32::from_bits(1),
            f32::INFINITY,
            f32::NAN,
        ];
        for value in values {
            for modulus in moduli {
                let actual = fmod(value, modulus);
                let reference = libm::fmodf(value, modulus);
                if reference.is_nan() {
                    assert!(actual.is_nan(), "x={value:?}, y={modulus:?}");
                } else {
                    assert_eq!(
                        actual.to_bits(),
                        reference.to_bits(),
                        "x={value:?}, y={modulus:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn sqrtf_reports_nan_for_negative_inputs() {
        assert!(sqrt(-1.0).is_nan());
    }

    #[test]
    fn expf_and_tanhf_match_host_libm() {
        for value in [-3.0, -0.5, 0.0, 0.5, 2.0] {
            approx_eq(exp(value), libm::expf(value));
            approx_eq(tanh(value), libm::tanhf(value));
        }
    }
}
