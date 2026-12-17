mod package_author;

#[cfg(not(target_arch = "arm"))]
mod proptest_fob;

#[test]
fn float_assertions_handle_non_finite_values_without_nan_arithmetic() {
    assert_f32_eq!(f32::INFINITY, f32::INFINITY);
    assert_f32_eq!(f32::NEG_INFINITY, f32::NEG_INFINITY);
    assert_f32_eq!(0.0, -0.0);
    assert_f32_ne!(f32::INFINITY, f32::NEG_INFINITY);
    assert_f32_ne!(f32::NAN, f32::NAN);
}
