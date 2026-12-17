//! Property-based tests for `vescpkg-rs-units`.
#![cfg(not(target_arch = "arm"))]

use proptest::prelude::*;
use vescpkg_rs_units::{
    Angle, Current, Energy, Latitude, Longitude, Power, Ratio, SignedRatio, Speed, SystemInstant,
    Temperature, TickDuration, Torque, Voltage,
};

proptest! {
    #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, .. ProptestConfig::default() })]

    #[test]
    fn system_instant_wrap_round_trip(start in any::<u32>(), elapsed in any::<u32>()) {
        let then = SystemInstant::from_ticks(start);
        let now = then.wrapping_add(TickDuration::from_ticks(elapsed));
        prop_assert_eq!(now.wrapping_duration_since(then).as_ticks(), elapsed);
        prop_assert_eq!(now.wrapping_sub(TickDuration::from_ticks(elapsed)), then);
    }

    #[test]
    fn half_cycle_order_is_antisymmetric(a in any::<u32>(), delta in 1_u32..0x8000_0000) {
        let later = SystemInstant::from_ticks(a.wrapping_add(delta));
        let earlier = SystemInstant::from_ticks(a);
        prop_assert!(later.is_after(earlier));
        prop_assert!(earlier.is_before(later));
        prop_assert!(!earlier.is_after(later));
        prop_assert!(!later.is_before(earlier));
    }

    #[test]
    fn ratio_clamp_lerp_and_slew_stay_bounded(a in -10.0_f32..10.0, b in -10.0_f32..10.0, p in -4.0_f32..4.0, step in 0.0_f32..1.0) {
        let ratio = Ratio::clamped(a);
        let target = Ratio::clamped(b);
        let interpolated = ratio.lerp(target, p);
        let slewed = ratio.slew_toward(target, Ratio::clamped(step));
        prop_assert!((Ratio::MIN..=Ratio::MAX).contains(&interpolated.as_ratio()));
        prop_assert!((Ratio::MIN..=Ratio::MAX).contains(&slewed.as_ratio()));
        prop_assert!((slewed.as_ratio() - ratio.as_ratio()).abs() <= step + f32::EPSILON);
    }

    #[test]
    fn bounded_constructors_reject_non_finite_and_out_of_range(x in any::<f32>()) {
        if !x.is_finite() || !(0.0..=1.0).contains(&x) {
            prop_assert!(Ratio::from_ratio(x).is_err());
        }
        if !x.is_finite() || !(-1.0..=1.0).contains(&x) {
            prop_assert!(SignedRatio::from_ratio(x).is_err());
        }
    }

    #[test]
    fn signed_ratio_lerp_is_clamped(a in -1.0_f32..=1.0, b in -1.0_f32..=1.0, p in -3.0_f32..=3.0) {
        let result = SignedRatio::from_ratio(a).expect("generated in bounds").lerp(SignedRatio::from_ratio(b).expect("generated in bounds"), p);
        prop_assert!((-1.0..=1.0).contains(&result.as_ratio()));
    }

    #[test]
    fn coordinates_accept_only_finite_legal_ranges(lat in any::<f64>(), lon in any::<f64>()) {
        prop_assert_eq!(Latitude::try_from_degrees(lat).is_ok(), lat.is_finite() && (-90.0..=90.0).contains(&lat));
        prop_assert_eq!(Longitude::try_from_degrees(lon).is_ok(), lon.is_finite() && (-180.0..=180.0).contains(&lon));
    }

    #[test]
    fn speed_conversions_round_trip(mps in -1000.0_f32..1000.0) {
        let speed = Speed::from_meters_per_second(mps);
        prop_assert!((speed.as_kilometers_per_hour() / 3.6 - mps).abs() <= 0.001);
        prop_assert!((speed.as_miles_per_hour() / 2.236_936_3 - mps).abs() <= 0.001);
    }

    #[test]
    fn angle_conversions_round_trip(degrees in -100_000.0_f32..100_000.0) {
        let angle = Angle::from_degrees(degrees);
        prop_assert!((Angle::from_radians(angle.as_radians()).as_degrees() - degrees).abs() <= 0.02);
    }

    #[test]
    fn scalar_units_preserve_values(value in -1.0e6_f32..1.0e6) {
        prop_assert_eq!(
            Temperature::from_degrees_celsius(value)
                .as_degrees_celsius()
                .to_bits(),
            value.to_bits()
        );
        prop_assert!((Energy::from_joules(value).as_joules() - value).abs() <= value.abs() * 2.0e-7 + 0.0001);
        prop_assert_eq!(Power::from_watts(value).as_watts().to_bits(), value.to_bits());
        prop_assert_eq!(Current::from_amps(value).as_amps().to_bits(), value.to_bits());
        prop_assert_eq!(Voltage::from_volts(value).as_volts().to_bits(), value.to_bits());
        prop_assert_eq!(
            Torque::from_newton_meters(value)
                .as_newton_meters()
                .to_bits(),
            value.to_bits()
        );
    }
}
