use core::time::Duration;

use super::{
    Acceleration, AccelerationG, Angle, AngularVelocity, Charge, Current, DeciampCurrent, Distance,
    DistancePerEnergy, Energy, EnergyPerDistance, Finite, Frequency, Latitude, Longitude,
    NonFiniteValueError, Percent, Power, PropulsionGain, PropulsionGainError, Ratio, Resistance,
    Rpm, RpmPerSecond, STANDARD_GRAVITY_MPS2, SampleRate, SignedRatio, Speed, SystemInstant,
    Temperature, TickDuration, Torque, VescSeconds, Voltage,
};

macro_rules! assert_f32_eq {
    ($actual:expr, $expected:expr $(,)?) => {
        let actual: f32 = $actual;
        let expected: f32 = $expected;
        assert_eq!(actual.to_bits(), expected.to_bits());
    };
}

macro_rules! assert_f64_eq {
    ($actual:expr, $expected:expr $(,)?) => {
        let actual: f64 = $actual;
        let expected: f64 = $expected;
        assert_eq!(actual.to_bits(), expected.to_bits());
    };
}

#[test]
fn finite_values_accept_finite_scalars_and_reject_non_finite_scalars() {
    let voltage = Voltage::from_volts(12.5);
    assert_eq!(
        Finite::try_new(voltage).expect("finite voltage").get(),
        voltage
    );
    assert_eq!(
        voltage.checked_finite().expect("finite voltage").get(),
        voltage
    );

    let latitude = Latitude::from_degrees(40.0);
    assert_eq!(
        latitude.checked_finite().expect("finite latitude").get(),
        latitude
    );

    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let voltage = Voltage::from_volts(value);
        assert_eq!(voltage.checked_finite(), Err(NonFiniteValueError));
        assert_eq!(Finite::try_new(voltage), Err(NonFiniteValueError));

        let latitude = Latitude::from_degrees(f64::from(value));
        assert_eq!(latitude.checked_finite(), Err(NonFiniteValueError));
        assert_eq!(Finite::try_new(latitude), Err(NonFiniteValueError));
    }
}

#[test]
fn scalar_units_round_trip_through_named_accessors() {
    assert_f32_eq!(Voltage::from_volts(50.5).as_volts(), 50.5);
    assert_f32_eq!(Current::from_amps(12.25).as_amps(), 12.25);
    assert_f32_eq!(Power::from_watts(600.0).as_watts(), 600.0);
    assert_f32_eq!(Energy::from_watt_hours(42.0).as_watt_hours(), 42.0);
    assert_f32_eq!(Charge::from_amp_hours(3.2).as_amp_hours(), 3.2);
    assert_f32_eq!(
        Rpm::from_revolutions_per_minute(12_000.0).as_revolutions_per_minute(),
        12_000.0
    );
    assert_f32_eq!(
        Speed::from_meters_per_second(4.5).as_meters_per_second(),
        4.5
    );
    assert_f32_eq!(
        Temperature::from_degrees_celsius(23.0).as_degrees_celsius(),
        23.0
    );
    let latitude_degrees: f64 = Latitude::from_degrees(40.015).as_degrees();
    let longitude_degrees: f64 = Longitude::from_degrees(-105.2705).as_degrees();
    assert_f64_eq!(latitude_degrees, 40.015);
    assert_f64_eq!(longitude_degrees, -105.2705);
    assert_f32_eq!(Frequency::from_hertz(1000.0).as_hertz(), 1000.0);
    assert_f32_eq!(SampleRate::from_hertz(200.0).as_hertz(), 200.0);
    assert_f32_eq!(VescSeconds::from_seconds(2.5).as_seconds(), 2.5);
    assert!((Angle::from_radians(1.5).as_radians() - 1.5).abs() <= 2.0 * f32::EPSILON);
    assert_f32_eq!(Angle::from_degrees(90.0).as_degrees(), 90.0);
    assert_f32_eq!(Torque::from_newton_meters(4.5).as_newton_meters(), 4.5);
    assert_f32_eq!(
        Acceleration::from_meters_per_second_squared(3.5).as_meters_per_second_squared(),
        3.5
    );
    assert_f32_eq!(AccelerationG::from_g(1.0).as_g(), 1.0);
    assert_f32_eq!(
        AngularVelocity::from_degrees_per_second(90.0).as_degrees_per_second(),
        90.0
    );
}

#[test]
fn signed_deciamp_current_preserves_wire_value_and_converts_to_amps() {
    let current = DeciampCurrent::from_deciamps(-42);

    assert_eq!(current.as_deciamps(), -42);
    assert_f32_eq!(current.as_current().as_amps(), -4.200_000_3);
}

#[test]
fn local_unit_conversions_stay_in_the_embedded_units_layer() {
    assert_f32_eq!(Energy::from_watt_hours(2.0).as_joules(), 7200.0);
    assert_f32_eq!(Energy::from_joules(7200.0).as_watt_hours(), 2.0);
    assert_f32_eq!(Charge::from_amp_hours(3.2).as_amp_hours(), 3.2);
    assert_f32_eq!(
        Speed::from_kilometers_per_hour(36.0).as_meters_per_second(),
        10.0
    );
    assert_f32_eq!(Speed::from_miles_per_hour(60.0).as_miles_per_hour(), 60.0);
}

#[test]
fn angle_units_convert_between_degrees_and_radians_once_at_boundaries() {
    let right_angle_degrees = Angle::from_radians(core::f32::consts::FRAC_PI_2);
    let right_angle_radians = Angle::from_degrees(90.0);

    assert!((right_angle_degrees.as_degrees() - 90.0).abs() < f32::EPSILON);
    assert!((right_angle_radians.as_radians() - core::f32::consts::FRAC_PI_2).abs() < f32::EPSILON);
}

#[test]
fn angular_velocity_units_convert_between_degrees_and_radians_once_at_boundaries() {
    let right_angle_per_second =
        AngularVelocity::from_radians_per_second(core::f32::consts::FRAC_PI_2);

    assert!((right_angle_per_second.as_degrees_per_second() - 90.0).abs() < f32::EPSILON);
    assert!(
        (AngularVelocity::from_degrees_per_second(180.0).as_radians_per_second()
            - core::f32::consts::PI)
            .abs()
            < f32::EPSILON
    );
}

#[test]
fn rpm_converts_to_radians_per_second() {
    assert_f32_eq!(Rpm::ZERO.as_radians_per_second(), 0.0);
    assert_f32_eq!(
        Rpm::from_revolutions_per_minute(60.0).as_radians_per_second(),
        core::f32::consts::TAU
    );
    assert_f32_eq!(
        Rpm::from_revolutions_per_minute(-30.0).as_radians_per_second(),
        -core::f32::consts::PI
    );
    assert!(
        Rpm::from_revolutions_per_minute(f32::NAN)
            .as_radians_per_second()
            .is_nan()
    );
}

#[test]
fn angular_velocity_over_time_is_an_angle_without_round_trips() {
    let rate = AngularVelocity::from_degrees_per_second(120.0);
    let duration = VescSeconds::from_seconds(0.25);

    assert_f32_eq!((rate * duration).as_degrees(), 30.0);
    assert_f32_eq!((duration * rate).as_degrees(), 30.0);
    assert_f32_eq!(
        (Angle::from_degrees(30.0) / duration).as_degrees_per_second(),
        120.0
    );
}

#[test]
fn sample_rate_reports_one_sample_period() {
    assert_f32_eq!(
        SampleRate::from_hertz(200.0)
            .sample_period()
            .unwrap()
            .as_seconds(),
        0.005
    );
    assert_f32_eq!(
        SampleRate::from_hertz(0.5)
            .sample_period()
            .unwrap()
            .as_seconds(),
        2.0
    );
    assert_eq!(SampleRate::from_hertz(0.0).sample_period(), None);
    assert_eq!(SampleRate::from_hertz(f32::NAN).sample_period(), None);
    assert_eq!(
        SampleRate::from_hertz(f32::from_bits(1)).sample_period(),
        None
    );
}

#[test]
fn scalar_units_support_same_unit_arithmetic_traits() {
    let mut angle = Angle::from_degrees(8.0) - Angle::from_degrees(3.0);
    angle += Angle::from_degrees(2.0);
    angle -= Angle::from_degrees(2.0);
    let rate = -AngularVelocity::from_degrees_per_second(12.0);
    let mut current = Current::from_amps(10.0) * 0.25 + Current::from_amps(1.0);

    assert_f32_eq!(angle.as_degrees(), 5.0);
    assert_f32_eq!(rate.as_degrees_per_second(), -12.0);
    assert_f32_eq!(current.as_amps(), 3.5);
    assert_f32_eq!((current / 2.0).as_amps(), 1.75);
    current *= 2.0;
    assert_f32_eq!(current.as_amps(), 7.0);
    current /= 2.0;
    assert_f32_eq!(current.as_amps(), 3.5);
    assert!(current.is_finite());
    assert!(!Current::from_amps(f32::NAN).is_finite());
    assert!(!Current::from_amps(f32::INFINITY).is_finite());
    assert_f32_eq!(
        Current::from_amps(10.0)
            .clamp(Current::from_amps(0.0), Current::from_amps(5.0))
            .as_amps(),
        5.0
    );
    assert_f32_eq!(
        Current::from_amps(-3.0)
            .clamp(Current::from_amps(0.0), Current::from_amps(5.0))
            .as_amps(),
        0.0
    );
    assert_f32_eq!((-angle).abs().as_degrees(), 5.0);
    assert_eq!(
        Current::from_amps(-0.0).abs().as_amps().to_bits(),
        0.0_f32.to_bits()
    );
    assert_f32_eq!(rate.signum(), -1.0);
    assert_f32_eq!(Current::ZERO.signum(), 1.0);
    assert_f32_eq!(Current::from_amps(-0.0).signum(), 1.0);
    assert_f32_eq!(Current::from_amps(f32::NAN).signum(), 1.0);
    assert!(current.is_positive());
    assert!(Current::ZERO.is_zero());
    assert_f32_eq!(
        Current::from_amps(4.0)
            .min(Current::from_amps(6.0))
            .as_amps(),
        4.0
    );
    assert_f32_eq!(
        Current::from_amps(6.0)
            .min(Current::from_amps(f32::NAN))
            .as_amps(),
        6.0
    );
    assert_f32_eq!(
        Current::from_amps(4.0)
            .max(Current::from_amps(f32::NAN))
            .as_amps(),
        4.0
    );
    assert_f32_eq!(Angle::from_degrees(6.0) / Angle::from_degrees(3.0), 2.0);
}

#[test]
fn efficiency_units_remain_generic_ratios_between_energy_and_distance() {
    let energy_per_distance = EnergyPerDistance::from_watt_hours_per_meter(12.5);
    let distance_per_energy = DistancePerEnergy::from_meters_per_watt_hour(0.08);

    assert_f32_eq!(energy_per_distance.as_watt_hours_per_meter(), 12.5);
    assert_f32_eq!(distance_per_energy.as_meters_per_watt_hour(), 0.08);
    assert_f32_eq!(
        (Energy::from_watt_hours(25.0) / Distance::from_meters(2.0)).as_watt_hours_per_meter(),
        12.5
    );
    assert_f32_eq!(
        (Distance::from_meters(2.0) / Energy::from_watt_hours(25.0)).as_meters_per_watt_hour(),
        0.08
    );
}

#[test]
fn energy_per_distance_uses_human_scale_ride_efficiency_units() {
    let city_efficiency = EnergyPerDistance::from_watt_hours_per_kilometer(18.0);
    let highway_efficiency = EnergyPerDistance::from_watt_hours_per_mile(32.0);

    assert_f32_eq!(city_efficiency.as_watt_hours_per_kilometer(), 18.0);
    assert_f32_eq!(city_efficiency.as_watt_hours_per_meter(), 0.018);
    assert_f32_eq!(highway_efficiency.as_watt_hours_per_mile(), 32.0);
    assert_f32_eq!(
        highway_efficiency.as_watt_hours_per_meter(),
        32.0 / 1609.344
    );
}

#[test]
fn energy_divided_by_distance_reports_ride_efficiency_without_manual_conversion() {
    let commute_energy = Energy::from_watt_hours(540.0);
    let commute_distance = Distance::from_meters(30_000.0);
    let efficiency = commute_energy / commute_distance;

    assert_f32_eq!(efficiency.as_watt_hours_per_kilometer(), 18.0);
    assert!((efficiency.as_watt_hours_per_mile() - 28.968_191).abs() < 0.000_01);
}

#[test]
fn electrical_units_support_obvious_no_panic_arithmetic() {
    let voltage = Voltage::from_volts(50.4);
    let current = Current::from_amps(10.0);
    let resistance = voltage / current;
    let power = voltage * current;

    assert_f32_eq!(power.as_watts(), 504.0);
    assert_f32_eq!((current * voltage).as_watts(), 504.0);
    assert_f32_eq!((power / voltage).as_amps(), 10.0);
    assert_f32_eq!((power / current).as_volts(), 50.4);
    assert_f32_eq!(resistance.as_ohms(), 5.04);
    assert_f32_eq!((voltage / resistance).as_amps(), 10.0);
    assert_f32_eq!(
        (Voltage::from_volts(12.0) / Resistance::from_ohms(0.5)).as_amps(),
        24.0
    );

    let zero_ohm_pos = (Voltage::from_volts(12.0) / Resistance::ZERO).as_amps();
    assert!(zero_ohm_pos.is_infinite() && zero_ohm_pos.is_sign_positive());
    assert!((Voltage::ZERO / Resistance::ZERO).as_amps().is_nan());
    assert!(
        (Voltage::from_volts(f32::NAN) / Resistance::from_ohms(0.5))
            .as_amps()
            .is_nan()
    );
    assert!(
        (Voltage::from_volts(12.0) / Resistance::from_ohms(f32::NAN))
            .as_amps()
            .is_nan()
    );
}

#[test]
fn package_author_estimates_energy_from_pack_power_over_tick_window() {
    use super::prelude::*;

    let pack_voltage = Voltage::from_volts(50.4);
    let pack_current = Current::from_amps(10.0);
    let sample_window = TickDuration::from_ticks(20_000);
    let energy = (pack_voltage * pack_current) * sample_window;

    assert!((energy.as_watt_hours() - (1008.0 / 3600.0)).abs() < 0.000_01);
}

#[test]
fn package_author_derives_speed_from_distance_and_tick_window() {
    use super::prelude::*;

    let distance = Distance::from_meters(42.0);
    let sample_window = TickDuration::from_ticks(30_000);
    let speed = distance / sample_window;

    assert_f32_eq!(speed.as_meters_per_second(), 14.0);
    assert_f32_eq!((speed * sample_window).as_meters(), 42.0);
}

#[test]
fn package_author_reports_ride_efficiency_without_float_handoff() {
    use super::prelude::*;

    let energy = Energy::from_watt_hours(540.0);
    let distance = Distance::from_meters(30_000.0);
    let efficiency = energy / distance;

    assert_f32_eq!(efficiency.as_watt_hours_per_kilometer(), 18.0);
}

#[test]
fn package_author_uses_known_good_bounded_constants_for_commands() {
    use super::prelude::*;

    const DUTY_LIMIT: Ratio = Ratio::from_ratio_const(0.85);
    const REGEN_LIMIT: SignedRatio = SignedRatio::from_ratio_const(-0.25);
    const BATTERY_WARNING: Percent = Percent::from_percent_const(20.0);

    assert_f32_eq!(DUTY_LIMIT.as_ratio(), 0.85);
    assert_f32_eq!(REGEN_LIMIT.as_ratio(), -0.25);
    assert_f32_eq!(BATTERY_WARNING.as_percent(), 20.0);
}

#[test]
fn package_author_keeps_trip_math_typed_until_display() {
    use super::prelude::*;

    let cruise_speed = Speed::from_kilometers_per_hour(36.0);
    let elapsed = TickDuration::from_ticks(60_000);
    let distance = cruise_speed * elapsed;
    let energy = Power::from_watts(180.0) * elapsed;
    let efficiency = energy / distance;

    assert!((distance.as_meters() - 60.0).abs() < 0.000_01);
    assert!((energy.as_watt_hours() - (3.0 / 10.0)).abs() < 0.000_01);
    assert!((efficiency.as_watt_hours_per_kilometer() - 5.0).abs() < 0.000_01);
}

#[test]
fn bounded_units_reject_out_of_range_values() {
    assert_f32_eq!(Ratio::from_ratio(0.5).expect("valid").as_ratio(), 0.5);

    let low = Ratio::from_ratio(-0.1).expect_err("too low");
    assert_f32_eq!(low.value(), -0.1);
    assert_f32_eq!(low.min(), 0.0);
    assert_f32_eq!(low.max(), 1.0);

    let high = Percent::from_percent(101.0).expect_err("too high");
    assert_f32_eq!(high.value(), 101.0);
    assert_f32_eq!(high.min(), 0.0);
    assert_f32_eq!(high.max(), 100.0);
}

#[test]
fn bounded_units_support_known_good_package_constants() {
    const CENTER_DUTY: Ratio = Ratio::from_ratio_const(0.5);
    const FULL_SCALE: Percent = Percent::from_percent_const(100.0);

    assert_f32_eq!(CENTER_DUTY.as_ratio(), 0.5);
    assert_f32_eq!(FULL_SCALE.as_percent(), 100.0);
}

#[test]
fn bounded_unit_constant_constructor_clamps_runtime_misuse() {
    assert_eq!(Ratio::from_ratio_const(2.0), Ratio::clamped(2.0));
    assert_eq!(Ratio::from_ratio_const(f32::NAN), Ratio::clamped(f32::NAN));
}

#[test]
fn bounded_units_clamp_without_panicking() {
    assert_f32_eq!(Ratio::clamped(-1.0).as_ratio(), 0.0);
    assert_f32_eq!(Ratio::clamped(2.0).as_ratio(), 1.0);
    assert_f32_eq!(Ratio::clamped(0.25).as_ratio(), 0.25);
    assert_f32_eq!(Ratio::clamped(f32::NAN).as_ratio(), 0.0);
}

#[test]
fn ratios_keep_closed_arithmetic_and_bound_predicates_typed() {
    let quarter = Ratio::from_ratio_const(0.25);
    let half = Ratio::from_ratio_const(0.5);

    assert_eq!(quarter * half, Ratio::from_ratio_const(0.125));
    assert_eq!(quarter.complement(), Ratio::from_ratio_const(0.75));
    assert_eq!(quarter.min(half), quarter);
    assert_eq!(quarter.max(half), half);
    assert_eq!(quarter.lerp(half, 0.5), Ratio::from_ratio_const(0.375));
    assert!(Ratio::default().is_zero());
    assert!(Ratio::from_ratio_const(1.0).is_full());
}

#[test]
fn ratios_slew_between_boolean_endpoints_without_leaving_bounds() {
    let quarter = Ratio::from_ratio_const(0.25);

    assert_eq!(Ratio::from(false), Ratio::ZERO);
    assert_eq!(Ratio::from(true), Ratio::FULL);
    assert_eq!(Ratio::ZERO.slew_toward(Ratio::FULL, quarter), quarter);
    assert_eq!(
        Ratio::FULL.slew_toward(Ratio::ZERO, quarter),
        Ratio::from_ratio_const(0.75)
    );
    assert_eq!(
        quarter.slew_toward(Ratio::from_ratio_const(0.4), quarter),
        Ratio::from_ratio_const(0.4)
    );
}

#[test]
fn fugit_timer_aliases_model_vesc_system_ticks() {
    let ticks = TickDuration::from_ticks(10_000);

    assert_eq!(ticks.as_ticks(), 10_000);
    assert_eq!(ticks.as_millis(), 1_000);
    assert_f32_eq!(ticks.as_vesc_seconds().as_seconds(), 1.0);
    assert_eq!(Duration::from(ticks), Duration::from_secs(1));
    assert_eq!(
        Duration::from(TickDuration::from_ticks(12_345)),
        Duration::from_micros(1_234_500)
    );
    assert_eq!(
        Duration::from(TickDuration::from_ticks(u32::MAX)),
        Duration::new(429_496, 729_500_000)
    );
}

#[test]
fn system_tick_seconds_follow_the_vesc_tick_rate() {
    let ticks_per_second = u16::try_from(crate::SYSTEM_TICK_RATE_HZ).unwrap_or_default();

    assert_ne!(ticks_per_second, 0);
    assert_f32_eq!(
        crate::time::system_ticks_as_secs_f32(TickDuration::from_ticks(u32::from(
            ticks_per_second
        ))),
        1.0
    );
}

#[test]
fn timestamp_ticks_convert_to_vesc_seconds() {
    assert_f32_eq!(
        SystemInstant::from_ticks(15_000)
            .since_wrap()
            .as_vesc_seconds()
            .as_seconds(),
        1.5
    );
}

#[test]
fn timestamp_delta_preserves_vesc_unsigned_wraparound() {
    let then = SystemInstant::from_ticks(u32::MAX - 4);
    let now = SystemInstant::from_ticks(5);

    assert_eq!(now.wrapping_duration_since(then).as_ticks(), 10);
    assert_eq!(then.wrapping_add(TickDuration::from_ticks(10)), now);
    assert_eq!(now.wrapping_sub(TickDuration::from_ticks(10)), then);
    assert!(now.is_after(then));
    assert!(then.is_before(now));
    assert!(!then.is_after(now));
    assert!(!now.is_after(now));
    assert!(SystemInstant::from_ticks(0).is_after(SystemInstant::from_ticks(u32::MAX)));
    assert!(!SystemInstant::from_ticks(u32::MAX).is_after(SystemInstant::from_ticks(0)));
}

#[test]
fn bounded_ratio_conversions_and_abs_stay_within_bounds() {
    assert_eq!(
        SignedRatio::from_ratio_const(-0.75).abs(),
        Ratio::from_ratio_const(0.75)
    );
    assert_eq!(
        Ratio::try_from(SignedRatio::from_ratio_const(0.5)),
        Ok(Ratio::from_ratio_const(0.5))
    );
    assert!(Ratio::try_from(SignedRatio::from_ratio_const(-0.1)).is_err());
    assert_eq!(
        SignedRatio::from(Ratio::from_ratio_const(0.5)),
        SignedRatio::from_ratio_const(0.5)
    );
    assert_eq!(
        Percent::from(Ratio::from_ratio_const(0.25)),
        Percent::from_percent_const(25.0)
    );
    assert_eq!(
        Ratio::from(Percent::from_percent_const(25.0)),
        Ratio::from_ratio_const(0.25)
    );
    assert_eq!(Ratio::try_from(0.5), Ok(Ratio::from_ratio_const(0.5)));
    assert!(Ratio::try_from(1.5).is_err());
    assert_eq!(
        Ratio::from_ratio_const(0.8)
            .clamp(Ratio::from_ratio_const(0.1), Ratio::from_ratio_const(0.5)),
        Ratio::from_ratio_const(0.5)
    );
}

#[test]
fn rpm_per_second_preserves_acceleration_units_across_time_and_sample_rate() {
    let accel = Rpm::from_revolutions_per_minute(100.0) / VescSeconds::from_seconds(0.02);
    assert_f32_eq!(accel.as_rpm_per_second(), 5_000.0);
    assert_eq!(accel, RpmPerSecond::from_rpm_per_second(5_000.0));
    assert_f32_eq!(
        (accel / SampleRate::from_hertz(1_000.0)).as_revolutions_per_minute(),
        5.0
    );
}

#[test]
fn system_tick_duration_arithmetic_stays_typed() {
    let two_seconds = TickDuration::from_ticks(20_000);

    assert_f32_eq!(
        (Speed::from_meters_per_second(2.0) * two_seconds).as_meters(),
        4.0
    );
    assert_f32_eq!(
        (Distance::from_meters(4.0) / two_seconds).as_meters_per_second(),
        2.0
    );
    assert_f32_eq!(
        (Power::from_watts(100.0) * two_seconds).as_watt_hours(),
        200.0 / 3600.0
    );
    assert_eq!(
        SystemInstant::from_ticks(12_345).since_wrap().as_millis(),
        1_234
    );
    assert_eq!(
        VescSeconds::from_seconds(0.125).as_sample_rate(),
        Some(SampleRate::from_hertz(8.0))
    );
    assert_eq!(VescSeconds::ZERO.as_sample_rate(), None);
    assert_eq!(VescSeconds::from_seconds(-0.1).as_sample_rate(), None);
    assert!(Angle::ZERO.has_same_sign(Angle::from_degrees(-0.0)));
    assert!(!Angle::ZERO.has_same_sign(Angle::from_degrees(-1.0)));
    assert_f32_eq!(
        Angle::from_degrees(2.0)
            .lerp(Angle::from_degrees(6.0), 0.25)
            .as_degrees(),
        3.0
    );
}

#[test]
fn propulsion_gain_validates_positive_finite_values() {
    let gain = PropulsionGain::try_from(0.042).expect("positive finite gain");
    assert_f32_eq!(gain.as_m_s2_per_a(), 0.042);
    assert_f32_eq!(gain.as_m_s2_per_a(), 0.042);
    assert_eq!(
        PropulsionGain::try_from(f32::NAN),
        Err(PropulsionGainError::NonFinite)
    );
    assert_eq!(
        PropulsionGain::try_from(f32::INFINITY),
        Err(PropulsionGainError::NonFinite)
    );
    assert_eq!(
        PropulsionGain::try_from(0.0),
        Err(PropulsionGainError::NonPositive)
    );
    assert_eq!(
        PropulsionGain::try_from(-0.1),
        Err(PropulsionGainError::NonPositive)
    );
}

#[test]
fn ratio_and_physical_unit_relationships_preserve_units() {
    let half = Ratio::from_ratio_const(0.5);
    let reverse_half = SignedRatio::from_ratio_const(-0.5);

    assert_f32_eq!((Voltage::from_volts(12.0) * half).as_volts(), 6.0);
    assert_f32_eq!((half * Voltage::from_volts(12.0)).as_volts(), 6.0);
    assert_f32_eq!(
        (Speed::from_meters_per_second(8.0) * reverse_half).as_meters_per_second(),
        -4.0
    );
    assert_f32_eq!(
        (reverse_half * Angle::from_degrees(10.0)).as_degrees(),
        -5.0
    );
    assert_eq!(
        Ratio::from_ratio_const(0.8).saturating_add(Ratio::from_ratio_const(0.5)),
        Ratio::FULL
    );
    assert_eq!(
        Ratio::from_ratio_const(0.3).saturating_sub(Ratio::from_ratio_const(0.5)),
        Ratio::ZERO
    );
    assert_eq!(
        Ratio::from_ratio_const(0.8).scaled_by(0.5),
        Ratio::from_ratio_const(0.4)
    );
    assert_eq!((reverse_half * half), SignedRatio::from_ratio_const(-0.25));
    assert_f32_eq!(
        (AngularVelocity::from_degrees_per_second(360.0) / SampleRate::from_hertz(720.0))
            .as_degrees(),
        0.5
    );
    assert_f32_eq!(
        (Angle::from_degrees(0.5) * SampleRate::from_hertz(720.0)).as_degrees_per_second(),
        360.0
    );
    assert_f32_eq!(
        (Speed::from_meters_per_second(4.0) * VescSeconds::from_seconds(2.5)).as_meters(),
        10.0
    );
    assert_f32_eq!(
        (Distance::from_meters(10.0) / VescSeconds::from_seconds(2.5)).as_meters_per_second(),
        4.0
    );
    assert_f32_eq!(
        Frequency::from_hertz(20.0) * VescSeconds::from_seconds(0.25),
        5.0
    );
    assert_f32_eq!(
        SampleRate::from_hertz(720.0) * VescSeconds::from_seconds(0.5),
        360.0
    );
    assert_f32_eq!(
        Frequency::from_hertz(50.0) / SampleRate::from_hertz(200.0),
        0.25
    );
    assert_f32_eq!(
        SampleRate::from_hertz(200.0) / Frequency::from_hertz(50.0),
        4.0
    );
    assert_f32_eq!(
        AccelerationG::ONE
            .as_acceleration()
            .as_meters_per_second_squared(),
        STANDARD_GRAVITY_MPS2
    );
    assert_f32_eq!(Acceleration::STANDARD_GRAVITY.as_g().as_g(), 1.0);
    assert!((Acceleration::STANDARD_GRAVITY.excess_over_gravity_g()).abs() < 1.0e-6);
    assert_f32_eq!(
        Acceleration::from_meters_per_second_squared(f32::NAN).excess_over_gravity_g(),
        0.0
    );
    assert_f32_eq!(
        (Speed::from_meters_per_second(6.0) / VescSeconds::from_seconds(2.0))
            .as_meters_per_second_squared(),
        3.0
    );
    assert_f32_eq!(
        (Acceleration::from_meters_per_second_squared(3.0) * VescSeconds::from_seconds(2.0))
            .as_meters_per_second(),
        6.0
    );
    assert_f32_eq!(
        (VescSeconds::from_seconds(2.0) * Acceleration::from_meters_per_second_squared(3.0))
            .as_meters_per_second(),
        6.0
    );
    let gain = PropulsionGain::try_new(0.125).expect("valid propulsion gain");
    assert_f32_eq!(
        (gain * Current::from_amps(16.0)).as_meters_per_second_squared(),
        2.0
    );
    assert_f32_eq!(
        (Current::from_amps(16.0) * gain).as_meters_per_second_squared(),
        2.0
    );
    assert_f32_eq!(
        (Acceleration::from_meters_per_second_squared(2.0) / gain).as_amps(),
        16.0
    );
}

#[test]
fn exact_tick_conversion_rejects_rounding_and_overflow() {
    for ticks in [0, 1, 9_999, 10_000, 16_777_217, u32::MAX] {
        let span = TickDuration::from_ticks(ticks);
        assert_eq!(
            TickDuration::checked_from_duration(Duration::from(span)),
            Some(span)
        );
    }
    assert_eq!(
        TickDuration::checked_from_duration(Duration::from_nanos(100_001)),
        None
    );
    assert_eq!(
        TickDuration::checked_from_duration(Duration::new(429_496, 729_600_000)),
        None
    );
    assert_eq!(TickDuration::checked_from_duration(Duration::MAX), None);
}

#[test]
fn checked_elapsed_rejects_future_and_ambiguous_instants() {
    let now = SystemInstant::from_ticks(4);
    for (then, expected) in [
        (u32::MAX, Some(5)),
        (4, Some(0)),
        (5, None),
        (0x8000_0004, None),
        (0x8000_0005, Some(0x7fff_ffff)),
    ] {
        assert_eq!(
            now.checked_duration_since(SystemInstant::from_ticks(then)),
            expected.map(TickDuration::from_ticks)
        );
    }
}

#[test]
fn tick_deadlines_keep_strict_boundaries_and_firmware_rounding() {
    assert_eq!(TickDuration::RESOLUTION, Duration::from_micros(100));
    let start = SystemInstant::from_ticks(u32::MAX - 5_000);
    let second = TickDuration::saturating_from_secs(1);
    assert_eq!(
        SystemInstant::from_ticks(4_999).wrapping_duration_since(start),
        second
    );
    assert!(SystemInstant::from_ticks(5_000).wrapping_duration_since(start) > second);
    assert_eq!(
        SystemInstant::from_ticks(0)
            .wrapping_sub(TickDuration::saturating_from_secs(60))
            .as_ticks(),
        0_u32.wrapping_sub(600_000)
    );
    let delay = VescSeconds::from_seconds(0.000_19).saturating_to_ticks();
    assert_eq!(delay, TickDuration::from_ticks(1));
    assert_eq!(
        TickDuration::saturating_from_millis(750),
        TickDuration::from_ticks(7_500)
    );
    assert_eq!(
        TickDuration::from_ticks(u32::MAX).as_micros(),
        429_496_729_500
    );
    assert_eq!(size_of::<SystemInstant>(), size_of::<u32>());
    assert_eq!(size_of::<TickDuration>(), size_of::<u32>());
}

#[test]
fn tick_conversions_saturate_only_when_requested() {
    let max = TickDuration::from_ticks(u32::MAX);
    assert_eq!(TickDuration::saturating_from_secs(u32::MAX), max);
    assert_eq!(TickDuration::saturating_from_millis(u32::MAX), max);
    for seconds in [f32::NAN, f32::NEG_INFINITY, -1.0, 0.0, 0.000_099] {
        assert_eq!(
            VescSeconds::from_seconds(seconds).saturating_to_ticks(),
            TickDuration::ZERO
        );
    }
    for seconds in [f32::INFINITY, f32::MAX] {
        assert_eq!(
            VescSeconds::from_seconds(seconds).saturating_to_ticks(),
            max
        );
    }
}
