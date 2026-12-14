use super::{
    Acceleration, Angle, AngularAcceleration, AngularVelocity, Current, Curvature, Distance,
    Energy, Force, Mass, MomentOfInertia, Power, RotationalDamping, RotationalStiffness, Seconds,
    Speed, Torque,
};

macro_rules! assert_f64_eq {
    ($actual:expr, $expected:expr $(,)?) => {
        let actual: f64 = $actual;
        let expected: f64 = $expected;
        assert_eq!(actual.to_bits(), expected.to_bits());
    };
}

#[test]
fn scalar_constructors_and_accessors_round_trip() {
    assert_f64_eq!(Mass::from_kilograms(82.5).as_kilograms(), 82.5);
    assert_f64_eq!(Distance::from_meters(12.25).as_meters(), 12.25);
    assert_f64_eq!(
        Speed::from_meters_per_second(7.5).as_meters_per_second(),
        7.5
    );
    assert_f64_eq!(
        Acceleration::from_meters_per_second_squared(9.81).as_meters_per_second_squared(),
        9.81
    );
    assert_f64_eq!(Angle::from_radians(1.25).as_radians(), 1.25);
    assert_f64_eq!(
        AngularVelocity::from_radians_per_second(3.5).as_radians_per_second(),
        3.5
    );
    assert_f64_eq!(
        AngularAcceleration::from_radians_per_second_squared(-4.25).as_radians_per_second_squared(),
        -4.25
    );
    assert_f64_eq!(Curvature::from_per_meter(0.5).as_per_meter(), 0.5);
    assert_f64_eq!(Force::from_newtons(150.0).as_newtons(), 150.0);
    assert_f64_eq!(Torque::from_newton_meters(24.0).as_newton_meters(), 24.0);
    assert_f64_eq!(
        MomentOfInertia::from_kilogram_meters_squared(0.08).as_kilogram_meters_squared(),
        0.08
    );
    assert_f64_eq!(
        RotationalStiffness::from_newton_meters_per_radian(320.0).as_newton_meters_per_radian(),
        320.0
    );
    assert_f64_eq!(
        RotationalDamping::from_newton_meter_seconds_per_radian(14.0)
            .as_newton_meter_seconds_per_radian(),
        14.0
    );
    assert_f64_eq!(Current::from_amps(45.0).as_amps(), 45.0);
    assert_f64_eq!(Energy::from_joules(3600.0).as_joules(), 3600.0);
    assert_f64_eq!(Power::from_watts(1200.0).as_watts(), 1200.0);
    assert_f64_eq!(Seconds::from_seconds(0.004).as_seconds(), 0.004);
}

#[test]
fn degree_radian_and_millisecond_second_conversions() {
    let quarter_turn = Angle::from_degrees(90.0);
    assert!((quarter_turn.as_radians() - core::f64::consts::FRAC_PI_2).abs() < 1e-15);
    assert!((Angle::from_radians(core::f64::consts::PI).as_degrees() - 180.0).abs() < 1e-13);

    let spin = AngularVelocity::from_degrees_per_second(180.0);
    assert!((spin.as_radians_per_second() - core::f64::consts::PI).abs() < 1e-15);
    assert!(
        (AngularVelocity::from_radians_per_second(core::f64::consts::TAU).as_degrees_per_second()
            - 360.0)
            .abs()
            < 1e-12
    );

    let dt = Seconds::from_milliseconds(250.0);
    assert_f64_eq!(dt.as_seconds(), 0.25);
    assert_f64_eq!(Seconds::from_seconds(1.5).as_milliseconds(), 1500.0);
}

#[test]
fn scalar_ops_predicates_and_extrema() {
    let a = Force::from_newtons(-12.0);
    let b = Force::from_newtons(5.0);

    assert!(Force::ZERO.is_zero());
    assert!(!a.is_zero());
    assert!(a.is_negative());
    assert!(!a.is_positive());
    assert!(b.is_positive());
    assert!(!b.is_negative());
    assert!(a.is_finite());
    assert!(!Force::from_newtons(f64::NAN).is_finite());

    assert_f64_eq!(a.abs().as_newtons(), 12.0);
    assert_f64_eq!(a.signum(), -1.0);
    assert_f64_eq!(Force::ZERO.signum(), 1.0);
    assert_f64_eq!(b.signum(), 1.0);

    assert_f64_eq!(a.min(b).as_newtons(), -12.0);
    assert_f64_eq!(a.max(b).as_newtons(), 5.0);

    let lo = Force::from_newtons(-5.0);
    let hi = Force::from_newtons(10.0);
    assert_f64_eq!(a.clamp(lo, hi).as_newtons(), -5.0);
    assert_f64_eq!(b.clamp(lo, hi).as_newtons(), 5.0);
    assert_f64_eq!(Force::from_newtons(25.0).clamp(lo, hi).as_newtons(), 10.0);
    // Inverted bounds should not panic.
    assert_f64_eq!(a.clamp(hi, lo).as_newtons(), -5.0);

    let mut acc = a + b;
    assert_f64_eq!(acc.as_newtons(), -7.0);
    acc += Force::from_newtons(10.0);
    assert_f64_eq!(acc.as_newtons(), 3.0);
    acc -= Force::from_newtons(1.0);
    assert_f64_eq!(acc.as_newtons(), 2.0);
    assert_f64_eq!((acc - Force::from_newtons(5.0)).as_newtons(), -3.0);
    assert_f64_eq!((-acc).as_newtons(), -2.0);

    assert_f64_eq!((acc * 3.0).as_newtons(), 6.0);
    assert_f64_eq!((2.5 * acc).as_newtons(), 5.0);
    acc *= 4.0;
    assert_f64_eq!(acc.as_newtons(), 8.0);
    assert_f64_eq!((acc / 2.0).as_newtons(), 4.0);
    acc /= 4.0;
    assert_f64_eq!(acc.as_newtons(), 2.0);
    assert_f64_eq!(Force::from_newtons(10.0) / acc, 5.0);
}

#[test]
fn conversions_from_f32_units_preserve_si_values() {
    let d: Distance = crate::Distance::from_meters(12.5).into();
    assert_f64_eq!(d.as_meters(), 12.5);

    let v: Speed = crate::Speed::from_meters_per_second(6.25).into();
    assert_f64_eq!(v.as_meters_per_second(), 6.25);

    let a: Acceleration = crate::Acceleration::from_meters_per_second_squared(3.5).into();
    assert_f64_eq!(a.as_meters_per_second_squared(), 3.5);

    let src_angle = crate::Angle::from_degrees(90.0);
    let angle: Angle = src_angle.into();
    assert_f64_eq!(angle.as_radians(), f64::from(src_angle.as_radians()));

    let src_omega = crate::AngularVelocity::from_degrees_per_second(180.0);
    let omega: AngularVelocity = src_omega.into();
    assert_f64_eq!(
        omega.as_radians_per_second(),
        f64::from(src_omega.as_radians_per_second())
    );

    let torque: Torque = crate::Torque::from_newton_meters(18.5).into();
    assert_f64_eq!(torque.as_newton_meters(), 18.5);

    let current: Current = crate::Current::from_amps(32.0).into();
    assert_f64_eq!(current.as_amps(), 32.0);

    let src_energy = crate::Energy::from_watt_hours(2.0);
    let energy: Energy = src_energy.into();
    assert_f64_eq!(energy.as_joules(), 7200.0);

    let power: Power = crate::Power::from_watts(850.0).into();
    assert_f64_eq!(power.as_watts(), 850.0);

    let secs: Seconds = crate::VescSeconds::from_seconds(0.125).into();
    assert_f64_eq!(secs.as_seconds(), 0.125);
}

#[test]
fn dimensional_algebra_matches_si_physics() {
    let dt = Seconds::from_seconds(0.5);
    let speed = Speed::from_meters_per_second(10.0);
    let distance = Distance::from_meters(5.0);
    assert_f64_eq!((speed * dt).as_meters(), 5.0);
    assert_f64_eq!((dt * speed).as_meters(), 5.0);
    assert_f64_eq!((distance / dt).as_meters_per_second(), 10.0);

    let accel = Acceleration::from_meters_per_second_squared(4.0);
    assert_f64_eq!((accel * dt).as_meters_per_second(), 2.0);
    assert_f64_eq!((dt * accel).as_meters_per_second(), 2.0);
    assert_f64_eq!((speed / dt).as_meters_per_second_squared(), 20.0);

    let omega = AngularVelocity::from_radians_per_second(6.0);
    let theta = Angle::from_radians(3.0);
    assert_f64_eq!((omega * dt).as_radians(), 3.0);
    assert_f64_eq!((dt * omega).as_radians(), 3.0);
    assert_f64_eq!((theta / dt).as_radians_per_second(), 6.0);

    let alpha = AngularAcceleration::from_radians_per_second_squared(8.0);
    assert_f64_eq!((alpha * dt).as_radians_per_second(), 4.0);
    assert_f64_eq!((dt * alpha).as_radians_per_second(), 4.0);
    assert_f64_eq!((omega / dt).as_radians_per_second_squared(), 12.0);

    let mass = Mass::from_kilograms(80.0);
    let force = Force::from_newtons(320.0);
    assert_f64_eq!((mass * accel).as_newtons(), 320.0);
    assert_f64_eq!((accel * mass).as_newtons(), 320.0);
    assert_f64_eq!((force / mass).as_meters_per_second_squared(), 4.0);

    let lever_arm = Distance::from_meters(0.25);
    let torque = Torque::from_newton_meters(80.0);
    assert_f64_eq!((torque / lever_arm).as_newtons(), 320.0);
    assert_f64_eq!((force * lever_arm).as_newton_meters(), 80.0);
    assert_f64_eq!((lever_arm * force).as_newton_meters(), 80.0);

    assert_f64_eq!((speed / lever_arm).as_radians_per_second(), 40.0);
    assert_f64_eq!((omega * lever_arm).as_meters_per_second(), 1.5);
    assert_f64_eq!((lever_arm * omega).as_meters_per_second(), 1.5);

    let k_theta = RotationalStiffness::from_newton_meters_per_radian(15.0);
    assert_f64_eq!((k_theta * theta).as_newton_meters(), 45.0);
    assert_f64_eq!((theta * k_theta).as_newton_meters(), 45.0);

    let c_theta = RotationalDamping::from_newton_meter_seconds_per_radian(2.5);
    assert_f64_eq!((c_theta * omega).as_newton_meters(), 15.0);
    assert_f64_eq!((omega * c_theta).as_newton_meters(), 15.0);

    let inertia = MomentOfInertia::from_kilogram_meters_squared(4.0);
    assert_f64_eq!((torque / inertia).as_radians_per_second_squared(), 20.0);
    assert_f64_eq!((inertia * alpha).as_newton_meters(), 32.0);
    assert_f64_eq!((alpha * inertia).as_newton_meters(), 32.0);

    assert_f64_eq!((force * speed).as_watts(), 3200.0);
    assert_f64_eq!((speed * force).as_watts(), 3200.0);

    assert_f64_eq!((torque * omega).as_watts(), 480.0);
    assert_f64_eq!((omega * torque).as_watts(), 480.0);

    let power = Power::from_watts(500.0);
    let energy = Energy::from_joules(250.0);
    assert_f64_eq!((power * dt).as_joules(), 250.0);
    assert_f64_eq!((dt * power).as_joules(), 250.0);
    assert_f64_eq!((energy / dt).as_watts(), 500.0);

    let kappa = Curvature::from_per_meter(0.25);
    let radius = Distance::from_meters(2.0);
    assert_f64_eq!(kappa * radius, 0.5);
    assert_f64_eq!(radius * kappa, 0.5);
}

#[cfg(feature = "std")]
#[test]
fn std_trigonometry_helpers_work_in_radians() {
    let angle = Angle::from_degrees(30.0);
    assert!((angle.sin() - 0.5).abs() < 1e-15);
    assert!((angle.cos() - (3.0_f64.sqrt() * 0.5)).abs() < 1e-15);

    let (s, c) = angle.sin_cos();
    assert_f64_eq!(s, angle.sin());
    assert_f64_eq!(c, angle.cos());

    let recovered = Angle::asin(0.5);
    assert!((recovered.as_degrees() - 30.0).abs() < 1e-13);
}
