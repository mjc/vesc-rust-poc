//! Public API checks for opt-in tire contact and wheel-speed mechanics.

use keel_sim::{
    AppliedLoads, ContactMode, ContactState, FrictionLimit, GradeProfile, Plant, PlantState,
    SurfaceFeature, TerrainProfile, TimeStep,
    units::{Angle, AngularVelocity, Distance, Force, Seconds, Speed, Torque},
};

fn state(position_m: f64, speed_mps: f64) -> PlantState {
    PlantState::try_new(
        Distance::from_meters(position_m),
        Speed::from_meters_per_second(speed_mps),
        Angle::ZERO,
        AngularVelocity::ZERO,
        Angle::ZERO,
        AngularVelocity::ZERO,
    )
    .expect("finite initial state")
}

fn loads(motor_nm: f64) -> AppliedLoads {
    AppliedLoads::try_new(
        Torque::from_newton_meters(motor_nm),
        Torque::ZERO,
        Force::ZERO,
    )
    .expect("finite applied loads")
}

fn limit(coefficient: f64) -> FrictionLimit {
    FrictionLimit::try_new(coefficient).expect("valid friction coefficient")
}

fn step_size(seconds: f64) -> TimeStep {
    TimeStep::try_new(Seconds::from_seconds(seconds)).expect("positive time step")
}

fn crest() -> Plant {
    let feature = SurfaceFeature::try_new(
        Distance::ZERO,
        Distance::from_meters(4.0),
        Distance::from_meters(0.1),
    )
    .expect("valid crest");
    let terrain =
        TerrainProfile::try_new(GradeProfile::flat(), Some(feature)).expect("valid crest terrain");
    Plant::default().with_terrain(terrain)
}

#[test]
fn rolling_contact_preserves_the_legacy_plant_path() {
    let plant = Plant::default();
    let initial = state(0.3, 3.0);
    let applied = loads(5.0);
    let dt = step_size(0.002);
    let contact = ContactState::try_new(plant, initial, limit(0.8)).unwrap();

    assert_eq!(contact.mode(), ContactMode::Rolling);
    assert_eq!(contact.wheel_speed(), initial.speed());
    assert_eq!(
        contact.evaluate(applied).unwrap(),
        plant.evaluate(initial, applied).unwrap()
    );
    assert_eq!(
        contact.observe(applied).unwrap(),
        plant.observe(initial, applied).unwrap()
    );
    assert_eq!(
        contact.step(applied, dt).unwrap().state(),
        plant.step(initial, applied, dt).unwrap(),
    );
}

#[test]
fn traction_limit_causes_wheel_slip_then_resticks_after_torque_release() {
    let plant = Plant::default();
    let surface = limit(0.2);
    let dt = step_size(0.002);
    let mut contact = ContactState::try_new(plant, state(0.0, 0.0), surface).unwrap();

    contact = contact.step(loads(100.0), dt).unwrap();
    assert_eq!(contact.mode(), ContactMode::Slipping);
    assert!(
        (contact.wheel_speed() - contact.state().speed())
            .as_meters_per_second()
            .abs()
            > 0.01,
        "wheel and ground speeds should diverge under torque beyond available traction"
    );
    let response = contact.evaluate(loads(100.0)).unwrap();
    let saturated_force = surface.coefficient() * response.normal().as_newtons();
    assert!(
        (response.friction().as_newtons().abs() - saturated_force).abs() < 1e-6,
        "slipping contact should use the available Coulomb friction"
    );

    let mut restuck = false;
    for _ in 0..250 {
        contact = contact.step(AppliedLoads::zero(), dt).unwrap();
        if contact.mode() == ContactMode::Rolling {
            restuck = true;
            break;
        }
    }

    assert!(
        restuck,
        "released wheel slip should decay back to static contact"
    );
    assert!(
        (contact.wheel_speed() - contact.state().speed())
            .as_meters_per_second()
            .abs()
            < 1e-6,
        "rolling contact should satisfy the no-slip speed constraint"
    );
}

#[test]
fn zero_speed_breakaway_friction_and_motion_mirror_with_torque_sign() {
    let plant = Plant::default();
    let surface = limit(0.2);
    let dt = step_size(0.002);
    let at_rest = state(0.0, 0.0);
    let positive = ContactState::try_new(plant, at_rest, surface).unwrap();
    let negative = ContactState::try_new(plant, at_rest, surface).unwrap();

    let positive_force = positive
        .evaluate(loads(100.0))
        .unwrap()
        .friction()
        .as_newtons();
    let negative_force = negative
        .evaluate(loads(-100.0))
        .unwrap()
        .friction()
        .as_newtons();
    assert!(positive_force > 0.0);
    assert!(negative_force < 0.0);
    assert!(
        (positive_force + negative_force).abs() < 1e-9,
        "zero-speed breakaway friction should reverse with motor torque: +{positive_force} N vs {negative_force} N"
    );

    let positive = positive.step(loads(100.0), dt).unwrap();
    let negative = negative.step(loads(-100.0), dt).unwrap();
    assert_eq!(positive.mode(), ContactMode::Slipping);
    assert_eq!(negative.mode(), ContactMode::Slipping);
    assert!(
        (positive.state().speed() + negative.state().speed())
            .as_meters_per_second()
            .abs()
            < 1e-9
    );
    assert!(
        (positive.wheel_speed() + negative.wheel_speed())
            .as_meters_per_second()
            .abs()
            < 1e-9
    );
}

#[test]
fn crest_flight_tracks_positive_gap_and_recontacts_the_surface() {
    let plant = crest();
    let mut contact = ContactState::try_new(plant, state(0.0, 7.0), limit(0.8)).unwrap();
    let dt = step_size(0.001);

    assert_eq!(contact.mode(), ContactMode::Airborne);
    let mut max_gap = contact.gap().as_meters();
    let mut halfway_gap = None;
    let mut peak_gap_at_65ms = None;
    let mut first_contact_at_ms = None;
    let mut first_contact_mode = None;
    let mut restuck_at_ms = None;
    for step in 1_usize..=1500 {
        contact = contact.step(AppliedLoads::zero(), dt).unwrap();
        if contact.mode() == ContactMode::Airborne {
            max_gap = max_gap.max(contact.gap().as_meters());
        } else if first_contact_at_ms.is_none() {
            first_contact_at_ms = Some(step);
            first_contact_mode = Some(contact.mode());
        }
        if step == 46 {
            halfway_gap = Some(contact.gap().as_meters());
        }
        if step == 65 {
            peak_gap_at_65ms = Some(contact.gap().as_meters());
        }
        if contact.mode() == ContactMode::Rolling {
            restuck_at_ms = Some(step);
            break;
        }
    }

    assert!(
        (max_gap - 0.002_319).abs() < 0.0002,
        "crest flight peak gap should match the 2.319 mm ballistic fixture, got {max_gap:.6} m"
    );
    let halfway_gap = halfway_gap.expect("flight should last through its midpoint");
    assert!(
        (halfway_gap - 0.001_771_55).abs() < 0.0002,
        "gap at 46 ms should be near the 1.772 mm ballistic value, got {halfway_gap:.6} m"
    );
    let peak_gap_at_65ms = peak_gap_at_65ms.expect("flight should pass the gap maximum");
    assert!(
        (peak_gap_at_65ms - 0.002_319).abs() < 0.0002,
        "gap near the 64.53 ms peak should be near 2.319 mm, got {peak_gap_at_65ms:.6} m"
    );
    let first_contact_at_ms =
        first_contact_at_ms.expect("wheel should meet the track again after the crest");
    assert!(first_contact_at_ms.abs_diff(92_usize) <= 2);
    let restuck_at_ms = restuck_at_ms.expect("recontact should settle back to rolling contact");
    assert_eq!(first_contact_mode, Some(ContactMode::Slipping));
    assert!(restuck_at_ms > first_contact_at_ms);
    assert!(contact.gap().as_meters().abs() < 1e-6);
    assert!(
        (contact.wheel_speed() - contact.state().speed())
            .as_meters_per_second()
            .abs()
            < 1e-6
    );
}

#[test]
#[expect(
    clippy::float_cmp,
    reason = "an airborne wheel must have exactly zero normal and friction forces"
)]
fn airborne_motor_torque_spins_wheel_without_tire_force_or_axle_kick() {
    let plant = crest();
    let initial = ContactState::try_new(plant, state(0.0, 7.0), limit(0.8)).unwrap();
    assert_eq!(initial.mode(), ContactMode::Airborne);
    let torque_nm = 100.0;
    let dt = step_size(0.002);
    let applied = loads(torque_nm);
    let before = initial.evaluate(applied).unwrap();
    assert_eq!(before.friction().as_newtons(), 0.0);
    assert_eq!(before.normal().as_newtons(), 0.0);
    let coasting_response = initial.evaluate(AppliedLoads::zero()).unwrap();
    assert_eq!(
        before.axle(),
        coasting_response.axle(),
        "motor torque with no tire contact should not directly accelerate the axle"
    );

    let coasting = initial.step(AppliedLoads::zero(), dt).unwrap();
    let driven = initial.step(applied, dt).unwrap();
    assert_eq!(driven.mode(), ContactMode::Airborne);
    assert_eq!(
        driven.evaluate(applied).unwrap().friction().as_newtons(),
        0.0
    );
    assert_eq!(driven.evaluate(applied).unwrap().normal().as_newtons(), 0.0);

    let radius = plant.board().radius().as_meters();
    let inertia = plant.board().wheel_inertia().as_kilogram_meters_squared();
    let expected_wheel_speed_delta = torque_nm * radius * dt.duration().as_seconds() / inertia;
    let actual_wheel_speed_delta =
        (driven.wheel_speed() - initial.wheel_speed()).as_meters_per_second();
    assert!(
        (actual_wheel_speed_delta - expected_wheel_speed_delta).abs() < 1e-9,
        "free wheel should gain Rω by τR/I·dt: expected {expected_wheel_speed_delta}, got {actual_wheel_speed_delta} m/s"
    );
    let axle_speed_delta = (driven.state().speed() - coasting.state().speed())
        .as_meters_per_second()
        .abs();
    assert!(
        axle_speed_delta < 1e-3,
        "wheel torque in flight should not cause a large axle-speed jump; delta={axle_speed_delta} m/s"
    );

    let observation = driven.observe(applied).unwrap();
    let expected_rotor_rate = driven.wheel_speed().as_meters_per_second() / radius
        - driven.state().deck_rate().as_radians_per_second();
    assert!((observation.rotor_rate().as_radians_per_second() - expected_rotor_rate).abs() < 1e-9);
    assert!(
        (observation.rotor_rate().as_radians_per_second()
            - driven.state().speed().as_meters_per_second() / radius)
            .abs()
            > 0.01,
        "free-spinning rotor observation should differ from the axle speed"
    );
}

#[test]
fn crest_contact_is_mirror_symmetric_and_stable_across_time_steps() {
    let plant = crest();
    let friction = limit(0.8);
    let mut forward = ContactState::try_new(plant, state(0.0, 7.0), friction).unwrap();
    let mut reverse = ContactState::try_new(plant, state(0.0, -7.0), friction).unwrap();
    let mut coarse = ContactState::try_new(plant, state(0.0, 7.0), friction).unwrap();
    let fine_dt = step_size(0.001);
    let coarse_dt = step_size(0.002);

    assert_eq!(forward.mode(), reverse.mode());
    for index in 0..100 {
        forward = forward.step(AppliedLoads::zero(), fine_dt).unwrap();
        reverse = reverse.step(AppliedLoads::zero(), fine_dt).unwrap();
        assert_eq!(forward.mode(), reverse.mode());
        assert!(
            (forward.state().position() + reverse.state().position())
                .as_meters()
                .abs()
                < 1e-9
        );
        assert!(
            (forward.state().speed() + reverse.state().speed())
                .as_meters_per_second()
                .abs()
                < 1e-9
        );
        assert!(
            (forward.wheel_speed() + reverse.wheel_speed())
                .as_meters_per_second()
                .abs()
                < 1e-9
        );
        assert!((forward.gap() - reverse.gap()).as_meters().abs() < 1e-9);
        if index % 2 == 0 {
            coarse = coarse.step(AppliedLoads::zero(), coarse_dt).unwrap();
        }
    }

    assert!(
        (forward.state().position() - coarse.state().position())
            .as_meters()
            .abs()
            < 0.005,
        "equivalent 100 ms runs should remain close across 1 ms and 2 ms steps"
    );
    assert_eq!(forward.mode(), coarse.mode());
    assert!(
        (forward.state().speed() - coarse.state().speed())
            .as_meters_per_second()
            .abs()
            < 0.05
    );
    assert!(
        (forward.wheel_speed() - coarse.wheel_speed())
            .as_meters_per_second()
            .abs()
            < 0.05
    );
    assert!(
        (forward.gap() - coarse.gap()).as_meters().abs() < 0.0005,
        "flight gap should converge across time steps"
    );
    assert!(forward.gap().as_meters().is_finite());
    assert!(reverse.gap().as_meters().is_finite());
}
