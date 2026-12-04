use super::reverse_stop::ReverseStop;
use vescpkg_rs::prelude::{AngleDegrees, Distance, Rpm, TimestampTicks, VescSeconds};

#[test]
fn reverse_distance_enters_and_returns_through_smooth_progress() {
    let mut reverse = ReverseStop::new();
    let elapsed = VescSeconds::from_seconds(1.0 / 832.0);
    reverse.reset(Distance::from_meters(1.0));

    reverse.update(
        Distance::from_meters(0.97),
        Rpm::from_revolutions_per_minute(-500.0),
        AngleDegrees::ZERO,
        TimestampTicks::from_ticks(1),
        true,
        elapsed,
    );
    assert!(reverse.active());
    assert_eq!(reverse.setpoint(), AngleDegrees::ZERO);

    let mut distance = 0.97;
    for step in 1..=25 {
        distance -= 0.01;
        reverse.update(
            Distance::from_meters(distance),
            Rpm::from_revolutions_per_minute(-500.0),
            reverse.setpoint(),
            TimestampTicks::from_ticks(step),
            true,
            elapsed,
        );
    }
    assert!(reverse.setpoint().is_positive());
}

#[test]
fn disabled_reverse_stop_tracks_distance_without_activating() {
    let mut reverse = ReverseStop::new();
    reverse.update(
        Distance::from_meters(-1.0),
        Rpm::from_revolutions_per_minute(-1_000.0),
        AngleDegrees::ZERO,
        TimestampTicks::from_ticks(0),
        false,
        VescSeconds::from_seconds(1.0 / 832.0),
    );

    assert!(!reverse.active());
}

#[test]
fn reverse_stop_enters_below_minus_150_erpm_and_targets_13_degrees() {
    let mut reverse = ReverseStop::new();
    let elapsed = VescSeconds::from_seconds(1.0 / 832.0);
    reverse.reset(Distance::from_meters(1.0));

    reverse.update(
        Distance::from_meters(0.97),
        Rpm::from_revolutions_per_minute(-149.0),
        AngleDegrees::ZERO,
        TimestampTicks::from_ticks(1),
        true,
        elapsed,
    );
    assert!(!reverse.active());

    reverse.update(
        Distance::from_meters(0.94),
        Rpm::from_revolutions_per_minute(-151.0),
        AngleDegrees::ZERO,
        TimestampTicks::from_ticks(2),
        true,
        elapsed,
    );
    assert!(reverse.active());

    for step in 3..=3000 {
        reverse.update(
            Distance::from_meters(0.76),
            Rpm::from_revolutions_per_minute(-151.0),
            reverse.setpoint(),
            TimestampTicks::from_ticks(step),
            true,
            elapsed,
        );
    }
    assert!((reverse.setpoint().as_degrees() - 13.0).abs() < 0.05);
}

#[test]
fn reverse_stop_blocks_only_backward_push_start_when_enabled() {
    assert!(!ReverseStop::blocks_push_start(
        false,
        Rpm::from_revolutions_per_minute(-1_500.0)
    ));
    assert!(!ReverseStop::blocks_push_start(
        true,
        Rpm::from_revolutions_per_minute(1_500.0)
    ));
    assert!(ReverseStop::blocks_push_start(
        true,
        Rpm::from_revolutions_per_minute(-1_500.0)
    ));
}

#[test]
fn reverse_stop_should_enter_and_check_fault_cover_active_and_footpad_states() {
    let mut reverse = ReverseStop::new();
    let elapsed = VescSeconds::from_seconds(1.0 / 832.0);
    reverse.reset(Distance::from_meters(1.0));
    assert!(!reverse.should_enter(true));

    reverse.update(
        Distance::from_meters(0.97),
        Rpm::from_revolutions_per_minute(-500.0),
        AngleDegrees::ZERO,
        TimestampTicks::from_ticks(1),
        true,
        elapsed,
    );
    assert!(reverse.should_enter(true));
    assert!(!reverse.should_enter(false));
    assert_eq!(
        reverse.check_fault(false, TimestampTicks::from_ticks(1)),
        Some(crate::protocol::FloatOutBoyStopCondition::SwitchFull)
    );
    assert_eq!(
        reverse.check_fault(true, TimestampTicks::from_ticks(1)),
        None
    );

    for step in 2..=3000 {
        reverse.update(
            Distance::from_meters(0.79),
            Rpm::from_revolutions_per_minute(-500.0),
            reverse.setpoint(),
            TimestampTicks::from_ticks(step),
            true,
            elapsed,
        );
    }
    assert_eq!(
        reverse.check_fault(true, TimestampTicks::from_ticks(30_000)),
        Some(crate::protocol::FloatOutBoyStopCondition::ReverseStop)
    );
}
