//! Behavioral coverage for the Phase 1 clock, readings, telemetry, and events.

use core::time::Duration;

use vescpkg_rs::{
    EventQueue, MetricSlot, OverflowPolicy, PeriodicClock, ReadingExt, Sample, SchedulePolicy,
    TimestampTicks, Unavailable, duration_from_10khz_ticks,
};

#[test]
fn converts_ticks_at_ten_kilohertz() {
    assert_eq!(
        duration_from_10khz_ticks(25_025),
        Duration::from_millis(2_502).saturating_add(Duration::from_micros(500))
    );
}

#[test]
fn periodic_clock_seeds_and_accumulates_across_wraparound() {
    let mut clock = PeriodicClock::new();
    let first = clock.advance_ticks(
        TimestampTicks::from_ticks(u32::MAX - 499),
        Duration::from_millis(100),
        SchedulePolicy::FixedDelay,
    );
    assert_eq!(first.delta, Duration::ZERO);
    assert_eq!(first.sequence, 1);
    let wrapped = clock.advance_ticks(
        TimestampTicks::from_ticks(500),
        Duration::from_millis(100),
        SchedulePolicy::FixedDelay,
    );
    assert_eq!(wrapped.delta, Duration::from_millis(100));
    assert_eq!(wrapped.sequence, 2);
    assert!(wrapped.elapsed > first.elapsed);
}

#[test]
fn fixed_rate_reports_full_missed_periods() {
    let mut clock = PeriodicClock::new();
    let period = Duration::from_millis(100);
    let _ = clock.advance_ticks(
        TimestampTicks::from_ticks(1),
        period,
        SchedulePolicy::FixedRate,
    );
    let on_time = clock.advance_ticks(
        TimestampTicks::from_ticks(1_001),
        period,
        SchedulePolicy::FixedRate,
    );
    assert_eq!(on_time.missed_deadlines, 0);
    let late = clock.advance_ticks(
        TimestampTicks::from_ticks(3_001),
        period,
        SchedulePolicy::FixedRate,
    );
    assert_eq!(late.missed_deadlines, 1);
}

#[test]
fn nominal_clock_first_tick_uses_nominal_elapsed() {
    let mut clock = PeriodicClock::new();
    let first = clock.advance_nominal(Duration::from_millis(25));
    let second = clock.advance_nominal(Duration::from_millis(25));
    assert_eq!(first.elapsed, Duration::from_millis(25));
    assert_eq!(first.delta, Duration::ZERO);
    assert_eq!(second.elapsed, Duration::from_millis(50));
    assert_eq!(second.delta, Duration::from_millis(25));
}

#[test]
fn sample_age_and_reading_extensions_are_wrap_safe() {
    let now = TimestampTicks::from_ticks(50);
    let sample = Sample::new(17_u8, TimestampTicks::from_ticks(u32::MAX - 49));
    assert_eq!(sample.age_at(now), Duration::from_millis(10));
    assert!(sample.is_fresh_at(now, Duration::from_millis(10)));
    let reading: Result<_, Unavailable> = Ok(sample);
    assert_eq!(
        reading.fresh_value(now, Duration::from_millis(10)),
        Some(17)
    );
    let reading: Result<Sample<u8>, _> = Err(Unavailable::NotReady);
    assert_eq!(reading.value(), None);
}

#[test]
fn metric_slot_stores_takes_and_clears_values() {
    let mut slot = MetricSlot::new();
    assert!(!slot.is_set());
    slot.set(4_u16);
    assert_eq!(slot.get(), Some(4));
    assert_eq!(slot.take(), Some(4));
    slot.set(5);
    slot.clear();
    assert_eq!(slot.get(), None);
}

#[test]
fn event_queue_drop_newest_preserves_chronological_contents() {
    let mut queue = EventQueue::<u8, 2>::new(OverflowPolicy::DropNewest);
    assert!(queue.emit(1));
    assert!(queue.emit(2));
    assert!(!queue.emit(3));
    assert_eq!(queue.dropped(), 1);
    assert_eq!(queue.iter().collect::<Vec<_>>(), [1, 2]);
}

#[test]
fn event_queue_overwrite_oldest_and_zero_capacity() {
    let mut queue = EventQueue::<u8, 2>::new(OverflowPolicy::OverwriteOldest);
    for event in [1, 2, 3] {
        assert!(queue.emit(event));
    }
    assert_eq!(queue.pop(), Some(2));
    assert_eq!(queue.pop(), Some(3));
    assert_eq!(queue.dropped(), 1);
    let mut empty = EventQueue::<u8, 0>::new(OverflowPolicy::OverwriteOldest);
    assert!(!empty.emit(1));
    assert_eq!(empty.dropped(), 1);
    assert_eq!(empty.pop(), None);
    assert_eq!(empty.capacity(), 0);
}
