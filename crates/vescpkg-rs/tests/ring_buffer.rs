//! Behavioral tests for the bounded ring buffer and rolling statistics helpers.

use vescpkg_rs::{MovingAverage, RingBuffer};

#[test]
fn ring_buffer_preserves_chronological_order_after_wraparound() {
    let mut buffer = RingBuffer::<_, 3>::new();
    assert_eq!(buffer.push("one"), None);
    assert_eq!(buffer.push("two"), None);
    assert_eq!(buffer.push("three"), None);
    assert!(buffer.is_full());
    assert_eq!(buffer.push("four"), Some("one"));
    assert_eq!(
        buffer.iter().copied().collect::<std::vec::Vec<_>>(),
        ["two", "three", "four"]
    );
    assert_eq!(buffer.oldest(), Some(&"two"));
    assert_eq!(buffer.latest(), Some(&"four"));
    assert_eq!(buffer.get(1), Some(&"three"));
    assert_eq!(buffer.get(3), None);
}

#[test]
fn ring_buffer_pop_oldest_reuses_space_and_clear_resets_state() {
    let mut buffer = RingBuffer::<_, 2>::new();
    assert_eq!(buffer.pop_oldest(), None);
    buffer.push(10);
    buffer.push(20);
    assert_eq!(buffer.pop_oldest(), Some(10));
    assert!(!buffer.is_full());
    assert_eq!(buffer.push(30), None);
    assert_eq!(
        buffer.iter().copied().collect::<std::vec::Vec<_>>(),
        [20, 30]
    );
    buffer.clear();
    assert!(buffer.is_empty());
    assert_eq!(buffer.len(), 0);
    assert_eq!(buffer.oldest(), None);
    assert_eq!(buffer.latest(), None);
}

#[test]
fn ring_buffer_iterator_supports_both_ends_and_exact_size() {
    let mut buffer = RingBuffer::<_, 4>::new();
    for value in 1..=4 {
        buffer.push(value);
    }
    let mut iter = buffer.iter();
    assert_eq!(iter.len(), 4);
    assert_eq!(iter.next(), Some(&1));
    assert_eq!(iter.next_back(), Some(&4));
    assert_eq!(iter.len(), 2);
    assert_eq!(iter.next_back(), Some(&3));
    assert_eq!(iter.next(), Some(&2));
    assert_eq!(iter.next(), None);
    assert_eq!(iter.next_back(), None);
}

#[test]
fn zero_and_one_capacity_ring_buffers_are_well_defined() {
    let mut zero = RingBuffer::<u8, 0>::new();
    assert_eq!(zero.capacity(), 0);
    assert!(zero.is_empty());
    assert!(zero.is_full());
    assert_eq!(zero.push(7), Some(7));
    assert_eq!(zero.pop_oldest(), None);
    assert_eq!(zero.iter().count(), 0);

    let mut one = RingBuffer::<u8, 1>::default();
    assert_eq!(one.push(7), None);
    assert_eq!(one.oldest(), Some(&7));
    assert_eq!(one.latest(), Some(&7));
    assert_eq!(one.push(8), Some(7));
    assert_eq!(one.pop_oldest(), Some(8));
}

#[test]
fn moving_average_tracks_rolling_mean_minimum_and_maximum() {
    let mut average = MovingAverage::<3>::new();
    assert_eq!(average.mean(), None);
    assert_eq!(average.push(1.0), Some(1.0));
    assert_eq!(average.push(2.0), Some(1.5));
    assert_eq!(average.push(6.0), Some(3.0));
    assert_eq!(average.min(), Some(1.0));
    assert_eq!(average.max(), Some(6.0));
    assert_eq!(average.push(8.0), Some(16.0 / 3.0));
    assert_eq!(average.min(), Some(2.0));
    assert_eq!(average.max(), Some(8.0));
    assert_eq!(average.len(), 3);
    average.clear();
    assert!(average.is_empty());
    assert_eq!(average.mean(), None);
    assert_eq!(average.min(), None);
    assert_eq!(average.max(), None);
}

#[test]
fn moving_average_ignores_nan_and_infinities() {
    let mut average = MovingAverage::<2>::new();
    assert_eq!(average.push(f32::NAN), None);
    assert_eq!(average.push(f32::INFINITY), None);
    assert_eq!(average.push(f32::NEG_INFINITY), None);
    assert_eq!(average.len(), 0);
    assert_eq!(average.push(4.0), Some(4.0));
    assert_eq!(average.push(f32::NAN), Some(4.0));
    assert_eq!(average.push(f32::INFINITY), Some(4.0));
    assert_eq!(average.len(), 1);
    assert_eq!(average.push(2.0), Some(3.0));
}

#[test]
fn moving_average_zero_and_one_capacity_are_well_defined() {
    let mut zero = MovingAverage::<0>::new();
    assert_eq!(zero.capacity(), 0);
    assert_eq!(zero.push(3.0), None);
    assert_eq!(zero.push(f32::NAN), None);
    assert_eq!(zero.mean(), None);

    let mut one = MovingAverage::<1>::default();
    assert_eq!(one.push(3.0), Some(3.0));
    assert_eq!(one.push(-1.0), Some(-1.0));
    assert_eq!(one.min(), Some(-1.0));
    assert_eq!(one.max(), Some(-1.0));
}
