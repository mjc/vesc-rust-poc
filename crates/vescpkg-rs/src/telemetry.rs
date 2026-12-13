//! Allocation-free typed telemetry and event sink primitives.
#![forbid(unsafe_code)]

/// Convert a supported package value into a telemetry scalar.
pub trait MetricValue: Copy {
    /// Return this value as a telemetry `f32`.
    fn as_telemetry_f32(self) -> f32;
}

macro_rules! metric_value {
    ($($type:ty => $expr:expr),* $(,)?) => {$ (
        impl MetricValue for $type {
            fn as_telemetry_f32(self) -> f32 { ($expr)(self) }
        }
    )*};
}
metric_value!(f32 => |v| v, bool => |v| if v { 1.0 } else { 0.0 });
impl MetricValue for u8 {
    fn as_telemetry_f32(self) -> f32 {
        f32::from(self)
    }
}
impl MetricValue for u16 {
    fn as_telemetry_f32(self) -> f32 {
        f32::from(self)
    }
}
impl MetricValue for i16 {
    fn as_telemetry_f32(self) -> f32 {
        f32::from(self)
    }
}
impl MetricValue for i32 {
    #[allow(
        clippy::cast_precision_loss,
        reason = "telemetry values intentionally use f32 precision"
    )]
    fn as_telemetry_f32(self) -> f32 {
        self as f32
    }
}
impl MetricValue for u32 {
    #[allow(
        clippy::cast_precision_loss,
        reason = "telemetry values intentionally use f32 precision"
    )]
    fn as_telemetry_f32(self) -> f32 {
        self as f32
    }
}
macro_rules! metric_getter { ($($type:ty => $getter:expr),* $(,)?) => {$ (
    impl MetricValue for $type { fn as_telemetry_f32(self) -> f32 { ($getter)(self) } }
)*}; }
metric_getter!(crate::ElectricalSpeed => |v: crate::ElectricalSpeed| v.as_revolutions_per_minute(), crate::MechanicalSpeed => |v: crate::MechanicalSpeed| v.as_revolutions_per_minute(), crate::Rpm => |v: crate::Rpm| v.as_revolutions_per_minute(), crate::Voltage => |v: crate::Voltage| v.as_volts(), crate::InputVoltage => |v: crate::InputVoltage| v.voltage().as_volts(), crate::Current => |v: crate::Current| v.as_amps(), crate::TotalMotorCurrent => |v: crate::TotalMotorCurrent| v.current().as_amps(), crate::InputCurrent => |v: crate::InputCurrent| v.current().as_amps(), crate::DutyCycle => |v: crate::DutyCycle| v.as_ratio(), crate::MosfetTemperature => |v: crate::MosfetTemperature| v.as_degrees_celsius(), crate::MotorTemperature => |v: crate::MotorTemperature| v.as_degrees_celsius(), crate::Temperature => |v: crate::Temperature| v.as_degrees_celsius(), crate::BatteryLevel => |v: crate::BatteryLevel| v.as_fraction(), crate::Angle => |v: crate::Angle| v.as_radians(), crate::AngularVelocity => |v: crate::AngularVelocity| v.as_radians_per_second(), crate::Acceleration => |v: crate::Acceleration| v.as_meters_per_second_squared());

/// Metadata describing one telemetry field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TelemetryFieldMeta {
    /// Stable field identifier.
    pub id: u16,
    /// Field name.
    pub name: &'static str,
    /// Unit label.
    pub unit: &'static str,
}

/// Metadata describing one event variant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EventVariantMeta {
    /// Stable event identifier.
    pub id: u16,
    /// Event name.
    pub name: &'static str,
}

/// Schema for a typed telemetry record.
pub trait TelemetrySchema: Sized {
    /// Declared telemetry fields.
    const FIELDS: &'static [TelemetryFieldMeta];
}

/// A telemetry record that can be cleared and copied into application outputs.
pub trait TelemetryFlush: TelemetrySchema + Default {
    /// Clear all recorded values.
    fn clear(&mut self);
    /// Append recorded values to the output sink.
    fn flush_to_outputs(&self, outputs: &mut crate::AppOutputs);
}

impl TelemetrySchema for () {
    const FIELDS: &'static [TelemetryFieldMeta] = &[];
}
impl TelemetryFlush for () {
    fn clear(&mut self) {}
    fn flush_to_outputs(&self, _outputs: &mut crate::AppOutputs) {}
}

/// Schema for a typed event.
pub trait EventSchema: Copy {
    /// Declared event variants.
    const VARIANTS: &'static [EventVariantMeta];

    /// Return this event's stable identifier.
    fn event_id(self) -> u16;
}

/// An event variant with a stable display name and scalar value.
pub trait EventRecord: EventSchema {
    /// Return this event's stable name.
    fn event_name(self) -> &'static str;
    /// Return this event's associated scalar value.
    fn event_value(self) -> f32;
}

/// Single-value telemetry storage with no allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MetricSlot<T: Copy>(Option<T>);

impl<T: Copy> Default for MetricSlot<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy> MetricSlot<T> {
    /// Create an empty slot.
    #[must_use]
    pub const fn new() -> Self {
        Self(None)
    }

    /// Store a value, replacing any prior value.
    pub fn set(&mut self, value: T) {
        self.0 = Some(value);
    }

    /// Read the current value without clearing it.
    #[must_use]
    pub const fn get(&self) -> Option<T> {
        self.0
    }

    /// Read and clear the current value.
    pub fn take(&mut self) -> Option<T> {
        self.0.take()
    }

    /// Clear the current value.
    pub fn clear(&mut self) {
        self.0 = None;
    }

    /// Whether a value is present.
    #[must_use]
    pub const fn is_set(&self) -> bool {
        self.0.is_some()
    }
}

/// Behavior when an event queue is full.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OverflowPolicy {
    /// Reject the new event.
    DropNewest,
    /// Evict the oldest event and retain the new one.
    OverwriteOldest,
}

/// Fixed-capacity chronological event queue.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EventQueue<E: Copy, const N: usize> {
    entries: [Option<E>; N],
    head: usize,
    len: usize,
    policy: OverflowPolicy,
    dropped: u32,
}

impl<E: Copy, const N: usize> EventQueue<E, N> {
    /// Create an empty queue with the selected overflow behavior.
    #[must_use]
    pub const fn new(policy: OverflowPolicy) -> Self {
        Self {
            entries: [None; N],
            head: 0,
            len: 0,
            policy,
            dropped: 0,
        }
    }

    /// Enqueue an event, returning whether it was retained.
    pub fn emit(&mut self, event: E) -> bool {
        if N == 0 {
            self.dropped = self.dropped.saturating_add(1);
            return false;
        }
        if self.len == N {
            self.dropped = self.dropped.saturating_add(1);
            if self.policy == OverflowPolicy::DropNewest {
                return false;
            }
            self.head = (self.head + 1) % N;
            self.len -= 1;
        }
        let index = (self.head + self.len) % N;
        if let Some(slot) = self.entries.get_mut(index) {
            *slot = Some(event);
        }
        self.len += 1;
        true
    }

    /// Remove the oldest event.
    pub fn pop(&mut self) -> Option<E> {
        if self.len == 0 {
            return None;
        }
        let event = self.entries.get_mut(self.head).and_then(Option::take);
        self.head = (self.head + 1) % N;
        self.len -= 1;
        event
    }

    /// Number of queued events.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Whether the queue is empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Queue capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Number of events discarded since construction or the last clear.
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Remove all events and reset the drop counter.
    pub fn clear(&mut self) {
        self.entries = [None; N];
        self.head = 0;
        self.len = 0;
        self.dropped = 0;
    }

    /// Iterate over queued events from oldest to newest.
    pub fn iter(&self) -> impl Iterator<Item = E> + '_ {
        (0..self.len).filter_map(|offset| {
            self.entries
                .get((self.head + offset) % N)
                .copied()
                .flatten()
        })
    }

    /// Copy queued named events into an application output sink.
    pub fn flush_to_outputs(&self, outputs: &mut crate::AppOutputs)
    where
        E: EventRecord,
    {
        for event in self.iter() {
            outputs.notify_named(event.event_id(), event.event_name(), event.event_value());
        }
    }
}

impl<E: Copy, const N: usize> Default for EventQueue<E, N> {
    fn default() -> Self {
        Self::new(OverflowPolicy::DropNewest)
    }
}
