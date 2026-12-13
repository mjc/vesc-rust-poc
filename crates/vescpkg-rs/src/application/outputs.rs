//! Bounded event and telemetry records emitted by application updates.

/// Maximum records retained per update context.
pub const APP_OUTPUT_CAPACITY: usize = 4;

/// Compact application event record.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AppEvent {
    /// Application-defined event code.
    pub code: u16,
    /// Finite, application-defined associated value.
    pub value: f32,
}

/// Compact application telemetry record.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AppTelemetry {
    /// Application-defined metric key.
    pub key: u16,
    /// Finite metric value.
    pub value: f32,
}

/// Fixed-capacity, allocation-free output sink.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AppOutputs {
    events: [AppEvent; APP_OUTPUT_CAPACITY],
    telemetry: [AppTelemetry; APP_OUTPUT_CAPACITY],
    event_len: u8,
    telemetry_len: u8,
    dropped_events: u16,
    dropped_telemetry: u16,
}

impl AppOutputs {
    /// Create an empty fixed-capacity sink.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            events: [AppEvent {
                code: 0,
                value: 0.0,
            }; APP_OUTPUT_CAPACITY],
            telemetry: [AppTelemetry { key: 0, value: 0.0 }; APP_OUTPUT_CAPACITY],
            event_len: 0,
            telemetry_len: 0,
            dropped_events: 0,
            dropped_telemetry: 0,
        }
    }
    /// Store an event, counting it as dropped if full or non-finite.
    pub fn emit_event(&mut self, event: AppEvent) {
        if event.value.is_finite() && usize::from(self.event_len) < APP_OUTPUT_CAPACITY {
            if let Some(slot) = self.events.get_mut(usize::from(self.event_len)) {
                *slot = event;
            }
            self.event_len += 1;
        } else {
            self.dropped_events = self.dropped_events.saturating_add(1);
        }
    }
    /// Store a telemetry point, counting it as dropped if full or non-finite.
    pub fn record_telemetry(&mut self, point: AppTelemetry) {
        if point.value.is_finite() && usize::from(self.telemetry_len) < APP_OUTPUT_CAPACITY {
            if let Some(slot) = self.telemetry.get_mut(usize::from(self.telemetry_len)) {
                *slot = point;
            }
            self.telemetry_len += 1;
        } else {
            self.dropped_telemetry = self.dropped_telemetry.saturating_add(1);
        }
    }
    /// Return the retained event records in insertion order.
    #[must_use]
    pub fn events(&self) -> &[AppEvent] {
        self.events
            .get(..usize::from(self.event_len))
            .unwrap_or_default()
    }
    /// Return the retained telemetry points in insertion order.
    #[must_use]
    pub fn telemetry(&self) -> &[AppTelemetry] {
        self.telemetry
            .get(..usize::from(self.telemetry_len))
            .unwrap_or_default()
    }
    /// Return how many events could not be retained.
    #[must_use]
    pub const fn dropped_events(&self) -> u16 {
        self.dropped_events
    }
    /// Return how many telemetry points could not be retained.
    #[must_use]
    pub const fn dropped_telemetry(&self) -> u16 {
        self.dropped_telemetry
    }
    /// Clear retained records and overflow counts.
    pub fn clear(&mut self) {
        *self = Self::new();
    }
}

impl Default for AppOutputs {
    fn default() -> Self {
        Self::new()
    }
}
