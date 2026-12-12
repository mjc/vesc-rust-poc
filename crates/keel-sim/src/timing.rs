//! Separate delay lines for sampled sensors and the realized current.
#[cfg(test)]
mod tests;

#[derive(Clone, Debug)]
struct Delay<T, const N: usize> {
    slots: [Option<T>; N],
    next: usize,
}

impl<T: Copy, const N: usize> Default for Delay<T, N> {
    fn default() -> Self {
        Self {
            slots: [None; N],
            next: 0,
        }
    }
}

impl<T, const N: usize> Delay<T, N> {
    fn push(&mut self, input: Option<T>) -> Option<T> {
        if N == 0 {
            return input;
        }
        let old = core::mem::replace(&mut self.slots[self.next], input);
        self.next += 1;
        if self.next == N {
            self.next = 0;
        }
        old
    }
}

/// A measurement with its original acquisition tick.
#[derive(Clone, Copy, Debug)]
pub struct Reading<T> {
    /// Hardware reading at capture time.
    pub value: T,
    /// Acquisition tick in the caller's timebase.
    pub tick: u32,
}

impl<T> Reading<T> {
    /// Elapsed ticks assuming less than one full clock period between readings.
    #[must_use]
    pub fn age(&self, now: u32) -> u32 {
        now.wrapping_sub(self.tick)
    }
}

/// One independently delayed measurement channel. N is a count of simulation
/// steps. Use the acquisition tick to measure age under timing jitter.
#[derive(Clone, Debug)]
pub struct Sensor<T, const N: usize> {
    line: Delay<Reading<T>, N>,
    latest: Option<Reading<T>>,
}

impl<T: Copy, const N: usize> Default for Sensor<T, N> {
    fn default() -> Self {
        Self {
            line: Delay::default(),
            latest: None,
        }
    }
}

impl<T: Copy, const N: usize> Sensor<T, N> {
    /// Call once per step, passing None when acquisition stalls. Old readings
    /// retain their original timestamp, even when an identical value repeats.
    pub fn sample(&mut self, tick: u32, value: Option<T>) -> Option<Reading<T>> {
        let capture = value.map(|value| Reading { value, tick });
        if let Some(arrived) = self.line.push(capture) {
            self.latest = Some(arrived);
        }
        self.latest
    }
}

/// Delayed first-order motor response, initially at rest.
#[derive(Clone, Debug, Default)]
pub struct Drive<const N: usize> {
    commands: Delay<f64, N>,
    current: f64,
}

/// Current delivered over one interval of constant authority and demand.
#[derive(Clone, Copy, Debug)]
pub struct Delivered {
    /// Mean current for computing mechanical impulse (A).
    pub mean: f64,
    /// Current at the end of the interval (A).
    pub end: f64,
    /// The delayed target or starting current exceeded instantaneous authority.
    pub limited: bool,
}

impl<const N: usize> Drive<N> {
    /// Advance by dt seconds. Limits are the signed feasible interval in
    /// amps at the motor now, independent of limits at command issue time.
    /// This ideal hard limit omits firmware modulation and winding transients.
    /// Invalid inputs reject the step without consuming queued commands.
    pub fn advance(
        &mut self,
        request: f64,
        limits: (f64, f64),
        dt: f64,
        lag: f64,
    ) -> Option<Delivered> {
        let (min, max) = limits;
        if ![request, min, max, dt, lag].into_iter().all(f64::is_finite)
            || min > 0.0
            || max < 0.0
            || dt <= 0.0
            || lag < 0.0
            || !(max - min).is_finite()
        {
            return None;
        }
        let delayed = self.commands.push(Some(request)).unwrap_or_default();
        let start = self.current.clamp(min, max);
        let target = delayed.clamp(min, max);
        let limited = !(min..=max).contains(&delayed) || !(min..=max).contains(&self.current);
        // Exact integral of the step response. The series avoids losing the
        // entire mean increment when dt is tiny relative to the time constant.
        let ratio = if lag == 0.0 { f64::INFINITY } else { dt / lag };
        let gain = -(-ratio).exp_m1();
        let mean_gain = if ratio < 1e-5 {
            ratio * (0.5 - ratio / 6.0)
        } else {
            1.0 - gain / ratio
        };
        let at = |weight: f64| (start + (target - start) * weight).clamp(min, max);
        self.current = at(gain);
        Some(Delivered {
            mean: at(mean_gain),
            end: self.current,
            limited,
        })
    }
}
