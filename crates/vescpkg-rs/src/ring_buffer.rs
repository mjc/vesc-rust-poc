//! Fixed-capacity, allocation-free buffers for embedded telemetry and statistics.
#![forbid(unsafe_code)]

use core::iter::FusedIterator;

/// A bounded FIFO that keeps the newest N values in chronological order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RingBuffer<T, const N: usize> {
    entries: [Option<T>; N],
    head: usize,
    len: usize,
}

impl<T, const N: usize> RingBuffer<T, N> {
    /// Creates an empty ring buffer with capacity N.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            entries: [const { None }; N],
            head: 0,
            len: 0,
        }
    }

    /// Adds value as the newest item and returns any item evicted from the front.
    ///
    /// A zero-capacity buffer cannot retain values and returns Some(value).
    pub fn push(&mut self, value: T) -> Option<T> {
        if N == 0 {
            return Some(value);
        }
        if self.len == N {
            let evicted = self
                .entries
                .get_mut(self.head)
                .and_then(|slot| slot.replace(value));
            self.head = Self::next_index(self.head);
            evicted
        } else {
            let index = self.physical_index(self.len);
            if let Some(slot) = self.entries.get_mut(index) {
                *slot = Some(value);
                self.len += 1;
            } else {
                return Some(value);
            }
            None
        }
    }

    /// Removes and returns the oldest item, if the buffer is nonempty.
    pub fn pop_oldest(&mut self) -> Option<T> {
        if self.len == 0 {
            return None;
        }
        let value = self.entries.get_mut(self.head).and_then(Option::take);
        self.head = Self::next_index(self.head);
        self.len -= 1;
        value
    }

    /// Returns the oldest item, if present.
    #[must_use]
    pub fn oldest(&self) -> Option<&T> {
        self.get(0)
    }

    /// Returns the newest item, if present.
    #[must_use]
    pub fn latest(&self) -> Option<&T> {
        self.len.checked_sub(1).and_then(|index| self.get(index))
    }

    /// Returns the item at chronological index, where zero is the oldest.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<&T> {
        if index >= self.len {
            return None;
        }
        self.entries
            .get(self.physical_index(index))
            .and_then(Option::as_ref)
    }

    /// Returns the number of stored items.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns whether the buffer contains no items.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns whether the buffer has reached its capacity.
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.len == N
    }

    /// Returns the buffer's fixed capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Removes every item from the buffer.
    pub fn clear(&mut self) {
        for entry in &mut self.entries {
            *entry = None;
        }
        self.head = 0;
        self.len = 0;
    }

    /// Returns an iterator from oldest to newest.
    #[must_use]
    pub const fn iter(&self) -> RingBufferIter<'_, T, N> {
        RingBufferIter {
            buffer: self,
            front: 0,
            back: self.len,
        }
    }

    fn physical_index(&self, logical_index: usize) -> usize {
        let until_wrap = N - self.head;
        if logical_index >= until_wrap {
            logical_index - until_wrap
        } else {
            self.head + logical_index
        }
    }

    fn next_index(index: usize) -> usize {
        if index + 1 == N { 0 } else { index + 1 }
    }
}

impl<T, const N: usize> Default for RingBuffer<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// An exact-size, double-ended iterator over a `RingBuffer`.
#[derive(Clone, Debug)]
pub struct RingBufferIter<'a, T, const N: usize> {
    buffer: &'a RingBuffer<T, N>,
    front: usize,
    back: usize,
}

impl<'a, T, const N: usize> Iterator for RingBufferIter<'a, T, N> {
    type Item = &'a T;

    fn next(&mut self) -> Option<Self::Item> {
        if self.front >= self.back {
            return None;
        }
        let item = self.buffer.get(self.front);
        self.front += 1;
        item
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = self.back - self.front;
        (remaining, Some(remaining))
    }
}

impl<T, const N: usize> DoubleEndedIterator for RingBufferIter<'_, T, N> {
    fn next_back(&mut self) -> Option<Self::Item> {
        if self.front >= self.back {
            return None;
        }
        self.back -= 1;
        self.buffer.get(self.back)
    }
}

impl<T, const N: usize> ExactSizeIterator for RingBufferIter<'_, T, N> {}
impl<T, const N: usize> FusedIterator for RingBufferIter<'_, T, N> {}

impl<'a, T, const N: usize> IntoIterator for &'a RingBuffer<T, N> {
    type Item = &'a T;
    type IntoIter = RingBufferIter<'a, T, N>;

    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

/// A fixed-size rolling window of finite f32 samples.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MovingAverage<const N: usize> {
    samples: [f32; N],
    head: usize,
    len: usize,
}

impl<const N: usize> MovingAverage<N> {
    /// Creates an empty moving average with capacity N.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            samples: [0.0; N],
            head: 0,
            len: 0,
        }
    }

    /// Adds a finite sample and returns the updated mean.
    ///
    /// Non-finite samples are ignored. A zero-capacity window returns None.
    pub fn push(&mut self, sample: f32) -> Option<f32> {
        if !sample.is_finite() {
            return self.mean();
        }
        if N == 0 {
            return None;
        }
        if self.len == N {
            if let Some(slot) = self.samples.get_mut(self.head) {
                *slot = sample;
            }
            self.head = Self::next_index(self.head);
        } else {
            let index = self.physical_index(self.len);
            if let Some(slot) = self.samples.get_mut(index) {
                *slot = sample;
                self.len += 1;
            } else {
                return None;
            }
        }
        self.mean()
    }

    /// Returns the arithmetic mean of the current finite samples.
    #[must_use]
    pub fn mean(&self) -> Option<f32> {
        if self.len == 0 {
            return None;
        }
        let count = u32::try_from(self.len).ok()?;
        #[allow(
            clippy::cast_precision_loss,
            reason = "u32-to-f32 conversion selects Cortex-M4F VCVT.F32.U32 without a 64-bit conversion"
        )]
        let divisor = count as f32;
        let sum = self
            .iter()
            .fold(0.0_f32, |total, sample| total + sample / divisor);
        Some(sum)
    }

    /// Returns the smallest current sample.
    #[must_use]
    pub fn min(&self) -> Option<f32> {
        self.iter().reduce(f32::min)
    }

    /// Returns the largest current sample.
    #[must_use]
    pub fn max(&self) -> Option<f32> {
        self.iter().reduce(f32::max)
    }

    /// Returns the number of samples currently in the window.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns whether the window contains no samples.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns the window's fixed capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Removes all samples from the window.
    pub fn clear(&mut self) {
        self.samples.fill(0.0);
        self.head = 0;
        self.len = 0;
    }

    fn iter(&self) -> impl Iterator<Item = f32> + '_ {
        (0..self.len).filter_map(|index| self.samples.get(self.physical_index(index)).copied())
    }

    fn physical_index(&self, logical_index: usize) -> usize {
        let until_wrap = N - self.head;
        if logical_index >= until_wrap {
            logical_index - until_wrap
        } else {
            self.head + logical_index
        }
    }

    fn next_index(index: usize) -> usize {
        if index + 1 == N { 0 } else { index + 1 }
    }
}

impl<const N: usize> Default for MovingAverage<N> {
    fn default() -> Self {
        Self::new()
    }
}
