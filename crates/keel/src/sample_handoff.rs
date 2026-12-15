//! A bounded, latest-value handoff from the IMU callback to the worker.
//!
//! The package-state lock publishes the sample and sequence together. The
//! semaphore is only a wakeup hint; consumers always recheck this slot after a
//! signal, timeout, or spurious wake. A slow worker receives the newest sample
//! and a count of overwritten samples. The one-slot handoff adds no queue
//! allocation. Bounded waits let shutdown be checked before and after sleeping;
//! cancellation abandons the worker iteration, while Session generation checks
//! reject stale samples and results.

#[derive(Clone, Copy)]
pub(crate) struct SampleHandoff<T> {
    latest: Option<T>,
    sequence: u32,
}

impl<T> Default for SampleHandoff<T> {
    fn default() -> Self {
        Self {
            latest: None,
            sequence: 0,
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct SampleDelivery<T> {
    pub(crate) value: T,
    pub(crate) sequence: u32,
    pub(crate) missed: u32,
}

impl<T: Copy> SampleHandoff<T> {
    /// Replace the one pending value and advance its wrapping sequence.
    pub(crate) fn publish(&mut self, value: T) {
        self.sequence = self.sequence.wrapping_add(1);
        self.latest = Some(value);
    }

    /// Return the current value without consuming it.
    pub(crate) const fn latest(&self) -> Option<T> {
        self.latest
    }

    /// Return the current value mutably for test fixtures.
    #[cfg(test)]
    pub(crate) fn latest_mut(&mut self) -> Option<&mut T> {
        self.latest.as_mut()
    }

    /// Return the sequence of the latest publication.
    pub(crate) const fn sequence(&self) -> u32 {
        self.sequence
    }

    #[cfg(test)]
    pub(crate) fn set_sequence_for_test(&mut self, sequence: u32) {
        self.sequence = sequence;
    }

    /// Whether a sequence newer than `consumed` is waiting in the slot.
    pub(crate) const fn has_pending(&self, consumed: u32) -> bool {
        self.latest.is_some() && self.sequence != consumed
    }

    /// Snapshot the newest publication and how many earlier ones were
    /// overwritten since `consumed`. This does not consume the slot; the worker
    /// advances its own sequence after taking the snapshot.
    pub(crate) fn latest_after(&self, consumed: u32) -> Option<SampleDelivery<T>> {
        if !self.has_pending(consumed) {
            return None;
        }
        let value = self.latest?;
        Some(SampleDelivery {
            value,
            sequence: self.sequence,
            missed: self.sequence.wrapping_sub(consumed).wrapping_sub(1),
        })
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::SampleHandoff;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct CoherentSample {
        sequence: u32,
        acquired: u32,
        fields: [u32; 4],
    }

    #[test]
    fn bounded_slot_delivers_latest_and_counts_overwrites() {
        let mut handoff = SampleHandoff::default();
        handoff.publish(10_u32);
        handoff.publish(20);
        handoff.publish(30);

        let delivery = handoff.latest_after(0).expect("latest publication");
        assert_eq!(delivery.value, 30);
        assert_eq!(delivery.sequence, 3);
        assert_eq!(delivery.missed, 2);
        assert_eq!(handoff.latest_after(3).map(|sample| sample.value), None);
    }

    #[test]
    fn sequence_wrap_does_not_hide_a_new_publication() {
        let mut handoff = SampleHandoff {
            latest: Some(1_u32),
            sequence: u32::MAX,
        };
        handoff.publish(2);

        let delivery = handoff
            .latest_after(u32::MAX)
            .expect("wrapped publication is new");
        assert_eq!(delivery.value, 2);
        assert_eq!(delivery.sequence, 0);
        assert_eq!(delivery.missed, 0);
    }

    #[test]
    fn timeout_or_spurious_wakeup_without_new_sample_is_empty() {
        let mut handoff = SampleHandoff::default();
        assert!(!handoff.has_pending(0));
        assert!(handoff.latest_after(0).is_none());

        handoff.publish(7_u32);
        assert!(handoff.has_pending(0));
        assert!(handoff.latest_after(1).is_none());
    }

    #[test]
    fn latest_delivery_keeps_all_fields_from_one_publication() {
        let mut handoff = SampleHandoff::default();
        for sequence in 1..=3 {
            handoff.publish(CoherentSample {
                sequence,
                acquired: sequence.wrapping_mul(10),
                fields: [sequence; 4],
            });
        }

        let delivery = handoff.latest_after(0).expect("latest sample");
        assert_eq!(
            delivery.value,
            CoherentSample {
                sequence: 3,
                acquired: 30,
                fields: [3; 4],
            }
        );
        assert_eq!(delivery.missed, 2);
        assert_eq!(
            core::mem::size_of::<SampleHandoff<CoherentSample>>(),
            core::mem::size_of::<Option<CoherentSample>>() + core::mem::size_of::<u32>()
        );
    }

    #[test]
    fn reading_handoff_uses_only_one_slot_and_sequence_metadata() {
        type Reading = crate::session::Reading;

        assert_eq!(
            core::mem::size_of::<SampleHandoff<Reading>>(),
            core::mem::size_of::<Option<Reading>>() + core::mem::size_of::<u32>()
        );
    }

    #[test]
    fn concurrent_publication_never_exposes_fields_from_different_samples() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, Ordering};

        let handoff = Arc::new(
            vescpkg_rs::FirmwareMutex::try_new(SampleHandoff::<CoherentSample>::default())
                .expect("host mutex"),
        );
        let finished = Arc::new(AtomicBool::new(false));
        let producer_handoff = Arc::clone(&handoff);
        let producer_finished = Arc::clone(&finished);
        let producer = std::thread::spawn(move || {
            for sequence in 1..=10_000 {
                producer_handoff.with_lock(|slot| {
                    slot.publish(CoherentSample {
                        sequence,
                        acquired: sequence.wrapping_mul(10),
                        fields: [sequence; 4],
                    });
                });
            }
            producer_finished.store(true, Ordering::Release);
        });

        while !finished.load(Ordering::Acquire) {
            if let Some(sample) = handoff.with_lock(|slot| SampleHandoff::latest(&*slot)) {
                assert_eq!(sample.acquired, sample.sequence.wrapping_mul(10));
                assert_eq!(sample.fields, [sample.sequence; 4]);
            }
            std::thread::yield_now();
        }
        producer.join().expect("producer thread");
    }
}
