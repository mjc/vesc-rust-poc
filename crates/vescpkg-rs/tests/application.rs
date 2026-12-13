//! Exercise a stateful app through the package loader and callback boundary.
#![cfg(feature = "test-support")]
#![forbid(unsafe_code)]

use core::sync::atomic::{AtomicUsize, Ordering};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

static STOPS: AtomicUsize = AtomicUsize::new(0);

struct Counter(u8);

impl VescApp for Counter {
    const UPDATE_INTERVAL_MS: u16 = 25;

    fn start() -> Self {
        Self(1)
    }

    fn update(&mut self, _: AppInputs) {
        self.0 = self.0.wrapping_add(1);
    }

    fn on_message(&mut self, message: &[u8], reply: &mut AppDataReply<'_>) {
        if message == b"count" {
            let _ = reply.write(&[self.0]);
        }
    }

    fn stop(&mut self) {
        STOPS.fetch_add(1, Ordering::SeqCst);
    }
}

vesc_app!(CounterPackage, state = Counter, library);

#[test]
fn one_worker_and_the_callback_share_state_and_rollback_allows_reload() {
    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<CounterPackage>().unwrap();
    assert_eq!(firmware.thread_spawn_count(), 1);
    let mut simulator = AppSimulator::<Counter>::new();
    for _ in 0..=u8::MAX {
        let actual = package.app_data::<CounterPackage>(b"count").unwrap();
        assert_eq!(actual.reply(), simulator.message(b"count"));
        assert_eq!(
            package.app_data::<CounterPackage>(b"?").unwrap().reply(),
            None
        );
        package
            .with_state_mut(|app| app.update(AppInputs::default()))
            .unwrap();
        simulator.advance_ms(25);
    }
    assert!(package.stop());
    assert_eq!(firmware.thread_termination_count(), 1);
    assert_eq!(STOPS.load(Ordering::SeqCst), 1);

    firmware.fail_second_thread_spawn();
    assert_eq!(
        firmware.start_package::<CounterPackage>().err(),
        Some(PackageStartError::ThreadSpawnFailed)
    );
    assert_eq!(STOPS.load(Ordering::SeqCst), 2);
    drop(firmware);
    let firmware = FirmwareTest::new();
    let package = firmware.start_package::<CounterPackage>().unwrap();
    assert_eq!(package.with_state(|app| app.0), Some(1));
    assert!(package.stop());
    simulator.stop();
    assert_eq!(STOPS.load(Ordering::SeqCst), 4);
}
