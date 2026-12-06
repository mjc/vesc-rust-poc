#![cfg(feature = "test-support")]

//! Integration tests for RAII firmware synchronization.

use std::sync::Arc;
use std::thread;

use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{
    FirmwareMutex, FirmwareSemaphore, SemaphoreWaitOutcome, SystemDuration, SystemTicks,
};

fn assert_send_sync<T: Send + Sync>() {}

#[test]
fn mutex_and_semaphore_implement_send_and_sync() {
    assert_send_sync::<FirmwareMutex<u32>>();
    assert_send_sync::<FirmwareSemaphore>();
}

#[test]
fn mutex_with_lock_unlocks_before_owned_mutex_is_released() {
    let firmware = FirmwareTest::new();
    let mut mutex = FirmwareMutex::try_new(10_u32).expect("fake firmware creates a mutex");

    let doubled = mutex.with_lock(|value| {
        assert_eq!(firmware.mutex_lock_count(), 1);
        assert_eq!(firmware.mutex_unlock_count(), 0);
        *value *= 2;
        *value
    });

    assert_eq!(doubled, 20);
    assert_eq!(firmware.mutex_unlock_count(), 1);

    *mutex.get_mut() += 5;
    assert_eq!(mutex.into_inner(), 25);
    assert_eq!(firmware.mutex_free_count(), 1);
}

#[test]
fn mutex_with_lock_unlocks_on_panic_unwind() {
    let firmware = FirmwareTest::new();
    let mutex = FirmwareMutex::try_new(1_u32).expect("fake firmware creates a mutex");

    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        mutex.with_lock(|value| {
            *value = 2;
            panic!("intentional panic inside with_lock");
        });
    }));

    assert!(result.is_err());
    assert_eq!(firmware.mutex_lock_count(), 1);
    assert_eq!(firmware.mutex_unlock_count(), 1);
    assert_eq!(mutex.with_lock(|value| *value), 2);
    drop(mutex);
    assert_eq!(firmware.mutex_free_count(), 1);
}

#[test]
fn mutex_serializes_concurrent_cross_thread_mutations() {
    let firmware = FirmwareTest::new();
    let mutex = Arc::new(FirmwareMutex::try_new(0_u32).expect("fake firmware creates a mutex"));
    let mut handles = Vec::new();
    for _ in 0..4 {
        let shared = Arc::clone(&mutex);
        handles.push(thread::spawn(move || {
            for _ in 0..250 {
                shared.with_lock(|counter| {
                    *counter += 1;
                });
            }
        }));
    }
    for handle in handles {
        handle.join().expect("worker thread joined");
    }

    assert_eq!(mutex.with_lock(|counter| *counter), 1_000);
    assert_eq!(firmware.mutex_lock_count(), 1_001);
    assert_eq!(firmware.mutex_unlock_count(), 1_001);
    drop(mutex);
    assert_eq!(firmware.mutex_free_count(), 1);
}

#[test]
fn semaphore_can_be_shared_across_threads_and_exposes_wait_signal_reset() {
    let firmware = FirmwareTest::new();
    let semaphore = Arc::new(FirmwareSemaphore::new().expect("fake firmware creates a semaphore"));

    let worker_sem = Arc::clone(&semaphore);
    thread::spawn(move || {
        worker_sem.signal();
    })
    .join()
    .expect("signaler thread joined");

    semaphore.wait();
    assert_eq!(
        semaphore.wait_timeout(SystemTicks::from_ticks(25)),
        SemaphoreWaitOutcome::Signaled
    );
    assert_eq!(
        semaphore.wait_timeout_duration(SystemDuration::new(SystemTicks::from_ticks(25))),
        SemaphoreWaitOutcome::Signaled
    );
    semaphore.reset();

    assert_eq!(firmware.semaphore_wait_count(), 1);
    assert_eq!(firmware.semaphore_timed_wait_ticks(), Some(25));
    assert_eq!(firmware.semaphore_signal_count(), 1);
    assert_eq!(firmware.semaphore_reset_count(), 1);
    drop(semaphore);
    assert_eq!(firmware.semaphore_free_count(), 1);
}

#[test]
fn semaphore_wait_outcomes_have_named_predicates() {
    assert!(SemaphoreWaitOutcome::Signaled.is_signaled());
    assert!(!SemaphoreWaitOutcome::Signaled.is_timed_out());
    assert!(!SemaphoreWaitOutcome::TimedOut.is_signaled());
    assert!(SemaphoreWaitOutcome::TimedOut.is_timed_out());
}

#[test]
fn synchronization_creation_and_timed_wait_failures_are_reported() {
    let firmware = FirmwareTest::new();
    firmware.fail_mutex_creation();
    firmware.fail_semaphore_creation();
    assert!(FirmwareMutex::try_new(0_u32).is_none());
    assert!(FirmwareSemaphore::new().is_none());

    drop(firmware);
    let firmware = FirmwareTest::new();
    let semaphore = FirmwareSemaphore::new().expect("fake firmware creates a semaphore");
    firmware.fail_semaphore_timeout();
    assert_eq!(
        semaphore.wait_timeout(SystemTicks::from_ticks(5)),
        SemaphoreWaitOutcome::TimedOut
    );
}
