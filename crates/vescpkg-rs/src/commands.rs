//! Owned command-packet reply callbacks.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU16, Ordering};

const MAX_COMMAND_PACKET: usize = 512;
const REPLY_ACTIVE_BIT: u16 = 1;
const REPLY_OWNED_BIT: u16 = 2;
const REPLY_STATUS_MASK: u16 = 3;

#[cfg(not(target_arch = "arm"))]
static COMMAND_REPLY_STATE: AtomicU16 = AtomicU16::new(0);

fn next_gen_tag(prev_state: u16) -> u16 {
    let mut gen_tag = (prev_state & !REPLY_STATUS_MASK).wrapping_add(4);
    if gen_tag == 0 {
        gen_tag = 4;
    }
    gen_tag
}

fn validate_packet_len(packet: &[u8]) -> Result<u32, CommandError> {
    if packet.is_empty() {
        return Err(CommandError::EmptyPacket);
    }
    if packet.len() > MAX_COMMAND_PACKET {
        return Err(CommandError::PacketTooLong);
    }
    u32::try_from(packet.len()).map_err(|_| CommandError::PacketTooLong)
}

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    COMMAND_REPLY_STATE.fetch_and(!REPLY_ACTIVE_BIT, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn current_reply_state() -> u16 {
    COMMAND_REPLY_STATE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn current_reply_state() -> u16 {
    crate::runtime::current_callback_flags()
        .map_or(0, |flags| flags.command_reply_state.load(Ordering::Acquire))
}

fn is_reply_active() -> bool {
    (current_reply_state() & REPLY_ACTIVE_BIT) != 0
}

fn resolved_reply<H: CommandReplyHandler>() -> unsafe extern "C" fn(*mut u8, u32) {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::__vescpkg_sym_image_offset!(reply::<H>);
        let raw_address = reply::<H> as *const () as usize;
        let resolved = crate::runtime::current_native_image().resolve_addr(raw_address);
        // SAFETY: `resolved` is the relocated address of `reply::<H>` in this
        // loaded package image and retains its exact C ABI.
        unsafe { core::mem::transmute::<usize, unsafe extern "C" fn(*mut u8, u32)>(resolved) }
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        reply::<H>
    }
}

/// Failure returned by command reply processing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum CommandError {
    /// The command processor slot is not available.
    Unavailable,
    /// The command packet has no command byte.
    EmptyPacket,
    /// The command packet exceeds the firmware payload limit.
    PacketTooLong,
    /// Another command reply callback already owns the firmware slot.
    Busy,
}

impl_error!(CommandError {
    Unavailable => "command processor is unavailable",
    EmptyPacket => "command packet is empty",
    PacketTooLong => "command packet exceeds the firmware payload limit",
    Busy => "command reply callback is already owned",
});

/// Safe callback behavior for one command reply.
pub trait CommandReplyHandler {
    /// Handle a firmware-owned reply through a scoped slice.
    fn reply(data: &[u8]);
}

/// Optional command-processing capability handle.
#[derive(Debug, Clone, Copy)]
pub struct Commands {
    _private: (),
}

/// RAII lease for a registered command reply callback.
#[must_use = "dropping CommandReplyLease immediately unregisters the command reply callback"]
pub struct CommandReplyLease<H: CommandReplyHandler> {
    owner: core::mem::ManuallyDrop<CommandReplyOwner>,
    _handler: PhantomData<H>,
}

struct CommandReplyOwner {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
}

impl CommandReplyOwner {
    #[cfg_attr(
        not(target_arch = "arm"),
        allow(
            clippy::unused_self,
            reason = "ARM leases read CallbackFlags from self"
        )
    )]
    fn reply_state(&self) -> &'static AtomicU16 {
        #[cfg(target_arch = "arm")]
        {
            &self.flags.command_reply_state
        }
        #[cfg(not(target_arch = "arm"))]
        {
            &COMMAND_REPLY_STATE
        }
    }

    fn claim() -> Result<Self, CommandError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(CommandError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let state = &flags.command_reply_state;
        #[cfg(not(target_arch = "arm"))]
        let state = &COMMAND_REPLY_STATE;

        let mut cur = state.load(Ordering::Acquire);
        loop {
            if (cur & REPLY_OWNED_BIT) != 0 {
                return Err(CommandError::Busy);
            }
            match state.compare_exchange_weak(
                cur,
                cur | REPLY_OWNED_BIT,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => break,
                Err(next) => cur = next,
            }
        }
        Ok(Self {
            #[cfg(target_arch = "arm")]
            flags,
        })
    }
}

impl Drop for CommandReplyOwner {
    fn drop(&mut self) {
        let reply_state = self.reply_state();
        let next_disarmed = next_gen_tag(reply_state.load(Ordering::Acquire));
        reply_state.store(next_disarmed, Ordering::Release);
    }
}

impl Commands {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Process a command packet and retain its reply callback until drop.
    pub fn process<H: CommandReplyHandler>(
        &self,
        packet: &mut [u8],
    ) -> Result<CommandReplyLease<H>, CommandError> {
        let _ = self;
        Self::process_with(packet, |data, length, reply_fn| {
            // SAFETY: `data` points to `length` writable packet bytes for this
            // call, and `reply_fn` is the relocated static C ABI trampoline.
            unsafe { crate::ffi::commands_process_packet(data, length, reply_fn) }.is_some()
        })
    }

    fn process_with<H: CommandReplyHandler>(
        packet: &mut [u8],
        process_packet: impl FnOnce(*mut u8, u32, unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) -> Result<CommandReplyLease<H>, CommandError> {
        // Validate packet length before claiming ownership so invalid packets
        // still report EmptyPacket / PacketTooLong while another lease is live.
        let length = validate_packet_len(packet)?;
        let owner = CommandReplyOwner::claim()?;
        let reply_state = owner.reply_state();
        let gen_tag = next_gen_tag(reply_state.load(Ordering::Acquire));
        // Arm before invoking firmware because `commands_process_packet` may
        // call the reply callback synchronously before returning.
        reply_state.store(
            gen_tag | REPLY_OWNED_BIT | REPLY_ACTIVE_BIT,
            Ordering::Release,
        );
        let registered = process_packet(packet.as_mut_ptr(), length, resolved_reply::<H>());
        if !registered {
            reply_state.store(next_gen_tag(gen_tag) | REPLY_OWNED_BIT, Ordering::Release);
            drop(owner);
            return Err(CommandError::Unavailable);
        }
        Ok(CommandReplyLease {
            owner: core::mem::ManuallyDrop::new(owner),
            _handler: PhantomData,
        })
    }
}

impl<H: CommandReplyHandler> CommandReplyLease<H> {
    fn release_with(
        &mut self,
        unregister: impl FnOnce(unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) {
        let reply_state = self.owner.reply_state();
        let next_disarmed = next_gen_tag(reply_state.load(Ordering::Acquire));
        reply_state.store(next_disarmed | REPLY_OWNED_BIT, Ordering::Release);
        // Even if `commands_unregister_reply_func` is absent (`false`), `reply_state`
        // is already disarmed and its generation tag has advanced, so any late firmware
        // call fails closed and the next `commands_process_packet` overwrites the slot.
        let _unregistered = unregister(resolved_reply::<H>());
        // SAFETY: `release_with` runs once from either `CommandReplyLease::drop_with`
        // (which immediately forgets `self`) or `Drop`.
        unsafe { core::mem::ManuallyDrop::drop(&mut self.owner) };
    }

    #[cfg(test)]
    fn drop_with(mut self, unregister: impl FnOnce(unsafe extern "C" fn(*mut u8, u32)) -> bool) {
        self.release_with(unregister);
        core::mem::forget(self);
    }
}

impl<H: CommandReplyHandler> Drop for CommandReplyLease<H> {
    fn drop(&mut self) {
        self.release_with(|reply_fn| {
            // SAFETY: `reply_fn` matches the callback pointer previously registered with firmware.
            unsafe { crate::ffi::commands_unregister_reply_func(reply_fn) }.is_some()
        });
    }
}

#[inline(never)]
unsafe extern "C" fn reply<H: CommandReplyHandler>(data: *mut u8, len: u32) {
    if !is_reply_active() {
        return;
    }
    let len = len as usize;
    if data.is_null() || len > MAX_COMMAND_PACKET {
        return;
    }
    // SAFETY: firmware invokes `reply` with `data` pointing to `len` readable
    // bytes valid for this callback; `data` is non-null and `len <= MAX_COMMAND_PACKET`.
    H::reply(unsafe { core::slice::from_raw_parts(data, len) });
}

impl crate::Firmware {
    /// Return the optional command-processing capability handle.
    #[must_use]
    pub fn commands(&self) -> Commands {
        Commands::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        COMMAND_REPLY_STATE, CommandError, CommandReplyHandler, Commands, REPLY_ACTIVE_BIT,
        REPLY_OWNED_BIT, reply,
    };
    use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering};

    static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static LAST_LEN: AtomicUsize = AtomicUsize::new(0);
    static LAST_FIRST_BYTE: AtomicU8 = AtomicU8::new(0);

    struct Handler;

    impl CommandReplyHandler for Handler {
        fn reply(data: &[u8]) {
            CALLS.fetch_add(1, Ordering::Relaxed);
            LAST_LEN.store(data.len(), Ordering::Relaxed);
            LAST_FIRST_BYTE.store(data.first().copied().unwrap_or_default(), Ordering::Relaxed);
        }
    }

    struct ResetFlagsGuard;

    impl Drop for ResetFlagsGuard {
        fn drop(&mut self) {
            COMMAND_REPLY_STATE.store(0, Ordering::Release);
        }
    }

    fn lock_command_tests() -> (std::sync::MutexGuard<'static, ()>, ResetFlagsGuard) {
        let guard = TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        COMMAND_REPLY_STATE.store(0, Ordering::Release);
        CALLS.store(0, Ordering::Relaxed);
        LAST_LEN.store(0, Ordering::Relaxed);
        LAST_FIRST_BYTE.store(0, Ordering::Relaxed);
        (guard, ResetFlagsGuard)
    }

    #[test]
    fn late_reply_after_lease_drop_fails_closed() {
        let (_lock, _reset) = lock_command_tests();
        COMMAND_REPLY_STATE.store(4 | REPLY_ACTIVE_BIT, Ordering::Release);
        let mut data = [1, 2, 3];
        // SAFETY: `data` points to `data.len()` readable bytes for this test invocation.
        unsafe { reply::<Handler>(data.as_mut_ptr(), data.len() as u32) };
        COMMAND_REPLY_STATE.store(8, Ordering::Release);
        // SAFETY: `reply` fails closed when inactive while `data` remains valid.
        unsafe { reply::<Handler>(data.as_mut_ptr(), data.len() as u32) };
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn synchronous_reply_during_process_packet_is_delivered() {
        let (_lock, _reset) = lock_command_tests();
        let mut packet = [0x2a, 0x01, 0x02];
        let lease = Commands::process_with::<Handler>(&mut packet, |data, len, reply_fn| {
            // Firmware invokes the reply callback synchronously before returning.
            // SAFETY: `data` points to `len` readable bytes from `packet` during this call.
            unsafe { reply_fn(data, len) };
            true
        })
        .expect("command packet processing succeeds");

        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
        assert_eq!(LAST_LEN.load(Ordering::Relaxed), 3);
        assert_eq!(LAST_FIRST_BYTE.load(Ordering::Relaxed), 0x2a);
        lease.drop_with(|_| true);
        assert_eq!(
            COMMAND_REPLY_STATE.load(Ordering::Acquire) & (REPLY_ACTIVE_BIT | REPLY_OWNED_BIT),
            0
        );
    }

    #[test]
    fn failed_process_packet_and_missing_unregister_release_ownership() {
        let (_lock, _reset) = lock_command_tests();
        let mut packet = [0x55, 0x66];

        let err = Commands::process_with::<Handler>(&mut packet, |_, _, _| false).err();
        assert_eq!(err, Some(CommandError::Unavailable));
        assert_eq!(
            COMMAND_REPLY_STATE.load(Ordering::Acquire) & (REPLY_ACTIVE_BIT | REPLY_OWNED_BIT),
            0
        );

        // Late reply invocation after failure must fail closed.
        // SAFETY: `packet` is valid for its length and `reply` fails closed when inactive.
        unsafe { reply::<Handler>(packet.as_mut_ptr(), packet.len() as u32) };
        assert_eq!(CALLS.load(Ordering::Relaxed), 0);

        // Even if the firmware table has no `commands_unregister_reply_func` slot (`false`),
        // dropping the lease must disarm the callback and release ownership for later callers.
        let lease = Commands::process_with::<Handler>(&mut packet, |data, len, reply_fn| {
            // SAFETY: `data` points to `len` readable bytes from `packet` during this call.
            unsafe { reply_fn(data, len) };
            true
        })
        .expect("subsequent command processing succeeds after error cleanup");
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
        lease.drop_with(|_| false);
        assert_eq!(
            COMMAND_REPLY_STATE.load(Ordering::Acquire) & (REPLY_ACTIVE_BIT | REPLY_OWNED_BIT),
            0
        );

        // SAFETY: late callback on an unregistered firmware slot still fails closed.
        unsafe { reply::<Handler>(packet.as_mut_ptr(), packet.len() as u32) };
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);

        let next = Commands::process_with::<Handler>(&mut packet, |_, _, _| true)
            .expect("later claim must succeed when unregister slot is absent");
        next.drop_with(|_| true);
    }

    #[test]
    fn empty_packet_is_rejected_before_claiming_live_reply_slot() {
        let (_lock, _reset) = lock_command_tests();
        let mut live_packet = [0x10];
        let lease = Commands::process_with::<Handler>(&mut live_packet, |_, _, _| true)
            .expect("initial lease claimed");

        let mut empty = [];
        assert_eq!(
            Commands::process_with::<Handler>(&mut empty, |_, _, _| true).err(),
            Some(CommandError::EmptyPacket)
        );
        lease.drop_with(|_| true);
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional command-processing capability handle.
    #[must_use]
    pub fn commands(&self) -> Commands {
        Commands::new()
    }
}
