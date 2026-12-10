//! Owned command-packet reply callbacks.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

const MAX_COMMAND_PACKET: usize = 512;
#[cfg(feature = "provisional-bulk-eeprom")]
const COMM_FW_VERSION_PACKET_ID: u8 = 0;
const COMM_TERMINAL_CMD_PACKET_ID: u8 = 20;
const COMM_PRINT_PACKET_ID: u8 = 21;
const MAX_TERMINAL_PROBE_PACKET: usize = 64;
const TERMINAL_PROBE_IDLE: u8 = 0;
const TERMINAL_PROBE_PENDING: u8 = 1;
const TERMINAL_PROBE_MATCHED: u8 = 2;
const TERMINAL_PROBE_UNMATCHED: u8 = 3;

#[cfg(not(target_arch = "arm"))]
static COMMAND_REPLY_OWNED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static COMMAND_REPLY_ACTIVE: AtomicBool = AtomicBool::new(false);

fn prefix_digest(bytes: &[u8]) -> u32 {
    let mut hash = 0x811c_9dc5_u32;
    for &byte in bytes {
        hash ^= u32::from(byte);
        hash = hash.wrapping_mul(0x0100_0193);
    }
    hash
}

struct ProbeCommandReply;

impl CommandReplyHandler for ProbeCommandReply {
    fn reply(data: &[u8]) {
        let Some(&packet_id) = data.first() else {
            return;
        };
        let Some(probe) = crate::runtime::enter_runtime_probe() else {
            return;
        };
        #[cfg(feature = "provisional-bulk-eeprom")]
        if packet_id == COMM_FW_VERSION_PACKET_ID
            && let (Some(&major), Some(&minor)) = (data.get(1), data.get(2))
        {
            probe.fw_version_reply_major.store(major, Ordering::Release);
            probe.fw_version_reply_minor.store(minor, Ordering::Release);
            probe.fw_version_reply_state.store(1, Ordering::Release);
            return;
        }
        if packet_id == COMM_PRINT_PACKET_ID {
            let state = probe.terminal_state.load(Ordering::Acquire);
            if state == TERMINAL_PROBE_PENDING || state == TERMINAL_PROBE_UNMATCHED {
                let prefix_len = usize::from(probe.prefix_len.load(Ordering::Acquire));
                if let Some(actual) = data.get(1..).and_then(|body| body.get(..prefix_len))
                    && prefix_digest(actual) == probe.prefix_hash.load(Ordering::Acquire)
                {
                    probe
                        .terminal_state
                        .store(TERMINAL_PROBE_MATCHED, Ordering::Release);
                } else if state == TERMINAL_PROBE_PENDING {
                    probe
                        .terminal_state
                        .store(TERMINAL_PROBE_UNMATCHED, Ordering::Release);
                }
            }
        }
    }
}

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    COMMAND_REPLY_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_reply_active() -> bool {
    COMMAND_REPLY_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_reply_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.command_reply_active.load(Ordering::Acquire))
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

/// Result of waiting for a `COMM_PRINT` reply to a `COMM_TERMINAL_CMD` probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TerminalProbeOutcome {
    /// A `COMM_PRINT` reply started with the expected prefix.
    Matched,
    /// One or more `COMM_PRINT` replies arrived, none matching the expected prefix.
    Unmatched,
    /// No `COMM_PRINT` reply arrived before the polling budget elapsed.
    NoReply,
}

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
    inner: RawCommandReplyLease,
    _handler: PhantomData<H>,
}

struct RawCommandReplyLease {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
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
        Self::process_raw(packet, resolved_reply::<H>()).map(|inner| CommandReplyLease {
            inner,
            _handler: PhantomData,
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn process_raw(
        packet: &mut [u8],
        reply_fn: unsafe extern "C" fn(*mut u8, u32),
    ) -> Result<RawCommandReplyLease, CommandError> {
        Self::process_raw_with(packet, reply_fn, |data, length, callback| {
            // SAFETY: `data` points to `length` writable packet bytes for this
            // call, and `callback` is the relocated static C ABI trampoline.
            unsafe { crate::ffi::commands_process_packet(data, length, callback) }.is_some()
        })
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn run_probe(self, packet: &mut [u8]) -> Result<(), CommandError> {
        let lease = self.process::<ProbeCommandReply>(packet)?;
        drop(lease);
        Ok(())
    }

    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) fn probe_fw_version_with(
        self,
        probe: &crate::runtime::RuntimeProbeState,
    ) -> Result<(u8, u8), CommandError> {
        probe.fw_version_reply_state.store(0, Ordering::Release);
        let mut packet = [COMM_FW_VERSION_PACKET_ID];
        self.run_probe(&mut packet)?;
        if probe.fw_version_reply_state.load(Ordering::Acquire) == 1 {
            Ok((
                probe.fw_version_reply_major.load(Ordering::Acquire),
                probe.fw_version_reply_minor.load(Ordering::Acquire),
            ))
        } else {
            Err(CommandError::Unavailable)
        }
    }

    fn build_terminal_packet(
        command: &[u8],
    ) -> Result<([u8; MAX_TERMINAL_PROBE_PACKET], usize), CommandError> {
        if command.is_empty() {
            return Err(CommandError::EmptyPacket);
        }
        let mut packet = [0_u8; MAX_TERMINAL_PROBE_PACKET];
        let packet_len = command
            .len()
            .checked_add(1)
            .ok_or(CommandError::PacketTooLong)?;
        let Some(cmd_dst) = packet.get_mut(1..packet_len) else {
            return Err(CommandError::PacketTooLong);
        };
        cmd_dst.copy_from_slice(command);
        let Some(first) = packet.first_mut() else {
            return Err(CommandError::PacketTooLong);
        };
        *first = COMM_TERMINAL_CMD_PACKET_ID;
        Ok((packet, packet_len))
    }

    /// Dispatch one `COMM_TERMINAL_CMD` packet and ignore its terminal print output.
    pub fn send_terminal_command(self, command: &[u8]) -> Result<(), CommandError> {
        let (mut packet, packet_len) = Self::build_terminal_packet(command)?;
        let packet_slice = packet
            .get_mut(..packet_len)
            .ok_or(CommandError::PacketTooLong)?;
        self.run_probe(packet_slice)
    }

    /// Dispatch `COMM_TERMINAL_CMD` and keep the reply lease open while waiting
    /// up to `poll_steps_10ms` x 10 ms for firmware's async `COMM_PRINT` reply.
    pub fn probe_terminal_prefix(
        self,
        threads: crate::FirmwareThreadControl,
        command: &[u8],
        expected_prefix: &[u8],
        poll_steps_10ms: u16,
    ) -> Result<TerminalProbeOutcome, CommandError> {
        use crate::thread::FirmwareThreads as _;

        const POLL_STEP: core::time::Duration = core::time::Duration::from_millis(10);
        let probe = crate::runtime::enter_runtime_probe().ok_or(CommandError::Unavailable)?;
        Self::probe_terminal_prefix_with(
            probe.as_state(),
            command,
            expected_prefix,
            poll_steps_10ms,
            |packet| self.process::<ProbeCommandReply>(packet),
            || {
                let stop = threads.should_terminate();
                if !stop {
                    threads.sleep_for(POLL_STEP);
                }
                !stop
            },
            drop,
        )
    }

    fn probe_terminal_prefix_with<L>(
        probe: &crate::runtime::RuntimeProbeState,
        command: &[u8],
        expected_prefix: &[u8],
        poll_steps_10ms: u16,
        send: impl FnOnce(&mut [u8]) -> Result<L, CommandError>,
        mut sleep_once: impl FnMut() -> bool,
        release_lease: impl FnOnce(L),
    ) -> Result<TerminalProbeOutcome, CommandError> {
        if expected_prefix.is_empty() {
            return Err(CommandError::EmptyPacket);
        }
        let prefix_len =
            u8::try_from(expected_prefix.len()).map_err(|_| CommandError::PacketTooLong)?;
        let (mut packet, packet_len) = Self::build_terminal_packet(command)?;
        let packet_slice = packet
            .get_mut(..packet_len)
            .ok_or(CommandError::PacketTooLong)?;

        probe
            .prefix_hash
            .store(prefix_digest(expected_prefix), Ordering::Release);
        probe.prefix_len.store(prefix_len, Ordering::Release);
        probe
            .terminal_state
            .store(TERMINAL_PROBE_PENDING, Ordering::Release);

        let lease = match send(packet_slice) {
            Ok(lease) => lease,
            Err(err) => {
                probe
                    .terminal_state
                    .store(TERMINAL_PROBE_IDLE, Ordering::Release);
                return Err(err);
            }
        };

        let mut unmatched_polls = 0_u8;
        let mut step = 0_u16;
        loop {
            let state = probe.terminal_state.load(Ordering::Acquire);
            if state == TERMINAL_PROBE_MATCHED {
                break;
            }
            if state == TERMINAL_PROBE_UNMATCHED {
                unmatched_polls = unmatched_polls.saturating_add(1);
                if unmatched_polls > 1 {
                    break;
                }
            }
            if step >= poll_steps_10ms || !sleep_once() {
                break;
            }
            step = step.saturating_add(1);
        }

        release_lease(lease);
        let outcome = match probe
            .terminal_state
            .swap(TERMINAL_PROBE_IDLE, Ordering::AcqRel)
        {
            TERMINAL_PROBE_MATCHED => TerminalProbeOutcome::Matched,
            TERMINAL_PROBE_UNMATCHED => TerminalProbeOutcome::Unmatched,
            _ => TerminalProbeOutcome::NoReply,
        };
        Ok(outcome)
    }

    fn process_raw_with(
        packet: &mut [u8],
        reply_fn: unsafe extern "C" fn(*mut u8, u32),
        process_packet: impl FnOnce(*mut u8, u32, unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) -> Result<RawCommandReplyLease, CommandError> {
        if packet.is_empty() {
            return Err(CommandError::EmptyPacket);
        }
        if packet.len() > MAX_COMMAND_PACKET {
            return Err(CommandError::PacketTooLong);
        }
        let length = u32::try_from(packet.len()).map_err(|_| CommandError::PacketTooLong)?;

        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(CommandError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let (owned, active) = (&flags.command_reply_owned, &flags.command_reply_active);
        #[cfg(not(target_arch = "arm"))]
        let (owned, active) = (&COMMAND_REPLY_OWNED, &COMMAND_REPLY_ACTIVE);

        if owned
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(CommandError::Busy);
        }
        // Arm before invoking firmware because `commands_process_packet` may
        // call the reply callback synchronously before returning.
        active.store(true, Ordering::Release);
        let registered = process_packet(packet.as_mut_ptr(), length, reply_fn);
        if !registered {
            active.store(false, Ordering::Release);
            owned.store(false, Ordering::Release);
            return Err(CommandError::Unavailable);
        }
        Ok(RawCommandReplyLease {
            #[cfg(target_arch = "arm")]
            flags,
        })
    }

    #[cfg(test)]
    fn process_with<H: CommandReplyHandler>(
        packet: &mut [u8],
        process_packet: impl FnOnce(*mut u8, u32, unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) -> Result<CommandReplyLease<H>, CommandError> {
        Self::process_raw_with(packet, resolved_reply::<H>(), process_packet).map(|inner| {
            CommandReplyLease {
                inner,
                _handler: PhantomData,
            }
        })
    }
}

impl RawCommandReplyLease {
    #[cfg_attr(
        not(target_arch = "arm"),
        allow(
            clippy::unused_self,
            reason = "ARM leases read CallbackFlags from self"
        )
    )]
    fn release_firmware(&self, reply_fn: unsafe extern "C" fn(*mut u8, u32)) {
        #[cfg(target_arch = "arm")]
        let (owned, active) = (
            &self.flags.command_reply_owned,
            &self.flags.command_reply_active,
        );
        #[cfg(not(target_arch = "arm"))]
        let (owned, active) = (&COMMAND_REPLY_OWNED, &COMMAND_REPLY_ACTIVE);

        active.store(false, Ordering::Release);
        // SAFETY: `reply_fn` matches the callback pointer previously registered with firmware.
        if unsafe { crate::ffi::commands_unregister_reply_func(reply_fn) }.is_some() {
            owned.store(false, Ordering::Release);
        }
    }

    #[cfg(test)]
    #[allow(
        clippy::unused_self,
        reason = "host test helper mirrors ARM RawCommandReplyLease::release_firmware"
    )]
    fn release_raw(
        &self,
        reply_fn: unsafe extern "C" fn(*mut u8, u32),
        unregister: impl FnOnce(unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) {
        let (owned, active) = (&COMMAND_REPLY_OWNED, &COMMAND_REPLY_ACTIVE);
        active.store(false, Ordering::Release);
        if unregister(reply_fn) {
            owned.store(false, Ordering::Release);
        }
    }
}

impl<H: CommandReplyHandler> CommandReplyLease<H> {
    #[cfg(test)]
    fn drop_with(self, unregister: impl FnOnce(unsafe extern "C" fn(*mut u8, u32)) -> bool) {
        self.inner.release_raw(resolved_reply::<H>(), unregister);
        core::mem::forget(self);
    }
}

impl<H: CommandReplyHandler> Drop for CommandReplyLease<H> {
    fn drop(&mut self) {
        self.inner.release_firmware(resolved_reply::<H>());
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
        COMMAND_REPLY_ACTIVE, COMMAND_REPLY_OWNED, CommandError, CommandReplyHandler, Commands,
        ProbeCommandReply, TerminalProbeOutcome, reply,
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
            COMMAND_REPLY_ACTIVE.store(false, Ordering::Release);
            COMMAND_REPLY_OWNED.store(false, Ordering::Release);
        }
    }

    fn lock_command_tests() -> (std::sync::MutexGuard<'static, ()>, ResetFlagsGuard) {
        let guard = TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        COMMAND_REPLY_ACTIVE.store(false, Ordering::Release);
        COMMAND_REPLY_OWNED.store(false, Ordering::Release);
        CALLS.store(0, Ordering::Relaxed);
        LAST_LEN.store(0, Ordering::Relaxed);
        LAST_FIRST_BYTE.store(0, Ordering::Relaxed);
        (guard, ResetFlagsGuard)
    }

    #[test]
    fn late_reply_after_lease_drop_fails_closed() {
        let (_lock, _reset) = lock_command_tests();
        COMMAND_REPLY_ACTIVE.store(true, Ordering::Release);
        let mut data = [1, 2, 3];
        // SAFETY: `data` points to `data.len()` readable bytes for this test invocation.
        unsafe { reply::<Handler>(data.as_mut_ptr(), data.len() as u32) };
        COMMAND_REPLY_ACTIVE.store(false, Ordering::Release);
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
        assert!(!COMMAND_REPLY_ACTIVE.load(Ordering::Acquire));
        assert!(!COMMAND_REPLY_OWNED.load(Ordering::Acquire));
    }

    #[test]
    fn failed_process_packet_disarms_active_and_releases_ownership() {
        let (_lock, _reset) = lock_command_tests();
        let mut packet = [0x55, 0x66];

        let err = Commands::process_with::<Handler>(&mut packet, |_, _, _| false).err();
        assert_eq!(err, Some(CommandError::Unavailable));
        assert!(!COMMAND_REPLY_ACTIVE.load(Ordering::Acquire));
        assert!(!COMMAND_REPLY_OWNED.load(Ordering::Acquire));

        // Late reply invocation after failure must fail closed.
        // SAFETY: `packet` is valid for its length and `reply` fails closed when inactive.
        unsafe { reply::<Handler>(packet.as_mut_ptr(), packet.len() as u32) };
        assert_eq!(CALLS.load(Ordering::Relaxed), 0);

        // Ownership was released, so a subsequent call must succeed rather than return Busy.
        let lease = Commands::process_with::<Handler>(&mut packet, |data, len, reply_fn| {
            // SAFETY: `data` points to `len` readable bytes from `packet` during this call.
            unsafe { reply_fn(data, len) };
            true
        })
        .expect("subsequent command processing succeeds after error cleanup");
        assert_eq!(CALLS.load(Ordering::Relaxed), 1);
        lease.drop_with(|_| true);
    }

    #[test]
    fn terminal_probe_holds_lease_for_delayed_reply_and_distinguishes_unmatched_and_timeout() {
        let (_lock, _reset) = lock_command_tests();
        let probe = crate::runtime::enter_runtime_probe().expect("runtime probe");

        // Delayed match arriving while polling keeps lease armed across sleeps.
        let mut sleeps = 0_usize;
        let delayed = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv enable",
            b"OCV learn enabled",
            10,
            |packet| Commands::process_with::<ProbeCommandReply>(packet, |_, _, _| true),
            || {
                sleeps += 1;
                if sleeps == 2 {
                    let mut reply_pkt = *b"\x15OCV learn enabled\n";
                    // SAFETY: `reply_pkt` is valid for its length and active while lease is held.
                    unsafe {
                        reply::<ProbeCommandReply>(reply_pkt.as_mut_ptr(), reply_pkt.len() as u32);
                    }
                }
                true
            },
            |lease| lease.drop_with(|_| true),
        );
        assert_eq!(delayed, Ok(TerminalProbeOutcome::Matched));
        assert_eq!(sleeps, 2);
        assert!(!COMMAND_REPLY_ACTIVE.load(Ordering::Acquire));

        // Silent drop / timeout reports NoReply after full poll budget and drops lease.
        let mut timeout_sleeps = 0_usize;
        let no_reply = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv save",
            b"OCV EEPROM: saved",
            3,
            |packet| Commands::process_with::<ProbeCommandReply>(packet, |_, _, _| true),
            || {
                timeout_sleeps += 1;
                true
            },
            |lease| lease.drop_with(|_| true),
        );
        assert_eq!(no_reply, Ok(TerminalProbeOutcome::NoReply));
        assert_eq!(timeout_sleeps, 3);
        assert!(!COMMAND_REPLY_ACTIVE.load(Ordering::Acquire));

        // Isolated unmatched reply returns Unmatched without burning full timeout.
        let mut unmatched_sleeps = 0_usize;
        let unmatched = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv save",
            b"OCV EEPROM: saved",
            10,
            |packet| {
                Commands::process_with::<ProbeCommandReply>(packet, |_, _, reply_fn| {
                    let mut pkt = *b"\x15OCV EEPROM: RAM only - spinning\n";
                    // SAFETY: `pkt` stays valid for synchronous reply call.
                    unsafe { reply_fn(pkt.as_mut_ptr(), pkt.len() as u32) };
                    true
                })
            },
            || {
                unmatched_sleeps += 1;
                true
            },
            |lease| lease.drop_with(|_| true),
        );
        assert_eq!(unmatched, Ok(TerminalProbeOutcome::Unmatched));
        assert_eq!(unmatched_sleeps, 1);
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
