//! Owned command-packet reply callbacks.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU16, Ordering};

const MAX_COMMAND_PACKET: usize = 512;
#[cfg(feature = "provisional-bulk-eeprom")]
const COMM_FW_VERSION_PACKET_ID: u8 = 0;
const COMM_TERMINAL_CMD_PACKET_ID: u8 = 20;
const COMM_PRINT_PACKET_ID: u8 = 21;
const MAX_TERMINAL_PROBE_PACKET: usize = 64;
const TERMINAL_PROBE_IDLE: u32 = 0;
const TERMINAL_PROBE_PENDING: u32 = 1;
const TERMINAL_PROBE_MATCHED: u32 = 2;
const TERMINAL_PROBE_UNMATCHED: u32 = 3;
const REPLY_ACTIVE_BIT: u16 = 1;
const REPLY_OWNED_BIT: u16 = 2;
const REPLY_STATUS_MASK: u32 = 3;
#[cfg(feature = "provisional-bulk-eeprom")]
const FW_VERSION_VALID_BIT: u32 = 1 << 16;

#[cfg(not(target_arch = "arm"))]
static COMMAND_REPLY_STATE: AtomicU16 = AtomicU16::new(0);

fn next_gen_tag(prev_state: u16) -> u16 {
    let mut gen_tag = (prev_state & !u16::try_from(REPLY_STATUS_MASK).unwrap_or(3)).wrapping_add(4);
    if gen_tag == 0 {
        gen_tag = 4;
    }
    gen_tag
}

#[cfg(feature = "provisional-bulk-eeprom")]
const fn fw_waiting_word(gen_tag: u32) -> u32 {
    ((gen_tag >> 2) & 0x7FFF) << 17
}

#[cfg(feature = "provisional-bulk-eeprom")]
const fn fw_matched_word(gen_tag: u32, major: u8, minor: u8) -> u32 {
    fw_waiting_word(gen_tag) | FW_VERSION_VALID_BIT | ((major as u32) << 8) | (minor as u32)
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

struct ProbeCommandReply;

impl ProbeCommandReply {
    fn handle(gen_tag: u32, data: &[u8]) {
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
            let waiting = fw_waiting_word(gen_tag);
            let matched = fw_matched_word(gen_tag, major, minor);
            let _ = probe.fw_version_reply.compare_exchange(
                waiting,
                matched,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return;
        }
        if packet_id == COMM_PRINT_PACKET_ID {
            let cur = probe.terminal_state.load(Ordering::Acquire);
            if (cur & !REPLY_STATUS_MASK) != gen_tag {
                return;
            }
            let status = cur & REPLY_STATUS_MASK;
            if status != TERMINAL_PROBE_PENDING && status != TERMINAL_PROBE_UNMATCHED {
                return;
            }
            let prefix_len = usize::from(probe.prefix_len.load(Ordering::Acquire));
            if prefix_len == 0 || prefix_len > probe.expected_prefix.len() {
                return;
            }
            let matches_prefix = data
                .get(1..)
                .and_then(|body| body.get(..prefix_len))
                .zip(probe.expected_prefix.get(..prefix_len))
                .is_some_and(|(actual, expected_slice)| {
                    actual
                        .iter()
                        .zip(expected_slice)
                        .all(|(&got, expected)| got == expected.load(Ordering::Acquire))
                });
            if matches_prefix {
                let _ = probe.terminal_state.compare_exchange(
                    cur,
                    gen_tag | TERMINAL_PROBE_MATCHED,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
            } else if status == TERMINAL_PROBE_PENDING {
                let _ = probe.terminal_state.compare_exchange(
                    cur,
                    gen_tag | TERMINAL_PROBE_UNMATCHED,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
            }
        }
    }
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

fn resolved_probe_reply() -> unsafe extern "C" fn(*mut u8, u32) {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::__vescpkg_sym_image_offset!(probe_reply);
        let raw_address = probe_reply as *const () as usize;
        let resolved = crate::runtime::current_native_image().resolve_addr(raw_address);
        // SAFETY: `resolved` is the relocated address of `probe_reply` in this
        // loaded package image and retains its exact C ABI.
        unsafe { core::mem::transmute::<usize, unsafe extern "C" fn(*mut u8, u32)>(resolved) }
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        probe_reply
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

struct RawCommandReplyLease {
    owner: core::mem::ManuallyDrop<CommandReplyOwner>,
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

    #[cfg(feature = "provisional-bulk-eeprom")]
    pub(crate) fn probe_fw_version_with(
        self,
        probe: &crate::runtime::RuntimeProbeState,
    ) -> Result<(u8, u8), CommandError> {
        let _ = self;
        Self::probe_fw_version_inner(
            probe,
            |owner, packet, before_arm| {
                Self::process_claimed_raw_with(
                    owner,
                    packet,
                    resolved_probe_reply(),
                    before_arm,
                    |data, len, cb| {
                        // SAFETY: `data` points to `len` writable bytes and `cb` is relocated.
                        unsafe { crate::ffi::commands_process_packet(data, len, cb) }.is_some()
                    },
                )
            },
            |mut lease, after_disarm| {
                lease.release_with(
                    resolved_probe_reply(),
                    |reply_fn| {
                        // SAFETY: `reply_fn` matches the callback pointer registered above.
                        unsafe { crate::ffi::commands_unregister_reply_func(reply_fn) }.is_some()
                    },
                    after_disarm,
                );
            },
        )
    }

    #[cfg(feature = "provisional-bulk-eeprom")]
    fn probe_fw_version_inner<L>(
        probe: &crate::runtime::RuntimeProbeState,
        send: impl FnOnce(
            CommandReplyOwner,
            &mut [u8],
            &mut dyn FnMut(u32),
        ) -> Result<L, (CommandError, CommandReplyOwner)>,
        release_lease: impl FnOnce(L, &mut dyn FnMut()),
    ) -> Result<(u8, u8), CommandError> {
        let mut packet = [COMM_FW_VERSION_PACKET_ID];
        let _len = validate_packet_len(&packet)?;
        // Claim ownership before clearing shared `fw_version_reply` so concurrent Busy
        // callers never wipe an active firmware probe's reply state.
        let owner = CommandReplyOwner::claim()?;
        let mut armed_gen = 0_u32;
        let lease = match send(owner, &mut packet, &mut |gen_tag| {
            armed_gen = gen_tag;
            probe
                .fw_version_reply
                .store(fw_waiting_word(gen_tag), Ordering::Release);
        }) {
            Ok(lease) => lease,
            Err((err, owner)) => {
                probe.fw_version_reply.store(0, Ordering::Release);
                drop(owner);
                return Err(err);
            }
        };

        let reply_word = probe.fw_version_reply.load(Ordering::Acquire);
        release_lease(lease, &mut || {
            probe.fw_version_reply.store(0, Ordering::Release);
        });

        let expected_prefix = fw_waiting_word(armed_gen) | FW_VERSION_VALID_BIT;
        if (reply_word & !0xFFFF) == expected_prefix {
            let major = ((reply_word >> 8) & 0xFF) as u8;
            let minor = (reply_word & 0xFF) as u8;
            Ok((major, minor))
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

    /// Best-effort submission of one `COMM_TERMINAL_CMD` packet without waiting
    /// for a reply.
    ///
    /// Firmware's `commands_process_packet` discards a new `COMM_TERMINAL_CMD`
    /// when its command worker is busy; `Ok(())` only means the packet was
    /// passed to the firmware command processor. Callers needing confirmation
    /// must use [`Commands::probe_terminal_prefix`].
    pub fn try_submit_terminal_command(self, command: &[u8]) -> Result<(), CommandError> {
        let (mut packet, packet_len) = Self::build_terminal_packet(command)?;
        let packet_slice = packet
            .get_mut(..packet_len)
            .ok_or(CommandError::PacketTooLong)?;
        let _ = self;
        let reply_fn = resolved_probe_reply();
        let mut lease = Self::process_raw(packet_slice, reply_fn)?;
        lease.release_with(
            reply_fn,
            |cb| {
                // SAFETY: `cb` matches the callback pointer previously registered with firmware.
                unsafe { crate::ffi::commands_unregister_reply_func(cb) }.is_some()
            },
            &mut || {},
        );
        Ok(())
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
            |owner, packet, before_arm| {
                Self::process_claimed_raw_with(
                    owner,
                    packet,
                    resolved_probe_reply(),
                    before_arm,
                    |data, len, cb| {
                        // SAFETY: `data` points to `len` writable bytes and `cb` is relocated.
                        unsafe { crate::ffi::commands_process_packet(data, len, cb) }.is_some()
                    },
                )
            },
            || {
                let stop = threads.should_terminate();
                if !stop {
                    threads.sleep_for(POLL_STEP);
                }
                !stop
            },
            |mut lease, after_disarm| {
                lease.release_with(
                    resolved_probe_reply(),
                    |reply_fn| {
                        // SAFETY: `reply_fn` matches the callback pointer registered above.
                        unsafe { crate::ffi::commands_unregister_reply_func(reply_fn) }.is_some()
                    },
                    after_disarm,
                );
            },
        )
    }

    fn probe_terminal_prefix_with<L>(
        probe: &crate::runtime::RuntimeProbeState,
        command: &[u8],
        expected_prefix: &[u8],
        poll_steps_10ms: u16,
        send: impl FnOnce(
            CommandReplyOwner,
            &mut [u8],
            &mut dyn FnMut(u32),
        ) -> Result<L, (CommandError, CommandReplyOwner)>,
        mut sleep_once: impl FnMut() -> bool,
        release_lease: impl FnOnce(L, &mut dyn FnMut()),
    ) -> Result<TerminalProbeOutcome, CommandError> {
        if expected_prefix.is_empty() {
            return Err(CommandError::EmptyPacket);
        }
        if expected_prefix.len() > probe.expected_prefix.len() {
            return Err(CommandError::PacketTooLong);
        }
        let prefix_len =
            u8::try_from(expected_prefix.len()).map_err(|_| CommandError::PacketTooLong)?;
        let (mut packet, packet_len) = Self::build_terminal_packet(command)?;
        let packet_slice = packet
            .get_mut(..packet_len)
            .ok_or(CommandError::PacketTooLong)?;
        let _len = validate_packet_len(packet_slice)?;

        // Claim exclusive reply ownership before initializing shared probe state so
        // concurrent Busy callers never overwrite or clear an active probe's fields.
        let owner = CommandReplyOwner::claim()?;
        for (slot, &byte) in probe.expected_prefix.iter().zip(expected_prefix) {
            slot.store(byte, Ordering::Release);
        }
        probe.prefix_len.store(prefix_len, Ordering::Release);

        let mut armed_gen = 0_u32;
        let lease = match send(owner, packet_slice, &mut |gen_tag| {
            armed_gen = gen_tag;
            probe
                .terminal_state
                .store(gen_tag | TERMINAL_PROBE_PENDING, Ordering::Release);
        }) {
            Ok(lease) => lease,
            Err((err, owner)) => {
                probe
                    .terminal_state
                    .store(TERMINAL_PROBE_IDLE, Ordering::Release);
                drop(owner);
                return Err(err);
            }
        };

        let mut unmatched_polls = 0_u8;
        let mut step = 0_u16;
        loop {
            let raw = probe.terminal_state.load(Ordering::Acquire);
            let status = if (raw & !REPLY_STATUS_MASK) == armed_gen {
                raw & REPLY_STATUS_MASK
            } else {
                TERMINAL_PROBE_IDLE
            };
            if status == TERMINAL_PROBE_MATCHED {
                break;
            }
            if status == TERMINAL_PROBE_UNMATCHED {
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

        let mut raw_state = TERMINAL_PROBE_IDLE;
        release_lease(lease, &mut || {
            raw_state = probe
                .terminal_state
                .swap(TERMINAL_PROBE_IDLE, Ordering::AcqRel);
        });
        let status = if (raw_state & !REPLY_STATUS_MASK) == armed_gen {
            raw_state & REPLY_STATUS_MASK
        } else {
            TERMINAL_PROBE_IDLE
        };
        let outcome = match status {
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
        // Validate packet length before claiming ownership so invalid packets
        // still report EmptyPacket / PacketTooLong while another lease is live.
        let _len = validate_packet_len(packet)?;
        let owner = CommandReplyOwner::claim()?;
        Self::process_claimed_raw_with(owner, packet, reply_fn, |_| {}, process_packet)
            .map_err(|(err, _)| err)
    }

    fn process_claimed_raw_with(
        owner: CommandReplyOwner,
        packet: &mut [u8],
        reply_fn: unsafe extern "C" fn(*mut u8, u32),
        before_arm: impl FnOnce(u32),
        process_packet: impl FnOnce(*mut u8, u32, unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) -> Result<RawCommandReplyLease, (CommandError, CommandReplyOwner)> {
        let length = match validate_packet_len(packet) {
            Ok(len) => len,
            Err(err) => return Err((err, owner)),
        };

        let reply_state = owner.reply_state();
        let gen_tag = next_gen_tag(reply_state.load(Ordering::Acquire));
        before_arm(u32::from(gen_tag));
        // Arm before invoking firmware because `commands_process_packet` may
        // call the reply callback synchronously before returning.
        reply_state.store(
            gen_tag | REPLY_OWNED_BIT | REPLY_ACTIVE_BIT,
            Ordering::Release,
        );
        let registered = process_packet(packet.as_mut_ptr(), length, reply_fn);
        if !registered {
            reply_state.store(next_gen_tag(gen_tag) | REPLY_OWNED_BIT, Ordering::Release);
            return Err((CommandError::Unavailable, owner));
        }
        Ok(RawCommandReplyLease {
            owner: core::mem::ManuallyDrop::new(owner),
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
    fn release_with(
        &mut self,
        reply_fn: unsafe extern "C" fn(*mut u8, u32),
        unregister: impl FnOnce(unsafe extern "C" fn(*mut u8, u32)) -> bool,
        after_disarm: &mut dyn FnMut(),
    ) {
        let reply_state = self.owner.reply_state();
        let next_disarmed = next_gen_tag(reply_state.load(Ordering::Acquire));
        reply_state.store(next_disarmed | REPLY_OWNED_BIT, Ordering::Release);
        // Even if `commands_unregister_reply_func` is absent (`false`), `reply_state`
        // is already disarmed and its generation tag has advanced, so any late firmware
        // call fails closed and the next `commands_process_packet` overwrites the slot.
        let _unregistered = unregister(reply_fn);
        after_disarm();
        // SAFETY: `release_with` runs once from either `CommandReplyLease::release_with`
        // (which immediately forgets `self`) or `Drop`.
        unsafe { core::mem::ManuallyDrop::drop(&mut self.owner) };
    }
}

impl<H: CommandReplyHandler> CommandReplyLease<H> {
    #[cfg(test)]
    fn drop_with(mut self, unregister: impl FnOnce(unsafe extern "C" fn(*mut u8, u32)) -> bool) {
        self.inner
            .release_with(resolved_reply::<H>(), unregister, &mut || {});
        core::mem::forget(self);
    }
}

impl<H: CommandReplyHandler> Drop for CommandReplyLease<H> {
    fn drop(&mut self) {
        self.inner.release_with(
            resolved_reply::<H>(),
            |reply_fn| {
                // SAFETY: `reply_fn` matches the callback pointer previously registered with firmware.
                unsafe { crate::ffi::commands_unregister_reply_func(reply_fn) }.is_some()
            },
            &mut || {},
        );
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

#[inline(never)]
unsafe extern "C" fn probe_reply(data: *mut u8, len: u32) {
    let token = current_reply_state();
    if (token & REPLY_ACTIVE_BIT) == 0 {
        return;
    }
    let len = len as usize;
    if data.is_null() || len > MAX_COMMAND_PACKET {
        return;
    }
    let gen_tag = u32::from(token & !0x0003);
    // SAFETY: firmware invokes `probe_reply` with `data` pointing to `len` readable
    // bytes valid for this callback; `data` is non-null and `len <= MAX_COMMAND_PACKET`.
    ProbeCommandReply::handle(gen_tag, unsafe { core::slice::from_raw_parts(data, len) });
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
        COMMAND_REPLY_STATE, CommandError, CommandReplyHandler, Commands, ProbeCommandReply,
        REPLY_ACTIVE_BIT, REPLY_OWNED_BIT, REPLY_STATUS_MASK, TerminalProbeOutcome, probe_reply,
        reply,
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
        let mut valid = [0x11];
        assert_eq!(
            Commands::process_with::<Handler>(&mut valid, |_, _, _| true).err(),
            Some(CommandError::Busy)
        );

        lease.drop_with(|_| true);
    }

    fn mock_probe_send(
        owner: super::CommandReplyOwner,
        packet: &mut [u8],
        before_arm: impl FnOnce(u32),
        process_packet: impl FnOnce(*mut u8, u32, unsafe extern "C" fn(*mut u8, u32)) -> bool,
    ) -> Result<super::RawCommandReplyLease, (CommandError, super::CommandReplyOwner)> {
        Commands::process_claimed_raw_with(
            owner,
            packet,
            super::resolved_probe_reply(),
            before_arm,
            process_packet,
        )
    }

    #[test]
    fn terminal_probe_holds_lease_for_delayed_reply_and_rejects_concurrent_busy() {
        let (_lock, _reset) = lock_command_tests();
        let probe = crate::runtime::enter_runtime_probe().expect("runtime probe");

        let mut sleeps = 0_usize;
        let delayed = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv enable",
            b"OCV learn enabled",
            10,
            |owner, packet, before_arm| mock_probe_send(owner, packet, before_arm, |_, _, _| true),
            || {
                sleeps += 1;
                if sleeps == 2 {
                    // Concurrent probe during sleep fails Busy without clobbering active probe state.
                    let busy_sleeps = core::cell::Cell::new(0);
                    let concurrent = Commands::probe_terminal_prefix_with(
                        probe,
                        b"other cmd",
                        b"DIFFERENT PREFIX",
                        2,
                        |owner, packet, before_arm| {
                            mock_probe_send(owner, packet, before_arm, |_, _, _| true)
                        },
                        || {
                            busy_sleeps.set(busy_sleeps.get() + 1);
                            true
                        },
                        |mut lease, after_disarm| {
                            lease.release_with(
                                super::resolved_probe_reply(),
                                |_| true,
                                after_disarm,
                            );
                        },
                    );
                    assert_eq!(concurrent, Err(CommandError::Busy));
                    assert_eq!(busy_sleeps.get(), 0);

                    let mut reply_pkt = *b"\x15OCV learn enabled\n";
                    // SAFETY: `reply_pkt` is valid for its length and active while lease is held.
                    unsafe {
                        probe_reply(reply_pkt.as_mut_ptr(), reply_pkt.len() as u32);
                    }
                }
                true
            },
            |mut lease, after_disarm| {
                lease.release_with(super::resolved_probe_reply(), |_| true, after_disarm);
            },
        );
        assert_eq!(delayed, Ok(TerminalProbeOutcome::Matched));
        assert_eq!(sleeps, 2);
        assert_eq!(
            COMMAND_REPLY_STATE.load(Ordering::Acquire) & REPLY_ACTIVE_BIT,
            0
        );
    }

    #[test]
    fn terminal_probe_distinguishes_unmatched_timeout_and_exact_prefix_bytes() {
        let (_lock, _reset) = lock_command_tests();
        let probe = crate::runtime::enter_runtime_probe().expect("runtime probe");

        // Silent drop / timeout reports NoReply after full poll budget and drops lease.
        let mut timeout_sleeps = 0_usize;
        let no_reply = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv save",
            b"OCV EEPROM: saved",
            3,
            |owner, packet, before_arm| mock_probe_send(owner, packet, before_arm, |_, _, _| true),
            || {
                timeout_sleeps += 1;
                true
            },
            |mut lease, after_disarm| {
                lease.release_with(super::resolved_probe_reply(), |_| true, after_disarm);
            },
        );
        assert_eq!(no_reply, Ok(TerminalProbeOutcome::NoReply));
        assert_eq!(timeout_sleeps, 3);
        assert_eq!(
            COMMAND_REPLY_STATE.load(Ordering::Acquire) & REPLY_ACTIVE_BIT,
            0
        );

        // Isolated unmatched reply returns Unmatched without burning full timeout.
        let mut unmatched_sleeps = 0_usize;
        let unmatched = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv save",
            b"OCV EEPROM: saved",
            10,
            |owner, packet, before_arm| {
                mock_probe_send(owner, packet, before_arm, |_, _, reply_fn| {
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
            |mut lease, after_disarm| {
                lease.release_with(super::resolved_probe_reply(), |_| true, after_disarm);
            },
        );
        assert_eq!(unmatched, Ok(TerminalProbeOutcome::Unmatched));
        assert_eq!(unmatched_sleeps, 1);

        // Direct byte comparison rejects colliding FNV-1a prefixes (`PKCYOZLG` vs `LIGNQWHM`).
        let collision = Commands::probe_terminal_prefix_with(
            probe,
            b"probe",
            b"PKCYOZLG",
            1,
            |owner, packet, before_arm| {
                mock_probe_send(owner, packet, before_arm, |_, _, reply_fn| {
                    let mut pkt = *b"\x15LIGNQWHM\n";
                    // SAFETY: `pkt` stays valid for synchronous reply call.
                    unsafe { reply_fn(pkt.as_mut_ptr(), pkt.len() as u32) };
                    true
                })
            },
            || true,
            |mut lease, after_disarm| {
                lease.release_with(super::resolved_probe_reply(), |_| true, after_disarm);
            },
        );
        assert_eq!(collision, Ok(TerminalProbeOutcome::Unmatched));
    }

    #[test]
    fn stale_probe_generation_callback_cannot_complete_subsequent_probe() {
        let (_lock, _reset) = lock_command_tests();
        let probe = crate::runtime::enter_runtime_probe().expect("runtime probe");

        let next = Commands::probe_terminal_prefix_with(
            probe,
            b"batt_soc ocv save",
            b"OCV EEPROM: saved",
            2,
            |owner, packet, before_arm| mock_probe_send(owner, packet, before_arm, |_, _, _| true),
            || {
                let active_gen =
                    u32::from(COMMAND_REPLY_STATE.load(Ordering::Acquire)) & !REPLY_STATUS_MASK;
                let stale_gen = active_gen.wrapping_sub(8).max(4);
                assert_ne!(stale_gen, active_gen);
                // Simulate a delayed callback from an earlier probe generation waking up
                // with a matching prefix during the successor probe's poll loop.
                ProbeCommandReply::handle(stale_gen, b"\x15OCV EEPROM: saved\n");
                true
            },
            |mut lease, after_disarm| {
                lease.release_with(super::resolved_probe_reply(), |_| true, after_disarm);
            },
        );
        assert_eq!(next, Ok(TerminalProbeOutcome::NoReply));
    }

    #[cfg(feature = "provisional-bulk-eeprom")]
    #[test]
    fn fw_version_probe_rejects_concurrent_busy_without_clobbering_reply() {
        let (_lock, _reset) = lock_command_tests();
        let probe = crate::runtime::enter_runtime_probe().expect("runtime probe");

        let result = Commands::probe_fw_version_inner(
            probe,
            |owner, packet, before_arm| {
                mock_probe_send(owner, packet, before_arm, |_, _, reply_fn| {
                    let mut pkt = [0_u8, 7, 0];
                    // SAFETY: `pkt` stays valid for synchronous reply call.
                    unsafe { reply_fn(pkt.as_mut_ptr(), pkt.len() as u32) };
                    // Competing caller while owner is still held returns Busy and must not clear reply.
                    let busy = Commands::probe_fw_version_inner(
                        probe,
                        |o, p, ba| mock_probe_send(o, p, ba, |_, _, _| true),
                        |mut lease, after_disarm| {
                            lease.release_with(
                                super::resolved_probe_reply(),
                                |_| true,
                                after_disarm,
                            );
                        },
                    );
                    assert_eq!(busy, Err(CommandError::Busy));
                    true
                })
            },
            |mut lease, after_disarm| {
                lease.release_with(super::resolved_probe_reply(), |_| true, after_disarm);
            },
        );
        assert_eq!(result, Ok((7, 0)));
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
