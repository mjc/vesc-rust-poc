//! Owned packet framing around the concrete VESC `PACKET_STATE_t` layout.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::marker::PhantomData;
#[cfg(not(target_arch = "arm"))]
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

#[cfg(feature = "alloc")]
use crate::rust_alloc::boxed::Box;
use vescpkg_rs_sys::raw::{PACKET_BUFFER_LEN, PACKET_MAX_PL_LEN, PacketState};

const MAX_PACKET_BYTES: usize = PACKET_MAX_PL_LEN;

#[cfg(not(target_arch = "arm"))]
static PACKET_CODEC_REGISTERED: AtomicBool = AtomicBool::new(false);
#[cfg(not(target_arch = "arm"))]
static PACKET_CODEC_ACTIVE: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "arm"))]
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn disable_callback_dispatch() {
    PACKET_CODEC_ACTIVE.store(false, Ordering::Release);
}

#[cfg(not(target_arch = "arm"))]
fn is_packet_codec_active() -> bool {
    PACKET_CODEC_ACTIVE.load(Ordering::Acquire)
}

#[cfg(target_arch = "arm")]
fn is_packet_codec_active() -> bool {
    crate::runtime::current_callback_flags()
        .is_some_and(|flags| flags.packet_codec_active.load(Ordering::Acquire))
}

struct RegisteredCodec {
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
}

/// Failure returned by packet framing operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PacketError {
    /// The loaded firmware does not expose the packet slot.
    Unavailable,
    /// A packet payload is empty.
    EmptyPacket,
    /// A packet exceeds the pinned firmware framing buffer.
    PacketTooLong,
    /// Another packet codec already owns the global firmware callback.
    Busy,
}

impl_error!(PacketError {
    Unavailable => "packet framing capability is unavailable",
    EmptyPacket => "packet payload is empty",
    PacketTooLong => "packet exceeds the firmware framing buffer",
    Busy => "packet codec is already registered",
});

/// Safe callback behavior for a packet codec.
pub trait PacketHandler {
    /// Transmit one complete framed packet buffer through a scoped slice.
    fn send(data: &[u8]);
    /// Handle one decoded packet payload through a scoped slice.
    fn process(data: &[u8]);
}

/// Firmware packet state owned by the package while registered.
pub struct PacketCodec<H: PacketHandler> {
    state: PacketState,
    _handler: PhantomData<H>,
}

/// Active packet registration borrowing its codec and firmware-owned state.
#[must_use = "dropping PacketRegistration immediately resets and unregisters the packet codec"]
pub struct PacketRegistration<'a, H: PacketHandler> {
    codec: &'a mut PacketCodec<H>,
    registration: RegisteredCodec,
}

/// Active packet registration that owns a heap-allocated codec and firmware-owned state.
///
/// This form can be stored directly in package runtime state; use
/// [`PacketCodec::register_owned`] when a callback must outlive the startup
/// stack frame.
#[cfg(feature = "alloc")]
#[must_use = "dropping OwnedPacketRegistration immediately resets and unregisters the packet codec"]
pub struct OwnedPacketRegistration<H: PacketHandler> {
    codec: Box<PacketCodec<H>>,
    registration: RegisteredCodec,
}

impl<H: PacketHandler> PacketCodec<H> {
    /// Construct an unregistered packet codec with zeroed framing state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: PacketState {
                send_func: None,
                process_func: None,
                rx_read_ptr: 0,
                rx_write_ptr: 0,
                bytes_left: 0,
                rx_buffer: [0; PACKET_BUFFER_LEN],
                tx_buffer: [0; PACKET_BUFFER_LEN],
            },
            _handler: PhantomData,
        }
    }

    /// Register the package-owned state and typed callback trampolines.
    pub fn register(&mut self) -> Result<PacketRegistration<'_, H>, PacketError> {
        let registration = self.register_impl()?;
        Ok(PacketRegistration {
            codec: self,
            registration,
        })
    }

    /// Consume this codec and return a registration that owns heap-allocated state.
    #[cfg(feature = "alloc")]
    pub fn register_owned(self) -> Result<OwnedPacketRegistration<H>, PacketError> {
        let mut codec = Box::new(self);
        let registration = codec.register_impl()?;
        Ok(OwnedPacketRegistration {
            codec,
            registration,
        })
    }

    fn register_impl(&mut self) -> Result<RegisteredCodec, PacketError> {
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(PacketError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let (registered_flag, active_flag) =
            (&flags.packet_codec_registered, &flags.packet_codec_active);
        #[cfg(not(target_arch = "arm"))]
        let (registered_flag, active_flag) = (&PACKET_CODEC_REGISTERED, &PACKET_CODEC_ACTIVE);

        if registered_flag
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(PacketError::Busy);
        }
        active_flag.store(true, Ordering::Release);
        // SAFETY: `self.state` is exclusively owned for the lifetime of the
        // returned registration, and `packet_send`/`packet_process` are static
        // C ABI trampolines gated by `active_flag`.
        let registered = unsafe {
            crate::ffi::packet_init(packet_send::<H>, packet_process::<H>, &raw mut self.state)
        };
        if registered {
            return Ok(RegisteredCodec {
                #[cfg(target_arch = "arm")]
                flags,
            });
        }
        active_flag.store(false, Ordering::Release);
        registered_flag.store(false, Ordering::Release);
        Err(PacketError::Unavailable)
    }
}

impl<H: PacketHandler> Default for PacketCodec<H> {
    fn default() -> Self {
        Self::new()
    }
}

impl<H: PacketHandler> PacketRegistration<'_, H> {
    /// Feed one byte into the registered framing state.
    pub fn process_byte(&mut self, byte: u8) -> Result<(), PacketError> {
        process_byte(&mut self.codec.state, byte)
    }

    /// Send one bounded packet payload through the registered framing state.
    pub fn send_packet(&mut self, data: &[u8]) -> Result<(), PacketError> {
        send_packet(&mut self.codec.state, data)
    }
}

impl<H: PacketHandler> Drop for PacketRegistration<'_, H> {
    fn drop(&mut self) {
        release(&mut self.codec.state, &self.registration);
    }
}

#[cfg(feature = "alloc")]
impl<H: PacketHandler> OwnedPacketRegistration<H> {
    /// Feed one byte into the registered framing state.
    pub fn process_byte(&mut self, byte: u8) -> Result<(), PacketError> {
        process_byte(&mut self.codec.state, byte)
    }

    /// Send one bounded packet payload through the registered framing state.
    pub fn send_packet(&mut self, data: &[u8]) -> Result<(), PacketError> {
        send_packet(&mut self.codec.state, data)
    }
}

#[cfg(feature = "alloc")]
impl<H: PacketHandler> Drop for OwnedPacketRegistration<H> {
    fn drop(&mut self) {
        release(&mut self.codec.state, &self.registration);
    }
}

fn process_byte(state: &mut PacketState, byte: u8) -> Result<(), PacketError> {
    // SAFETY: `state` was initialized by `packet_init` and is exclusively borrowed here.
    unsafe { crate::ffi::packet_process_byte(byte, state) }
        .then_some(())
        .ok_or(PacketError::Unavailable)
}

fn send_packet(state: &mut PacketState, data: &[u8]) -> Result<(), PacketError> {
    if data.is_empty() {
        return Err(PacketError::EmptyPacket);
    }
    if data.len() > MAX_PACKET_BYTES {
        return Err(PacketError::PacketTooLong);
    }
    let length = u32::try_from(data.len()).map_err(|_| PacketError::PacketTooLong)?;
    // SAFETY: `data` points to `length` readable bytes and `state` is an
    // initialized `PacketState` exclusively borrowed for this call.
    unsafe { crate::ffi::packet_send_packet(data.as_ptr().cast_mut(), length, state) }
        .then_some(())
        .ok_or(PacketError::Unavailable)
}

fn release(state: &mut PacketState, registration: &RegisteredCodec) {
    #[cfg(not(target_arch = "arm"))]
    let _ = registration;
    #[cfg(target_arch = "arm")]
    let (registered_flag, active_flag) = (
        &registration.flags.packet_codec_registered,
        &registration.flags.packet_codec_active,
    );
    #[cfg(not(target_arch = "arm"))]
    let (registered_flag, active_flag) = (&PACKET_CODEC_REGISTERED, &PACKET_CODEC_ACTIVE);

    active_flag.store(false, Ordering::Release);
    // SAFETY: `state` is exclusively borrowed during registration drop and
    // resetting it clears firmware framing state before releasing ownership.
    let _ = unsafe { crate::ffi::packet_reset(state) };
    registered_flag.store(false, Ordering::Release);
}

unsafe extern "C" fn packet_send<H: PacketHandler>(data: *mut u8, len: u32) {
    if !is_packet_codec_active() {
        return;
    }
    let len = len as usize;
    // Framed wire buffers carry up to `MAX_PACKET_BYTES` (512) payload bytes
    // plus start/length/CRC/stop overhead (up to 518 bytes) inside `tx_buffer`
    // (`PACKET_BUFFER_LEN` = 520).
    if data.is_null() || len > PACKET_BUFFER_LEN {
        return;
    }
    // SAFETY: firmware invokes `packet_send` with `data` pointing to `len`
    // readable bytes inside `tx_buffer`; `data` is non-null and `len <= PACKET_BUFFER_LEN`.
    let data = unsafe { core::slice::from_raw_parts(data, len) };
    H::send(data);
}

unsafe extern "C" fn packet_process<H: PacketHandler>(data: *mut u8, len: u32) {
    if !is_packet_codec_active() {
        return;
    }
    let len = len as usize;
    if data.is_null() || len > MAX_PACKET_BYTES {
        return;
    }
    // SAFETY: firmware invokes `packet_process` with `data` pointing to `len`
    // readable payload bytes; `data` is non-null and `len <= MAX_PACKET_BYTES`.
    let data = unsafe { core::slice::from_raw_parts(data, len) };
    H::process(data);
}

#[cfg(test)]
mod tests {
    use super::{
        MAX_PACKET_BYTES, PACKET_BUFFER_LEN, PACKET_CODEC_ACTIVE, PacketHandler, packet_process,
        packet_send,
    };
    use core::sync::atomic::{AtomicUsize, Ordering};

    static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    static SEND_CALLS: AtomicUsize = AtomicUsize::new(0);
    static LAST_SEND_LEN: AtomicUsize = AtomicUsize::new(0);
    static PROCESS_CALLS: AtomicUsize = AtomicUsize::new(0);
    static LAST_PROCESS_LEN: AtomicUsize = AtomicUsize::new(0);

    struct Handler;

    impl PacketHandler for Handler {
        fn send(data: &[u8]) {
            SEND_CALLS.fetch_add(1, Ordering::Relaxed);
            LAST_SEND_LEN.store(data.len(), Ordering::Relaxed);
        }

        fn process(data: &[u8]) {
            PROCESS_CALLS.fetch_add(1, Ordering::Relaxed);
            LAST_PROCESS_LEN.store(data.len(), Ordering::Relaxed);
        }
    }

    struct ResetActiveGuard;

    impl Drop for ResetActiveGuard {
        fn drop(&mut self) {
            PACKET_CODEC_ACTIVE.store(false, Ordering::Release);
        }
    }

    fn lock_packet_tests() -> (std::sync::MutexGuard<'static, ()>, ResetActiveGuard) {
        let guard = TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        PACKET_CODEC_ACTIVE.store(false, Ordering::Release);
        SEND_CALLS.store(0, Ordering::Relaxed);
        LAST_SEND_LEN.store(0, Ordering::Relaxed);
        PROCESS_CALLS.store(0, Ordering::Relaxed);
        LAST_PROCESS_LEN.store(0, Ordering::Relaxed);
        (guard, ResetActiveGuard)
    }

    #[test]
    fn late_packet_callbacks_after_drop_fail_closed() {
        let (_lock, _reset) = lock_packet_tests();
        PACKET_CODEC_ACTIVE.store(true, Ordering::Release);
        let mut data = [1, 2];
        // SAFETY: `data` points to `data.len()` readable bytes for these test calls.
        unsafe {
            packet_send::<Handler>(data.as_mut_ptr(), data.len() as u32);
            packet_process::<Handler>(data.as_mut_ptr(), data.len() as u32);
        }
        PACKET_CODEC_ACTIVE.store(false, Ordering::Release);
        // SAFETY: `data` remains valid and both trampolines fail closed when inactive.
        unsafe {
            packet_send::<Handler>(data.as_mut_ptr(), data.len() as u32);
            packet_process::<Handler>(data.as_mut_ptr(), data.len() as u32);
        }
        assert_eq!(SEND_CALLS.load(Ordering::Relaxed), 1);
        assert_eq!(PROCESS_CALLS.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn packet_send_forwards_512_byte_framed_payload_and_enforces_buffer_bounds() {
        let (_lock, _reset) = lock_packet_tests();
        PACKET_CODEC_ACTIVE.store(true, Ordering::Release);

        // A 512-byte payload frames to 3 header bytes + 512 payload + 2 CRC + 1 stop = 518 bytes.
        let mut framed_512 = [0xaa_u8; MAX_PACKET_BYTES + 6];
        assert_eq!(framed_512.len(), 518);
        // SAFETY: `framed_512` is a live 518-byte buffer valid for this test call.
        unsafe { packet_send::<Handler>(framed_512.as_mut_ptr(), framed_512.len() as u32) };
        assert_eq!(SEND_CALLS.load(Ordering::Relaxed), 1);
        assert_eq!(LAST_SEND_LEN.load(Ordering::Relaxed), 518);

        // Exact buffer capacity (520) is accepted; one byte beyond is rejected.
        let mut oversized = [0xbb_u8; PACKET_BUFFER_LEN + 1];
        // SAFETY: `oversized` has at least `PACKET_BUFFER_LEN` readable bytes.
        unsafe { packet_send::<Handler>(oversized.as_mut_ptr(), PACKET_BUFFER_LEN as u32) };
        assert_eq!(SEND_CALLS.load(Ordering::Relaxed), 2);
        assert_eq!(LAST_SEND_LEN.load(Ordering::Relaxed), PACKET_BUFFER_LEN);

        // SAFETY: `oversized` is valid for its length and rejected by the bounds guard.
        unsafe { packet_send::<Handler>(oversized.as_mut_ptr(), oversized.len() as u32) };
        assert_eq!(SEND_CALLS.load(Ordering::Relaxed), 2);

        // Decoded payloads in `packet_process` remain bounded to `MAX_PACKET_BYTES` (512).
        let mut payload = [0xcc_u8; MAX_PACKET_BYTES + 1];
        // SAFETY: `payload` has at least `MAX_PACKET_BYTES` readable bytes.
        unsafe { packet_process::<Handler>(payload.as_mut_ptr(), MAX_PACKET_BYTES as u32) };
        assert_eq!(PROCESS_CALLS.load(Ordering::Relaxed), 1);
        assert_eq!(LAST_PROCESS_LEN.load(Ordering::Relaxed), MAX_PACKET_BYTES);

        // SAFETY: `payload` is valid for its length and rejected by the bounds guard.
        unsafe { packet_process::<Handler>(payload.as_mut_ptr(), payload.len() as u32) };
        assert_eq!(PROCESS_CALLS.load(Ordering::Relaxed), 1);
    }
}
