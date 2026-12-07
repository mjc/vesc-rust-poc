//! Safe adapters for firmware callback pointers.

use core::ffi::c_int;
#[cfg(test)]
use core::ffi::c_void;
#[cfg(test)]
use core::ptr;
use core::ptr::NonNull;

#[cfg(test)]
use vescpkg_rs_sys::NativeImage;
use vescpkg_rs_sys::{LbmValue, LibInfo, MutablePacket, StopHandler};

/// Maximum app-data payload accepted by VESC firmware.
pub const MAX_APP_DATA_PAYLOAD_LEN: usize = 511;

/// Failure returned when an app-data callback cannot stage its reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum AppDataReplyError {
    /// The reply exceeds the firmware's 511-byte app-data limit.
    PayloadTooLarge,
    /// The requested response prefix length exceeds the caller's slice.
    SliceOutOfBounds,
}

impl core::fmt::Display for AppDataReplyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::PayloadTooLarge => f.write_str("app-data reply exceeds 511 bytes"),
            Self::SliceOutOfBounds => f.write_str("app-data reply length exceeds source slice"),
        }
    }
}

impl core::error::Error for AppDataReplyError {}

/// Borrowed application-data bytes delivered by firmware.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppDataPacket<'a>(&'a [u8]);

impl<'a> AppDataPacket<'a> {
    /// Wrap packet bytes for host-side callback tests.
    #[must_use]
    pub const fn from_bytes(bytes: &'a [u8]) -> Self {
        Self(bytes)
    }

    /// Borrow the packet payload.
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8] {
        self.0
    }
}

impl AsRef<[u8]> for AppDataPacket<'_> {
    fn as_ref(&self) -> &[u8] {
        self.0
    }
}

/// Runtime-owned storage for one app-data reply.
pub(crate) struct AppDataReplyBuffer {
    bytes: [u8; MAX_APP_DATA_PAYLOAD_LEN],
    len: Option<u16>,
}

impl AppDataReplyBuffer {
    #[cfg(not(target_arch = "arm"))]
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self {
            bytes: [0; MAX_APP_DATA_PAYLOAD_LEN],
            len: None,
        }
    }

    /// Initialize an `AppDataReplyBuffer` directly in heap storage without
    /// staging 511 zero bytes on the package loader's stack.
    ///
    /// # Safety
    ///
    /// `slot` must point to valid, aligned, writable storage for one
    /// `AppDataReplyBuffer`.
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) unsafe fn init_in_place(slot: *mut Self) {
        // SAFETY: the caller guarantees `slot` points to valid, aligned,
        // writable storage for `AppDataReplyBuffer`.
        unsafe {
            (&raw mut (*slot).bytes).write_bytes(0, 1);
            (&raw mut (*slot).len).write(None);
        }
    }

    #[cfg(any(test, feature = "test-support"))]
    pub(crate) fn clear(&mut self) {
        self.len = None;
    }

    #[cfg(not(any(test, feature = "test-support")))]
    fn clear(&mut self) {
        self.len = None;
    }

    #[cfg(any(test, feature = "test-support"))]
    pub(crate) fn as_bytes(&self) -> Option<&[u8]> {
        self.len.and_then(|len| self.bytes.get(..usize::from(len)))
    }

    #[cfg(not(any(test, feature = "test-support")))]
    fn as_bytes(&self) -> Option<&[u8]> {
        self.len.and_then(|len| self.bytes.get(..usize::from(len)))
    }
}

/// Outcome of staging a conditional app-data reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppDataReplyOutcome {
    /// A reply payload was staged for transmission.
    Staged,
    /// The handler chose not to emit a reply.
    NoReply,
}

/// Bounded byte cursor for staging a variable-length packet into a mutable buffer.
pub struct PacketWriter<'a> {
    bytes: &'a mut [u8],
    len: usize,
    overflowed: bool,
}

impl<'a> PacketWriter<'a> {
    /// Start writing at offset zero of `bytes`.
    #[must_use]
    pub fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            len: 0,
            overflowed: false,
        }
    }

    /// Return total capacity of the backing buffer in bytes.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.bytes.len()
    }

    /// Return the number of bytes written so far.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Return whether no bytes have been written yet.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Return how many bytes remain before reaching capacity.
    #[must_use]
    pub const fn remaining(&self) -> usize {
        self.bytes.len().saturating_sub(self.len)
    }

    /// Return whether any write attempted to exceed the backing buffer capacity.
    #[must_use]
    pub const fn overflowed(&self) -> bool {
        self.overflowed
    }

    /// Borrow the slice of bytes written so far.
    #[must_use]
    pub fn written(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or(self.bytes)
    }

    /// Append one byte if space remains, returning `false` on overflow.
    pub fn push_u8(&mut self, value: u8) -> bool {
        if let Some(slot) = self.bytes.get_mut(self.len) {
            *slot = value;
            self.len = self.len.saturating_add(1);
            true
        } else {
            self.overflowed = true;
            false
        }
    }

    /// Append as many bytes from `values` as fit, returning `false` on truncation.
    pub fn extend_from_slice(&mut self, values: &[u8]) -> bool {
        let Some(tail) = self.bytes.get_mut(self.len..) else {
            self.overflowed = true;
            return false;
        };
        let count = values.len().min(tail.len());
        if let (Some(dst), Some(src)) = (tail.get_mut(..count), values.get(..count)) {
            dst.copy_from_slice(src);
        }
        self.len = self.len.saturating_add(count);
        if count < values.len() {
            self.overflowed = true;
            false
        } else {
            true
        }
    }

    /// Append a big-endian `u16`.
    pub fn push_u16_be(&mut self, value: u16) -> bool {
        self.extend_from_slice(&value.to_be_bytes())
    }

    /// Append a little-endian `u16`.
    pub fn push_u16_le(&mut self, value: u16) -> bool {
        self.extend_from_slice(&value.to_le_bytes())
    }

    /// Append a big-endian `u32`.
    pub fn push_u32_be(&mut self, value: u32) -> bool {
        self.extend_from_slice(&value.to_be_bytes())
    }

    /// Append a little-endian `u32`.
    pub fn push_u32_le(&mut self, value: u32) -> bool {
        self.extend_from_slice(&value.to_le_bytes())
    }

    /// Overwrite an already-written byte at `index`, returning `false` if out of bounds.
    pub fn set_u8(&mut self, index: usize, value: u8) -> bool {
        if index < self.len
            && let Some(slot) = self.bytes.get_mut(index)
        {
            *slot = value;
            true
        } else {
            false
        }
    }
}

/// Callback-scoped writer for one app-data reply.
///
/// Package code can stage reply bytes through this capability but cannot
/// construct or retain the runtime-owned storage behind it.
pub struct AppDataReply<'a> {
    buffer: &'a mut AppDataReplyBuffer,
}

impl AppDataReply<'_> {
    pub(crate) fn new(buffer: &mut AppDataReplyBuffer) -> AppDataReply<'_> {
        AppDataReply { buffer }
    }

    /// Copy one callback-local response into owned storage.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::PayloadTooLarge`] when `bytes`
    /// exceeds VESC's 511-byte app-data limit.
    pub fn write(&mut self, bytes: &[u8]) -> Result<(), AppDataReplyError> {
        let Some(destination) = self.buffer.bytes.get_mut(..bytes.len()) else {
            return Err(AppDataReplyError::PayloadTooLarge);
        };
        let len = u16::try_from(bytes.len()).map_err(|_| AppDataReplyError::PayloadTooLarge)?;
        destination.copy_from_slice(bytes);
        self.buffer.len = Some(len);
        Ok(())
    }

    /// Copy the first `len` bytes of `bytes` into owned reply storage.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::SliceOutOfBounds`] when `len > bytes.len()`,
    /// or [`AppDataReplyError::PayloadTooLarge`] when `len` exceeds 511 bytes.
    pub fn write_prefix(&mut self, bytes: &[u8], len: usize) -> Result<(), AppDataReplyError> {
        let prefix = bytes
            .get(..len)
            .ok_or(AppDataReplyError::SliceOutOfBounds)?;
        self.write(prefix)
    }

    /// Borrow callback-owned scratch space without using the callback stack.
    ///
    /// The scratch bytes are discarded unless [`Self::write`] is called later.
    /// Returns `None` when `LEN` exceeds the firmware app-data buffer.
    pub fn with_scratch<const LEN: usize, R>(
        &mut self,
        operation: impl FnOnce(&mut [u8; LEN]) -> R,
    ) -> Option<R> {
        let scratch = <&mut [u8; LEN]>::try_from(self.buffer.bytes.get_mut(..LEN)?).ok()?;
        Some(operation(scratch))
    }

    /// Stage a variable-length response directly into runtime-owned storage using [`PacketWriter`].
    ///
    /// Clears any previously staged reply before invoking `fill`.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::PayloadTooLarge`] when writes overflow the 511-byte
    /// app-data limit.
    pub fn write_with(
        &mut self,
        fill: impl FnOnce(&mut PacketWriter<'_>),
    ) -> Result<(), AppDataReplyError> {
        self.write_with_outcome(|writer| {
            fill(writer);
            AppDataReplyOutcome::Staged
        })
        .map(|_| ())
    }

    /// Conditionally stage a variable-length response using [`PacketWriter`].
    ///
    /// Clears any previously staged reply before invoking `fill`.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::PayloadTooLarge`] when staging is requested
    /// after writes overflowed the 511-byte app-data limit.
    pub fn write_with_outcome(
        &mut self,
        fill: impl FnOnce(&mut PacketWriter<'_>) -> AppDataReplyOutcome,
    ) -> Result<AppDataReplyOutcome, AppDataReplyError> {
        self.buffer.len = None;
        let mut writer = PacketWriter::new(&mut self.buffer.bytes);
        let outcome = fill(&mut writer);
        match outcome {
            AppDataReplyOutcome::NoReply => return Ok(AppDataReplyOutcome::NoReply),
            AppDataReplyOutcome::Staged => {}
        }
        if writer.overflowed() {
            return Err(AppDataReplyError::PayloadTooLarge);
        }
        let len = u16::try_from(writer.len()).map_err(|_| AppDataReplyError::PayloadTooLarge)?;
        self.buffer.len = Some(len);
        Ok(AppDataReplyOutcome::Staged)
    }

    /// Stage a variable-length response directly in a fixed-capacity app-data scratch array.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::SliceOutOfBounds`] when `LEN` or the written length exceeds the
    /// scratch buffer, or [`AppDataReplyError::PayloadTooLarge`] when `len` exceeds 511 bytes.
    pub fn write_with_scratch<const LEN: usize>(
        &mut self,
        fill: impl FnOnce(&mut [u8; LEN]) -> Option<usize>,
    ) -> Result<AppDataReplyOutcome, AppDataReplyError> {
        let Some(scratch) = self
            .buffer
            .bytes
            .get_mut(..LEN)
            .and_then(|slice| <&mut [u8; LEN]>::try_from(slice).ok())
        else {
            return Err(AppDataReplyError::SliceOutOfBounds);
        };
        // Invalidate any previously staged reply before letting the caller write into `scratch`.
        self.buffer.len = None;
        let Some(len) = fill(scratch) else {
            return Ok(AppDataReplyOutcome::NoReply);
        };
        if len > LEN {
            return Err(AppDataReplyError::SliceOutOfBounds);
        }
        if len > MAX_APP_DATA_PAYLOAD_LEN {
            return Err(AppDataReplyError::PayloadTooLarge);
        }
        let len = u16::try_from(len).map_err(|_| AppDataReplyError::PayloadTooLarge)?;
        self.buffer.len = Some(len);
        Ok(AppDataReplyOutcome::Staged)
    }
}

struct PreparedAppDataReply<'a>(&'a [u8]);

impl PreparedAppDataReply<'_> {
    fn send_with(self, send: impl FnOnce(&[u8])) {
        send(self.0);
    }
}

/// Borrow nullable loader metadata from a firmware entrypoint.
///
/// # Safety
///
/// `info` must be null or point to live, exclusively borrowed loader metadata
/// for the returned borrow.
pub unsafe fn loader_info_mut<'a>(info: *mut LibInfo) -> Option<&'a mut LibInfo> {
    // SAFETY: the caller guarantees a non-null pointer is live and exclusively borrowed.
    NonNull::new(info).map(|mut info| unsafe { info.as_mut() })
}

/// Resolve a package-local code address through loader metadata.
#[cfg(any(test, all(not(test), target_arch = "arm")))]
pub(crate) fn resolve_native_handler_addr(info: &LibInfo, handler_addr: usize) -> usize {
    vescpkg_rs_sys::NativeImage::from_info(info).resolve_addr(handler_addr)
}

pub(crate) fn stop_handler_for_loader(info: &LibInfo, stop_handler: StopHandler) -> StopHandler {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        #[expect(
            clippy::as_conversions,
            reason = "Rust provides no non-cast conversion from a function pointer to its code address"
        )]
        fn address(handler: StopHandler) -> usize {
            handler as usize
        }

        let handler_addr = resolve_native_handler_addr(info, address(stop_handler));
        // SAFETY: `handler_addr` is the relocated address of the same stop
        // function and therefore retains its exact C ABI.
        unsafe { core::mem::transmute::<usize, StopHandler>(handler_addr) }
    }

    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        let _ = info;
        stop_handler
    }
}

/// Convert firmware app-data callback arguments into a packet view.
pub(crate) unsafe fn app_data_packet<'a>(data: *mut u8, len: u32) -> Option<AppDataPacket<'a>> {
    let len = usize::try_from(len).ok()?;
    // SAFETY: the caller guarantees the firmware buffer covers `len` bytes.
    unsafe { borrowed_slice(data.cast_const(), len) }.map(AppDataPacket)
}

/// Permission to perform slow or re-entrant firmware effects.
///
/// Production package code cannot construct or retain this value. Lifecycle
/// contexts lend it only for an explicit effect phase.
pub struct FirmwareEffects {
    #[cfg(all(not(test), target_arch = "arm"))]
    gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
    _private: (),
}

impl FirmwareEffects {
    #[cfg(not(all(not(test), target_arch = "arm")))]
    pub(crate) const fn new() -> Self {
        Self {
            #[cfg(all(not(test), target_arch = "arm"))]
            gpio_leases: None,
            _private: (),
        }
    }

    #[cfg(all(not(test), target_arch = "arm"))]
    pub(crate) fn with_gpio_leases<R>(
        gpio_leases: Option<&'static core::sync::atomic::AtomicU32>,
        operation: impl for<'effects> FnOnce(&'effects Self) -> R,
    ) -> R {
        operation(&Self {
            gpio_leases,
            _private: (),
        })
    }

    #[cfg(not(all(not(test), target_arch = "arm")))]
    pub(crate) fn with<R>(operation: impl for<'effects> FnOnce(&'effects Self) -> R) -> R {
        operation(&Self::new())
    }

    /// Access firmware capabilities during this unlocked effect phase.
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            crate::Firmware::from_gpio_leases(self.gpio_leases)
        }
        #[cfg(not(all(not(test), target_arch = "arm")))]
        {
            #[cfg(target_arch = "arm")]
            {
                crate::Firmware::from_gpio_leases(None)
            }
            #[cfg(not(target_arch = "arm"))]
            {
                crate::Firmware::new()
            }
        }
    }

    /// Return a lifetime-bound custom-EEPROM handle for this effect phase.
    #[must_use]
    pub const fn eeprom(&self) -> crate::Eeprom<'_> {
        crate::Eeprom::new(self)
    }

    /// Return a lifetime-bound mutable settings handle for this effect phase.
    #[must_use]
    pub const fn settings(&self) -> crate::SettingsMut<'_> {
        crate::SettingsMut::new(self)
    }

    /// Return a lifetime-bound NVM handle for this effect phase.
    #[must_use]
    pub const fn nvm(&self) -> crate::NvmEffects<'_> {
        crate::NvmEffects::new(crate::Nvm::new(), self)
    }

    /// Return a lifetime-bound controller-input handle for this effect phase.
    #[must_use]
    pub const fn inputs(&self) -> crate::InputsEffects<'_> {
        crate::InputsEffects::new(self)
    }

    /// Send a NUL-terminated C string directly through firmware's constant `%s` path.
    ///
    /// Static C-string literals (such as `c"saved"`) bypass stack buffering and byte copying.
    ///
    /// # Errors
    ///
    /// Returns [`crate::LogError::Unsupported`] when the target firmware does not expose its
    /// logging slot.
    pub fn log_cstr(&self, message: &core::ffi::CStr) -> Result<(), crate::LogError> {
        // SAFETY: `CStr` guarantees a readable, NUL-terminated C string for this call.
        let sent = unsafe { crate::ffi::printf_data(message.as_ptr()) };
        sent.ok_or(crate::LogError::Unsupported)
    }
}

/// One admitted firmware callback with short, exclusive package-state phases.
///
/// The callback keeps package state alive until this context is dropped.
/// [`Self::with_state`] acquires the state lock only for its closure, while
/// [`Self::with_effects`] lends firmware-effect permission only outside that
/// state borrow.
pub struct StatefulCallbackContext<'a, T: crate::PackageRuntimeState> {
    state: crate::runtime::PackageStateSession<'a, T>,
    #[cfg(any(test, feature = "test-support"))]
    state_phase_count: usize,
}

impl<'a, T: crate::PackageRuntimeState> StatefulCallbackContext<'a, T> {
    pub(crate) fn begin(source: &crate::PackageStateAccess<'a, T>) -> Option<Self> {
        source.begin_callback().map(|state| Self {
            state,
            #[cfg(any(test, feature = "test-support"))]
            state_phase_count: 0,
        })
    }

    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    pub(crate) fn for_test(state: &'a mut T) -> Self {
        Self {
            state: crate::runtime::PackageStateSession::direct(state),
            state_phase_count: 0,
        }
    }

    /// Access firmware capabilities for this callback.
    #[must_use]
    pub fn firmware(&self) -> crate::Firmware {
        #[cfg(target_arch = "arm")]
        {
            crate::Firmware::from_gpio_leases(Some(self.state.gpio_leases()))
        }
        #[cfg(not(target_arch = "arm"))]
        {
            crate::Firmware::new()
        }
    }

    /// Run one short, shared read-only package-state phase.
    ///
    /// The state lock is released before this method returns while the callback
    /// lifecycle admission remains active. References borrowed from package
    /// state cannot escape the closure.
    pub fn with_state<R>(&mut self, operation: impl for<'state> FnOnce(&'state T) -> R) -> R {
        #[cfg(any(test, feature = "test-support"))]
        {
            self.state_phase_count += 1;
        }
        self.state.with_state(operation)
    }

    /// Run one short, exclusive mutable package-state phase.
    ///
    /// The state lock is released before this method returns while the callback
    /// lifecycle admission remains active. References borrowed from package
    /// state cannot escape the closure.
    pub fn with_state_mut<R>(
        &mut self,
        operation: impl for<'state> FnOnce(&'state mut T) -> R,
    ) -> R {
        #[cfg(any(test, feature = "test-support"))]
        {
            self.state_phase_count += 1;
        }
        self.state.with_state_mut(operation)
    }

    #[cfg(any(test, feature = "test-support"))]
    pub(crate) const fn state_phase_count(&self) -> usize {
        self.state_phase_count
    }

    /// Run one slow or potentially re-entrant firmware-effect phase.
    ///
    /// The borrowed permission cannot escape this closure. Because both state
    /// and effect phases require exclusive context access, safe package code
    /// cannot nest one inside the other.
    pub fn with_effects<R>(
        &mut self,
        operation: impl for<'effects> FnOnce(&'effects FirmwareEffects) -> R,
    ) -> R {
        #[cfg(all(not(test), target_arch = "arm"))]
        {
            FirmwareEffects::with_gpio_leases(Some(self.state.gpio_leases()), operation)
        }
        #[cfg(not(all(not(test), target_arch = "arm")))]
        {
            FirmwareEffects::with(operation)
        }
    }
}

/// App-data behavior backed by package state recovered from firmware.
pub trait AppDataHandler {
    /// Package state installed by startup.
    type State: crate::PackageRuntimeState;

    /// Handle one firmware app-data packet and optionally write its response.
    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    );
}

/// Package-local app-data callback generated by the firmware callback macros.
///
/// The callback's package-local address is consumed by [`crate::PackageStart`]
/// during registration. PIC may materialize it as either an image offset or an
/// already loaded address. Package code implements this trait through a callback
/// macro rather than naming the firmware ABI entry directly.
///
/// C map: Float Out Boy passes `on_command_received` directly to
/// `VESC_IF->set_app_data_handler` at `third_party/float-out-boy/src/main.c:2456`;
/// VESC stores and invokes that exact function pointer at
/// `third_party/vesc/comm/commands.c:1820-1828` and `:770-776`.
#[doc(hidden)]
pub unsafe trait PackageAppDataCallback: AppDataHandler + Sized {
    /// Return the callback's package-local function address.
    #[doc(hidden)]
    fn image_address() -> usize;

    /// Return the runtime state type required by this callback, when stateful.
    #[doc(hidden)]
    #[must_use]
    fn state_type() -> Option<core::any::TypeId> {
        Some(core::any::TypeId::of::<Self::State>())
    }

    /// Return state access rooted in this package's loader identity.
    #[doc(hidden)]
    #[cfg(target_arch = "arm")]
    #[must_use]
    fn state_source() -> crate::PackageStateAccess<'static, Self::State>;

    /// Return host-test state access rooted in the package runtime store.
    #[doc(hidden)]
    #[cfg(not(target_arch = "arm"))]
    #[must_use]
    fn state_source() -> crate::PackageStateAccess<'static, Self::State> {
        crate::PackageStateAccess::from_store(
            <Self::State as crate::PackageRuntimeState>::runtime_store(),
        )
    }
}

fn prepare_app_data_reply<'a, T: AppDataHandler>(
    source: &crate::PackageStateAccess<'_, T::State>,
    packet: AppDataPacket<'_>,
    buffer: &'a mut AppDataReplyBuffer,
) -> Option<PreparedAppDataReply<'a>> {
    buffer.clear();
    let mut context = StatefulCallbackContext::begin(source)?;
    let mut reply = AppDataReply::new(buffer);
    T::handle(&mut context, packet, &mut reply);
    buffer.as_bytes().map(PreparedAppDataReply)
}

#[cfg(any(test, feature = "test-support"))]
pub(crate) fn invoke_stateful_app_data_handler_with_reply<T: AppDataHandler>(
    packet: &[u8],
    reply_out: &mut [u8],
) -> Option<(usize, Option<usize>)> {
    let source = crate::PackageStateAccess::from_store(
        <T::State as crate::PackageRuntimeState>::runtime_store(),
    );
    let mut context = StatefulCallbackContext::begin(&source)?;
    let mut buffer = AppDataReplyBuffer::new();
    let mut reply = AppDataReply::new(&mut buffer);
    T::handle(&mut context, AppDataPacket::from_bytes(packet), &mut reply);
    let reply_len = buffer.as_bytes().map(|bytes| {
        let copied = bytes.len().min(reply_out.len());
        if let (Some(dst), Some(src)) = (reply_out.get_mut(..copied), bytes.get(..copied)) {
            dst.copy_from_slice(src);
        }
        bytes.len()
    });
    Some((context.state_phase_count(), reply_len))
}

#[cfg(any(test, feature = "test-support"))]
pub(crate) fn invoke_stateful_app_data_handler<T: AppDataHandler>(packet: &[u8]) -> bool {
    invoke_stateful_app_data_handler_with_reply::<T>(packet, &mut []).is_some()
}

#[cfg(any(test, feature = "test-support"))]
pub(crate) fn invoke_stateful_app_data_handler_with_phase_count<T: AppDataHandler>(
    packet: &[u8],
) -> Option<usize> {
    invoke_stateful_app_data_handler_with_reply::<T>(packet, &mut []).map(|(phases, _)| phases)
}

/// Firmware ABI trampoline for a state-backed app-data handler.
///
/// # Safety
///
/// `data` must be null with `len == 0` or point to `len` readable bytes that stay valid for this
/// call.
pub unsafe extern "C" fn app_data_handler<T: PackageAppDataCallback>(data: *mut u8, len: u32) {
    // SAFETY: the caller guarantees `data` is null with `len == 0` or points
    // to `len` readable bytes for the duration of this callback.
    let Some(packet) = (unsafe { app_data_packet(data, len) }) else {
        return;
    };
    let source = T::state_source();
    #[cfg(target_arch = "arm")]
    let _ = source.with_app_data_reply_buffer(|buffer| {
        if let Some(reply) = prepare_app_data_reply::<T>(&source, packet, buffer) {
            #[cfg(not(test))]
            reply.send_with(|bytes| {
                let _ = crate::bindings::AppDataBindings::send_app_data_bytes(
                    &crate::bindings::RealBindings,
                    bytes,
                );
            });
            #[cfg(test)]
            let _ = reply;
        }
    });
    #[cfg(not(target_arch = "arm"))]
    {
        let mut buffer = AppDataReplyBuffer::new();
        if let Some(reply) = prepare_app_data_reply::<T>(&source, packet, &mut buffer) {
            #[cfg(not(test))]
            reply.send_with(|bytes| {
                let _ = crate::bindings::AppDataBindings::send_app_data_bytes(
                    &crate::bindings::RealBindings,
                    bytes,
                );
            });
            #[cfg(test)]
            let _ = reply;
        }
    }
}

/// Define a package-local app-data callback backed by package state.
///
/// C map: generated callbacks recover package state through `ARG(PROG_ADDR)`
/// from `third_party/vesc_pkg_lib/vesc_c_if.h:697-700` before dispatching.
#[macro_export]
macro_rules! firmware_stateful_app_data_callback {
    ($callback:ty) => {
        const _: () = {
            #[doc = "Package-local firmware app-data callback."]
            #[inline(never)]
            pub unsafe extern "C" fn __vescpkg_app_data_callback(data: *mut u8, len: u32) {
                // SAFETY: firmware invokes the registered app-data callback with
                // `data` pointing to `len` readable bytes for this call.
                unsafe { $crate::__macro_support::app_data_handler::<$callback>(data, len) };
            }

            // SAFETY: `__vescpkg_app_data_callback` has the exact VESC app-data C ABI
            // and is emitted inside this package image.
            unsafe impl $crate::__macro_support::PackageAppDataCallback for $callback {
                fn image_address() -> usize {
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_app_data_callback);
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_app_data_callback
                    );
                    __vescpkg_app_data_callback as *const () as usize
                }

                fn state_type() -> Option<core::any::TypeId> {
                    Some(core::any::TypeId::of::<
                        <$callback as $crate::AppDataHandler>::State,
                    >())
                }

                #[cfg(target_arch = "arm")]
                fn state_source() -> $crate::PackageStateAccess<'static, Self::State> {
                    // SAFETY: `__firmware_package_state_ptr` recovers the live `Self::State`
                    // installed by package startup in this image's ARG slot.
                    unsafe {
                        $crate::__macro_support::__package_state_access(
                            <Self::State as $crate::PackageRuntimeState>::runtime_store(),
                            || {
                                $crate::__macro_support::__firmware_package_state_ptr::<
                                    Self::State,
                                >(
                                    $crate::firmware_package_program_address!(
                                        __vescpkg_app_data_callback
                                    ),
                                )
                            },
                        )
                    }
                }
            }
        };
    };
    ($name:ident, $callback:ty) => {
        #[doc = "Package-local firmware app-data callback."]
        #[cfg_attr(all(not(test), target_arch = "arm"), unsafe(no_mangle))]
        #[inline(never)]
        pub unsafe extern "C" fn $name(data: *mut u8, len: u32) {
            // SAFETY: firmware invokes the registered app-data callback with
            // `data` pointing to `len` readable bytes for this call.
            unsafe { $crate::__macro_support::app_data_handler::<$callback>(data, len) };
        }

        $crate::__vescpkg_image_offset!($name);

        // SAFETY: `$name` has the exact VESC app-data C ABI and is emitted
        // inside this package image.
        unsafe impl $crate::__macro_support::PackageAppDataCallback for $callback {
            fn image_address() -> usize {
                $crate::__vescpkg_stack_audit_record!(
                    $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                    0_u32,
                    $name
                );
                $name as *const () as usize
            }

            fn state_type() -> Option<core::any::TypeId> {
                Some(core::any::TypeId::of::<
                    <$callback as $crate::AppDataHandler>::State,
                >())
            }

            #[cfg(target_arch = "arm")]
            fn state_source() -> $crate::PackageStateAccess<'static, Self::State> {
                // SAFETY: `__firmware_package_state_ptr` recovers the live `Self::State`
                // installed by package startup in this image's ARG slot.
                unsafe {
                    $crate::__macro_support::__package_state_access(
                        <Self::State as $crate::PackageRuntimeState>::runtime_store(),
                        || {
                            $crate::__macro_support::__firmware_package_state_ptr::<Self::State>(
                                $crate::firmware_package_program_address!($name),
                            )
                        },
                    )
                }
            }
        }
    };
}

/// Convert `LispBM` extension callback arguments into typed values.
///
/// # Safety
///
/// `args` must be null with `arg_count == 0` or point to `arg_count` `LispBM`
/// values that stay valid for the returned borrow.
pub(crate) unsafe fn lbm_args<'a>(args: *mut u32, arg_count: u32) -> Option<&'a [LbmValue]> {
    let len = usize::try_from(arg_count).ok()?;
    // SAFETY: the caller guarantees the pointer covers `arg_count` live values.
    unsafe { borrowed_slice(args.cast::<LbmValue>().cast_const(), len) }
}

/// Borrowed serialized custom-config bytes with their firmware ABI length.
///
/// VESC's `set_cfg` callback carries only a pointer, so the callback's const
/// `LEN` is the length contract shared by get, set, and package state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigBytes<'a, const LEN: usize>(&'a [u8; LEN]);

impl<'a, const LEN: usize> ConfigBytes<'a, LEN> {
    /// Wrap serialized configuration bytes.
    #[must_use]
    pub const fn new(bytes: &'a [u8; LEN]) -> Self {
        Self(bytes)
    }

    /// Return the serialized configuration bytes.
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8; LEN] {
        self.0
    }
}

/// Borrowed custom-config XML bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigXml<'a>(&'a [u8]);

impl<'a> ConfigXml<'a> {
    /// Wrap custom-config XML bytes.
    #[must_use]
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self(bytes)
    }

    /// Return the XML bytes.
    #[must_use]
    pub const fn as_bytes(self) -> &'a [u8] {
        self.0
    }
}

/// Mutable custom-config output buffer for `get_cfg` callbacks.
struct CustomConfigGetBuffer<'a>(MutablePacket<'a>);

impl CustomConfigGetBuffer<'_> {
    /// Borrow the firmware-provided output buffer.
    pub unsafe fn new<'a>(buffer: *mut u8, len: usize) -> Option<CustomConfigGetBuffer<'a>> {
        // SAFETY: the caller guarantees the buffer is writable for `len` bytes.
        unsafe { mutable_bytes(buffer, len) }.map(CustomConfigGetBuffer)
    }

    /// Write serialized config bytes into the firmware-provided output buffer.
    fn write<const LEN: usize>(&mut self, payload: ConfigBytes<'_, LEN>) -> c_int {
        let Some(destination) = self.0.0.get_mut(..payload.as_bytes().len()) else {
            return 0;
        };
        destination.copy_from_slice(payload.as_bytes());
        c_int::try_from(payload.as_bytes().len()).unwrap_or(c_int::MAX)
    }
}

/// Borrowed custom-config input for `set_cfg` callbacks.
unsafe fn custom_config_payload<'a, const LEN: usize>(
    buffer: *mut u8,
) -> Option<ConfigBytes<'a, LEN>> {
    // SAFETY: the caller guarantees the firmware buffer contains `LEN` bytes.
    let bytes = unsafe { borrowed_slice(buffer.cast_const(), LEN) }?;
    <&[u8; LEN]>::try_from(bytes).ok().map(ConfigBytes::new)
}

/// Custom-config behavior backed by package runtime state.
pub trait StatefulCustomConfigCallback<const LEN: usize> {
    /// Package state installed by startup.
    type State: crate::PackageRuntimeState;
    /// Package-specific configuration rejection.
    type Error;

    /// Return the static serialized default config.
    fn default_config() -> ConfigBytes<'static, LEN>;

    /// Return the current config borrowed from package state.
    fn current_config(state: &Self::State) -> ConfigBytes<'_, LEN>;

    /// Store config bytes borrowed for the duration of this callback.
    ///
    /// # Errors
    ///
    /// Returns the package-specific error when the configuration is rejected.
    fn set_config(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        config: ConfigBytes<'_, LEN>,
    ) -> Result<(), Self::Error>;

    /// Return the config XML bytes.
    fn config_xml() -> ConfigXml<'static>;
}

/// Concrete package-local custom-config symbols generated for a callback type.
///
/// Package authors get this implementation from
/// [`crate::firmware_stateful_custom_config_callbacks`].
#[doc(hidden)]
pub unsafe trait PackageCustomConfigCallback<const LEN: usize>:
    StatefulCustomConfigCallback<LEN> + Sized
{
    /// Return state access rooted in this package's loader identity.
    #[doc(hidden)]
    #[cfg(target_arch = "arm")]
    #[must_use]
    fn state_source() -> crate::PackageStateAccess<'static, Self::State>;

    /// Return host-test state access rooted in the package runtime store.
    #[doc(hidden)]
    #[cfg(not(target_arch = "arm"))]
    #[must_use]
    fn state_source() -> crate::PackageStateAccess<'static, Self::State> {
        crate::PackageStateAccess::from_store(
            <Self::State as crate::PackageRuntimeState>::runtime_store(),
        )
    }

    /// Return package-local get, set, and XML callback addresses.
    #[doc(hidden)]
    fn image_addresses() -> (usize, usize, usize);

    #[doc(hidden)]
    unsafe fn get(buffer: *mut u8, is_default: bool) -> core::ffi::c_int {
        // SAFETY: firmware supplies a writable `LEN`-byte config buffer when it
        // requests bytes; the trampoline validates the pointer before writing.
        unsafe { stateful_custom_config_get::<Self, LEN>(buffer, is_default) }
    }

    #[doc(hidden)]
    unsafe fn set(buffer: *mut u8) -> bool {
        // SAFETY: firmware supplies a readable `LEN`-byte config buffer; the
        // trampoline validates the pointer before exposing those bytes.
        unsafe { stateful_custom_config_set::<Self, LEN>(buffer) }
    }

    #[doc(hidden)]
    unsafe fn xml(buffer: *mut *mut u8) -> core::ffi::c_int {
        // SAFETY: firmware supplies one writable pointer slot; the trampoline
        // validates it before storing the package's static XML address.
        unsafe { stateful_custom_config_xml::<Self, LEN>(buffer) }
    }
}

/// Firmware ABI trampoline for state-backed custom-config get callbacks.
///
/// # Safety
///
/// `buffer` must point to `LEN` writable bytes when the firmware expects a config copy.
pub unsafe extern "C" fn stateful_custom_config_get<T, const LEN: usize>(
    buffer: *mut u8,
    is_default: bool,
) -> c_int
where
    T: PackageCustomConfigCallback<LEN>,
{
    // SAFETY: the callback contract guarantees a writable `LEN`-byte buffer.
    let Some(mut buffer) = (unsafe { CustomConfigGetBuffer::new(buffer, LEN) }) else {
        return 0;
    };
    if is_default {
        return buffer.write(T::default_config());
    }
    T::state_source()
        .with(|state| buffer.write(T::current_config(state)))
        .unwrap_or(0)
}

/// Firmware ABI trampoline for state-backed custom-config set callbacks.
///
/// # Safety
///
/// VESC must uphold its `set_cfg` callback contract: `buffer` points to the
/// complete `LEN`-byte serialized config for the duration of this call. The C
/// callback ABI does not provide a separate runtime length.
pub unsafe extern "C" fn stateful_custom_config_set<T, const LEN: usize>(buffer: *mut u8) -> bool
where
    T: PackageCustomConfigCallback<LEN>,
{
    // SAFETY: firmware upholds its `set_cfg` contract that `buffer` points to
    // `LEN` readable config bytes for the duration of this callback.
    unsafe { custom_config_payload::<LEN>(buffer) }.is_some_and(|payload| {
        let source = T::state_source();
        StatefulCallbackContext::begin(&source)
            .is_some_and(|mut context| T::set_config(&mut context, payload).is_ok())
    })
}

#[cfg(any(test, feature = "test-support"))]
pub(crate) fn invoke_stateful_custom_config_handler<T, const LEN: usize>(config: &[u8; LEN]) -> bool
where
    T: StatefulCustomConfigCallback<LEN>,
{
    let source = crate::PackageStateAccess::from_store(
        <T::State as crate::PackageRuntimeState>::runtime_store(),
    );
    StatefulCallbackContext::begin(&source)
        .is_some_and(|mut context| T::set_config(&mut context, ConfigBytes::new(config)).is_ok())
}

/// Firmware XML pointer output for `get_cfg_xml` callbacks.
struct CustomConfigXmlOut(NonNull<*mut u8>);

impl CustomConfigXmlOut {
    /// Borrow the firmware-provided XML output pointer slot.
    pub fn new(buffer: *mut *mut u8) -> Option<Self> {
        NonNull::new(buffer).map(Self)
    }

    /// Return XML bytes to firmware by pointer and byte count.
    fn return_xml(self, xml: ConfigXml<'static>) -> c_int {
        // SAFETY: construction validated the output slot, and the static XML
        // bytes remain live after this callback returns.
        unsafe { *self.0.as_ptr() = xml.as_bytes().as_ptr().cast_mut() };
        c_int::try_from(xml.as_bytes().len()).unwrap_or(c_int::MAX)
    }
}

/// Firmware ABI trampoline for state-backed custom-config XML callbacks.
///
/// # Safety
///
/// `buffer` must be a valid writable pointer to the firmware's output pointer slot.
pub unsafe extern "C" fn stateful_custom_config_xml<T, const LEN: usize>(
    buffer: *mut *mut u8,
) -> c_int
where
    T: PackageCustomConfigCallback<LEN>,
{
    CustomConfigXmlOut::new(buffer).map_or(0, |buffer| buffer.return_xml(T::config_xml()))
}

#[cfg(test)]
fn resolve_custom_config_get_callback(
    image: NativeImage,
    callback: crate::ffi::CustomConfigGet,
) -> crate::ffi::CustomConfigGet {
    let address = image.resolve_addr(callback as *const () as usize);
    // SAFETY: `address` is the resolved address of `callback` with the same C ABI.
    unsafe { core::mem::transmute::<usize, crate::ffi::CustomConfigGet>(address) }
}

#[cfg(test)]
fn resolve_custom_config_set_callback(
    image: NativeImage,
    callback: crate::ffi::CustomConfigSet,
) -> crate::ffi::CustomConfigSet {
    let address = image.resolve_addr(callback as *const () as usize);
    // SAFETY: `address` is the resolved address of `callback` with the same C ABI.
    unsafe { core::mem::transmute::<usize, crate::ffi::CustomConfigSet>(address) }
}

#[cfg(test)]
fn resolve_custom_config_xml_callback(
    image: NativeImage,
    callback: crate::ffi::CustomConfigXml,
) -> crate::ffi::CustomConfigXml {
    let address = image.resolve_addr(callback as *const () as usize);
    // SAFETY: `address` is the resolved address of `callback` with the same C ABI.
    unsafe { core::mem::transmute::<usize, crate::ffi::CustomConfigXml>(address) }
}

/// Register custom-config callbacks resolved into a loaded native image.
///
/// VESC records the loaded native image base at `third_party/vesc/lispBM/lispif_c_lib.c:1095-1098`,
/// and custom-config registration checks loaded function pointers in
/// `third_party/vesc/conf_custom.c:34-42`.
///
/// # Safety
///
/// `image` must own all three callback addresses, and resolving each address
/// must produce a valid executable function pointer that remains installed
/// until the callbacks are cleared.
#[cfg(test)]
unsafe fn register_custom_config_callbacks_from_image<B>(
    bindings: &B,
    image: NativeImage,
    get_cfg: crate::ffi::CustomConfigGet,
    set_cfg: crate::ffi::CustomConfigSet,
    get_cfg_xml: crate::ffi::CustomConfigXml,
) where
    B: crate::bindings::CustomConfigBindings,
{
    // SAFETY: the caller guarantees that `image` owns all three callbacks and
    // resolving them yields valid executable pointers for the registration lifetime.
    unsafe {
        bindings.register_custom_config_callbacks(
            resolve_custom_config_get_callback(image, get_cfg),
            resolve_custom_config_set_callback(image, set_cfg),
            resolve_custom_config_xml_callback(image, get_cfg_xml),
        );
    }
}

/// Define package-local custom-config callback symbols backed by package state.
#[macro_export]
macro_rules! firmware_stateful_custom_config_callbacks {
    ($callback:ty, $len:expr) => {
        const _: () = {
            #[doc = "Package-local firmware custom-config get callback generated by `firmware_stateful_custom_config_callbacks!`."]
            #[inline(never)]
            pub unsafe extern "C" fn __vescpkg_custom_config_get(
                buffer: *mut u8,
                is_default: bool,
            ) -> core::ffi::c_int {
                // SAFETY: firmware invokes `get_cfg` with a writable `$len`-byte buffer.
                unsafe {
                    <$callback as $crate::__macro_support::PackageCustomConfigCallback<$len>>::get(
                        buffer,
                        is_default,
                    )
                }
            }

            #[doc = "Package-local firmware custom-config set callback generated by `firmware_stateful_custom_config_callbacks!`."]
            #[inline(never)]
            pub unsafe extern "C" fn __vescpkg_custom_config_set(buffer: *mut u8) -> bool {
                // SAFETY: firmware invokes `set_cfg` with a readable `$len`-byte buffer.
                unsafe {
                    <$callback as $crate::__macro_support::PackageCustomConfigCallback<$len>>::set(
                        buffer,
                    )
                }
            }

            #[doc = "Package-local firmware custom-config XML callback generated by `firmware_stateful_custom_config_callbacks!`."]
            #[inline(never)]
            pub unsafe extern "C" fn __vescpkg_custom_config_xml(
                buffer: *mut *mut u8,
            ) -> core::ffi::c_int {
                // SAFETY: firmware invokes `get_cfg_xml` with one writable pointer slot.
                unsafe {
                    <$callback as $crate::__macro_support::PackageCustomConfigCallback<$len>>::xml(
                        buffer,
                    )
                }
            }

            // SAFETY: all three generated symbols match VESC's custom-config C ABI
            // and are emitted inside this package image.
            unsafe impl $crate::__macro_support::PackageCustomConfigCallback<$len> for $callback {
                #[cfg(target_arch = "arm")]
                fn state_source() -> $crate::PackageStateAccess<
                    'static,
                    <$callback as $crate::StatefulCustomConfigCallback<$len>>::State,
                > {
                    unsafe fn package_state_ptr()
                    -> Option<
                        core::ptr::NonNull<
                            <$callback as $crate::StatefulCustomConfigCallback<$len>>::State,
                        >,
                    > {
                        // SAFETY: caller guarantees this image's loader ARG holds a live state value.
                        unsafe {
                            $crate::__macro_support::__firmware_package_state_ptr::<
                                <$callback as $crate::StatefulCustomConfigCallback<$len>>::State,
                            >($crate::firmware_package_program_address!(
                                __vescpkg_custom_config_get
                            ))
                        }
                    }

                    // SAFETY: `package_state_ptr` resolves the live startup-installed state for this image.
                    unsafe {
                        $crate::__macro_support::__package_state_access(
                            <<$callback as $crate::StatefulCustomConfigCallback<$len>>::State as $crate::PackageRuntimeState>::runtime_store(),
                            package_state_ptr,
                        )
                    }
                }

                fn image_addresses() -> (usize, usize, usize) {
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_custom_config_get);
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_custom_config_set);
                    $crate::__vescpkg_sym_image_offset!(__vescpkg_custom_config_xml);
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_custom_config_get
                    );
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_custom_config_set
                    );
                    $crate::__vescpkg_stack_audit_record!(
                        $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                        0_u32,
                        __vescpkg_custom_config_xml
                    );
                    (
                        __vescpkg_custom_config_get as *const () as usize,
                        __vescpkg_custom_config_set as *const () as usize,
                        __vescpkg_custom_config_xml as *const () as usize,
                    )
                }
            }
        };
    };
    ($get_name:ident, $set_name:ident, $xml_name:ident, $callback:ty, $len:expr) => {
        #[doc = "Package-local firmware custom-config get callback generated by `firmware_stateful_custom_config_callbacks!`."]
        #[cfg_attr(all(not(test), target_arch = "arm"), unsafe(no_mangle))]
        #[inline(never)]
        pub unsafe extern "C" fn $get_name(
            buffer: *mut u8,
            is_default: bool,
        ) -> core::ffi::c_int {
            // SAFETY: firmware invokes `get_cfg` with a writable `$len`-byte buffer.
            unsafe {
                <$callback as $crate::__macro_support::PackageCustomConfigCallback<$len>>::get(
                    buffer,
                    is_default,
                )
            }
        }

        $crate::__vescpkg_image_offset!($get_name);

        #[doc = "Package-local firmware custom-config set callback generated by `firmware_stateful_custom_config_callbacks!`."]
        #[cfg_attr(all(not(test), target_arch = "arm"), unsafe(no_mangle))]
        #[inline(never)]
        pub unsafe extern "C" fn $set_name(buffer: *mut u8) -> bool {
            // SAFETY: firmware invokes `set_cfg` with a readable `$len`-byte buffer.
            unsafe {
                <$callback as $crate::__macro_support::PackageCustomConfigCallback<$len>>::set(
                    buffer,
                )
            }
        }

        $crate::__vescpkg_image_offset!($set_name);

        #[doc = "Package-local firmware custom-config XML callback generated by `firmware_stateful_custom_config_callbacks!`."]
        #[cfg_attr(all(not(test), target_arch = "arm"), unsafe(no_mangle))]
        #[inline(never)]
        pub unsafe extern "C" fn $xml_name(buffer: *mut *mut u8) -> core::ffi::c_int {
            // SAFETY: firmware invokes `get_cfg_xml` with one writable pointer slot.
            unsafe {
                <$callback as $crate::__macro_support::PackageCustomConfigCallback<$len>>::xml(
                    buffer,
                )
            }
        }

        $crate::__vescpkg_image_offset!($xml_name);

        // SAFETY: all three generated symbols match VESC's custom-config C ABI
        // and are emitted inside this package image.
        unsafe impl $crate::__macro_support::PackageCustomConfigCallback<$len> for $callback {
            #[cfg(target_arch = "arm")]
            fn state_source() -> $crate::PackageStateAccess<
                'static,
                <$callback as $crate::StatefulCustomConfigCallback<$len>>::State,
            > {
                unsafe fn package_state_ptr()
                -> Option<
                    core::ptr::NonNull<
                        <$callback as $crate::StatefulCustomConfigCallback<$len>>::State,
                    >,
                > {
                    // SAFETY: caller guarantees this image's loader ARG holds a live state value.
                    unsafe {
                        $crate::__macro_support::__firmware_package_state_ptr::<
                            <$callback as $crate::StatefulCustomConfigCallback<$len>>::State,
                        >($crate::firmware_package_program_address!($get_name))
                    }
                }

                // SAFETY: `package_state_ptr` resolves the live startup-installed state for this image.
                unsafe {
                    $crate::__macro_support::__package_state_access(
                        <<$callback as $crate::StatefulCustomConfigCallback<$len>>::State as $crate::PackageRuntimeState>::runtime_store(),
                        package_state_ptr,
                    )
                }
            }

            fn image_addresses() -> (usize, usize, usize) {
                $crate::__vescpkg_stack_audit_record!(
                    $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                    0_u32,
                    $get_name
                );
                $crate::__vescpkg_stack_audit_record!(
                    $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                    0_u32,
                    $set_name
                );
                $crate::__vescpkg_stack_audit_record!(
                    $crate::__macro_support::__STACK_AUDIT_PACKET_CALLBACK,
                    0_u32,
                    $xml_name
                );
                (
                    $get_name as *const () as usize,
                    $set_name as *const () as usize,
                    $xml_name as *const () as usize,
                )
            }
        }
    };
}

/// Compute the firmware `PROG_ADDR` for the package image that owns a symbol.
///
/// Package authors should pass a package-local callback symbol and receive a
/// typed `PackageProgramAddress`; the raw VESC name stays here because this is
/// the SDK boundary that mirrors `vesc_pkg_lib`.
///
/// VESC's loader identifies a native package by its loaded image base. The
/// package entry macro exports a tiny relocation-free helper next to `prog_ptr`
/// that returns that address regardless of where this callback is linked.
///
/// C map: `PROG_ADDR` is defined as `((uint32_t)&prog_ptr)` in
/// `third_party/vesc_pkg_lib/vesc_c_if.h:697`; VESC stores and calls that
/// native image base at `third_party/vesc/lispBM/lispif_c_lib.c:1087-1100`, and
/// `lib_get_arg` later matches it at `third_party/vesc/lispBM/lispif_c_lib.c:152-156`.
#[macro_export]
macro_rules! firmware_package_program_address {
    ($symbol:path) => {{
        unsafe extern "C" {
            fn __vescpkg_program_address() -> u32;
        }
        let _ = $symbol;
        // SAFETY: `package_start!` defines this package-local helper with the
        // declared C ABI and return type.
        $crate::__macro_support::PackageProgramAddress::new(unsafe { __vescpkg_program_address() })
    }};
}

/// Macro implementation hook for scoped firmware callback state access.
#[doc(hidden)]
#[must_use]
pub unsafe fn __firmware_package_state_ptr<T: 'static>(
    program: crate::PackageProgramAddress,
) -> Option<NonNull<T>> {
    let bindings = crate::bindings::RealBindings;
    // SAFETY: the caller guarantees the loader ARG contains a live `T`.
    unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<T>(&bindings, program) }
}

/// Copy a fixed-size firmware array into Rust-owned storage.
///
/// # Safety
///
/// `values` must be null or point to `N` initialized, readable `T` values.
pub unsafe fn firmware_array<T: Copy, const N: usize>(values: *const T) -> Option<[T; N]> {
    let values = NonNull::new(values.cast_mut())?;
    // SAFETY: the caller guarantees `values` covers `N` initialized `T` values.
    let values = unsafe { core::slice::from_raw_parts(values.as_ptr().cast_const(), N) };
    values.try_into().ok()
}

unsafe fn borrowed_slice<'a, T>(data: *const T, len: usize) -> Option<&'a [T]> {
    if len == 0 {
        return Some(&[]);
    }

    len.checked_mul(core::mem::size_of::<T>())
        .filter(|bytes| isize::try_from(*bytes).is_ok())?;

    let data = NonNull::new(data.cast_mut())?;
    // SAFETY: the caller guarantees the non-null region contains `len` live
    // values; the byte-count check above keeps the slice within `isize::MAX`.
    Some(unsafe { core::slice::from_raw_parts(data.as_ptr(), len) })
}

unsafe fn mutable_bytes<'a>(data: *mut u8, len: usize) -> Option<MutablePacket<'a>> {
    isize::try_from(len).ok()?;
    let data = NonNull::new(data)?;
    // SAFETY: the caller guarantees exclusive access to `len` writable bytes;
    // the length check above keeps the slice within `isize::MAX`.
    Some(MutablePacket(unsafe {
        core::slice::from_raw_parts_mut(data.as_ptr(), len)
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::boxed::Box;

    struct AppDataDispatchState {
        handled: bool,
        effect_reentered: bool,
        committed_after_effect: bool,
    }

    static APP_DATA_DISPATCH_STATE: crate::PackageStateStore<AppDataDispatchState> =
        crate::PackageStateStore::new();
    static APP_DATA_DISPATCH_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    impl crate::PackageRuntimeState for AppDataDispatchState {
        fn runtime_store() -> &'static crate::PackageStateStore<Self> {
            &APP_DATA_DISPATCH_STATE
        }
    }

    struct AppDataDispatchHandler;

    impl AppDataHandler for AppDataDispatchHandler {
        type State = AppDataDispatchState;

        fn handle(
            context: &mut StatefulCallbackContext<'_, Self::State>,
            packet: AppDataPacket<'_>,
            reply: &mut AppDataReply<'_>,
        ) {
            context.with_state_mut(|state| state.handled = true);
            let effect_reentered = context.with_effects(|_| {
                APP_DATA_DISPATCH_STATE
                    .with_expected_mut(crate::runtime::ExpectedState::Any, |state| {
                        state.effect_reentered = true;
                    })
                    .is_some()
            });
            context.with_state_mut(|state| state.committed_after_effect = effect_reentered);
            if !packet.as_bytes().is_empty() {
                let _ = reply.write(packet.as_bytes());
            }
        }
    }

    #[test]
    fn native_handler_resolution_accepts_offsets_and_loaded_addresses() {
        let info = LibInfo {
            stop_fun: None,
            arg: ptr::null_mut(),
            base_addr: 0x2000,
        };

        assert_eq!(resolve_native_handler_addr(&info, 0xb1), 0x20b1);
        assert_eq!(resolve_native_handler_addr(&info, 0x20b1), 0x20b1);
    }

    #[test]
    fn package_state_returns_none_without_firmware_arg() {
        struct State;

        let bindings = crate::test_support::FakeAppDataBindings::new();
        let prog_addr = crate::PackageProgramAddress::new(0x2000);

        assert!(
            // SAFETY: `FakeAppDataBindings` returns `None` for unset ARG slots.
            unsafe {
                crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, prog_addr)
            }
            .is_none()
        );
    }

    #[test]
    fn package_state_mutates_firmware_arg_state() {
        #[derive(Debug, PartialEq, Eq)]
        struct State {
            value: u32,
        }

        let bindings = crate::test_support::FakeAppDataBindings::new();
        let prog_addr = crate::PackageProgramAddress::new(0x2000);
        let mut state = State { value: 7 };
        bindings
            .app_data_arg
            .set(ptr::from_mut(&mut state).cast::<c_void>() as usize);

        // SAFETY: `app_data_arg` points to the live local `state` for this test.
        let mut state_ptr = unsafe {
            crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, prog_addr)
        }
        .expect("state");
        // SAFETY: `state` is exclusively owned by this test and not aliased here.
        unsafe { state_ptr.as_mut() }.value = 9;

        assert_eq!(state, State { value: 9 });
    }

    #[test]
    fn package_arg_contract_matches_vesc_prog_addr_lookup() {
        #[derive(Debug, PartialEq, Eq)]
        struct State {
            value: u32,
        }

        struct FirmwareArgLookup {
            loaded_prog_addr: crate::PackageProgramAddress,
            arg: core::cell::Cell<usize>,
        }

        impl crate::bindings::AppDataBindings for FirmwareArgLookup {
            unsafe fn set_app_data_handler(
                &self,
                _handler: vescpkg_rs_sys::AppDataHandler,
            ) -> bool {
                true
            }

            unsafe fn clear_app_data_handler(&self) -> bool {
                true
            }

            fn system_time_ticks(&self) -> u32 {
                0
            }

            fn system_time_seconds(&self) -> f32 {
                0.0
            }

            fn timestamp_age_seconds(&self, _timestamp: u32) -> f32 {
                0.0
            }

            fn timer_time_now(&self) -> u32 {
                0
            }

            fn timer_seconds_elapsed_since(&self, _timestamp: u32) -> f32 {
                0.0
            }

            fn arg(
                &self,
                prog_addr: crate::PackageProgramAddress,
            ) -> Option<crate::PackageArgument> {
                // C map: firmware's `lib_get_arg` searches loaded libraries by
                // `base_addr == prog_addr` and returns the matching `arg` slot at
                // `third_party/vesc/lispBM/lispif_c_lib.c:152-158`.
                (prog_addr == self.loaded_prog_addr)
                    .then_some(self.arg.get() as *mut c_void)
                    .and_then(core::ptr::NonNull::new)
                    .map(crate::PackageArgument::new)
            }

            unsafe fn send_app_data(&self, _data: *const u8, _len: u32) {}
        }

        // C map: native package startup is called with `loaded_libs[i]`, whose
        // `base_addr` was set from the package image address at
        // `third_party/vesc/lispBM/lispif_c_lib.c:1093-1100`.
        let program = crate::PackageProgramAddress::new(0x2000);
        let mut info = LibInfo {
            stop_fun: None,
            arg: ptr::null_mut(),
            base_addr: program.get(),
        };
        let mut state = State { value: 7 };

        info.arg = core::ptr::from_mut(&mut state).cast();

        let bindings = FirmwareArgLookup {
            loaded_prog_addr: crate::PackageProgramAddress::new(info.base_addr),
            arg: core::cell::Cell::new(info.arg as usize),
        };

        // C map: `PROG_ADDR` is `((uint32_t)&prog_ptr)` and `ARG` is
        // `*VESC_IF->get_arg(PROG_ADDR)` at
        // `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`. The Rust SDK keeps
        // that address/pointer plumbing typed as `PackageProgramAddress`,
        // `PackageArgument`, and finally package-owned `State`.
        assert!(
            // SAFETY: mismatched `prog_addr` returns `None` from `FirmwareArgLookup`.
            unsafe {
                crate::bindings::AppDataBindings::arg_state_ptr::<State>(
                    &bindings,
                    crate::PackageProgramAddress::new(0x2004),
                )
            }
            .is_none()
        );
        // SAFETY: `FirmwareArgLookup` returns the live local `state` pointer for `program`.
        let mut state_ptr =
            unsafe { crate::bindings::AppDataBindings::arg_state_ptr::<State>(&bindings, program) }
                .expect("package ARG state");
        // SAFETY: `state` is exclusively owned by this test and not aliased here.
        unsafe { state_ptr.as_mut() }.value = 9;

        assert_eq!(state, State { value: 9 });
    }

    #[test]
    fn custom_config_get_buffer_writes_payload_bytes() {
        let mut buffer = [0_u8; 3];
        // SAFETY: `buffer` is an exclusively owned 3-byte array live for `output`.
        let mut output = unsafe { CustomConfigGetBuffer::new(buffer.as_mut_ptr(), buffer.len()) }
            .expect("config output");

        assert_eq!(output.write(ConfigBytes::new(b"abc")), 3);
        assert_eq!(&buffer, b"abc");
        // SAFETY: null pointer is explicitly rejected without dereferencing.
        assert!(unsafe { CustomConfigGetBuffer::new(ptr::null_mut(), 3) }.is_none());
    }

    #[test]
    fn firmware_packet_and_array_helpers_reject_null() {
        // SAFETY: zero-length `lbm_args` returns an empty slice without dereferencing null.
        assert_eq!(unsafe { lbm_args(ptr::null_mut(), 0) }, Some(&[][..]));
        // SAFETY: null non-empty `lbm_args` returns `None` without dereferencing.
        assert!(unsafe { lbm_args(ptr::null_mut(), 1) }.is_none());
        // SAFETY: null `firmware_array` returns `None` without dereferencing.
        assert!(unsafe { firmware_array::<f32, 3>(ptr::null()) }.is_none());

        let values = [1.0_f32, 2.0, 3.0];
        assert_eq!(
            // SAFETY: `values` points to 3 initialized `f32` elements.
            unsafe { firmware_array::<f32, 3>(values.as_ptr()) },
            Some(values)
        );
    }

    #[test]
    fn app_data_packet_accepts_empty_packet() {
        // SAFETY: zero-length packet returns an empty slice without dereferencing null.
        let packet = unsafe { app_data_packet(ptr::null_mut(), 0) }.expect("empty packet is valid");

        assert_eq!(packet.as_bytes(), []);
    }

    #[test]
    fn app_data_packet_accepts_nonempty_packet() {
        let mut bytes = [3_u8, 1, 4];
        // SAFETY: `bytes` points to 3 readable bytes live for `packet`.
        let packet = unsafe {
            app_data_packet(
                bytes.as_mut_ptr(),
                u32::try_from(bytes.len()).unwrap_or(u32::MAX),
            )
        }
        .expect("valid packet");

        assert_eq!(packet.as_bytes(), &[3, 1, 4]);
    }

    #[test]
    fn app_data_packet_rejects_null_nonempty_packet() {
        // SAFETY: null non-empty packet returns `None` without dereferencing.
        assert!(unsafe { app_data_packet(ptr::null_mut(), 3) }.is_none());
    }

    #[test]
    fn app_data_reply_owns_callback_local_bytes() {
        let mut buffer = AppDataReplyBuffer::new();
        let mut callback_local = [101, 31, 4, 2];

        {
            let mut reply = AppDataReply::new(&mut buffer);
            assert_eq!(reply.write(&callback_local), Ok(()));
        }
        callback_local.fill(0);

        assert_eq!(buffer.as_bytes(), Some(&[101, 31, 4, 2][..]));
    }

    #[test]
    fn app_data_reply_enforces_the_vesc_payload_limit() {
        let mut buffer = AppDataReplyBuffer::new();
        let mut reply = AppDataReply::new(&mut buffer);

        assert_eq!(reply.write(&[0; 511]), Ok(()));
        assert_eq!(
            reply.write(&[0; 512]),
            Err(AppDataReplyError::PayloadTooLarge)
        );
        assert_eq!(reply.write_prefix(&[1, 2, 3], 2), Ok(()));
        assert_eq!(
            reply.write_prefix(&[1, 2, 3], 4),
            Err(AppDataReplyError::SliceOutOfBounds)
        );
        assert_eq!(buffer.as_bytes(), Some(&[1, 2][..]));
    }

    #[test]
    fn prepared_app_data_reply_sends_after_package_state_is_released() {
        let _lock = APP_DATA_DISPATCH_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut state = AppDataDispatchState {
            handled: false,
            effect_reentered: false,
            committed_after_effect: false,
        };
        // SAFETY: `state` remains live until `APP_DATA_DISPATCH_STATE.clear()` below.
        assert!(unsafe { APP_DATA_DISPATCH_STATE.install(&mut state) });
        let source = crate::PackageStateAccess::from_store(&APP_DATA_DISPATCH_STATE);
        let packet = AppDataPacket::from_bytes(&[101, 31]);
        let mut buffer = AppDataReplyBuffer::new();
        let bindings = crate::test_support::FakeAppDataBindings::new();

        let reply = prepare_app_data_reply::<AppDataDispatchHandler>(&source, packet, &mut buffer)
            .expect("prepared reply");
        reply.send_with(|bytes| {
            assert_eq!(bytes, &[101, 31]);
            assert_eq!(
                APP_DATA_DISPATCH_STATE.with_expected(
                    crate::runtime::ExpectedState::Any,
                    |state| {
                        (
                            state.handled,
                            state.effect_reentered,
                            state.committed_after_effect,
                        )
                    }
                ),
                Some((true, true, true))
            );
            assert!(crate::bindings::AppDataBindings::send_app_data_bytes(
                &bindings, bytes,
            ));
        });

        assert_eq!(bindings.send_calls.get(), 1);
        assert_eq!(bindings.last_len.get(), 2);
        APP_DATA_DISPATCH_STATE.clear();
    }

    #[test]
    fn callback_without_a_reply_clears_the_reused_runtime_buffer() {
        let _lock = APP_DATA_DISPATCH_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut state = AppDataDispatchState {
            handled: false,
            effect_reentered: false,
            committed_after_effect: false,
        };
        // SAFETY: `state` remains live until `APP_DATA_DISPATCH_STATE.clear()` below.
        assert!(unsafe { APP_DATA_DISPATCH_STATE.install(&mut state) });
        let source = crate::PackageStateAccess::from_store(&APP_DATA_DISPATCH_STATE);
        let mut buffer = AppDataReplyBuffer::new();
        AppDataReply::new(&mut buffer)
            .write(&[101, 31])
            .expect("seed stale reply");

        assert!(
            prepare_app_data_reply::<AppDataDispatchHandler>(
                &source,
                AppDataPacket::from_bytes(&[]),
                &mut buffer,
            )
            .is_none()
        );
        assert_eq!(
            APP_DATA_DISPATCH_STATE.with_expected(crate::runtime::ExpectedState::Any, |state| {
                (
                    state.handled,
                    state.effect_reentered,
                    state.committed_after_effect,
                )
            }),
            Some((true, true, true))
        );
        assert!(buffer.as_bytes().is_none());
        APP_DATA_DISPATCH_STATE.clear();
    }

    #[test]
    fn borrowed_slice_rejects_lengths_larger_than_isize() {
        let data = NonNull::<u8>::dangling().as_ptr();

        // SAFETY: `len = usize::MAX` is rejected before creating any slice from `data`.
        assert!(unsafe { borrowed_slice(data, usize::MAX) }.is_none());
        // SAFETY: `len = usize::MAX` is rejected before creating any mutable slice.
        assert!(unsafe { mutable_bytes(NonNull::<u8>::dangling().as_ptr(), usize::MAX) }.is_none());
    }

    #[test]
    fn custom_config_xml_out_writes_pointer_and_len() {
        let xml = b"<xml/>";
        let mut out = ptr::null_mut();
        let output = CustomConfigXmlOut::new(&raw mut out).expect("xml output");

        assert_eq!(output.return_xml(ConfigXml::new(xml)), 6);
        assert_eq!(out, xml.as_ptr().cast_mut());
        assert!(CustomConfigXmlOut::new(ptr::null_mut()).is_none());
    }

    #[test]
    fn register_custom_config_callbacks_from_image_resolves_explicit_symbols() {
        use crate::PackageStateStore;
        use crate::test_support::FakeAppDataBindings;

        struct State;
        struct TestCustomConfig;

        static RUNTIME: PackageStateStore<State> = PackageStateStore::new();

        impl crate::PackageRuntimeState for State {
            fn runtime_store() -> &'static PackageStateStore<Self> {
                &RUNTIME
            }
        }

        impl StatefulCustomConfigCallback<3> for TestCustomConfig {
            type State = State;
            type Error = ();

            fn default_config() -> ConfigBytes<'static, 3> {
                ConfigBytes::new(b"abc")
            }

            fn current_config(_state: &Self::State) -> ConfigBytes<'_, 3> {
                ConfigBytes::new(b"abc")
            }

            fn set_config(
                _context: &mut StatefulCallbackContext<'_, Self::State>,
                _config: ConfigBytes<'_, 3>,
            ) -> Result<(), Self::Error> {
                Ok(())
            }

            fn config_xml() -> ConfigXml<'static> {
                ConfigXml::new(b"<x/>")
            }
        }

        // SAFETY: unit-test implementation provides dummy addresses never invoked by firmware.
        unsafe impl PackageCustomConfigCallback<3> for TestCustomConfig {
            fn image_addresses() -> (usize, usize, usize) {
                (0, 0, 0)
            }
        }

        let bindings = FakeAppDataBindings::new();
        let image = NativeImage::new(0x2000);
        let get_cfg = stateful_custom_config_get::<TestCustomConfig, 3>;
        let set_cfg = stateful_custom_config_set::<TestCustomConfig, 3>;
        let get_cfg_xml = stateful_custom_config_xml::<TestCustomConfig, 3>;

        // SAFETY: `FakeAppDataBindings` records the resolved pointers without invoking them.
        unsafe {
            register_custom_config_callbacks_from_image(
                &bindings,
                image,
                get_cfg,
                set_cfg,
                get_cfg_xml,
            );
        };
        assert_eq!(bindings.custom_config_register_calls.get(), 1);
        assert_eq!(
            bindings.last_custom_config_get.get(),
            image.resolve_addr(get_cfg as *const () as usize)
        );
        assert_eq!(
            bindings.last_custom_config_set.get(),
            image.resolve_addr(set_cfg as *const () as usize)
        );
        assert_eq!(
            bindings.last_custom_config_xml.get(),
            image.resolve_addr(get_cfg_xml as *const () as usize)
        );
    }

    #[test]
    fn stateful_custom_config_trampolines_validate_and_update_state() {
        use crate::PackageStateStore;
        use crate::types::CustomConfigImage;

        #[derive(Debug, PartialEq, Eq)]
        struct State {
            config: CustomConfigImage<5>,
            effect_reentered: bool,
            committed_after_effect: bool,
        }

        struct TestCustomConfig;

        static SLOT: PackageStateStore<State> = PackageStateStore::new();

        impl crate::PackageRuntimeState for State {
            fn runtime_store() -> &'static PackageStateStore<Self> {
                &SLOT
            }
        }

        impl StatefulCustomConfigCallback<5> for TestCustomConfig {
            type State = State;
            type Error = ();

            fn default_config() -> ConfigBytes<'static, 5> {
                ConfigBytes::new(&[1, 2, 3, 4, 0])
            }

            fn current_config(state: &Self::State) -> ConfigBytes<'_, 5> {
                ConfigBytes::new(state.config.as_bytes())
            }

            fn set_config(
                context: &mut StatefulCallbackContext<'_, Self::State>,
                config: ConfigBytes<'_, 5>,
            ) -> Result<(), Self::Error> {
                let config =
                    CustomConfigImage::from_serialized(config.as_bytes(), [1, 2, 3, 4]).ok_or(())?;
                context.with_state_mut(|state| state.config = config);
                let effect_reentered = context.with_effects(|_| {
                    SLOT.with_expected_mut(crate::runtime::ExpectedState::Any, |state| {
                        state.effect_reentered = true;
                    })
                    .is_some()
                });
                context.with_state_mut(|state| state.committed_after_effect = effect_reentered);
                Ok(())
            }

            fn config_xml() -> ConfigXml<'static> {
                ConfigXml::new(b"<typed/>")
            }
        }

        // SAFETY: unit-test implementation provides dummy addresses never invoked by firmware.
        unsafe impl PackageCustomConfigCallback<5> for TestCustomConfig {
            fn image_addresses() -> (usize, usize, usize) {
                (0, 0, 0)
            }
        }

        let state = Box::leak(Box::new(State {
            config: CustomConfigImage::from_raw_bytes([1, 2, 3, 4, 9]),
            effect_reentered: false,
            committed_after_effect: false,
        }));
        // SAFETY: `state` is leaked and stays live until `SLOT.clear()` below.
        assert!(unsafe { SLOT.install(state) });

        let mut out = [0_u8; 5];
        assert_eq!(
            // SAFETY: `out` points to 5 writable bytes for this trampoline call.
            unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), true) },
            5
        );
        assert_eq!(out, [1, 2, 3, 4, 0]);

        assert_eq!(
            // SAFETY: `out` points to 5 writable bytes for this trampoline call.
            unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), false) },
            5
        );
        assert_eq!(out, [1, 2, 3, 4, 9]);
        assert_eq!(
            // SAFETY: null buffer is rejected by `stateful_custom_config_get` without dereferencing.
            unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(ptr::null_mut(), false) },
            0
        );

        let mut incoming = [1_u8, 2, 3, 4, 7];
        // SAFETY: `incoming` points to 5 readable bytes for this trampoline call.
        assert!(unsafe {
            stateful_custom_config_set::<TestCustomConfig, 5>(incoming.as_mut_ptr())
        });
        assert_eq!(state.config.as_bytes(), &[1, 2, 3, 4, 7]);
        assert!(state.effect_reentered);
        assert!(state.committed_after_effect);
        // SAFETY: null buffer is rejected by `stateful_custom_config_set` without dereferencing.
        assert!(!unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(ptr::null_mut()) });
        assert_eq!(state.config.as_bytes(), &[1, 2, 3, 4, 7]);

        incoming[0] = 9;
        // SAFETY: `incoming` points to 5 readable bytes for this trampoline call.
        assert!(!unsafe {
            stateful_custom_config_set::<TestCustomConfig, 5>(incoming.as_mut_ptr())
        });
        assert_eq!(state.config.as_bytes(), &[1, 2, 3, 4, 7]);

        SLOT.clear();
    }

    #[test]
    fn stateful_custom_config_callback_validates_loader_state_identity() {
        use crate::types::CustomConfigImage;
        use crate::{PackageStateAccess, PackageStateStore};
        use core::ptr::NonNull;
        use core::sync::atomic::{AtomicPtr, Ordering};

        #[derive(Debug, PartialEq, Eq)]
        struct State {
            config: CustomConfigImage<5>,
        }

        struct TestCustomConfig;

        static RUNTIME: PackageStateStore<State> = PackageStateStore::new();
        static FALLBACK: AtomicPtr<State> = AtomicPtr::new(ptr::null_mut());

        unsafe fn fallback_state() -> Option<NonNull<State>> {
            NonNull::new(FALLBACK.load(Ordering::Acquire))
        }

        impl crate::PackageRuntimeState for State {
            fn runtime_store() -> &'static PackageStateStore<Self> {
                &RUNTIME
            }
        }

        impl StatefulCustomConfigCallback<5> for TestCustomConfig {
            type State = State;
            type Error = ();

            fn default_config() -> ConfigBytes<'static, 5> {
                ConfigBytes::new(&[1, 2, 3, 4, 0])
            }

            fn current_config(state: &Self::State) -> ConfigBytes<'_, 5> {
                ConfigBytes::new(state.config.as_bytes())
            }

            fn set_config(
                context: &mut StatefulCallbackContext<'_, Self::State>,
                config: ConfigBytes<'_, 5>,
            ) -> Result<(), Self::Error> {
                let config =
                    CustomConfigImage::from_serialized(config.as_bytes(), [1, 2, 3, 4]).ok_or(())?;
                context.with_state_mut(|state| state.config = config);
                Ok(())
            }

            fn config_xml() -> ConfigXml<'static> {
                ConfigXml::new(b"<source/>")
            }
        }

        // SAFETY: unit-test implementation returns the test `FALLBACK` state pointer.
        unsafe impl PackageCustomConfigCallback<5> for TestCustomConfig {
            fn state_source() -> PackageStateAccess<'static, Self::State> {
                // SAFETY: `fallback_state` returns null or the leaked `runtime_state` below.
                unsafe { crate::__macro_support::__package_state_access(&RUNTIME, fallback_state) }
            }

            fn image_addresses() -> (usize, usize, usize) {
                (0, 0, 0)
            }
        }

        // C map: package callbacks recover loader-owned state through
        // `ARG(PROG_ADDR)` at `third_party/vesc_pkg_lib/vesc_c_if.h:697-700`;
        // VESC resolves that package argument at
        // `third_party/vesc/lispBM/lispif_c_lib.c:151-158`. The Rust runtime
        // slot and loader ARG must identify the same firmware-owned state.
        let runtime_state = Box::leak(Box::new(State {
            config: CustomConfigImage::from_raw_bytes([1, 2, 3, 4, 9]),
        }));
        // SAFETY: `runtime_state` is leaked and remains live until `RUNTIME.clear()` below.
        assert!(unsafe { RUNTIME.install(runtime_state) });
        FALLBACK.store(core::ptr::from_mut(runtime_state), Ordering::Release);

        let mut out = [0_u8; 5];
        assert_eq!(
            // SAFETY: `out` points to 5 writable bytes for this trampoline call.
            unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), false) },
            5
        );
        assert_eq!(out, [1, 2, 3, 4, 9]);

        let mut incoming = [1_u8, 2, 3, 4, 7];
        // SAFETY: `incoming` points to 5 readable bytes for this trampoline call.
        assert!(unsafe {
            stateful_custom_config_set::<TestCustomConfig, 5>(incoming.as_mut_ptr())
        });
        assert_eq!(runtime_state.config.as_bytes(), &[1, 2, 3, 4, 7]);

        RUNTIME.clear();
        assert_eq!(
            // SAFETY: `out` points to 5 writable bytes; runtime is cleared so this returns 0.
            unsafe { stateful_custom_config_get::<TestCustomConfig, 5>(out.as_mut_ptr(), false) },
            0
        );
        // SAFETY: null buffer is rejected without dereferencing.
        assert!(!unsafe { stateful_custom_config_set::<TestCustomConfig, 5>(ptr::null_mut()) });

        FALLBACK.store(ptr::null_mut(), Ordering::Release);
    }

    #[test]
    fn app_data_reply_write_with_scratch_stages_bounded_lengths() {
        let mut buffer = AppDataReplyBuffer::new();
        {
            let mut reply = AppDataReply::new(&mut buffer);
            assert_eq!(
                reply.write_with_scratch::<4>(|_| None),
                Ok(AppDataReplyOutcome::NoReply)
            );
            assert_eq!(
                reply.write_with_scratch::<4>(|_| Some(5)),
                Err(AppDataReplyError::SliceOutOfBounds)
            );
            assert_eq!(
                reply.write_with_scratch::<{ MAX_APP_DATA_PAYLOAD_LEN + 1 }>(|_| Some(1)),
                Err(AppDataReplyError::SliceOutOfBounds)
            );
            assert_eq!(
                reply.write_with_scratch::<4>(|scratch| {
                    scratch[..3].copy_from_slice(&[7, 8, 9]);
                    Some(3)
                }),
                Ok(AppDataReplyOutcome::Staged)
            );
            assert_eq!(
                reply.write_with_scratch::<4>(|scratch| {
                    scratch[0] = 0;
                    None
                }),
                Ok(AppDataReplyOutcome::NoReply)
            );
        }
        assert_eq!(buffer.as_bytes(), None);

        {
            let mut reply = AppDataReply::new(&mut buffer);
            assert_eq!(
                reply.write_with_scratch::<4>(|scratch| {
                    scratch[..3].copy_from_slice(&[7, 8, 9]);
                    Some(3)
                }),
                Ok(AppDataReplyOutcome::Staged)
            );
        }
        assert_eq!(buffer.as_bytes(), Some(&[7, 8, 9][..]));
    }

    #[test]
    fn app_data_reply_write_with_packet_writer_stages_and_detects_overflow() {
        let mut buffer = AppDataReplyBuffer::new();
        {
            let mut reply = AppDataReply::new(&mut buffer);
            assert_eq!(
                reply.write_with(|writer| {
                    assert!(writer.push_u8(101));
                    let count_idx = writer.len();
                    assert!(writer.push_u8(0));
                    assert!(writer.push_u32_be(0x0102_0304));
                    assert!(writer.set_u8(count_idx, 9));
                }),
                Ok(())
            );
        }
        assert_eq!(buffer.as_bytes(), Some(&[101, 9, 1, 2, 3, 4][..]));

        {
            let mut reply = AppDataReply::new(&mut buffer);
            assert_eq!(
                reply.write_with(|writer| {
                    assert!(writer.extend_from_slice(&[1; MAX_APP_DATA_PAYLOAD_LEN]));
                    assert!(!writer.push_u8(2));
                }),
                Err(AppDataReplyError::PayloadTooLarge)
            );
        }
        assert_eq!(buffer.as_bytes(), None);
    }
}
