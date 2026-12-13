use super::{StatefulCallbackContext, borrowed_slice};
use vesc_protocol::buffer::{BeReader, BeWriter, CursorError, LeReader, LeWriter};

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
    /// A typed cursor write exceeded the reply buffer.
    Cursor(CursorError),
}

impl core::fmt::Display for AppDataReplyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::PayloadTooLarge => f.write_str("app-data reply exceeds 511 bytes"),
            Self::SliceOutOfBounds => f.write_str("app-data reply length exceeds source slice"),
            Self::Cursor(error) => write!(
                f,
                "app-data reply needs {} bytes with {} remaining",
                error.needed(),
                error.remaining()
            ),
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

    /// Create a checked big-endian reader over this packet's borrowed bytes.
    #[must_use]
    pub const fn be_reader(self) -> BeReader<'a> {
        BeReader::new(self.0)
    }

    /// Create a checked little-endian reader over this packet's borrowed bytes.
    #[must_use]
    pub const fn le_reader(self) -> LeReader<'a> {
        LeReader::new(self.0)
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

    pub(crate) fn clear(&mut self) {
        self.len = None;
    }

    pub(crate) fn as_bytes(&self) -> Option<&[u8]> {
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
/// construct or retain the runtime-owned storage behind it. Direct copies
/// validate the input before replacing a staged reply. In-place writers
/// discard the previous reply as soon as they borrow the storage.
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
    /// Lending the buffer cancels any staged reply. Scratch writes are not
    /// transmitted. Use [`Self::write_with_scratch`] to stage a response.
    /// Returns `None` when `LEN` exceeds the firmware app-data buffer.
    pub fn with_scratch<const LEN: usize, R>(
        &mut self,
        operation: impl FnOnce(&mut [u8; LEN]) -> R,
    ) -> Option<R> {
        let scratch = <&mut [u8; LEN]>::try_from(self.buffer.bytes.get_mut(..LEN)?).ok()?;
        self.buffer.len = None;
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

    /// Write typed big-endian values directly into the owned reply buffer.
    ///
    /// The reply remains empty if `write` fails or if a value does not fit.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::Cursor`] when the writer runs out of capacity.
    pub fn write_be(
        &mut self,
        write: impl FnOnce(&mut BeWriter<'_>) -> Result<(), CursorError>,
    ) -> Result<(), AppDataReplyError> {
        self.buffer.len = None;
        let mut writer = BeWriter::new(&mut self.buffer.bytes);
        write(&mut writer).map_err(AppDataReplyError::Cursor)?;
        let len =
            u16::try_from(writer.written()).map_err(|_| AppDataReplyError::PayloadTooLarge)?;
        self.buffer.len = Some(len);
        Ok(())
    }

    /// Write typed little-endian values directly into the owned reply buffer.
    ///
    /// The reply remains empty if `write` fails or if a value does not fit.
    ///
    /// # Errors
    ///
    /// Returns [`AppDataReplyError::Cursor`] when the writer runs out of capacity.
    pub fn write_le(
        &mut self,
        write: impl FnOnce(&mut LeWriter<'_>) -> Result<(), CursorError>,
    ) -> Result<(), AppDataReplyError> {
        self.buffer.len = None;
        let mut writer = LeWriter::new(&mut self.buffer.bytes);
        write(&mut writer).map_err(AppDataReplyError::Cursor)?;
        let len =
            u16::try_from(writer.written()).map_err(|_| AppDataReplyError::PayloadTooLarge)?;
        self.buffer.len = Some(len);
        Ok(())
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

pub(super) struct PreparedAppDataReply<'a>(&'a [u8]);

impl PreparedAppDataReply<'_> {
    pub(super) fn send_with(self, send: impl FnOnce(&[u8])) {
        send(self.0);
    }
}

/// Convert firmware app-data callback arguments into a packet view.
pub(super) unsafe fn app_data_packet<'a>(data: *mut u8, len: u32) -> Option<AppDataPacket<'a>> {
    let len = usize::try_from(len).ok()?;
    // SAFETY: the caller guarantees the firmware buffer covers `len` bytes.
    unsafe { borrowed_slice(data.cast_const(), len) }.map(AppDataPacket)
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

pub(super) fn prepare_app_data_reply<'a, T: AppDataHandler>(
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
