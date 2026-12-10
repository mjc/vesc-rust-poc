//! Safe adapters for firmware callback pointers.

use core::ptr::NonNull;

use vescpkg_rs_sys::{LbmValue, LibInfo, MutablePacket, StopHandler};

mod app_data;
mod custom_config;
#[cfg(test)]
mod tests;

#[cfg(any(test, feature = "test-support", target_arch = "arm"))]
pub(crate) use app_data::AppDataReplyBuffer;
pub use app_data::{
    AppDataHandler, AppDataPacket, AppDataReply, AppDataReplyError, AppDataReplyOutcome,
    MAX_APP_DATA_PAYLOAD_LEN, PackageAppDataCallback, PacketWriter, app_data_handler,
};
#[cfg(any(test, feature = "test-support"))]
pub(crate) use app_data::{
    invoke_stateful_app_data_handler, invoke_stateful_app_data_handler_with_phase_count,
    invoke_stateful_app_data_handler_with_reply,
};
#[cfg(any(test, feature = "test-support"))]
pub(crate) use custom_config::invoke_stateful_custom_config_handler;
pub use custom_config::{
    ConfigBytes, ConfigXml, PackageCustomConfigCallback, StatefulCustomConfigCallback,
};

/// Borrow nullable loader metadata from a firmware entrypoint.
///
/// # Safety
///
/// `info` must be null or point to live, exclusively borrowed loader metadata
/// for the returned borrow.
pub(crate) unsafe fn loader_info_mut<'a>(info: *mut LibInfo) -> Option<&'a mut LibInfo> {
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
pub(crate) unsafe fn firmware_array<T: Copy, const N: usize>(values: *const T) -> Option<[T; N]> {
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
