//! Hidden implementation hooks for exported package macros.

pub use crate::package_runtime::{
    advance_periodic_clock, tick_from_app_clock, wait_periodic_interval,
};
#[cfg(not(target_arch = "arm"))]
pub use crate::package_runtime::{
    run_package_host_main, run_package_tooling_cli, run_raw_request_cli,
};
pub use crate::{PackageUpdate, Update};

/// Mark a function symbol whose PIC reference may materialize through the GOT.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_image_offset {
    ($name:ident) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        const _: () = {
            mod __vescpkg_image_offset_asm {
                core::arch::global_asm!(
                    concat!(".global __vescpkg_image_offset_", stringify!($name)),
                    concat!(
                        ".set __vescpkg_image_offset_",
                        stringify!($name),
                        ", ",
                        stringify!($name)
                    ),
                );
            }
        };
    };
}

/// Record a unique Rust-mangled callback symbol in `.vescpkg.image_offsets` when used on ARM.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_sym_image_offset {
    ($func:path) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        // SAFETY: assembler section directives emit metadata only and execute no instructions.
        unsafe {
            core::arch::asm!(
                ".pushsection .vescpkg.image_offsets,\"R\",%progbits",
                ".4byte {func}",
                ".popsection",
                func = sym $func,
                options(nomem, nostack, preserves_flags),
            );
        }
    };
}

/// Packet-thread callback role (`1536`-byte package stack budget).
#[doc(hidden)]
pub const __STACK_AUDIT_PACKET_CALLBACK: u32 = 1;
/// IMU-thread callback role (`640`-byte package stack budget).
#[doc(hidden)]
pub const __STACK_AUDIT_IMU_CALLBACK: u32 = 2;
/// Spawned firmware thread role (`working_area_bytes - 416` usable stack budget).
#[doc(hidden)]
pub const __STACK_AUDIT_THREAD_SPAWN: u32 = 3;

/// Record a stack-audit metadata entry `(kind, arg, func)` in `.vescpkg.stack_audit` on ARM.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_stack_audit_record {
    ($kind:expr, $arg:expr, $func:path) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        // SAFETY: assembler section directives emit non-allocated `(INFO)` metadata only.
        unsafe {
            core::arch::asm!(
                ".pushsection .vescpkg.stack_audit,\"R\",%progbits",
                ".balign 4",
                ".4byte {kind}",
                ".4byte {arg}",
                ".4byte {func}",
                ".popsection",
                kind = const $kind,
                arg = const $arg,
                func = sym $func,
                options(nomem, nostack, preserves_flags),
            );
        }
    };
}

/// Emit a serialized package contract record into the contract metadata section on ARM.
#[doc(hidden)]
#[macro_export]
macro_rules! __vescpkg_contract_record {
    ($asm_bytes:literal) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        const _: () = {
            mod __vescpkg_contract_asm {
                core::arch::global_asm!(
                    ".pushsection .vescpkg.contract,\"R\",%progbits",
                    $asm_bytes,
                    ".popsection",
                );
            }
        };
    };
}

/// Build package state access from a macro-generated firmware lookup.
///
/// # Safety
///
/// `firmware_state` must return the live state installed in `runtime`, and that state must
/// remain valid for the duration of each callback.
#[doc(hidden)]
pub const unsafe fn __package_state_access<T: Send + 'static>(
    runtime: &crate::PackageStateStore<T>,
    firmware_state: unsafe fn() -> Option<core::ptr::NonNull<T>>,
) -> crate::PackageStateAccess<'_, T> {
    // SAFETY: this hook forwards the macro-generated lookup contract unchanged.
    unsafe { crate::PackageStateAccess::with_firmware_fallback(runtime, firmware_state) }
}

pub use crate::firmware::__firmware_package_state_ptr;
pub use crate::firmware::app_data_handler;
pub use crate::firmware::{PackageAppDataCallback, PackageCustomConfigCallback};
pub use crate::imu::{PackageImuReadCallback, imu_read_callback};
pub use crate::init::__package_start_from_raw;
pub use crate::types::loader::{LoaderInfo, PackageProgramAddress};

/// Drop guard that drops an already-initialized struct field if a later field
/// fails or unwinds during [`crate::init_in_place!`].
#[cfg(feature = "in-place-init")]
#[doc(hidden)]
pub struct FieldInitGuard<'a, T> {
    ptr: *mut T,
    committed: &'a core::cell::Cell<bool>,
}

#[cfg(feature = "in-place-init")]
impl<T> Drop for FieldInitGuard<'_, T> {
    fn drop(&mut self) {
        if !self.committed.get() {
            // SAFETY: `FieldInitGuard` is only constructed after `self.ptr` was
            // initialized by `Init::__init`, and `committed` remains `false` only
            // when a subsequent field failed or unwound before the parent completed.
            unsafe {
                core::ptr::drop_in_place(self.ptr);
            }
        }
    }
}

/// Initialize one struct field in place through [`pin_init::Init`].
///
/// # Safety
///
/// `dst` must point to valid, properly aligned, exclusively owned uninitialized
/// storage for `F`.
#[cfg(feature = "in-place-init")]
#[doc(hidden)]
#[inline]
pub unsafe fn init_field_in_place<F, I, E>(
    dst: *mut F,
    init: I,
    committed: &core::cell::Cell<bool>,
) -> Result<FieldInitGuard<'_, F>, E>
where
    I: pin_init::Init<F, E>,
{
    // SAFETY: Caller guarantees `dst` points to valid, aligned, exclusively owned
    // uninitialized storage for `F`, which has identical layout to `MaybeUninit<F>`.
    let slot = unsafe { pin_init::PinUninit::new(&mut *dst.cast::<core::mem::MaybeUninit<F>>()) };
    match init.__init(slot) {
        Ok(_ok) => Ok(FieldInitGuard {
            ptr: dst,
            committed,
        }),
        Err(err) => Err(err.into_inner()),
    }
}

/// Complete an in-place initialization begun by [`crate::init_in_place!`].
///
/// # Safety
///
/// If `res` is `Ok(())`, every field of `T` inside `slot` must have been
/// fully initialized and all field drop guards must have been disarmed.
#[cfg(feature = "in-place-init")]
#[doc(hidden)]
#[inline]
pub unsafe fn finish_init_in_place<T, E>(
    slot: pin_init::PinUninit<'_, T>,
    res: Result<(), E>,
) -> pin_init::InitResult<'_, T, E> {
    match res {
        Ok(()) => {
            // SAFETY: Caller guarantees every field of `T` is initialized.
            Ok(unsafe { slot.init_ok() })
        }
        Err(err) => Err(slot.init_err(err)),
    }
}

pub use crate::application::{start_application, stop_application};
