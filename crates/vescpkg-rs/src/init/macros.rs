/// Define VESC firmware entrypoints, optional state storage, host `main`, and
/// PIC callback trampolines for a [`crate::VescPackage`] implementation.
///
/// Options (comma-separated, in any order):
/// - `state = StateType`: declares private runtime state storage and implements
///   [`crate::PackageRuntimeState`] for `StateType` (omit for stateless `State = ()` packages).
/// - `app_data = HandlerType`: emits the PIC app-data callback trampoline.
/// - `imu_read = HandlerType`: emits the PIC IMU read callback trampoline.
/// - `custom_config = (HandlerType, LEN)`: emits the PIC custom-config callback trampolines.
/// - `library`: suppresses the host `fn main() {}` stub (use in `lib.rs` crates).
#[macro_export]
macro_rules! vesc_package {
    ($package:path $(, $($rest:tt)*)?) => {
        $crate::vesc_package!(@parse
            package = $package,
            has_main = true,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [],
    ) => {
        $crate::vesc_package!(@emit_main $has_main);
        $crate::vesc_package!(@emit_entry $package);
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [,],
    ) => {
        $crate::vesc_package!(@emit_main $has_main);
        $crate::vesc_package!(@emit_entry $package);
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [state = $state:ty $(, $($rest:tt)*)?],
    ) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }

                fn stop(&mut self) -> $crate::PackageStopDisposition {
                    <$package as $crate::VescPackage>::stop(self)
                }
            }
        };
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [app_data = $handler:ty $(, $($rest:tt)*)?],
    ) => {
        $crate::firmware_stateful_app_data_callback!($handler);
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [imu_read = $handler:ty $(, $($rest:tt)*)?],
    ) => {
        $crate::firmware_imu_read_callback!($handler);
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $has_main:tt,
        options = [custom_config = ($handler:ty, $len:expr) $(, $($rest:tt)*)?],
    ) => {
        $crate::firmware_stateful_custom_config_callbacks!($handler, $len);
        $crate::vesc_package!(@parse
            package = $package,
            has_main = $has_main,
            options = [$($($rest)*)?],
        );
    };
    (@parse
        package = $package:path,
        has_main = $_has_main:tt,
        options = [library $(, $($rest:tt)*)?],
    ) => {
        $crate::vesc_package!(@parse
            package = $package,
            has_main = false,
            options = [$($($rest)*)?],
        );
    };
    (@emit_main true) => {
        #[cfg(all(not(target_arch = "arm"), not(test)))]
        fn main() {}
    };
    (@emit_main false) => {};
    (@emit_entry $package:path) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        #[used]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_ptr")]
        pub(crate) static prog_ptr: u32 = 0;

        /// Return this package's loaded image base for stateful callbacks.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_address")]
        pub extern "C" fn __vescpkg_program_address() -> u32 {
            let address: u32;
            // SAFETY: `prog_ptr` is the first word in the package image and
            // this helper is linked into the adjacent program-address section, within the
            // range of Thumb's PC-relative `adr` instruction.
            unsafe {
                core::arch::asm!(
                    "adr {address}, prog_ptr",
                    address = out(reg) address,
                    options(readonly, nostack, preserves_flags),
                );
            }
            address
        }

        /// Firmware loader entrypoint that runs the package start function.
        #[cfg(not(test))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        extern "C" fn package_lib_init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            // SAFETY: firmware invokes `init` with null or an exclusively
            // borrowed `LoaderInfo` valid for the package startup call.
            let start = unsafe { $crate::__macro_support::__package_start_from_raw(info) };
            match <$package as $crate::VescPackage>::start(start) {
                Ok(started) => started.finish_start(true),
                Err(_) => false,
            }
        }

        /// ARM package initializer placed in the firmware init section.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".init_fun")]
        pub extern "C" fn init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    };
}

/// Define the VESC firmware entrypoints for a package start function.
///
/// Prefer [`vesc_package!`] with [`crate::VescPackage`] for new packages.
///
/// Supported forms:
/// - `package_start!(start)`: stateless package (`start(&mut PackageStart<'_>) -> Result<(), PackageStartError>`).
/// - `package_start!(start, State [, stop])`: declares the `PackageStateStore<State>` and calls `start(PackageStart<'_>) -> Result<StatefulPackageStart<'_, State>, PackageStartError>`.
/// - `package_start!(start, State = init [, stop])`: installs `init` before calling `start(&mut StatefulPackageStart<'_, State>) -> Result<(), PackageStartError>`.
#[deprecated(note = "use `vesc_package!` with `VescPackage` instead")]
#[macro_export]
macro_rules! package_start {
    ($start:path, $state:ty = $init:expr, $stop:path) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }

                fn stop(&mut self) -> $crate::PackageStopDisposition {
                    $stop(self)
                }
            }
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            let Ok(mut started) = start.install_runtime_state::<$state>($init) else {
                return false;
            };
            let ok = $start(&mut started).is_ok();
            started.finish_start(ok)
        });
    };
    ($start:path, $state:ty = $init:expr) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }
            }
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            let Ok(mut started) = start.install_runtime_state::<$state>($init) else {
                return false;
            };
            let ok = $start(&mut started).is_ok();
            started.finish_start(ok)
        });
    };
    ($start:path, $state:ty, $stop:path) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }

                fn stop(&mut self) -> $crate::PackageStopDisposition {
                    $stop(self)
                }
            }
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            match $start(start) {
                Ok(started) => started.finish_start(true),
                Err(_) => false,
            }
        });
    };
    ($start:path, $state:ty) => {
        const _: () = {
            static __VESCPKG_PACKAGE_STATE: $crate::PackageStateStore<$state> =
                $crate::PackageStateStore::new();

            impl $crate::PackageRuntimeState for $state {
                fn runtime_store() -> &'static $crate::PackageStateStore<Self> {
                    &__VESCPKG_PACKAGE_STATE
                }
            }
        };

        $crate::package_start!(@entry $start, |start: $crate::PackageStart<'_>| {
            match $start(start) {
                Ok(started) => started.finish_start(true),
                Err(_) => false,
            }
        });
    };
    ($start:path) => {
        $crate::package_start!(@entry $start, |mut start: $crate::PackageStart<'_>| {
            let ok = $start(&mut start).is_ok();
            start.finish_start(ok)
        });
    };
    (@entry $start:path, $invoke:expr) => {
        #[cfg(all(not(test), target_arch = "arm"))]
        #[used]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_ptr")]
        pub(crate) static prog_ptr: u32 = 0;

        /// Return this package's loaded image base for stateful callbacks.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[doc(hidden)]
        #[inline(never)]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".program_address")]
        pub extern "C" fn __vescpkg_program_address() -> u32 {
            let address: u32;
            // SAFETY: `prog_ptr` is the first word in the package image and
            // this helper is linked into the adjacent program-address section, within the
            // range of Thumb's PC-relative `adr` instruction.
            unsafe {
                core::arch::asm!(
                    "adr {address}, prog_ptr",
                    address = out(reg) address,
                    options(readonly, nostack, preserves_flags),
                );
            }
            address
        }

        /// Firmware loader entrypoint that runs the package start function.
        #[inline(never)]
        #[cfg_attr(not(test), unsafe(no_mangle))]
        extern "C" fn package_lib_init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            // SAFETY: firmware invokes `init` with null or an exclusively
            // borrowed `LoaderInfo` valid for the package startup call.
            let start = unsafe { $crate::__macro_support::__package_start_from_raw(info) };
            let invoke = $invoke;
            invoke(start)
        }

        /// ARM package initializer placed in the firmware init section.
        #[cfg(all(not(test), target_arch = "arm"))]
        #[unsafe(no_mangle)]
        #[unsafe(link_section = ".init_fun")]
        pub extern "C" fn init(info: *mut $crate::__macro_support::LoaderInfo) -> bool {
            package_lib_init(info)
        }
    };
}

/// Initialize a struct in place as a [`crate::pin_init::Init`] value without
/// requiring a direct `pin-init` dependency in downstream crates.
///
/// Each field expression may be either a plain field value `T` or any nested
/// [`crate::pin_init::Init<T, E>`] initializer. Missing, duplicate, or packed
/// fields are rejected at compile time.
#[cfg(feature = "in-place-init")]
#[macro_export]
macro_rules! init_in_place {
    ($($seg:ident)::+ ( $init:expr $(,)? )) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $($seg)::+>| {
                let _ = || -> $($seg)::+ {
                    fn __vescpkg_never<T>() -> T {
                        loop {}
                    }
                    $($seg)::+(__vescpkg_never())
                };
                let _ = |__vescpkg_ref: &$($seg)::+| {
                    let _ = &__vescpkg_ref.0;
                };
                let __vescpkg_base: *mut $($seg)::+ = __vescpkg_slot.get_mut().as_mut_ptr();
                let __vescpkg_res = '__vescpkg_init: {
                    let __vescpkg_committed = ::core::cell::Cell::new(false);
                    let __vescpkg_init = $init;
                    let __vescpkg_field_ptr = {
                        // SAFETY: `__vescpkg_base` points to valid, aligned, uninitialized
                        // storage for the tuple struct, and the compile-time closures above verify
                        // it is a non-packed single-field tuple struct.
                        unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).0) }
                    };
                    // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned,
                    // uninitialized field slot.
                    let _vescpkg_guard = match unsafe {
                        $crate::__macro_support::init_field_in_place(
                            __vescpkg_field_ptr,
                            __vescpkg_init,
                            &__vescpkg_committed,
                        )
                    } {
                        ::core::result::Result::Ok(guard) => guard,
                        ::core::result::Result::Err(err) => {
                            #[allow(unreachable_code)]
                            break '__vescpkg_init ::core::result::Result::Err(err);
                        }
                    };
                    __vescpkg_committed.set(true);
                    ::core::result::Result::Ok(())
                };
                // SAFETY: When `__vescpkg_res` is `Ok(())`, field `0` was initialized
                // and the drop guard was disarmed by setting `__vescpkg_committed` to `true`.
                unsafe {
                    $crate::__macro_support::finish_init_in_place(__vescpkg_slot, __vescpkg_res)
                }
            },
        )
    };
    ($ty:path { $($field:ident : $init:expr),* $(,)? }) => {
        $crate::pin_init::init_from_closure(
            move |mut __vescpkg_slot: $crate::pin_init::PinUninit<'_, $ty>| {
                let _ = || -> $ty {
                    fn __vescpkg_never<T>() -> T {
                        loop {}
                    }
                    $ty {
                        $( $field: __vescpkg_never(), )*
                    }
                };
                let _ = |__vescpkg_ref: &$ty| {
                    $( let _ = &__vescpkg_ref.$field; )*
                };
                let __vescpkg_base: *mut $ty = __vescpkg_slot.get_mut().as_mut_ptr();
                let __vescpkg_res = '__vescpkg_init: {
                    let __vescpkg_committed = ::core::cell::Cell::new(false);
                    $(
                        let __vescpkg_init = $init;
                        let __vescpkg_field_ptr = {
                            // SAFETY: `__vescpkg_base` points to valid, aligned, uninitialized
                            // storage for `$ty`, and the compile-time closures above verify
                            // every field is unique, exhaustive, and not unaligned/packed.
                            unsafe { ::core::ptr::addr_of_mut!((*__vescpkg_base).$field) }
                        };
                        // SAFETY: `__vescpkg_field_ptr` points to the exclusively owned,
                        // uninitialized field slot; `_vescpkg_guard` drops the field if any
                        // later field fails or unwinds.
                        let _vescpkg_guard = match unsafe {
                            $crate::__macro_support::init_field_in_place(
                                __vescpkg_field_ptr,
                                __vescpkg_init,
                                &__vescpkg_committed,
                            )
                        } {
                            ::core::result::Result::Ok(guard) => guard,
                            ::core::result::Result::Err(err) => {
                                #[allow(unreachable_code)]
                                break '__vescpkg_init ::core::result::Result::Err(err);
                            }
                        };
                    )*
                    __vescpkg_committed.set(true);
                    ::core::result::Result::Ok(())
                };
                // SAFETY: When `__vescpkg_res` is `Ok(())`, every field of `$ty` was
                // initialized and all drop guards were disarmed by setting `__vescpkg_committed`
                // to `true`.
                unsafe {
                    $crate::__macro_support::finish_init_in_place(__vescpkg_slot, __vescpkg_res)
                }
            },
        )
    };
}
