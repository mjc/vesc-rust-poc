/// Run a message handler or a stateful [`crate::VescApp`] as a VESC package.
///
/// Use `vesc_app!(Package, state = MyApp)` for periodic updates and messages.
/// The SDK registers the handler, starts one worker with a 2048-byte working
/// area, and calls [`crate::VescApp::stop`] when it releases installed state.
/// Use [`crate::vesc_package!`] for custom thread sizing or scheduling.
///
/// Add `config = (settings, Preferences)` to expose a field of type
/// `Settings<Preferences>` through VESC custom configuration. The field
/// must be visible where you invoke the macro. Use the same invocation
/// on the host to enable the simulator's `configure` method.
///
/// For a simple request and response, pass a function instead.
///
/// The function receives one packet. Return `Some(bytes)` to reply, or
/// `None` to stay silent. The SDK copies up to 511 bytes before the callback
/// returns. It discards an oversized response in full.
///
/// ```
/// use vescpkg_rs::vesc_app;
///
/// fn handle_message(input: &[u8]) -> Option<&[u8]> {
///     match input {
///         b"ping" => Some(b"pong"),
///         _ => None,
///     }
/// }
///
/// vesc_app!(MyApp, handle_message, library);
/// assert_eq!(handle_message(b"ping"), Some(b"pong".as_slice()));
/// ```
///
/// Omit `library` to generate the default host entrypoint.
#[macro_export]
macro_rules! vesc_app {
    ($package:ident, state = $app:ty, config = ($field:ident, $schema:ty) $(, $mode:ident)? $(,)?) => {
        impl $crate::ConfigurableApp for $app {
            type Config = $schema;
            fn settings(&self) -> &$crate::Settings<$schema> { &self.$field }
            fn settings_mut(&mut self) -> &mut $crate::Settings<$schema> { &mut self.$field }
        }

        impl $crate::StatefulCustomConfigCallback<{ <$schema as $crate::VescConfig>::LEN }> for $package {
            type State = $app;
            type Error = $crate::ConfigError;

            fn default_config() -> $crate::ConfigBytes<'static, { <$schema as $crate::VescConfig>::LEN }> {
                $crate::ConfigBytes::new(&<$schema as $crate::VescConfig>::DEFAULT_BYTES)
            }

            fn current_config(state: &$app) -> $crate::ConfigBytes<'_, { <$schema as $crate::VescConfig>::LEN }> {
                $crate::ConfigBytes::new(state.$field.image())
            }

            fn set_config(
                context: &mut $crate::StatefulCallbackContext<'_, $app>,
                config: $crate::ConfigBytes<'_, { <$schema as $crate::VescConfig>::LEN }>,
            ) -> Result<(), Self::Error> {
                context.with_state_mut(|app| app.$field.apply_bytes(config.as_bytes()))
            }

            fn config_xml() -> $crate::ConfigXml<'static> {
                $crate::ConfigXml::new(<$schema as $crate::VescConfig>::XML)
            }
        }

        $crate::vesc_app!(@state $package, $app, [<$schema as $crate::VescConfig>::LEN] $(, $mode)?);
    };
    ($package:ident, state = $app:ty $(, $mode:ident)? $(,)?) => {
        $crate::vesc_app!(@state $package, $app, [] $(, $mode)?);
    };
    (@state $package:ident, $app:ty, [$($len:expr)?] $(, $mode:ident)?) => {
        struct $package;

        impl $crate::VescPackage for $package {
            type State = $app;

            fn start(start: $crate::PackageStart<'_>) -> $crate::PackageStartResult<'_, Self::State> {
                $crate::__macro_support::start_application::<Self>(start, |_installed| {
                    $(_installed.register_custom_config::<Self, { $len }>()?;)?
                    Ok(())
                })
            }

            fn stop(state: &mut Self::State) -> $crate::PackageStopDisposition {
                $crate::__macro_support::stop_application(state);
                $crate::PackageStopDisposition::Drop
            }
        }

        impl $crate::AppDataHandler for $package {
            type State = $app;

            fn handle(
                context: &mut $crate::StatefulCallbackContext<'_, Self::State>,
                packet: $crate::AppDataPacket<'_>,
                reply: &mut $crate::AppDataReply<'_>,
            ) {
                context.with_state_mut(|app| {
                    <$app as $crate::VescApp>::on_message(app, packet.as_bytes(), reply);
                });
            }
        }

        $crate::vesc_package!($package, state = $app, app_data = $package
            $(, custom_config = ($package, { $len }))? $(, $mode)?);
    };
    ($package:ident, $handler:path $(, $mode:ident)? $(,)?) => {
        $crate::vesc_package! {
            struct $package { app_data: $package, } $(, $mode)?
        }

        impl $crate::AppDataHandler for $package {
            type State = ();

            fn handle(
                _: &mut $crate::StatefulCallbackContext<'_, ()>,
                packet: $crate::AppDataPacket<'_>,
                reply: &mut $crate::AppDataReply<'_>,
            ) {
                if let Some(bytes) = $handler(packet.as_bytes()) {
                    let _ = reply.write(bytes);
                }
            }
        }
    };
}

/// Define VESC firmware entrypoints, optional state storage, host `main`, and
/// PIC callback trampolines for a [`crate::VescPackage`] implementation.
///
/// The `struct` form checks firmware capabilities, installs state, and registers
/// each listed callback. A startup error rolls back earlier registrations.
/// All fields are optional. Supply them in the order shown, with a trailing
/// comma on each field. Omit `state` to use `()`. Each entry in `requires`
/// names a fallible no-argument method on [`crate::FirmwareCapabilities`].
/// All checks use the same firmware snapshot before evaluating the state
/// initializer. A missing capability aborts startup with the first missing slot.
///
/// ```text
/// vesc_package! {
///     pub struct MyPackage {
///         requires: [nvm, imu],
///         state: State = State::default(),
///         custom_config: (Settings, 32),
///         app_data: Commands,
///         imu_read: Samples,
///     }
/// }
/// ```
///
/// For a library, write `}, library` after the fields. For a large state that
/// needs in-place initialization, custom startup order, optional callbacks,
/// or a stop hook, implement [`crate::VescPackage`] yourself. Pass the type
/// to this macro with the options below. This form generates trampolines
/// only, leaving registration to [`crate::VescPackage::start`].
///
/// Options for an existing package type (comma-separated, in any order):
/// - `state = StateType`: declares private runtime state storage and implements
///   [`crate::PackageRuntimeState`] for `StateType` (omit for stateless `State = ()` packages).
/// - `app_data = HandlerType`: emits the PIC app-data callback trampoline.
/// - `imu_read = HandlerType`: emits the PIC IMU read callback trampoline.
/// - `custom_config = (HandlerType, LEN)`: emits the PIC custom-config callback trampolines.
/// - `library`: suppresses the host `fn main() {}` stub (use in `lib.rs` crates).
#[macro_export]
macro_rules! vesc_package {
    (
        $(#[doc = $doc:literal])*
        $vis:vis struct $package:ident {
            $(requires: [$($capability:ident),+ $(,)?],)?
            $(state: $state:ty = $init:expr,)?
            $(custom_config: ($config:ty, $len:expr),)?
            $(app_data: $app:ty,)?
            $(imu_read: $imu:ty,)?
        } $(, $mode:ident)? $(,)?
    ) => {
        $(#[doc = $doc])*
        $vis struct $package;

        impl $crate::VescPackage for $package {
            type State = $crate::vesc_package!(@state $($state)?);

            fn start(start: $crate::PackageStart<'_>) -> $crate::PackageStartResult<'_, Self::State> {
                $(
                    let capabilities = start.firmware().capabilities();
                    $(let _ = capabilities.$capability()?;)+
                )?
                let started = start.install_runtime_state::<Self::State>(
                    $crate::vesc_package!(@initial $($init)?)
                )?;
                $(
                    let mut started = started;
                    started.register_custom_config::<$config, { $len }>()?;
                )?
                $(
                    let mut started = started;
                    started.register_app_data::<$app>()?;
                )?
                $(
                    let mut started = started;
                    started.register_imu_read_callback::<$imu>()?;
                )?
                Ok(started)
            }
        }

        $crate::vesc_package!(
            $package
            $(, state = $state)?
            $(, custom_config = ($config, $len))?
            $(, app_data = $app)?
            $(, imu_read = $imu)?
            $(, $mode)?
        );
    };
    (@state) => { () };
    (@state $state:ty) => { $state };
    (@initial) => { () };
    (@initial $init:expr) => { $init };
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
