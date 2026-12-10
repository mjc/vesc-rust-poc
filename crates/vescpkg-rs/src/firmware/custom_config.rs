use core::ffi::c_int;
use core::ptr::NonNull;

use vescpkg_rs_sys::MutablePacket;
#[cfg(test)]
use vescpkg_rs_sys::NativeImage;

use super::{StatefulCallbackContext, borrowed_slice, mutable_bytes};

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
pub(super) struct CustomConfigGetBuffer<'a>(MutablePacket<'a>);

impl CustomConfigGetBuffer<'_> {
    /// Borrow the firmware-provided output buffer.
    pub(super) unsafe fn new<'a>(buffer: *mut u8, len: usize) -> Option<CustomConfigGetBuffer<'a>> {
        // SAFETY: the caller guarantees the buffer is writable for `len` bytes.
        unsafe { mutable_bytes(buffer, len) }.map(CustomConfigGetBuffer)
    }

    /// Write serialized config bytes into the firmware-provided output buffer.
    pub(super) fn write<const LEN: usize>(&mut self, payload: ConfigBytes<'_, LEN>) -> c_int {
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
pub(super) unsafe extern "C" fn stateful_custom_config_get<T, const LEN: usize>(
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
pub(super) unsafe extern "C" fn stateful_custom_config_set<T, const LEN: usize>(
    buffer: *mut u8,
) -> bool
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
pub(super) struct CustomConfigXmlOut(NonNull<*mut u8>);

impl CustomConfigXmlOut {
    /// Borrow the firmware-provided XML output pointer slot.
    pub(super) fn new(buffer: *mut *mut u8) -> Option<Self> {
        NonNull::new(buffer).map(Self)
    }

    /// Return XML bytes to firmware by pointer and byte count.
    pub(super) fn return_xml(self, xml: ConfigXml<'static>) -> c_int {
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
pub(super) unsafe extern "C" fn stateful_custom_config_xml<T, const LEN: usize>(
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
pub(super) unsafe fn register_custom_config_callbacks_from_image<B>(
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
