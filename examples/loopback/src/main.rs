//! BLE loopback VESC package payload.
//!
//! This crate is the Cargo-owned package program. Generic loader, lifecycle, and firmware
//! wrapper code lives in `vescpkg-rs`.
//!
//! Device builds must stay `no_std` and must not link `alloc` or `std`.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings, clippy::pedantic)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
// An embedded package cannot unwind or print a useful panic report. Keep
// explicit crash shortcuts out of the production entrypoint and its modules.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(not(target_arch = "arm"))]
fn main() {}

mod app_data;
pub mod audio;
pub mod config;
pub mod custom_data;
pub mod display;
pub mod extensions;
pub mod sync;
pub mod threads;

pub use vesc_protocol::{Frame as ProtocolFrame, WireCommand, WireVersion};

pub(crate) struct LoopbackState;

vescpkg_rs::package_start!(crate::start, LoopbackState = LoopbackState);

pub(crate) fn start(
    start: &mut vescpkg_rs::PackageStart,
) -> Result<(), vescpkg_rs::PackageStartError> {
    threads::register(start)?;
    app_data::register(start)?;
    start.register_extensions(extensions::package_extension_descriptors())
}

#[cfg(test)]
mod tests {
    use super::extensions;

    #[test]
    fn rust_add_stays_a_plain_integer_function() {
        assert_eq!(extensions::rust_add(1, 2), 3);
        assert_eq!(extensions::rust_add(-8, 11), 3);
    }

    #[test]
    fn package_lib_init_runs_the_device_loopback_entrypoint_path() {
        let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let mut info = vescpkg_rs::test_support::LoaderInfo::new();

        assert!(super::package_lib_init(&raw mut info));
        assert!(info.has_stop_handler());
        assert!(vescpkg_rs::test_support::stop_package(&mut info));
    }

    #[test]
    fn loopback_start_returns_ok_without_duplicate_app_data_claim() {
        let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let mut info = vescpkg_rs::test_support::LoaderInfo::new();
        let mut start = vescpkg_rs::PackageStart::from_info(&mut info);
        start.install_runtime_state(super::LoopbackState).unwrap();

        assert_eq!(super::start(&mut start), Ok(()));
        assert!(start.finish_start(true));
        assert!(vescpkg_rs::test_support::stop_package(&mut info));
    }
}
