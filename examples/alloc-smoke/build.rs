//! Builds the allocator smoke-test VESC package metadata.

#![deny(warnings, clippy::pedantic)]

fn main() -> std::io::Result<()> {
    vescpkg_build_support::try_build_current_package()
}
