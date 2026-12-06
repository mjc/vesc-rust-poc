//! Builds the allocator smoke-test VESC package metadata.

#![deny(warnings, clippy::pedantic)]

fn main() {
    vescpkg_build_support::build_current_package();
}
