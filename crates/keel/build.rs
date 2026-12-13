//! Builds Keel package assets, ARM linker config, and release `.vescpkg` archive.

#![deny(warnings, clippy::pedantic)]

fn main() {
    vescpkg_build_support::build_current_package();
    cargo_vescpkg::build_script::build_release_package();
}
