//! Builds the control-loop smoke VESC package metadata.

#![deny(warnings, clippy::pedantic)]

fn main() {
    vescpkg_build_support::build_package(std::path::Path::new(env!("CARGO_MANIFEST_DIR")));
}
