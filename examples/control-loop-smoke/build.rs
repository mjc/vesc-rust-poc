//! Builds the control-loop smoke VESC package metadata.

#![deny(warnings, clippy::pedantic)]

fn main() {
    vescpkg_build_support::build_current_package();
}
