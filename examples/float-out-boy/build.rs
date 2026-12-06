//! Builds the Float Out Boy VESC package metadata.

#![deny(warnings, clippy::pedantic)]

fn main() {
    vescpkg_build_support::build_current_package();
}
