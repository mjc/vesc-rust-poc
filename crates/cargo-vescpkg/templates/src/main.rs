#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![forbid(unsafe_code)]

use vescpkg_rs::{PackageStart, PackageStartError, StatefulPackageStart, VescPackage};

struct Package;

impl VescPackage for Package {
    type State = ();

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        start.install_stateless()
    }
}

vescpkg_rs::vesc_package!(Package);

#[test]
fn starts_under_simulated_firmware() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let package = firmware
        .start_package::<Package>()
        .expect("package startup");
    assert!(package.is_state_installed());
}
