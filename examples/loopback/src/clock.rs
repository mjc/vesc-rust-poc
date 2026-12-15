//! Usage-shaped access to the distinct firmware clock domains.

use vescpkg_rs::HighResInstant;
use vescpkg_rs::prelude::*;

/// Read system ticks, firmware float uptime, and the high-resolution timer together.
#[must_use]
pub fn read_probe(clock: FirmwareClock) -> (SystemInstant, VescSeconds, HighResInstant) {
    (clock.now(), clock.uptime(), clock.high_res_now())
}

#[cfg(all(test, feature = "test-support"))]
mod tests {
    use super::read_probe;
    use vescpkg_rs::HighResInstant;
    use vescpkg_rs::prelude::*;
    use vescpkg_rs::test_support::FirmwareTest;

    #[test]
    fn package_clock_probe_keeps_domains_typed() {
        let firmware = FirmwareTest::new();
        firmware.set_clock_ticks(12_345);
        firmware.set_timer_ticks(77);

        assert_eq!(
            read_probe(firmware.clock()),
            (
                SystemInstant::from_ticks(12_345),
                VescSeconds::from_seconds(1.2345),
                HighResInstant::from_ticks(77),
            )
        );
    }
}
