#![cfg(feature = "test-support")]
#![allow(clippy::float_cmp)]
//! Integration coverage for leased GPIO access.

use vescpkg_rs::{
    DigitalOutputLevel, DigitalPin, GpioError, GpioMode, PackageRuntimeState, PackageStateStore,
};

struct PackageState;

static PACKAGE_STATE: PackageStateStore<PackageState> = PackageStateStore::new();

impl PackageRuntimeState for PackageState {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &PACKAGE_STATE
    }
}

#[test]
fn gpio_leases_are_exclusive_and_release_on_drop() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let ppm = gpio.acquire_digital(DigitalPin::PPM).expect("first lease");

    assert!(matches!(
        gpio.acquire_digital(DigitalPin::PPM),
        Err(GpioError::Busy)
    ));
    let mut ppm = ppm.into_output(GpioMode::Output).expect("output mode");
    ppm.write(DigitalOutputLevel::High).expect("write output");
    drop(ppm);

    assert!(gpio.acquire_digital(DigitalPin::PPM).is_ok());
}

#[test]
fn gpio_leases_reject_wrong_mode_and_cover_analog_ownership() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let ppm = gpio
        .acquire_digital(DigitalPin::PPM)
        .expect("digital lease");

    assert!(matches!(
        ppm.into_output(GpioMode::Input),
        Err(GpioError::WrongMode)
    ));
    // Failed mode transition releases the lease immediately.
    let ppm = gpio
        .acquire_digital(DigitalPin::PPM)
        .expect("reacquire after failed mode transition");
    let ppm = ppm.into_input(GpioMode::InputPullUp).expect("input mode");
    assert!(!ppm.read());
    let mut ppm = ppm
        .into_output(GpioMode::Output)
        .expect("reconfigure output");
    ppm.write(DigitalOutputLevel::High).expect("output write");
    drop(ppm);

    let adc = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC1)
        .expect("analog lease");
    assert_eq!(adc.read().expect("ADC present").voltage().as_volts(), 1.2);
}

#[test]
fn analog_gpio_reports_the_firmware_absence_sentinel_as_none() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_analog_voltages(1.2, -1.0);
    let gpio = firmware.gpio();
    let adc2 = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC2)
        .expect("ADC2 lease");

    assert_eq!(adc2.read(), None);
}

#[test]
fn gpio_leases_cover_pull_and_open_drain_modes() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let modes = [
        GpioMode::Input,
        GpioMode::InputPullDown,
        GpioMode::Output,
        GpioMode::OpenDrain,
        GpioMode::OpenDrainPullUp,
        GpioMode::OpenDrainPullDown,
    ];

    for mode in modes {
        let pin = gpio
            .acquire_digital(DigitalPin::HW_1)
            .expect("mode test lease");
        if matches!(mode, GpioMode::Input | GpioMode::InputPullDown) {
            let pin = pin.into_input(mode).expect("pinned input mode");
            assert!(!pin.read());
        } else {
            let mut pin = pin.into_output(mode).expect("pinned output mode");
            pin.write(DigitalOutputLevel::High)
                .expect("output mode write");
        }
    }
}

#[test]
fn package_stop_invalidates_retained_gpio_leases() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let retained = gpio
        .acquire_digital(DigitalPin::HW_2)
        .expect("retained lease");
    let retained_analog = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC1)
        .expect("retained analog lease");
    let mut info = vescpkg_rs::test_support::LoaderInfo::new();
    let started = vescpkg_rs::test_support::package_start(&mut info)
        .install_runtime_state(PackageState)
        .expect("package state");
    assert!(started.finish_start(true));
    assert!(vescpkg_rs::test_support::stop_package(&mut info));

    let replacement = gpio
        .acquire_digital(DigitalPin::HW_2)
        .expect("stop invalidated the retained lease");
    let replacement_analog = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC1)
        .expect("stop invalidated the retained analog lease");
    drop(replacement);
    drop(replacement_analog);
    drop(retained_analog);
    drop(retained);
}

#[test]
fn every_pinned_digital_pin_has_an_exclusive_safe_lease() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let pins = [
        DigitalPin::COMM_RX,
        DigitalPin::COMM_TX,
        DigitalPin::SWDIO,
        DigitalPin::SWCLK,
        DigitalPin::HALL1,
        DigitalPin::HALL2,
        DigitalPin::HALL3,
        DigitalPin::HALL4,
        DigitalPin::HALL5,
        DigitalPin::HALL6,
        DigitalPin::PPM,
        DigitalPin::HW_1,
        DigitalPin::HW_2,
    ];

    for pin in pins {
        let lease = gpio
            .acquire_digital(pin)
            .expect("pin has a lease")
            .into_input(GpioMode::Input)
            .expect("input mode");
        assert!(!lease.read());
    }
}
