//! Typed GPIO access for package code.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, Ordering};

use vescpkg_rs_sys::VescPin;
#[cfg(not(test))]
use vescpkg_rs_sys::VescPinMode;

use crate::types::AdcVoltage;
use crate::units::Voltage;

fn adc_voltage_from_firmware(raw: f32) -> Option<AdcVoltage> {
    (raw.is_finite() && raw >= 0.0).then(|| AdcVoltage::new(Voltage::from_volts(raw)))
}

#[cfg(not(target_arch = "arm"))]
static GPIO_LEASES: AtomicU32 = AtomicU32::new(0);
#[cfg(all(not(target_arch = "arm"), test))]
static GPIO_LEASE_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Digital input pin modes accepted by [`DigitalGpioLease::into_digital_input`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalInputMode {
    /// Digital input without an internal pull resistor.
    Input,
    /// Digital input with an internal pull-up.
    InputPullUp,
    /// Digital input with an internal pull-down.
    InputPullDown,
}

impl DigitalInputMode {
    /// Convert this input-only mode into the general [`GpioMode`].
    #[must_use]
    pub const fn gpio_mode(self) -> GpioMode {
        match self {
            Self::Input => GpioMode::Input,
            Self::InputPullUp => GpioMode::InputPullUp,
            Self::InputPullDown => GpioMode::InputPullDown,
        }
    }
}

/// Digital output pin modes accepted by [`DigitalGpioLease::into_digital_output`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalOutputMode {
    /// Push-pull digital output.
    Output,
    /// Open-drain output without a pull resistor.
    OpenDrain,
    /// Open-drain output with an internal pull-up.
    OpenDrainPullUp,
    /// Open-drain output with an internal pull-down.
    OpenDrainPullDown,
}

impl DigitalOutputMode {
    /// Convert this output-only mode into the general [`GpioMode`].
    #[must_use]
    pub const fn gpio_mode(self) -> GpioMode {
        match self {
            Self::Output => GpioMode::Output,
            Self::OpenDrain => GpioMode::OpenDrain,
            Self::OpenDrainPullUp => GpioMode::OpenDrainPullUp,
            Self::OpenDrainPullDown => GpioMode::OpenDrainPullDown,
        }
    }
}

/// Firmware GPIO configuration modes from `VESC_PIN_MODE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioMode {
    /// Digital input without an internal pull resistor.
    Input,
    /// Digital input with an internal pull-up.
    InputPullUp,
    /// Digital input with an internal pull-down.
    InputPullDown,
    /// Push-pull digital output.
    Output,
    /// Open-drain output without a pull resistor.
    OpenDrain,
    /// Open-drain output with an internal pull-up.
    OpenDrainPullUp,
    /// Open-drain output with an internal pull-down.
    OpenDrainPullDown,
    /// Analog input.
    Analog,
}

impl GpioMode {
    #[cfg(not(test))]
    const fn firmware_mode(self) -> VescPinMode {
        match self {
            Self::Input => VescPinMode::INPUT_NOPULL,
            Self::InputPullUp => VescPinMode::INPUT_PULL_UP,
            Self::InputPullDown => VescPinMode::INPUT_PULL_DOWN,
            Self::Output => VescPinMode::OUTPUT,
            Self::OpenDrain => VescPinMode::OUTPUT_OPEN_DRAIN,
            Self::OpenDrainPullUp => VescPinMode::OUTPUT_OPEN_DRAIN_PULL_UP,
            Self::OpenDrainPullDown => VescPinMode::OUTPUT_OPEN_DRAIN_PULL_DOWN,
            Self::Analog => VescPinMode::ANALOG,
        }
    }

    const fn accepts_digital_read(self) -> bool {
        match self {
            Self::Input | Self::InputPullUp | Self::InputPullDown => true,
            Self::Output
            | Self::OpenDrain
            | Self::OpenDrainPullUp
            | Self::OpenDrainPullDown
            | Self::Analog => false,
        }
    }

    const fn accepts_write(self) -> bool {
        match self {
            Self::Output | Self::OpenDrain | Self::OpenDrainPullUp | Self::OpenDrainPullDown => {
                true
            }
            Self::Input | Self::InputPullUp | Self::InputPullDown | Self::Analog => false,
        }
    }
}

/// Error returned by leased GPIO operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioError {
    /// Another package-owned lease already holds the pin.
    Busy,
    /// The operation does not match the currently configured mode.
    WrongMode,
    /// Firmware rejected a mode transition or digital operation.
    FirmwareRejected,
    /// Runtime GPIO lease storage is unavailable.
    Unavailable,
}

impl_error!(GpioError {
    Busy => "GPIO pin is already owned",
    WrongMode => "GPIO operation does not match the configured mode",
    FirmwareRejected => "firmware rejected the GPIO operation",
    Unavailable => "GPIO lease storage is unavailable",
});

#[cfg(feature = "embedded-hal")]
impl embedded_hal::digital::Error for GpioError {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

/// A firmware analog-input pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct AnalogPin(u32);

impl AnalogPin {
    /// VESC's first external analog input.
    pub const ADC1: Self = Self(VescPin::ADC1.0);
    /// VESC's second external analog input.
    pub const ADC2: Self = Self(VescPin::ADC2.0);

    /// Resolve a firmware ADC enum value without exposing the raw pin.
    #[must_use]
    pub const fn from_raw(raw: u32) -> Option<Self> {
        match raw {
            7 => Some(Self::ADC1),
            8 => Some(Self::ADC2),
            _ => None,
        }
    }

    const fn firmware_pin(self) -> VescPin {
        VescPin(self.0)
    }
}

/// A firmware digital GPIO pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct DigitalPin(VescPin);

impl DigitalPin {
    /// VESC communication receive pin.
    pub const COMM_RX: Self = Self(VescPin::COMM_RX);
    /// VESC communication transmit pin.
    pub const COMM_TX: Self = Self(VescPin::COMM_TX);
    /// VESC SWD data pin.
    pub const SWDIO: Self = Self(VescPin::SWDIO);
    /// VESC SWD clock pin.
    pub const SWCLK: Self = Self(VescPin::SWCLK);
    /// VESC Hall sensor 1 pin.
    pub const HALL1: Self = Self(VescPin::HALL1);
    /// VESC Hall sensor 2 pin.
    pub const HALL2: Self = Self(VescPin::HALL2);
    /// VESC Hall sensor 3 pin.
    pub const HALL3: Self = Self(VescPin::HALL3);
    /// VESC Hall sensor 4 pin.
    pub const HALL4: Self = Self(VescPin::HALL4);
    /// VESC Hall sensor 5 pin.
    pub const HALL5: Self = Self(VescPin::HALL5);
    /// VESC Hall sensor 6 pin.
    pub const HALL6: Self = Self(VescPin::HALL6);
    /// VESC's Servo/PPM pin.
    pub const PPM: Self = Self(VescPin::PPM);
    /// VESC hardware pin 1.
    pub const HW_1: Self = Self(VescPin::HW_1);
    /// VESC hardware pin 2.
    pub const HW_2: Self = Self(VescPin::HW_2);

    /// Resolve a pinned VESC digital-pin enum value without exposing the raw pin.
    #[must_use]
    pub const fn from_raw(raw: u32) -> Option<Self> {
        match raw {
            0 => Some(Self::COMM_RX),
            1 => Some(Self::COMM_TX),
            2 => Some(Self::SWDIO),
            3 => Some(Self::SWCLK),
            4 => Some(Self::HALL1),
            5 => Some(Self::HALL2),
            6 => Some(Self::HALL3),
            9 => Some(Self::HALL4),
            10 => Some(Self::HALL5),
            11 => Some(Self::HALL6),
            12 => Some(Self::PPM),
            13 => Some(Self::HW_1),
            14 => Some(Self::HW_2),
            _ => None,
        }
    }

    pub(crate) const fn raw(self) -> VescPin {
        self.0
    }
}

/// Digital GPIO output level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalOutputLevel {
    /// Logic-low output.
    Low,
    /// Logic-high output.
    High,
}

impl DigitalOutputLevel {
    const fn firmware_level(self) -> i32 {
        match self {
            Self::Low => 0,
            Self::High => 1,
        }
    }
}

/// Firmware GPIO capability.
#[cfg_attr(not(test), derive(Clone, Copy))]
pub struct Gpio {
    #[cfg(target_arch = "arm")]
    leases: Option<&'static AtomicU32>,
    #[cfg(test)]
    test: TestGpio,
}

impl Gpio {
    #[cfg(all(not(test), not(target_arch = "arm")))]
    pub(crate) const fn new() -> Self {
        Self {}
    }

    #[cfg(all(test, not(target_arch = "arm")))]
    pub(crate) fn new() -> Self {
        Self {
            test: TestGpio::default(),
        }
    }

    #[cfg(target_arch = "arm")]
    pub(crate) fn from_runtime_leases(leases: Option<&'static AtomicU32>) -> Self {
        Self { leases }
    }

    #[cfg(test)]
    fn test(analog_pair: (f32, f32)) -> Self {
        Self {
            test: TestGpio {
                analog_pair: core::cell::Cell::new(analog_pair),
                ..TestGpio::default()
            },
        }
    }

    /// Acquire exclusive ownership of an unconfigured digital pin.
    pub fn acquire_digital(
        &self,
        pin: DigitalPin,
    ) -> Result<DigitalGpioLease<'_, Unconfigured>, GpioError> {
        let leases = self.lease_state()?;
        let token = claim(leases, pin.0.0)?;
        Ok(DigitalGpioLease {
            gpio: self,
            pin,
            token,
            leases,
            _mode: PhantomData,
        })
    }

    /// Acquire exclusive ownership of an analog pin and configure analog mode.
    pub fn acquire_analog(&self, pin: AnalogPin) -> Result<AnalogGpioLease<'_>, GpioError> {
        let leases = self.lease_state()?;
        let token = claim(leases, pin.0)?;
        let lease = AnalogGpioLease {
            gpio: self,
            pin,
            token,
            leases,
        };
        if !set_mode(self, pin.firmware_pin(), GpioMode::Analog) {
            return Err(GpioError::FirmwareRejected);
        }
        Ok(lease)
    }

    /// Configure, sample, and release one analog pin.
    pub fn sample_analog(&self, pin: AnalogPin) -> Result<Option<AdcVoltage>, GpioError> {
        let pin = self.acquire_analog(pin)?;
        Ok(pin.read())
    }

    /// Configure, drive, and release one digital output pin.
    pub fn write_digital(
        &self,
        pin: DigitalPin,
        level: DigitalOutputLevel,
    ) -> Result<(), GpioError> {
        let mut pin = self
            .acquire_digital(pin)?
            .into_digital_output(DigitalOutputMode::Output)?;
        pin.write(level)
    }

    // The host fixture uses one process-wide bitmap; firmware uses the
    // loader-owned runtime bitmap attached to this capability.
    #[allow(clippy::unused_self, clippy::unnecessary_wraps)]
    #[cfg_attr(
        not(test),
        expect(
            clippy::trivially_copy_pass_by_ref,
            reason = "Gpio holds non-Copy test state under #[cfg(test)]"
        )
    )]
    fn lease_state(&self) -> Result<&'static AtomicU32, GpioError> {
        #[cfg(target_arch = "arm")]
        {
            #[cfg(not(test))]
            let leases = self.leases.or_else(crate::runtime::current_gpio_leases);
            #[cfg(test)]
            let leases = self.leases;
            leases.ok_or(GpioError::Unavailable)
        }
        #[cfg(not(target_arch = "arm"))]
        {
            Ok(&GPIO_LEASES)
        }
    }

    /// Read one analog pin as a typed firmware-scaled voltage.
    // The host fixture stores analog samples on `Gpio`; the firmware path
    // dispatches through a stateless VESC slot. Keep this private helper tied
    // to the capability object while allowing the target-only receiver to be
    // unused.
    #[allow(clippy::unused_self)]
    #[cfg_attr(
        not(test),
        expect(
            clippy::trivially_copy_pass_by_ref,
            reason = "Gpio holds non-Copy test state under #[cfg(test)]"
        )
    )]
    fn read_analog(&self, pin: AnalogPin) -> Option<AdcVoltage> {
        let pin = pin.firmware_pin();
        #[cfg(test)]
        {
            self.test
                .analog_pair_calls
                .set(self.test.analog_pair_calls.get() + 1);
            self.test.last_pin.set(pin.0);
            let (first, second) = self.test.analog_pair.get();
            adc_voltage_from_firmware(match pin.0 {
                7 => first,
                8 => second,
                _ => unreachable!("AnalogPin only exposes VESC ADC inputs"),
            })
        }
        #[cfg(not(test))]
        {
            // SAFETY: `pin` is a valid VESC analog pin identifier with no pointer preconditions.
            adc_voltage_from_firmware(unsafe { crate::ffi::io_read_analog(pin) })
        }
    }
}

/// Pin-mode typestate for an unconfigured [`DigitalGpioLease`].
pub struct Unconfigured;

/// Pin-mode typestate for a [`DigitalGpioLease`] configured as a digital input.
pub struct Input;

/// Pin-mode typestate for a [`DigitalGpioLease`] configured as a digital output.
pub struct Output;

/// An exclusive, non-cloneable digital GPIO lease parameterized by pin mode.
#[must_use = "dropping DigitalGpioLease immediately releases exclusive ownership of the GPIO pin"]
pub struct DigitalGpioLease<'a, Mode = Unconfigured> {
    gpio: &'a Gpio,
    pin: DigitalPin,
    token: u32,
    leases: &'a AtomicU32,
    _mode: PhantomData<Mode>,
}

impl<'a, Mode> DigitalGpioLease<'a, Mode> {
    fn transition_mode<NextMode>(
        mut self,
        mode: GpioMode,
    ) -> Result<DigitalGpioLease<'a, NextMode>, GpioError> {
        if !set_mode(self.gpio, self.pin.0, mode) {
            return Err(GpioError::FirmwareRejected);
        }
        let token = core::mem::replace(&mut self.token, 0);
        Ok(DigitalGpioLease {
            gpio: self.gpio,
            pin: self.pin,
            token,
            leases: self.leases,
            _mode: PhantomData,
        })
    }

    /// Configure the pin as a digital input using a checked input-only mode.
    ///
    /// Dropping on error immediately releases exclusive pin ownership.
    pub fn into_digital_input(
        self,
        mode: DigitalInputMode,
    ) -> Result<DigitalGpioLease<'a, Input>, GpioError> {
        self.transition_mode(mode.gpio_mode())
    }

    /// Configure the pin as a digital output using a checked output-only mode.
    ///
    /// Dropping on error immediately releases exclusive pin ownership.
    pub fn into_digital_output(
        self,
        mode: DigitalOutputMode,
    ) -> Result<DigitalGpioLease<'a, Output>, GpioError> {
        self.transition_mode(mode.gpio_mode())
    }

    /// Configure the pin as a digital input and transition to [`Input`] mode.
    ///
    /// Dropping on error immediately releases exclusive pin ownership.
    pub fn into_input(self, mode: GpioMode) -> Result<DigitalGpioLease<'a, Input>, GpioError> {
        if !mode.accepts_digital_read() {
            return Err(GpioError::WrongMode);
        }
        self.transition_mode(mode)
    }

    /// Configure the pin as a digital output and transition to [`Output`] mode.
    ///
    /// Dropping on error immediately releases exclusive pin ownership.
    pub fn into_output(self, mode: GpioMode) -> Result<DigitalGpioLease<'a, Output>, GpioError> {
        if !mode.accepts_write() {
            return Err(GpioError::WrongMode);
        }
        self.transition_mode(mode)
    }
}

impl DigitalGpioLease<'_, Input> {
    /// Read the logic level of the configured digital input.
    #[must_use]
    pub fn read(&self) -> bool {
        read(self.gpio, self.pin.0)
    }
}

impl DigitalGpioLease<'_, Output> {
    /// Drive the configured digital output.
    pub fn write(&mut self, level: DigitalOutputLevel) -> Result<(), GpioError> {
        if write(self.gpio, self.pin.0, level) {
            Ok(())
        } else {
            Err(GpioError::FirmwareRejected)
        }
    }
}

#[cfg(feature = "embedded-hal")]
impl embedded_hal::digital::ErrorType for DigitalGpioLease<'_, Input> {
    type Error = core::convert::Infallible;
}

#[cfg(feature = "embedded-hal")]
impl embedded_hal::digital::ErrorType for DigitalGpioLease<'_, Output> {
    type Error = GpioError;
}

#[cfg(feature = "embedded-hal")]
impl embedded_hal::digital::InputPin for DigitalGpioLease<'_, Input> {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.read())
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(!self.read())
    }
}

#[cfg(feature = "embedded-hal")]
impl embedded_hal::digital::OutputPin for DigitalGpioLease<'_, Output> {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.write(DigitalOutputLevel::Low)
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.write(DigitalOutputLevel::High)
    }
}

impl<Mode> Drop for DigitalGpioLease<'_, Mode> {
    fn drop(&mut self) {
        if self.token != 0 {
            self.leases.fetch_and(!self.token, Ordering::Release);
        }
    }
}

/// An exclusive, non-cloneable analog GPIO lease configured for analog sampling.
#[must_use = "dropping AnalogGpioLease immediately releases exclusive ownership of the analog pin"]
pub struct AnalogGpioLease<'a> {
    gpio: &'a Gpio,
    pin: AnalogPin,
    token: u32,
    leases: &'a AtomicU32,
}

impl AnalogGpioLease<'_> {
    /// Read the typed analog voltage from the leased analog pin.
    ///
    /// Returns `None` when firmware reports that the selected input is unavailable.
    #[must_use]
    pub fn read(&self) -> Option<AdcVoltage> {
        self.gpio.read_analog(self.pin)
    }
}

impl Drop for AnalogGpioLease<'_> {
    fn drop(&mut self) {
        self.leases.fetch_and(!self.token, Ordering::Release);
    }
}

fn claim(leases: &AtomicU32, pin: u32) -> Result<u32, GpioError> {
    let Some(token) = 1_u32.checked_shl(pin) else {
        return Err(GpioError::FirmwareRejected);
    };
    let mut used = leases.load(Ordering::Acquire);
    loop {
        if used & token != 0 {
            return Err(GpioError::Busy);
        }
        match leases.compare_exchange_weak(used, used | token, Ordering::Acquire, Ordering::Relaxed)
        {
            Ok(_) => return Ok(token),
            Err(actual) => used = actual,
        }
    }
}

#[cfg(not(target_arch = "arm"))]
pub(crate) fn reset_leases() {
    #[cfg(test)]
    let _lock = GPIO_LEASE_TEST_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    GPIO_LEASES.store(0, Ordering::Release);
}

#[cfg(target_arch = "arm")]
pub(crate) fn reset_leases() {}

#[allow(clippy::used_underscore_binding)]
#[cfg_attr(
    not(test),
    expect(
        clippy::trivially_copy_pass_by_ref,
        reason = "Gpio holds non-Copy test state under #[cfg(test)]"
    )
)]
fn set_mode(_gpio: &Gpio, pin: VescPin, mode: GpioMode) -> bool {
    #[cfg(test)]
    {
        let _ = (_gpio, pin, mode);
        true
    }
    #[cfg(not(test))]
    {
        // SAFETY: `pin` and `mode` are validated VESC GPIO scalar enum values.
        unsafe { crate::ffi::io_set_mode(pin, mode.firmware_mode()) }
    }
}

#[allow(clippy::used_underscore_binding)]
#[cfg_attr(
    not(test),
    expect(
        clippy::trivially_copy_pass_by_ref,
        reason = "Gpio holds non-Copy test state under #[cfg(test)]"
    )
)]
fn read(_gpio: &Gpio, pin: VescPin) -> bool {
    #[cfg(test)]
    {
        let _ = _gpio;
        let _ = pin;
        false
    }
    #[cfg(not(test))]
    {
        // SAFETY: `pin` is a validated VESC GPIO pin identifier with no pointer args.
        unsafe { crate::ffi::io_read(pin) }
    }
}

#[allow(clippy::used_underscore_binding)]
#[cfg_attr(
    not(test),
    expect(
        clippy::trivially_copy_pass_by_ref,
        reason = "Gpio holds non-Copy test state under #[cfg(test)]"
    )
)]
fn write(_gpio: &Gpio, pin: VescPin, level: DigitalOutputLevel) -> bool {
    #[cfg(test)]
    {
        let _ = (_gpio, pin, level);
        true
    }
    #[cfg(not(test))]
    {
        // SAFETY: `pin` and `level` are validated VESC GPIO scalars with no pointer args.
        unsafe { crate::ffi::io_write(pin, level.firmware_level()) }
    }
}

#[cfg(test)]
#[derive(Default)]
struct TestGpio {
    analog_pair_calls: core::cell::Cell<usize>,
    last_pin: core::cell::Cell<u32>,
    analog_pair: core::cell::Cell<(f32, f32)>,
}

#[cfg(test)]
mod tests {
    use super::{AnalogPin, DigitalOutputLevel, DigitalPin, GPIO_LEASE_TEST_LOCK, Gpio, VescPin};

    #[test]
    fn digital_pin_constants_match_the_pinned_vesc_enum() {
        let pins = [
            (DigitalPin::COMM_RX, 0),
            (DigitalPin::COMM_TX, 1),
            (DigitalPin::SWDIO, 2),
            (DigitalPin::SWCLK, 3),
            (DigitalPin::HALL1, 4),
            (DigitalPin::HALL2, 5),
            (DigitalPin::HALL3, 6),
            (DigitalPin::HALL4, 9),
            (DigitalPin::HALL5, 10),
            (DigitalPin::HALL6, 11),
            (DigitalPin::PPM, 12),
            (DigitalPin::HW_1, 13),
            (DigitalPin::HW_2, 14),
        ];
        for (pin, raw) in pins {
            assert_eq!(pin, DigitalPin(VescPin(raw)));
        }
    }

    #[test]
    fn pin_lookup_rejects_unassigned_enum_values() {
        assert_eq!(DigitalPin::from_raw(12), Some(DigitalPin::PPM));
        assert_eq!(DigitalPin::from_raw(7), None);
        assert_eq!(AnalogPin::from_raw(8), Some(AnalogPin::ADC2));
        assert_eq!(AnalogPin::from_raw(12), None);
    }

    #[test]
    fn gpio_uses_one_semantic_capability() {
        let _lock = GPIO_LEASE_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let gpio = Gpio::test((1.2, 3.4));
        assert_f32_eq!(
            gpio.sample_analog(AnalogPin::ADC1)
                .unwrap()
                .expect("ADC1 present")
                .voltage()
                .as_volts(),
            1.2
        );
        assert_f32_eq!(
            gpio.sample_analog(AnalogPin::ADC2)
                .unwrap()
                .expect("ADC2 present")
                .voltage()
                .as_volts(),
            3.4
        );
        assert_eq!(gpio.test.analog_pair_calls.get(), 2);
        assert_eq!(gpio.test.last_pin.get(), 8);
    }

    #[test]
    fn negative_and_non_finite_firmware_voltage_mean_adc_is_unavailable() {
        for invalid in [-1.0, f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
            let gpio = Gpio::test((1.2, invalid));
            assert_eq!(gpio.read_analog(AnalogPin::ADC2), None);
        }
    }

    #[test]
    fn checked_digital_input_and_output_modes_drive_pins() {
        let _lock = GPIO_LEASE_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let gpio = Gpio::test((0.0, 0.0));

        let mut out = gpio
            .acquire_digital(DigitalPin::HW_1)
            .unwrap()
            .into_digital_output(super::DigitalOutputMode::OpenDrainPullUp)
            .unwrap();
        out.write(DigitalOutputLevel::High).unwrap();
        drop(out);

        let input = gpio
            .acquire_digital(DigitalPin::HW_1)
            .unwrap()
            .into_digital_input(super::DigitalInputMode::InputPullDown)
            .unwrap();
        assert!(!input.read());
    }

    #[test]
    fn digital_gpio_uses_typed_ppm_pin_and_output_level() {
        let _lock = GPIO_LEASE_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let gpio = Gpio::test((0.0, 0.0));

        assert_eq!(DigitalOutputLevel::Low.firmware_level(), 0);
        assert_eq!(DigitalOutputLevel::High.firmware_level(), 1);

        gpio.write_digital(DigitalPin::PPM, DigitalOutputLevel::High)
            .unwrap();
        let mut ppm = gpio
            .acquire_digital(DigitalPin::PPM)
            .unwrap()
            .into_output(super::GpioMode::Output)
            .unwrap();
        ppm.write(DigitalOutputLevel::High).unwrap();
    }

    #[cfg(feature = "embedded-hal")]
    #[test]
    fn digital_gpio_implements_embedded_hal_1_0_traits() {
        use embedded_hal::digital::{Error as _, ErrorKind, InputPin, OutputPin, PinState};

        fn drive_output<P: OutputPin>(pin: &mut P) -> Result<(), P::Error> {
            pin.set_high()?;
            pin.set_low()?;
            pin.set_state(PinState::High)
        }

        fn sample_input<P: InputPin>(pin: &mut P) -> Result<(bool, bool), P::Error> {
            Ok((pin.is_high()?, pin.is_low()?))
        }

        let _lock = GPIO_LEASE_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        assert_eq!(super::GpioError::Busy.kind(), ErrorKind::Other);
        let gpio = Gpio::test((0.0, 0.0));

        let mut output = gpio
            .acquire_digital(DigitalPin::PPM)
            .unwrap()
            .into_output(super::GpioMode::Output)
            .unwrap();
        drive_output(&mut output).unwrap();
        drop(output);

        let mut input = gpio
            .acquire_digital(DigitalPin::PPM)
            .unwrap()
            .into_input(super::GpioMode::InputPullUp)
            .unwrap();
        let _: Result<bool, core::convert::Infallible> = input.is_high();
        assert_eq!(sample_input(&mut input).unwrap(), (false, true));
    }
}
