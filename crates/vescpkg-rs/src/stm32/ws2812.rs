//! VESC STM32F4 WS2812 peripheral driver.
//!
//! Each output resolves to a GPIO pad, timer channel, and DMA stream.
//! Package authors can select a built-in output or validate a custom STM32F405
//! AF2 mapping with
//! [`CustomOutputPin::for_stm32f4_af2`](crate::stm32::ws2812::CustomOutputPin::for_stm32f4_af2).
//!
//! Package authors should use the safe, target-agnostic `Ws2812Strip` RAII
//! wrapper, which enforces exclusive peripheral leasing (preventing pin or
//! shared-timer aliasing), manages pinned DMA half-word storage, and retains
//! the DMA buffer and peripheral lease if hardware teardown cannot stop DMA.
//! The low-level `unsafe` functions remain available for custom adapters.

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
use core::sync::atomic::{AtomicBool, AtomicUsize};
#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
use core::sync::atomic::{AtomicU8, Ordering};

/// Supported STM32F4 WS2812 output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputPin {
    /// STM32 pin B6, TIM4 channel 1, DMA1 stream 0/channel 2.
    B6,
    /// STM32 pin B7, TIM4 channel 2, DMA1 stream 3/channel 2.
    B7,
    /// Additional STM32 pin C6, TIM3 channel 1, DMA1 stream 4/channel 5.
    ///
    /// This mapping is not declared by the current VESC package source.
    C6,
    /// Additional STM32 pin C7, TIM3 channel 2, DMA1 stream 5/channel 5.
    ///
    /// This mapping is not declared by the current VESC package source.
    C7,
    /// Package-selected STM32F405 AF2 output.
    Custom(CustomOutputPin),
}

/// GPIO port for an STM32F405 AF2 output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum GpioPort {
    /// GPIOA.
    A = 0,
    /// GPIOB.
    B = 1,
    /// GPIOC.
    C = 2,
    /// GPIOD.
    D = 3,
}

/// Timer channel requested for an STM32F405 AF2 output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimerChannel {
    /// TIM3 channel 1.
    Tim3Ch1,
    /// TIM3 channel 2.
    Tim3Ch2,
    /// TIM3 channel 3.
    Tim3Ch3,
    /// TIM3 channel 4.
    Tim3Ch4,
    /// TIM4 channel 1.
    Tim4Ch1,
    /// TIM4 channel 2.
    Tim4Ch2,
    /// TIM4 channel 3.
    Tim4Ch3,
}

/// A validated STM32F405 AF2 pad, timer channel, and DMA route.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CustomOutputPin(CompactPinHardware);

impl CustomOutputPin {
    /// Resolve a supported AF2 output, returning `None` for unsupported routes.
    ///
    /// Assumes the target board and `ChibiOS` startup (`palInit`) enabled the
    /// selected GPIO port's clock in `RCC_AHB1ENR` and that the pad is wired for
    /// LED output on the package's physical MCU package.
    /// TIM3 and TIM4 channel 3 both use DMA1 stream 7 and are unsupported.
    #[must_use]
    pub const fn for_stm32f4_af2(port: GpioPort, pin: u8, timer: TimerChannel) -> Option<Self> {
        use GpioPort::{A, B, C, D};
        use TimerChannel::{Tim3Ch1, Tim3Ch2, Tim3Ch4, Tim4Ch1, Tim4Ch2};

        // DS8626, alternate function mapping. TimerDma holds the RM0090 routes.
        let route = match (port, pin, timer) {
            (A | C, 6, Tim3Ch1) | (B, 4, Tim3Ch1) => TimerDma::TIM3_CH1,
            (A | C, 7, Tim3Ch2) | (B, 5, Tim3Ch2) => TimerDma::TIM3_CH2,
            (B, 1, Tim3Ch4) | (C, 9, Tim3Ch4) => TimerDma::TIM3_CH4,
            (B, 6, Tim4Ch1) | (D, 12, Tim4Ch1) => TimerDma::TIM4_CH1,
            (B, 7, Tim4Ch2) | (D, 13, Tim4Ch2) => TimerDma::TIM4_CH2,
            _ => return None,
        };
        Some(Self(CompactPinHardware::new(port, pin, route)))
    }
}

/// WS2812 output-driver electrical mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputDrive {
    /// Configure an open-drain output for an external pull-up.
    OpenDrain,
    /// Configure a push-pull alternate-function output.
    PushPull,
}

/// Failure returned by safe `Ws2812Strip` operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Ws2812Error {
    /// Pulse count is below 2 (data + trailing reset), exceeds `MAX_PULSES`, or
    /// exceeds the STM32 DMA 16-bit transfer-count limit.
    InvalidPulseCount,
    /// Another live or retained strip already owns this pin or its shared STM32 timer.
    PeripheralBusy,
    /// No active firmware package runtime is installed to track peripheral leases.
    RuntimeUnavailable,
    /// Firmware heap allocation for the pinned DMA pulse buffer failed.
    AllocationFailed,
    /// STM32 timer/DMA setup failed during strip open.
    HardwareSetupFailed,
    /// Strip is faulted or closed and cannot accept updates or restarts.
    NotOperational,
    /// STM32 DMA quiesce failed or reported a DMA error flag.
    QuiesceFailed,
    /// The caller's pulse encoder closure reported failure.
    EncodeFailed,
    /// STM32 DMA restart failed after updating pulses.
    RestartFailed,
}

impl_error!(Ws2812Error {
    InvalidPulseCount => "WS2812 pulse count must be between 2 and MAX_PULSES within u16::MAX",
    PeripheralBusy => "WS2812 output pin or shared STM32 timer is already owned",
    RuntimeUnavailable => "package runtime is unavailable for WS2812 peripheral leasing",
    AllocationFailed => "failed to allocate pinned WS2812 DMA pulse buffer",
    HardwareSetupFailed => "STM32 WS2812 timer/DMA setup failed",
    NotOperational => "WS2812 strip is not operational",
    QuiesceFailed => "STM32 WS2812 DMA quiesce failed",
    EncodeFailed => "WS2812 pulse encoder rejected the frame",
    RestartFailed => "STM32 WS2812 DMA restart failed",
});

/// WS2812 timer compare value encoding a `0` bit at 84 MHz / 105-cycle PWM.
pub const ZERO_PULSE: u16 = 31;
/// WS2812 timer compare value encoding a `1` bit at 84 MHz / 105-cycle PWM.
pub const ONE_PULSE: u16 = 72;
/// WS2812 trailing reset compare value.
pub const RESET_PULSE: u16 = 0;

/// Encode one byte into its eight VESC WS2812 PWM duty pulses (MSB first).
#[must_use]
pub const fn encode_byte(byte: u8) -> [u16; 8] {
    const fn bit_pulse(byte: u8, bit: u8) -> u16 {
        if byte & bit == 0 {
            ZERO_PULSE
        } else {
            ONE_PULSE
        }
    }

    [
        bit_pulse(byte, 0x80),
        bit_pulse(byte, 0x40),
        bit_pulse(byte, 0x20),
        bit_pulse(byte, 0x10),
        bit_pulse(byte, 0x08),
        bit_pulse(byte, 0x04),
        bit_pulse(byte, 0x02),
        bit_pulse(byte, 0x01),
    ]
}

#[cfg(not(target_arch = "arm"))]
static WS2812_LEASES: AtomicU8 = AtomicU8::new(0);

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
mod host_mock {
    use core::sync::atomic::AtomicU64;

    use super::{
        AtomicBool, AtomicU8, AtomicUsize, CompactPinHardware, CustomOutputPin, Ordering,
        OutputDrive, OutputPin, TimerDma,
    };

    const NONE_TAG: u8 = u8::MAX;
    const CUSTOM_PIN_TAG: u8 = 4;

    pub(super) static FAIL_SETUP: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_QUIESCE: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_RESTART: AtomicBool = AtomicBool::new(false);
    pub(super) static FAIL_TEARDOWN: AtomicBool = AtomicBool::new(false);
    pub(super) static SETUP_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static QUIESCE_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static RESTART_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static TEARDOWN_COUNT: AtomicUsize = AtomicUsize::new(0);
    pub(super) static RETAINED_BUFFER_COUNT: AtomicUsize = AtomicUsize::new(0);
    static LAST_PIN: AtomicU64 = AtomicU64::new(u64::MAX);
    pub(super) static LAST_DRIVE: AtomicU8 = AtomicU8::new(NONE_TAG);
    pub(super) static LAST_PULSE_COUNT: AtomicUsize = AtomicUsize::new(0);

    const fn encode_pin(pin: OutputPin) -> u64 {
        match pin {
            OutputPin::B6 => 0,
            OutputPin::B7 => 1,
            OutputPin::C6 => 2,
            OutputPin::C7 => 3,
            OutputPin::Custom(CustomOutputPin(hw)) => u64::from_le_bytes([
                CUSTOM_PIN_TAG,
                hw.gpio_pin,
                hw.timer.and_channel,
                hw.timer.dma_stream_offset,
                hw.timer.dma_flag_shift,
                0,
                0,
                0,
            ]),
        }
    }

    const fn decode_pin(encoded: u64) -> Option<OutputPin> {
        match encoded.to_le_bytes() {
            [0, ..] => Some(OutputPin::B6),
            [1, ..] => Some(OutputPin::B7),
            [2, ..] => Some(OutputPin::C6),
            [3, ..] => Some(OutputPin::C7),
            [
                CUSTOM_PIN_TAG,
                gpio_pin,
                and_channel,
                dma_stream_offset,
                dma_flag_shift,
                ..,
            ] => Some(OutputPin::Custom(CustomOutputPin(CompactPinHardware {
                gpio_pin,
                timer: TimerDma {
                    and_channel,
                    dma_stream_offset,
                    dma_flag_shift,
                },
            }))),
            _ => None,
        }
    }

    const fn encode_drive(drive: OutputDrive) -> u8 {
        match drive {
            OutputDrive::OpenDrain => 0,
            OutputDrive::PushPull => 1,
        }
    }

    const fn decode_drive(tag: u8) -> Option<OutputDrive> {
        match tag {
            0 => Some(OutputDrive::OpenDrain),
            1 => Some(OutputDrive::PushPull),
            _ => None,
        }
    }

    pub(super) fn reset() {
        super::WS2812_LEASES.store(0, Ordering::Release);
        FAIL_SETUP.store(false, Ordering::Release);
        FAIL_QUIESCE.store(false, Ordering::Release);
        FAIL_RESTART.store(false, Ordering::Release);
        FAIL_TEARDOWN.store(false, Ordering::Release);
        SETUP_COUNT.store(0, Ordering::Release);
        QUIESCE_COUNT.store(0, Ordering::Release);
        RESTART_COUNT.store(0, Ordering::Release);
        TEARDOWN_COUNT.store(0, Ordering::Release);
        RETAINED_BUFFER_COUNT.store(0, Ordering::Release);
        LAST_PIN.store(u64::MAX, Ordering::Release);
        LAST_DRIVE.store(NONE_TAG, Ordering::Release);
        LAST_PULSE_COUNT.store(0, Ordering::Release);
    }

    pub(super) fn record_setup(pin: OutputPin, drive: OutputDrive, pulse_count: usize) -> bool {
        SETUP_COUNT.fetch_add(1, Ordering::AcqRel);
        LAST_PIN.store(encode_pin(pin), Ordering::Release);
        LAST_DRIVE.store(encode_drive(drive), Ordering::Release);
        LAST_PULSE_COUNT.store(pulse_count, Ordering::Release);
        !FAIL_SETUP.load(Ordering::Acquire)
    }

    pub(super) fn record_quiesce() -> bool {
        QUIESCE_COUNT.fetch_add(1, Ordering::AcqRel);
        !FAIL_QUIESCE.load(Ordering::Acquire)
    }

    pub(super) fn record_restart() -> bool {
        RESTART_COUNT.fetch_add(1, Ordering::AcqRel);
        !FAIL_RESTART.load(Ordering::Acquire)
    }

    pub(super) fn record_teardown() -> bool {
        TEARDOWN_COUNT.fetch_add(1, Ordering::AcqRel);
        !FAIL_TEARDOWN.load(Ordering::Acquire)
    }

    pub(super) fn record_retained_buffer() {
        RETAINED_BUFFER_COUNT.fetch_add(1, Ordering::AcqRel);
    }

    pub(super) fn last_setup() -> Option<(OutputPin, OutputDrive, usize)> {
        let pin = decode_pin(LAST_PIN.load(Ordering::Acquire))?;
        let drive = decode_drive(LAST_DRIVE.load(Ordering::Acquire))?;
        let pulses = LAST_PULSE_COUNT.load(Ordering::Acquire);
        Some((pin, drive, pulses))
    }
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn reset_host_state() {
    host_mock::reset();
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_setup(fail: bool) {
    host_mock::FAIL_SETUP.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_quiesce(fail: bool) {
    host_mock::FAIL_QUIESCE.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_restart(fail: bool) {
    host_mock::FAIL_RESTART.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn set_host_fail_teardown(fail: bool) {
    host_mock::FAIL_TEARDOWN.store(fail, Ordering::Release);
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_setup_count() -> usize {
    host_mock::SETUP_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_quiesce_count() -> usize {
    host_mock::QUIESCE_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_restart_count() -> usize {
    host_mock::RESTART_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_teardown_count() -> usize {
    host_mock::TEARDOWN_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_retained_buffer_count() -> usize {
    host_mock::RETAINED_BUFFER_COUNT.load(Ordering::Acquire)
}

#[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
pub(crate) fn host_last_setup() -> Option<(OutputPin, OutputDrive, usize)> {
    host_mock::last_setup()
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
const fn peripheral_lease_mask(pin: OutputPin) -> u8 {
    // Setup and teardown pulse the timer's RCC reset bit.
    if CompactPinHardware::for_pin(pin).timer.is_tim4() {
        1 << 0
    } else {
        1 << 1
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
#[cfg_attr(
    not(all(not(test), target_arch = "arm")),
    allow(
        clippy::unnecessary_wraps,
        reason = "ARM firmware returns Err(RuntimeUnavailable) when no runtime header is installed"
    )
)]
fn lease_bitmap() -> Result<&'static AtomicU8, Ws2812Error> {
    #[cfg(all(not(test), target_arch = "arm"))]
    {
        crate::runtime::current_ws2812_leases().ok_or(Ws2812Error::RuntimeUnavailable)
    }
    #[cfg(not(all(not(test), target_arch = "arm")))]
    {
        Ok(&WS2812_LEASES)
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
fn claim_peripheral_lease(leases: &AtomicU8, pin: OutputPin) -> Result<u8, Ws2812Error> {
    let mask = peripheral_lease_mask(pin);
    let mut current = leases.load(Ordering::Acquire);
    loop {
        if current & mask != 0 {
            return Err(Ws2812Error::PeripheralBusy);
        }
        match leases.compare_exchange_weak(
            current,
            current | mask,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => return Ok(mask),
            Err(actual) => current = actual,
        }
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
fn release_peripheral_lease(leases: &AtomicU8, mask: u8) {
    leases.fetch_and(!mask, Ordering::Release);
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
unsafe fn hw_setup(pin: OutputPin, drive: OutputDrive, pulses: &mut [u16]) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) holds the exclusive peripheral lease
        // and keeps the pinned DMA half-word buffer live until quiesce or teardown.
        unsafe { setup(pin, drive, pulses) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        host_mock::record_setup(pin, drive, pulses.len())
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = (pin, drive, pulses);
        true
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
unsafe fn hw_quiesce(pin: OutputPin) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) exclusively owns the live stream and
        // retains its pinned DMA buffer even if quiesce fails.
        unsafe { quiesce(pin) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = pin;
        host_mock::record_quiesce()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = pin;
        true
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
unsafe fn hw_restart(pin: OutputPin, pulses: &[u16]) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) exclusively owns the quiesced stream
        // and keeps its pinned DMA buffer live and immutable until quiesce/teardown.
        unsafe { restart(pin, pulses) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = (pin, pulses);
        host_mock::record_restart()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = (pin, pulses);
        true
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
unsafe fn hw_teardown(pin: OutputPin) -> bool {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: the caller (`Ws2812Strip`) exclusively owns the stream and
        // retains the DMA source buffer and lease when teardown returns `false`.
        unsafe { teardown(pin) }
    }
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    {
        let _ = pin;
        host_mock::record_teardown()
    }
    #[cfg(all(not(target_arch = "arm"), not(any(test, feature = "test-support"))))]
    {
        let _ = pin;
        true
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StripState {
    Running,
    Quiesced,
    Faulted,
    Closed,
}

/// Safe, target-agnostic RAII owner for one STM32F4 WS2812 circular-DMA strip.
///
/// `Ws2812Strip` encapsulates:
/// - Exclusive leasing of the STM32 output pin and its shared timer/DMA tuple
///   (`TIM4` for `B6`/`B7` and `Custom` TIM4 routes, `TIM3` for `C6`/`C7` and
///   `Custom` TIM3 routes), stored in the live package runtime on ARM (zero `.bss`
///   statics) and a process atomic on host.
/// - Pinned DMA half-word buffer storage (`DmaHalfWordBuffer` on ARM so moving
///   `Ws2812Strip` never relocates the DMA source address; inline storage with
///   host test observability on non-ARM targets).
/// - Fail-safe RAII teardown: [`Self::close`] lets callers retry a failed
///   hardware teardown, while [`Drop`] tears down automatically and internally
///   retains both the pinned DMA buffer and peripheral lease if hardware
///   refuses to stop DMA.
#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
#[must_use = "dropping Ws2812Strip tears down DMA and releases its peripheral lease unless hardware stop fails; call close to retry"]
pub struct Ws2812Strip<const MAX_PULSES: usize> {
    pin: OutputPin,
    drive: OutputDrive,
    storage: super::DmaHalfWordStorage<MAX_PULSES>,
    state: StripState,
    lease_mask: u8,
    leases: &'static AtomicU8,
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const MAX_PULSES: usize> core::fmt::Debug for Ws2812Strip<MAX_PULSES> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ws2812Strip")
            .field("pin", &self.pin)
            .field("drive", &self.drive)
            .field("state", &self.state)
            .field("pulse_count", &self.storage.len())
            .finish_non_exhaustive()
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const MAX_PULSES: usize> PartialEq for Ws2812Strip<MAX_PULSES> {
    fn eq(&self, other: &Self) -> bool {
        self.pin == other.pin
            && self.drive == other.drive
            && self.state == other.state
            && self.storage == other.storage
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const MAX_PULSES: usize> Ws2812Strip<MAX_PULSES> {
    /// Exclusively lease `pin`'s STM32 timer/DMA tuple, allocate a pinned pulse
    /// buffer of `pulse_count` half-words (pixel bits plus one trailing reset
    /// pulse), initialize all pixels to off (`ZERO_PULSE`), and start circular DMA.
    ///
    /// # Errors
    ///
    /// Returns [`Ws2812Error`] when `pulse_count` is invalid, the pin or its
    /// shared timer is already leased, the package runtime is unavailable on
    /// ARM, buffer allocation fails, or STM32 hardware setup fails.
    pub fn try_open(
        pin: OutputPin,
        drive: OutputDrive,
        pulse_count: usize,
    ) -> Result<Self, Ws2812Error> {
        if pulse_count < 2 || pulse_count > MAX_PULSES || pulse_count > usize::from(u16::MAX) {
            return Err(Ws2812Error::InvalidPulseCount);
        }
        let leases = lease_bitmap()?;
        let lease_mask = claim_peripheral_lease(leases, pin)?;
        let mut storage = super::DmaHalfWordStorage::<MAX_PULSES>::new();
        if !storage.prepare(pulse_count) {
            release_peripheral_lease(leases, lease_mask);
            return Err(Ws2812Error::AllocationFailed);
        }
        let Some(pulses) = storage.as_mut_slice() else {
            storage.release();
            release_peripheral_lease(leases, lease_mask);
            return Err(Ws2812Error::AllocationFailed);
        };
        if let Some((reset, data)) = pulses.split_last_mut() {
            data.fill(ZERO_PULSE);
            *reset = RESET_PULSE;
        }
        // SAFETY: `lease_mask` grants exclusive ownership of `pin`'s timer/DMA
        // tuple, and `storage` holds a pinned DMA buffer that remains allocated
        // until teardown succeeds.
        let started = unsafe { hw_setup(pin, drive, pulses) };
        if !started {
            // SAFETY: rolling back the exclusively leased peripheral after failed setup.
            let rolled_back = unsafe { hw_teardown(pin) };
            if rolled_back {
                storage.release();
                release_peripheral_lease(leases, lease_mask);
            } else {
                storage.retain();
                #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
                host_mock::record_retained_buffer();
            }
            return Err(Ws2812Error::HardwareSetupFailed);
        }
        Ok(Self {
            pin,
            drive,
            storage,
            state: StripState::Running,
            lease_mask,
            leases,
        })
    }

    /// Return the leased STM32 output pin.
    #[must_use]
    pub const fn pin(&self) -> OutputPin {
        self.pin
    }

    /// Return the configured output-driver electrical mode.
    #[must_use]
    pub const fn drive(&self) -> OutputDrive {
        self.drive
    }

    /// Return the prepared pulse count including the trailing reset pulse.
    #[must_use]
    pub const fn pulse_count(&self) -> usize {
        self.storage.len()
    }

    /// Return whether circular DMA is currently running and ready for updates.
    #[must_use]
    pub const fn is_operational(&self) -> bool {
        match self.state {
            StripState::Running => true,
            StripState::Quiesced | StripState::Faulted | StripState::Closed => false,
        }
    }

    /// Return whether DMA is currently stopped in a clean quiesced state.
    #[must_use]
    pub const fn is_quiesced(&self) -> bool {
        match self.state {
            StripState::Quiesced => true,
            StripState::Running | StripState::Faulted | StripState::Closed => false,
        }
    }

    /// Stop DMA cleanly without tearing down the peripheral or releasing storage.
    ///
    /// # Errors
    ///
    /// Returns [`Ws2812Error::NotOperational`] if the strip is faulted/closed,
    /// or [`Ws2812Error::QuiesceFailed`] if hardware cannot stop DMA cleanly.
    pub fn quiesce(&mut self) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Quiesced => return Ok(()),
            StripState::Running => {}
            StripState::Faulted | StripState::Closed => return Err(Ws2812Error::NotOperational),
        }
        // SAFETY: `self` exclusively owns this live stream and retains `self.storage`
        // even when `hw_quiesce` fails.
        if unsafe { hw_quiesce(self.pin) } {
            self.state = StripState::Quiesced;
            Ok(())
        } else {
            self.state = StripState::Faulted;
            Err(Ws2812Error::QuiesceFailed)
        }
    }

    /// Restart circular DMA on a previously quiesced strip using its current buffer.
    ///
    /// # Errors
    ///
    /// Returns [`Ws2812Error::NotOperational`] if the strip is not quiesced, or
    /// [`Ws2812Error::RestartFailed`] if hardware restart fails.
    pub fn restart(&mut self) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Quiesced => {}
            StripState::Running | StripState::Faulted | StripState::Closed => {
                return Err(Ws2812Error::NotOperational);
            }
        }
        let Some(pulses) = self.storage.as_slice() else {
            self.state = StripState::Faulted;
            return Err(Ws2812Error::RestartFailed);
        };
        // SAFETY: `self` exclusively owns the quiesced stream and keeps `self.storage`
        // live and immutable until the next successful quiesce or teardown.
        if unsafe { hw_restart(self.pin, pulses) } {
            self.state = StripState::Running;
            Ok(())
        } else {
            self.state = StripState::Faulted;
            Err(Ws2812Error::RestartFailed)
        }
    }

    /// Quiesce DMA (if running), invoke `encode` on the pixel-data pulse slice
    /// (excluding the trailing `RESET_PULSE`), and restart DMA.
    ///
    /// # Errors
    ///
    /// Returns [`Ws2812Error`] if the strip is not operational, DMA quiesce fails,
    /// `encode` returns `false`, or DMA restart fails.
    pub fn paint(&mut self, encode: impl FnOnce(&mut [u16]) -> bool) -> Result<(), Ws2812Error> {
        match self.state {
            StripState::Running => self.quiesce()?,
            StripState::Quiesced => {}
            StripState::Faulted | StripState::Closed => return Err(Ws2812Error::NotOperational),
        }
        let encoded = self
            .storage
            .as_mut_slice()
            .and_then(<[_]>::split_last_mut)
            .is_some_and(|(reset, data)| {
                let ok = encode(data);
                *reset = RESET_PULSE;
                ok
            });
        if !encoded {
            return Err(Ws2812Error::EncodeFailed);
        }
        self.restart()
    }

    /// Tear down the WS2812 peripheral, releasing the DMA buffer and peripheral
    /// lease on success.
    ///
    /// # Errors
    ///
    /// Returns `Err(self)` when hardware teardown cannot confirm that DMA stopped.
    /// The strip transitions to a non-operational state while retaining its pinned
    /// DMA buffer and peripheral lease so callers may retry [`Self::close`] later
    /// or drop the strip (which retains the buffer safely).
    pub fn close(mut self) -> Result<(), Self> {
        if self.try_teardown_inner() {
            Ok(())
        } else {
            Err(self)
        }
    }

    fn try_teardown_inner(&mut self) -> bool {
        match self.state {
            StripState::Closed => return true,
            StripState::Running | StripState::Quiesced | StripState::Faulted => {}
        }
        self.state = StripState::Faulted;
        // SAFETY: `self` exclusively owns the leased stream; storage and lease are
        // released only after `hw_teardown` confirms DMA has stopped.
        if !unsafe { hw_teardown(self.pin) } {
            return false;
        }
        self.state = StripState::Closed;
        self.storage.release();
        release_peripheral_lease(self.leases, self.lease_mask);
        true
    }

    /// Borrow host fixture pulses for package-driver characterization.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    #[must_use]
    pub fn pulses_for_test(&self) -> &[u16] {
        self.storage.as_slice().unwrap_or_default()
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const MAX_PULSES: usize> Drop for Ws2812Strip<MAX_PULSES> {
    fn drop(&mut self) {
        let needs_teardown = match self.state {
            StripState::Closed => false,
            StripState::Running | StripState::Quiesced | StripState::Faulted => true,
        };
        if needs_teardown && !self.try_teardown_inner() {
            // Hardware did not confirm DMA shutdown: retain `self.storage`
            // permanently (suppressing `DmaHalfWordBuffer::drop` on ARM) and keep
            // `self.lease_mask` claimed so no subsequent strip can alias the
            // stuck peripheral.
            self.storage.retain();
            #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
            host_mock::record_retained_buffer();
        }
    }
}

/// DMA-backed WS2812 pulse buffer with explicit quiesce and teardown ownership.
#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
#[derive(Debug, PartialEq)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub struct Ws2812DmaBuffer<const N: usize> {
    storage: super::DmaHalfWordStorage<N>,
    initialized: bool,
    operational: bool,
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const N: usize> Ws2812DmaBuffer<N> {
    /// Build an unallocated, inactive pulse buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            storage: super::DmaHalfWordStorage::new(),
            initialized: false,
            operational: false,
        }
    }

    /// Prepare zero pixels plus the trailing reset pulse and start DMA.
    #[must_use]
    pub fn setup(
        &mut self,
        pulse_count: usize,
        setup: impl FnOnce(&mut [u16]) -> bool,
        rollback: impl FnOnce(),
    ) -> bool {
        if !self.storage.prepare(pulse_count) {
            return false;
        }
        let Some((reset, data)) = self.storage.as_mut_slice().and_then(<[_]>::split_last_mut)
        else {
            self.storage.release();
            return false;
        };
        data.fill(ZERO_PULSE);
        *reset = RESET_PULSE;
        self.operational = setup(self.storage.as_mut_slice().unwrap_or_default());
        self.initialized = self.operational;
        if !self.operational {
            rollback();
            self.storage.release();
        }
        self.operational
    }

    /// Quiesce DMA, replace pixel pulses, and restart the stable source buffer.
    #[must_use]
    pub fn update(
        &mut self,
        encode: impl FnOnce(&mut [u16]) -> bool,
        quiesce: impl FnOnce() -> bool,
        restart: impl FnOnce(&[u16]) -> bool,
    ) -> bool {
        if !self.operational || !quiesce() {
            self.operational = false;
            return false;
        }
        let encoded = self
            .storage
            .as_mut_slice()
            .and_then(<[_]>::split_last_mut)
            .is_some_and(|(_, data)| encode(data));
        if !encoded {
            self.operational = false;
            return false;
        }
        self.operational = self.storage.as_slice().is_some_and(restart);
        self.operational
    }

    /// Stop DMA and release storage only after teardown succeeds.
    #[must_use]
    pub fn teardown(&mut self, teardown: impl FnOnce() -> bool) -> bool {
        if !self.initialized {
            return true;
        }
        self.operational = false;
        if !teardown() {
            return false;
        }
        self.initialized = false;
        self.storage.release();
        true
    }

    /// Return whether the stream can currently accept an update.
    #[must_use]
    pub const fn is_operational(&self) -> bool {
        self.operational
    }

    /// Borrow host fixture pulses for package-driver characterization.
    #[cfg(all(not(target_arch = "arm"), any(test, feature = "test-support")))]
    #[must_use]
    pub fn pulses_for_test(&self) -> &[u16] {
        self.storage.as_slice().unwrap_or_default()
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const N: usize> Default for Ws2812DmaBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(any(test, target_arch = "arm"))]
const DMA1_BASE: usize = 0x4002_6000;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCMR1: usize = 0x18;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCMR2: usize = 0x1c;
#[cfg(any(test, target_arch = "arm"))]
const TIM_CCR1: usize = 0x34;
#[cfg(test)]
const TIM_CCR2: usize = 0x38;
#[cfg(test)]
const TIM_CCR4: usize = 0x40;
#[cfg(target_arch = "arm")]
const TIM_PERIOD: u32 = 104;
#[cfg(target_arch = "arm")]
const PAL_MODE_INPUT: u32 = 0;
#[cfg(any(test, target_arch = "arm"))]
const PAL_MODE_ALTERNATE_2_MID_SPEED: u32 = 2 | (2 << 7) | (1 << 3);
#[cfg(any(test, target_arch = "arm"))]
const PAL_OPEN_DRAIN: u32 = 1 << 2;

#[cfg(any(test, target_arch = "arm"))]
const fn output_mode(drive: OutputDrive) -> u32 {
    PAL_MODE_ALTERNATE_2_MID_SPEED
        | match drive {
            OutputDrive::OpenDrain => PAL_OPEN_DRAIN,
            OutputDrive::PushPull => 0,
        }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CompactPinHardware {
    gpio_pin: u8,
    timer: TimerDma,
}

impl CompactPinHardware {
    const fn new(port: GpioPort, pin: u8, timer: TimerDma) -> Self {
        // High nibble selects the GPIO port, low nibble selects its pad.
        Self {
            gpio_pin: ((port as u8) << 4) | pin,
            timer,
        }
    }

    const fn for_pin(pin: OutputPin) -> Self {
        match pin {
            OutputPin::B6 => Self::new(GpioPort::B, 6, TimerDma::TIM4_CH1),
            OutputPin::B7 => Self::new(GpioPort::B, 7, TimerDma::TIM4_CH2),
            OutputPin::C6 => Self::new(GpioPort::C, 6, TimerDma::TIM3_CH1),
            OutputPin::C7 => Self::new(GpioPort::C, 7, TimerDma::TIM3_CH2),
            OutputPin::Custom(CustomOutputPin(hw)) => hw,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TimerDma {
    and_channel: u8,
    dma_stream_offset: u8,
    dma_flag_shift: u8,
}

impl TimerDma {
    const TIM4_CH1: Self = Self::new(0x80, 0, 0);
    const TIM4_CH2: Self = Self::new(0x81, 3, 22);
    const TIM3_CH1: Self = Self::new(0, 4, 0);
    const TIM3_CH2: Self = Self::new(1, 5, 6);
    const TIM3_CH4: Self = Self::new(3, 2, 16);

    const fn new(and_channel: u8, dma_stream: u8, dma_flag_shift: u8) -> Self {
        Self {
            and_channel,
            dma_stream_offset: 0x10 + dma_stream * 0x18,
            dma_flag_shift,
        }
    }

    const fn is_tim4(self) -> bool {
        self.and_channel & 0x80 != 0
    }
}

#[cfg(any(test, target_arch = "arm"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PinHardware {
    gpio: usize,
    gpio_pin: u32,
    timer: usize,
    timer_ccr: usize,
    timer_ccmr: usize,
    timer_ccmr_shift: u32,
    timer_ccer_shift: u32,
    timer_dma_source: u32,
    rcc_apb1_peripheral: u32,
    dma_stream: usize,
    dma_channel: u32,
    dma_flag_shift: u32,
}

#[cfg(any(test, target_arch = "arm"))]
impl PinHardware {
    const fn for_pin(pin: OutputPin) -> Self {
        let compact = CompactPinHardware::for_pin(pin);
        let is_tim4 = compact.timer.is_tim4();
        let channel = (compact.timer.and_channel & 0x03) as u32;
        let channel_usize = channel as usize;
        Self {
            gpio: 0x4002_0000 + (compact.gpio_pin >> 4) as usize * 0x400,
            gpio_pin: (compact.gpio_pin & 0x0f) as u32,
            timer: if is_tim4 { 0x4000_0800 } else { 0x4000_0400 },
            timer_ccr: TIM_CCR1 + channel_usize * 4,
            timer_ccmr: if channel >= 2 { TIM_CCMR2 } else { TIM_CCMR1 },
            timer_ccmr_shift: (channel & 1) * 8,
            timer_ccer_shift: channel * 4,
            timer_dma_source: 0x0200 << channel,
            rcc_apb1_peripheral: if is_tim4 { 0x0000_0004 } else { 0x0000_0002 },
            dma_stream: DMA1_BASE + compact.timer.dma_stream_offset as usize,
            dma_channel: if is_tim4 { 0x0400_0000 } else { 0x0a00_0000 },
            dma_flag_shift: compact.timer.dma_flag_shift as u32,
        }
    }

    #[cfg(any(test, target_arch = "arm"))]
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn stream_for(pin: OutputPin) -> super::Stm32F4CircularDmaPwm {
        let hw = Self::for_pin(pin);
        super::Stm32F4CircularDmaPwm::new(super::Stm32F4CircularDmaPwmConfig {
            gpio: hw.gpio,
            gpio_pin: hw.gpio_pin,
            timer: hw.timer,
            timer_ccr: hw.timer_ccr,
            timer_ccmr: hw.timer_ccmr,
            timer_ccmr_shift: hw.timer_ccmr_shift,
            timer_ccer_shift: hw.timer_ccer_shift,
            timer_dma_source: hw.timer_dma_source,
            rcc_apb1_peripheral: hw.rcc_apb1_peripheral,
            dma_stream: hw.dma_stream,
            dma_channel: hw.dma_channel,
            dma_flag_shift: hw.dma_flag_shift,
        })
    }
}

/// Configure and start a circular WS2812 timer/DMA stream.
///
/// # Safety
///
/// The caller must exclusively own the selected GPIO pad, timer channel, and
/// DMA stream. `pulses` must remain allocated at the same address and must not
/// be mutated until [`quiesce`] or a successful [`teardown`] stops DMA.
#[cfg(target_arch = "arm")]
#[cfg_attr(target_arch = "arm", inline(never))]
#[must_use]
pub unsafe fn setup(pin: OutputPin, drive: OutputDrive, pulses: &mut [u16]) -> bool {
    // SAFETY: the caller owns the source-mapped tuple and buffer for
    // the complete DMA lifetime, exactly as required by the generic stream.
    unsafe {
        PinHardware::stream_for(pin).setup(output_mode(drive), PAL_MODE_INPUT, TIM_PERIOD, pulses)
    }
}

/// Stop DMA so the caller may mutate or replace the pulse buffer.
///
/// # Safety
///
/// The caller must own a live stream previously created by [`setup`] for
/// `pin`, and must keep its source buffer allocated even when this returns
/// `false`.
#[cfg(target_arch = "arm")]
#[cfg_attr(target_arch = "arm", inline(never))]
#[must_use]
pub unsafe fn quiesce(pin: OutputPin) -> bool {
    // SAFETY: the caller retains exclusive ownership and the live source
    // buffer under this function's documented contract.
    unsafe { PinHardware::stream_for(pin).quiesce() }
}

/// Restart DMA with an updated stable pulse buffer.
///
/// # Safety
///
/// The caller must exclusively own the stream, must have successfully
/// quiesced it, and must keep `pulses` live and immutable until the next
/// successful [`quiesce`] or [`teardown`].
#[cfg(target_arch = "arm")]
#[cfg_attr(target_arch = "arm", inline(never))]
#[must_use]
pub unsafe fn restart(pin: OutputPin, pulses: &[u16]) -> bool {
    // SAFETY: the caller has quiesced this exclusively owned tuple and keeps
    // `pulses` stable for the restarted DMA lifetime.
    unsafe { PinHardware::stream_for(pin).restart(pulses) }
}

/// Stop and reset the WS2812 peripherals and return the pad to input.
///
/// # Safety
///
/// The caller must exclusively own the stream created by [`setup`]. When this
/// returns `false`, the DMA source buffer and owning state must remain live.
#[cfg(target_arch = "arm")]
#[must_use]
pub unsafe fn teardown(pin: OutputPin) -> bool {
    // SAFETY: the caller owns the live tuple and retains the source buffer if
    // the generic stream cannot confirm DMA shutdown.
    unsafe { PinHardware::stream_for(pin).teardown(PAL_MODE_INPUT) }
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;

    use super::{
        CustomOutputPin, DMA1_BASE, GpioPort, ONE_PULSE, OutputDrive, OutputPin,
        PAL_MODE_ALTERNATE_2_MID_SPEED, PAL_OPEN_DRAIN, PinHardware, RESET_PULSE, TIM_CCR1,
        TIM_CCR2, TIM_CCR4, TimerChannel, Ws2812DmaBuffer, Ws2812Error, Ws2812Strip, ZERO_PULSE,
        encode_byte, host_last_setup, host_quiesce_count, host_restart_count,
        host_retained_buffer_count, host_setup_count, host_teardown_count, output_mode,
        reset_host_state, set_host_fail_quiesce, set_host_fail_restart, set_host_fail_setup,
        set_host_fail_teardown,
    };

    #[test]
    fn every_byte_maps_to_the_vesc_ws2812_pulses() {
        let masks = [0x80_u8, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01];

        for byte in 0_u8..=u8::MAX {
            let pulses = encode_byte(byte);
            assert_eq!(
                pulses,
                masks.map(|mask| if byte & mask == 0 { 31 } else { 72 }),
                "wrong pulses for byte {byte:#04x}"
            );
        }
    }

    #[test]
    fn source_and_additional_stm32_pin_maps_keep_their_timer_dma_tuples() {
        let b6 = PinHardware::for_pin(OutputPin::B6);
        assert_eq!(
            (b6.gpio, b6.gpio_pin, b6.timer, b6.timer_ccr, b6.dma_stream),
            (0x4002_0400, 6, 0x4000_0800, TIM_CCR1, DMA1_BASE + 0x10)
        );

        let b7 = PinHardware::for_pin(OutputPin::B7);
        assert_eq!(
            (b7.gpio, b7.gpio_pin, b7.timer, b7.timer_ccr, b7.dma_stream),
            (0x4002_0400, 7, 0x4000_0800, TIM_CCR2, DMA1_BASE + 0x58)
        );

        let c6 = PinHardware::for_pin(OutputPin::C6);
        assert_eq!(
            (c6.gpio, c6.gpio_pin, c6.timer, c6.timer_ccr, c6.dma_stream),
            (0x4002_0800, 6, 0x4000_0400, TIM_CCR1, DMA1_BASE + 0x70)
        );
        assert_eq!(c6.timer_dma_source, 0x0200);
        assert_eq!(c6.dma_channel, 0x0a00_0000);
        assert_eq!(c6.dma_flag_shift, 0);

        let c7 = PinHardware::for_pin(OutputPin::C7);
        assert_eq!(
            (c7.gpio, c7.gpio_pin, c7.timer, c7.timer_ccr, c7.dma_stream),
            (0x4002_0800, 7, 0x4000_0400, TIM_CCR2, DMA1_BASE + 0x88)
        );
        assert_eq!(c7.timer_dma_source, 0x0400);
        assert_eq!(c7.dma_channel, 0x0a00_0000);
        assert_eq!(c7.dma_flag_shift, 6);
    }

    #[test]
    #[allow(clippy::too_many_lines)]
    fn custom_af2_extension_keeps_its_timer_dma_tuple_and_validates_routes() {
        const GPIOA: usize = 0x4002_0000;
        const GPIOB: usize = 0x4002_0400;
        const GPIOC: usize = 0x4002_0800;
        const GPIOD: usize = 0x4002_0c00;
        const TIM3: usize = 0x4000_0400;
        const TIM4: usize = 0x4000_0800;
        const DMA1_TIM3_CH: u32 = 0x0a00_0000;
        const DMA1_TIM4_CH: u32 = 0x0400_0000;

        let valid_routes = [
            (
                GpioPort::A,
                6_u8,
                TimerChannel::Tim3Ch1,
                GPIOA,
                TIM3,
                TIM_CCR1,
                0x0200_u32,
                DMA1_BASE + 0x70,
                DMA1_TIM3_CH,
                0_u32,
            ),
            (
                GpioPort::C,
                6,
                TimerChannel::Tim3Ch1,
                GPIOC,
                TIM3,
                TIM_CCR1,
                0x0200,
                DMA1_BASE + 0x70,
                DMA1_TIM3_CH,
                0,
            ),
            (
                GpioPort::B,
                4,
                TimerChannel::Tim3Ch1,
                GPIOB,
                TIM3,
                TIM_CCR1,
                0x0200,
                DMA1_BASE + 0x70,
                DMA1_TIM3_CH,
                0,
            ),
            (
                GpioPort::A,
                7,
                TimerChannel::Tim3Ch2,
                GPIOA,
                TIM3,
                TIM_CCR2,
                0x0400,
                DMA1_BASE + 0x88,
                DMA1_TIM3_CH,
                6,
            ),
            (
                GpioPort::C,
                7,
                TimerChannel::Tim3Ch2,
                GPIOC,
                TIM3,
                TIM_CCR2,
                0x0400,
                DMA1_BASE + 0x88,
                DMA1_TIM3_CH,
                6,
            ),
            (
                GpioPort::B,
                5,
                TimerChannel::Tim3Ch2,
                GPIOB,
                TIM3,
                TIM_CCR2,
                0x0400,
                DMA1_BASE + 0x88,
                DMA1_TIM3_CH,
                6,
            ),
            (
                GpioPort::B,
                1,
                TimerChannel::Tim3Ch4,
                GPIOB,
                TIM3,
                TIM_CCR4,
                0x1000,
                DMA1_BASE + 0x40,
                DMA1_TIM3_CH,
                16,
            ),
            (
                GpioPort::C,
                9,
                TimerChannel::Tim3Ch4,
                GPIOC,
                TIM3,
                TIM_CCR4,
                0x1000,
                DMA1_BASE + 0x40,
                DMA1_TIM3_CH,
                16,
            ),
            (
                GpioPort::B,
                6,
                TimerChannel::Tim4Ch1,
                GPIOB,
                TIM4,
                TIM_CCR1,
                0x0200,
                DMA1_BASE + 0x10,
                DMA1_TIM4_CH,
                0,
            ),
            (
                GpioPort::D,
                12,
                TimerChannel::Tim4Ch1,
                GPIOD,
                TIM4,
                TIM_CCR1,
                0x0200,
                DMA1_BASE + 0x10,
                DMA1_TIM4_CH,
                0,
            ),
            (
                GpioPort::B,
                7,
                TimerChannel::Tim4Ch2,
                GPIOB,
                TIM4,
                TIM_CCR2,
                0x0400,
                DMA1_BASE + 0x58,
                DMA1_TIM4_CH,
                22,
            ),
            (
                GpioPort::D,
                13,
                TimerChannel::Tim4Ch2,
                GPIOD,
                TIM4,
                TIM_CCR2,
                0x0400,
                DMA1_BASE + 0x58,
                DMA1_TIM4_CH,
                22,
            ),
        ];

        for (port, pin, channel, gpio, timer, ccr, dma_src, stream, dma_ch, flag_shift) in
            valid_routes
        {
            let custom = CustomOutputPin::for_stm32f4_af2(port, pin, channel)
                .expect("valid STM32F405 AF2 route");
            let hw = PinHardware::for_pin(OutputPin::Custom(custom));
            assert_eq!(
                (
                    hw.gpio,
                    hw.gpio_pin,
                    hw.timer,
                    hw.timer_ccr,
                    hw.timer_dma_source,
                    hw.dma_stream,
                    hw.dma_channel,
                    hw.dma_flag_shift,
                ),
                (
                    gpio,
                    u32::from(pin),
                    timer,
                    ccr,
                    dma_src,
                    stream,
                    dma_ch,
                    flag_shift,
                ),
                "unexpected hardware route for {port:?}{pin} / {channel:?}"
            );
        }

        assert!(CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch1).is_none());
        assert!(CustomOutputPin::for_stm32f4_af2(GpioPort::C, 8, TimerChannel::Tim3Ch3).is_none());
        assert!(CustomOutputPin::for_stm32f4_af2(GpioPort::B, 8, TimerChannel::Tim4Ch3).is_none());
    }

    #[test]
    fn every_output_pin_selects_matching_dma1_isr_ifcr_and_flag_shift() {
        const DMA1_LISR: usize = DMA1_BASE;
        const DMA1_HISR: usize = DMA1_BASE + 0x04;
        const DMA1_LIFCR: usize = DMA1_BASE + 0x08;
        const DMA1_HIFCR: usize = DMA1_BASE + 0x0c;

        let custom_c9 = OutputPin::Custom(
            CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
                .expect("PC9 TIM3 CH4 route"),
        );
        let expected = [
            // Streams 0–3 use LISR/LIFCR.
            (OutputPin::B6, DMA1_LISR, DMA1_LIFCR, 0),
            (OutputPin::B7, DMA1_LISR, DMA1_LIFCR, 22),
            (custom_c9, DMA1_LISR, DMA1_LIFCR, 16),
            // Streams 4–5 use HISR/HIFCR.
            (OutputPin::C6, DMA1_HISR, DMA1_HIFCR, 0),
            (OutputPin::C7, DMA1_HISR, DMA1_HIFCR, 6),
        ];

        for (pin, isr, ifcr, flag_shift) in expected {
            let stream = PinHardware::stream_for(pin);
            assert_eq!(
                stream.dma_interrupt_registers(),
                Some((isr, ifcr)),
                "wrong DMA1 ISR/IFCR registers for {pin:?}"
            );
            assert_eq!(
                stream.config().dma_flag_shift,
                flag_shift,
                "wrong DMA1 flag shift for {pin:?}"
            );
        }
    }

    #[test]
    fn output_drive_selects_push_pull_or_open_drain() {
        assert_eq!(
            output_mode(OutputDrive::PushPull),
            PAL_MODE_ALTERNATE_2_MID_SPEED
        );
        assert_eq!(
            output_mode(OutputDrive::OpenDrain),
            PAL_MODE_ALTERNATE_2_MID_SPEED | PAL_OPEN_DRAIN
        );
    }

    #[test]
    fn dma_buffer_owns_one_complete_setup_update_and_teardown_interval() {
        let mut buffer = Ws2812DmaBuffer::<9>::new();
        assert!(buffer.setup(
            9,
            |pulses| {
                assert_eq!(pulses, [31, 31, 31, 31, 31, 31, 31, 31, 0]);
                true
            },
            || panic!("successful setup rolled back")
        ));
        assert!(buffer.is_operational());

        assert!(buffer.update(
            |data| {
                assert_eq!(data.len(), 8);
                data.fill(72);
                true
            },
            || true,
            |pulses| {
                assert_eq!(pulses, [72, 72, 72, 72, 72, 72, 72, 72, 0]);
                true
            },
        ));
        assert!(buffer.teardown(|| true));
        assert!(!buffer.is_operational());
        assert!(buffer.storage.is_empty());
    }

    #[test]
    fn dma_buffer_rolls_back_failed_setup_and_retains_storage_until_safe_teardown() {
        let rollbacks = Cell::new(0);
        let mut buffer = Ws2812DmaBuffer::<9>::new();
        assert!(!buffer.setup(9, |_| false, || rollbacks.set(rollbacks.get() + 1)));
        assert_eq!(rollbacks.get(), 1);
        assert!(buffer.storage.is_empty());

        assert!(buffer.setup(9, |_| true, || panic!("successful setup rolled back")));
        assert!(!buffer.update(
            |_| true,
            || false,
            |_| panic!("restart followed failed quiesce")
        ));
        assert!(!buffer.is_operational());
        assert!(!buffer.storage.is_empty());
        assert!(!buffer.teardown(|| false));
        assert!(!buffer.storage.is_empty());
        assert!(buffer.teardown(|| true));
        assert!(buffer.storage.is_empty());
    }

    static WS2812_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn ws2812_strip_enforces_exclusive_pin_and_shared_timer_leasing() {
        let _lock = WS2812_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        reset_host_state();

        // Rejects invalid pulse counts without consuming a lease.
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::PushPull, 0),
            Err(Ws2812Error::InvalidPulseCount)
        );
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::PushPull, 1),
            Err(Ws2812Error::InvalidPulseCount)
        );
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::PushPull, 17),
            Err(Ws2812Error::InvalidPulseCount)
        );
        assert_eq!(host_setup_count(), 0);

        let b6 = Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::OpenDrain, 9)
            .expect("B6 open succeeds");
        assert_eq!(b6.pin(), OutputPin::B6);
        assert_eq!(b6.drive(), OutputDrive::OpenDrain);
        assert_eq!(b6.pulse_count(), 9);
        assert!(b6.is_operational());
        assert_eq!(
            host_last_setup(),
            Some((OutputPin::B6, OutputDrive::OpenDrain, 9))
        );

        // Same pin and same TIM4 partner B7 both conflict while B6 is open.
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::OpenDrain, 9),
            Err(Ws2812Error::PeripheralBusy)
        );
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B7, OutputDrive::PushPull, 9),
            Err(Ws2812Error::PeripheralBusy)
        );

        // Disjoint TIM3 custom pin can open simultaneously, while C6/C7 conflict with it.
        let custom_c9 = OutputPin::Custom(
            CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
                .expect("PC9 TIM3 CH4 route"),
        );
        let c9 = Ws2812Strip::<16>::try_open(custom_c9, OutputDrive::PushPull, 9)
            .expect("disjoint TIM3 strip opens");
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::C6, OutputDrive::PushPull, 9),
            Err(Ws2812Error::PeripheralBusy)
        );
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::C7, OutputDrive::PushPull, 9),
            Err(Ws2812Error::PeripheralBusy)
        );

        // Dropping releases each timer lease and tears down once.
        drop(b6);
        assert_eq!(host_teardown_count(), 1);
        let b7 = Ws2812Strip::<16>::try_open(OutputPin::B7, OutputDrive::PushPull, 9)
            .expect("B7 opens after B6 drops");
        drop(b7);
        drop(c9);
        assert_eq!(host_teardown_count(), 3);
    }

    #[test]
    fn ws2812_strip_paint_quiesce_and_restart_manage_pulse_buffer_safely() {
        let _lock = WS2812_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        reset_host_state();

        let custom_c9 = OutputPin::Custom(
            CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
                .expect("PC9 TIM3 CH4 route"),
        );
        let mut strip =
            Ws2812Strip::<16>::try_open(custom_c9, OutputDrive::PushPull, 9).expect("strip opens");
        assert_eq!(
            strip.pulses_for_test(),
            &[
                ZERO_PULSE,
                ZERO_PULSE,
                ZERO_PULSE,
                ZERO_PULSE,
                ZERO_PULSE,
                ZERO_PULSE,
                ZERO_PULSE,
                ZERO_PULSE,
                RESET_PULSE
            ]
        );

        strip
            .paint(|data| {
                assert_eq!(data.len(), 8);
                data.copy_from_slice(&encode_byte(0xff));
                true
            })
            .expect("paint succeeds");
        assert_eq!(host_quiesce_count(), 1);
        assert_eq!(host_restart_count(), 1);
        assert!(strip.is_operational());
        assert_eq!(
            strip.pulses_for_test(),
            &[
                ONE_PULSE,
                ONE_PULSE,
                ONE_PULSE,
                ONE_PULSE,
                ONE_PULSE,
                ONE_PULSE,
                ONE_PULSE,
                ONE_PULSE,
                RESET_PULSE
            ]
        );

        // Explicit quiesce/restart pair.
        strip.quiesce().expect("quiesce succeeds");
        assert!(strip.is_quiesced());
        assert!(!strip.is_operational());
        // Quiescing an already-quiesced strip is idempotent without touching hardware.
        strip.quiesce().expect("idempotent quiesce");
        assert_eq!(host_quiesce_count(), 2);

        // Encoding failure leaves the strip quiesced without restarting DMA.
        assert_eq!(strip.paint(|_| false), Err(Ws2812Error::EncodeFailed));
        assert!(strip.is_quiesced());
        assert_eq!(host_restart_count(), 1);

        strip.restart().expect("restart after quiesce succeeds");
        assert!(strip.is_operational());
        assert_eq!(host_restart_count(), 2);

        // Hardware quiesce failure faults the strip.
        set_host_fail_quiesce(true);
        assert_eq!(strip.paint(|_| true), Err(Ws2812Error::QuiesceFailed));
        assert!(!strip.is_operational());
        assert!(!strip.is_quiesced());
        assert_eq!(strip.restart(), Err(Ws2812Error::NotOperational));
        assert_eq!(strip.paint(|_| true), Err(Ws2812Error::NotOperational));

        // Explicit close still tears down cleanly and releases the lease.
        strip.close().expect("close succeeds");
        assert_eq!(host_teardown_count(), 1);
    }

    #[test]
    fn ws2812_strip_failed_setup_rolls_back_and_failed_close_allows_retry() {
        let _lock = WS2812_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        reset_host_state();

        set_host_fail_setup(true);
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::OpenDrain, 9),
            Err(Ws2812Error::HardwareSetupFailed)
        );
        assert_eq!(host_setup_count(), 1);
        assert_eq!(host_teardown_count(), 1);
        assert_eq!(host_retained_buffer_count(), 0);

        // Lease was released by rollback, so opening succeeds once setup works again.
        set_host_fail_setup(false);
        let strip = Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::OpenDrain, 9)
            .expect("open after rollback");

        set_host_fail_teardown(true);
        let strip = strip.close().expect_err("failed close returns Err(self)");
        assert!(!strip.is_operational());
        assert_eq!(strip.pulses_for_test().len(), 9);
        assert_eq!(host_teardown_count(), 2);
        // Lease remains held while strip is retained.
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::OpenDrain, 9),
            Err(Ws2812Error::PeripheralBusy)
        );

        // Subsequent retry succeeds and releases lease + buffer.
        set_host_fail_teardown(false);
        strip.close().expect("retry close succeeds");
        assert_eq!(host_teardown_count(), 3);
        assert_eq!(host_retained_buffer_count(), 0);
        let reopened = Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::OpenDrain, 9)
            .expect("reopen after retry close");
        drop(reopened);
    }

    #[test]
    fn ws2812_strip_drop_retains_buffer_and_lease_when_teardown_fails() {
        let _lock = WS2812_TEST_LOCK
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        reset_host_state();

        let custom_c9 = OutputPin::Custom(
            CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
                .expect("PC9 TIM3 CH4 route"),
        );
        let strip =
            Ws2812Strip::<16>::try_open(custom_c9, OutputDrive::PushPull, 9).expect("strip opens");
        set_host_fail_teardown(true);
        drop(strip);

        assert_eq!(host_teardown_count(), 1);
        assert_eq!(host_retained_buffer_count(), 1);
        // Lease stays claimed so no new strip can alias the stuck DMA stream.
        assert_eq!(
            Ws2812Strip::<16>::try_open(custom_c9, OutputDrive::PushPull, 9),
            Err(Ws2812Error::PeripheralBusy)
        );
        assert_eq!(
            Ws2812Strip::<16>::try_open(OutputPin::C6, OutputDrive::PushPull, 9),
            Err(Ws2812Error::PeripheralBusy)
        );

        // Restart failure faults strip cleanly too.
        reset_host_state();
        let mut strip = Ws2812Strip::<16>::try_open(OutputPin::B6, OutputDrive::PushPull, 9)
            .expect("strip opens after reset");
        set_host_fail_restart(true);
        assert_eq!(strip.paint(|_| true), Err(Ws2812Error::RestartFailed));
        assert!(!strip.is_operational());
        drop(strip);
        assert_eq!(host_retained_buffer_count(), 0);
    }
}
