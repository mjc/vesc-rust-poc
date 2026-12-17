//! Explicitly unsafe STM32F4 circular timer/DMA PWM stream.

#[cfg(all(feature = "alloc", any(target_arch = "arm", test)))]
use core::{
    alloc::{GlobalAlloc, Layout},
    ptr::NonNull,
};
#[cfg(target_arch = "arm")]
use core::{
    ffi::c_void,
    ptr,
    sync::atomic::{Ordering, fence},
};

/// Bounded half-word storage prepared for one DMA ownership interval.
///
/// Host builds retain inline storage for deterministic tests. ARM builds
/// acquire exactly the requested firmware allocation.
#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
#[derive(Debug)]
#[cfg_attr(not(target_arch = "arm"), derive(Clone, Copy))]
pub struct DmaHalfWordStorage<const N: usize> {
    #[cfg(not(target_arch = "arm"))]
    words: [u16; N],
    #[cfg(all(feature = "alloc", target_arch = "arm"))]
    words: Option<DmaHalfWordBuffer>,
    len: usize,
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const N: usize> DmaHalfWordStorage<N> {
    /// Build empty storage without allocating firmware memory.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            #[cfg(not(target_arch = "arm"))]
            words: [0; N],
            #[cfg(all(feature = "alloc", target_arch = "arm"))]
            words: None,
            len: 0,
        }
    }

    /// Prepare exactly `len` half-words for one exclusive DMA owner.
    ///
    /// Preparation fails for zero, values beyond `N`, or storage that has not
    /// been explicitly released from its previous ownership interval.
    #[must_use]
    pub fn prepare(&mut self, len: usize) -> bool {
        if len == 0 || len > N || !self.is_empty() {
            return false;
        }
        #[cfg(not(target_arch = "arm"))]
        self.words.get_mut(..len).unwrap_or_default().fill(0);
        #[cfg(target_arch = "arm")]
        {
            self.words = DmaHalfWordBuffer::new(len);
            if self.words.is_none() {
                return false;
            }
        }
        self.len = len;
        true
    }

    /// Return the prepared half-word count.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Return whether no DMA storage is currently prepared.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Borrow the prepared words for exclusive CPU mutation.
    #[must_use]
    pub fn as_mut_slice(&mut self) -> Option<&mut [u16]> {
        let len = self.len;
        if len == 0 {
            return None;
        }
        #[cfg(not(target_arch = "arm"))]
        let words = self.words.get_mut(..len);
        #[cfg(target_arch = "arm")]
        let words = self.words.as_mut()?.as_mut_slice(len);
        words
    }

    /// Borrow the prepared words for DMA.
    #[must_use]
    pub fn as_slice(&self) -> Option<&[u16]> {
        if self.len == 0 {
            return None;
        }
        #[cfg(not(target_arch = "arm"))]
        let words = self.words.get(..self.len);
        #[cfg(target_arch = "arm")]
        let words = self.words.as_ref()?.as_slice(self.len);
        words
    }

    /// Release the current ownership interval and its ARM allocation.
    pub fn release(&mut self) {
        #[cfg(not(target_arch = "arm"))]
        self.words.fill(0);
        #[cfg(all(feature = "alloc", target_arch = "arm"))]
        if let Some(words) = self.words.take() {
            words.release();
        }
        self.len = 0;
    }

    /// Retain any prepared ARM allocation permanently without freeing it.
    pub fn retain(&mut self) {
        #[cfg(all(feature = "alloc", target_arch = "arm"))]
        if let Some(words) = self.words.take() {
            words.retain();
        }
        self.len = 0;
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const N: usize> PartialEq for DmaHalfWordStorage<N> {
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}

#[cfg(any(not(target_arch = "arm"), feature = "alloc"))]
impl<const N: usize> Default for DmaHalfWordStorage<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Firmware-allocated half-word storage whose release is controlled by a DMA owner.
///
/// Dropping this buffer frees the underlying VESC heap allocation automatically;
/// call [`Self::retain`] when hardware teardown could not confirm DMA stopped.
#[cfg(all(feature = "alloc", any(target_arch = "arm", test)))]
#[must_use = "dropping DmaHalfWordBuffer frees the allocated DMA half-word buffer"]
#[derive(Debug)]
pub struct DmaHalfWordBuffer {
    pointer: NonNull<u16>,
    layout: Layout,
    capacity: usize,
}

// SAFETY: ownership moves with the allocation. Its external DMA owner must
// serialize access and quiesce DMA before CPU mutation or release.
#[cfg(all(feature = "alloc", any(target_arch = "arm", test)))]
unsafe impl Send for DmaHalfWordBuffer {}

#[cfg(all(feature = "alloc", any(target_arch = "arm", test)))]
impl DmaHalfWordBuffer {
    /// Allocate and zero `count` DMA half-words.
    ///
    /// Returns `None` when `count == 0`, when the byte layout overflows
    /// `isize::MAX`, or when firmware allocation fails.
    #[must_use]
    pub fn new(count: usize) -> Option<Self> {
        if count == 0 {
            return None;
        }
        let layout = Layout::array::<u16>(count).ok()?;
        if isize::try_from(layout.size()).is_err() {
            return None;
        }
        // SAFETY: `count != 0` so `layout.size() > 0` and fits within `isize::MAX`;
        // null reports allocation failure.
        let pointer = unsafe { crate::VescAllocator.alloc_zeroed(layout) };
        let pointer = NonNull::new(pointer)?.cast::<u16>();
        debug_assert!(pointer.as_ptr().is_aligned());
        Some(Self {
            pointer,
            layout,
            capacity: count,
        })
    }

    /// Borrow at most `count` initialized half-words for CPU mutation.
    #[must_use]
    pub fn as_mut_slice(&mut self, count: usize) -> Option<&mut [u16]> {
        (count <= self.capacity).then(|| {
            // SAFETY: `pointer` was allocated with `Layout::array::<u16>(capacity)`
            // and zero-initialized, so it is properly aligned for `u16` and
            // exclusively owns `self.capacity` initialized half-words.
            unsafe { core::slice::from_raw_parts_mut(self.pointer.as_ptr(), count) }
        })
    }

    /// Borrow at most `count` initialized half-words for DMA.
    #[must_use]
    pub fn as_slice(&self, count: usize) -> Option<&[u16]> {
        (count <= self.capacity).then(|| {
            // SAFETY: `pointer` was allocated with `Layout::array::<u16>(capacity)`
            // and zero-initialized, so it is properly aligned for `u16` and
            // remains live for `self.capacity` initialized half-words.
            unsafe { core::slice::from_raw_parts(self.pointer.as_ptr(), count) }
        })
    }

    /// Release this allocation after the owning DMA stream has stopped.
    pub fn release(self) {
        drop(self);
    }

    /// Retain this allocation permanently without freeing it when DMA shutdown
    /// could not be confirmed.
    #[cfg_attr(
        not(target_arch = "arm"),
        allow(
            dead_code,
            reason = "DmaHalfWordStorage::retain calls this only on ARM targets"
        )
    )]
    pub fn retain(self) {
        let _ = core::mem::ManuallyDrop::new(self);
    }
}

#[cfg(all(feature = "alloc", any(target_arch = "arm", test)))]
impl Drop for DmaHalfWordBuffer {
    fn drop(&mut self) {
        // SAFETY: `pointer` came from `VescAllocator` with `self.layout`;
        // `Drop` runs at most once unless suppressed by `retain()`.
        unsafe { crate::VescAllocator.dealloc(self.pointer.cast::<u8>().as_ptr(), self.layout) };
    }
}

/// Source-backed register map for one STM32F4 timer channel and DMA1 stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stm32F4CircularDmaPwmConfig {
    /// GPIO peripheral base address.
    pub gpio: usize,
    /// GPIO pad number.
    pub gpio_pin: u32,
    /// Timer peripheral base address.
    pub timer: usize,
    /// Timer capture/compare register offset.
    pub timer_ccr: usize,
    /// Timer capture/compare mode register offset.
    pub timer_ccmr: usize,
    /// Bit shift for this channel in its mode register.
    pub timer_ccmr_shift: u32,
    /// Bit shift for this channel in the capture/compare enable register.
    pub timer_ccer_shift: u32,
    /// Timer DMA request-enable bit.
    pub timer_dma_source: u32,
    /// Timer reset/clock-enable bit in RCC APB1.
    pub rcc_apb1_peripheral: u32,
    /// DMA1 stream register base address.
    pub dma_stream: usize,
    /// DMA channel selection bits.
    pub dma_channel: u32,
    /// Bit shift for this stream's DMA1 interrupt flags in `LISR`/`LIFCR`
    /// (streams 0–3) or `HISR`/`HIFCR` (streams 4–7).
    pub dma_flag_shift: u32,
}

/// Explicitly unsafe owner facade for an STM32F4 circular timer/DMA PWM stream.
#[derive(Debug, PartialEq, Eq)]
pub struct Stm32F4CircularDmaPwm(Stm32F4CircularDmaPwmConfig);

impl Stm32F4CircularDmaPwm {
    /// Retain a source-backed peripheral map without touching hardware.
    #[must_use]
    pub const fn new(config: Stm32F4CircularDmaPwmConfig) -> Self {
        Self(config)
    }

    /// Return the retained peripheral map.
    #[must_use]
    pub const fn config(&self) -> Stm32F4CircularDmaPwmConfig {
        self.0
    }

    /// Return the DMA1 `(ISR, IFCR)` register pair for this stream's index.
    #[cfg(any(test, target_arch = "arm"))]
    pub(crate) const fn dma_interrupt_registers(&self) -> Option<(usize, usize)> {
        dma1_interrupt_registers(self.0.dma_stream)
    }

    /// Configure and start a circular half-word timer/DMA stream.
    ///
    /// # Safety
    ///
    /// The config must describe live, aligned STM32F4 GPIO, timer, RCC, and
    /// DMA1 registers. The caller must exclusively own them. `words` must stay
    /// allocated at the same address and must not be mutated until
    /// [`Self::quiesce`] or a successful [`Self::teardown`] stops DMA.
    #[cfg(target_arch = "arm")]
    #[must_use]
    pub unsafe fn setup(
        &mut self,
        active_pad_mode: u32,
        inactive_pad_mode: u32,
        timer_period: u32,
        words: &mut [u16],
    ) -> bool {
        // SAFETY: the caller guarantees `self.0.gpio` and `self.0.gpio_pin`
        // refer to an exclusively owned live STM32F4 GPIO pad.
        let Some(mut pad) = (unsafe { self.pad() }) else {
            return false;
        };
        let Some(buffer_address) = u32::try_from(words.as_mut_ptr().addr()).ok() else {
            return false;
        };
        let Some(word_count) = dma_transfer_word_count(words.len()) else {
            return false;
        };
        let config = self.0;
        let Some(rcc_apb1_bit) = single_bit_index(config.rcc_apb1_peripheral) else {
            return false;
        };
        if self.dma_interrupt_registers().is_none() {
            return false;
        }
        let Some(peripheral_address) =
            u32::try_from(config.timer.saturating_add(config.timer_ccr)).ok()
        else {
            return false;
        };

        // SAFETY: the public `setup` contract guarantees exclusive ownership of
        // valid, aligned STM32F4 GPIO, timer, RCC, and DMA1 registers, and that
        // `words` stays live and immutable while DMA is enabled.
        unsafe {
            set_pad_mode(&mut pad, active_pad_mode);
            self.reset_timer();
            Self::enable_dma1_clock();
            write_peripheral_bit(RCC_APB1ENR, rcc_apb1_bit, true);
            if !self.disable_dma_stream() {
                set_pad_mode(&mut pad, inactive_pad_mode);
                return false;
            }
            write(register(config.dma_stream, DMA_STREAM_M1AR), 0);
            self.clear_dma_flags(DMA_ALL_FLAGS);
            write(
                register(config.dma_stream, DMA_STREAM_CR),
                config.dma_channel | DMA_STREAM_CONFIG,
            );
            write(register(config.dma_stream, DMA_STREAM_FCR), DMA_FIFO_CONFIG);
            write(register(config.dma_stream, DMA_STREAM_M0AR), buffer_address);
            write(register(config.dma_stream, DMA_STREAM_NDTR), word_count);
            write(
                register(config.dma_stream, DMA_STREAM_PAR),
                peripheral_address,
            );
            // Publish CPU writes to `words` before enabling the DMA stream.
            fence(Ordering::Release);
            modify(register(config.dma_stream, DMA_STREAM_CR), |value| {
                value | DMA_ENABLE
            });
            self.initialize_timer(timer_period);
            modify(register(config.timer, TIM_DIER), |value| {
                value | config.timer_dma_source
            });
        }
        true
    }

    /// Stop DMA so the caller may mutate or replace its source buffer.
    ///
    /// # Safety
    ///
    /// The config must remain valid and exclusively owned, and the caller must
    /// keep the source buffer allocated even when this returns `false`.
    #[cfg(target_arch = "arm")]
    #[must_use]
    pub unsafe fn quiesce(&mut self) -> bool {
        let config = self.0;
        let Some((isr, _)) = self.dma_interrupt_registers() else {
            return false;
        };
        // SAFETY: the public `quiesce` contract guarantees valid, exclusively
        // owned timer and DMA1 registers.
        unsafe {
            Self::enable_dma1_clock();
            modify(register(config.timer, TIM_DIER), |value| {
                value & !config.timer_dma_source
            });
            if !self.disable_dma_stream() {
                return false;
            }
            let flags = read(isr) >> config.dma_flag_shift;
            self.clear_dma_flags(DMA_ALL_FLAGS);
            flags & DMA_ERROR_FLAGS == 0
        }
    }

    /// Restart DMA with an updated stable half-word buffer.
    ///
    /// # Safety
    ///
    /// The config must remain valid and exclusively owned. The caller must
    /// have quiesced the stream and keep `words` live and immutable until the
    /// next successful quiesce or teardown.
    #[cfg(target_arch = "arm")]
    #[must_use]
    pub unsafe fn restart(&mut self, words: &[u16]) -> bool {
        let Some(buffer_address) = u32::try_from(words.as_ptr().addr()).ok() else {
            return false;
        };
        let Some(word_count) = dma_transfer_word_count(words.len()) else {
            return false;
        };
        let config = self.0;
        // SAFETY: the public `restart` contract guarantees a quiesced, valid,
        // exclusively owned DMA1/timer pair and a stable `words` buffer.
        unsafe {
            Self::enable_dma1_clock();
            write(register(config.dma_stream, DMA_STREAM_M0AR), buffer_address);
            write(register(config.dma_stream, DMA_STREAM_NDTR), word_count);
            // Publish updated CPU writes to `words` before re-enabling DMA.
            fence(Ordering::Release);
            modify(register(config.dma_stream, DMA_STREAM_CR), |value| {
                value | DMA_ENABLE
            });
            modify(register(config.timer, TIM_DIER), |value| {
                value | config.timer_dma_source
            });
        }
        true
    }

    /// Stop/reset the stream and return its pad to `inactive_pad_mode`.
    ///
    /// # Safety
    ///
    /// The config must describe the live, exclusively owned stream created by
    /// [`Self::setup`]. When this returns `false`, its source buffer must remain
    /// live because DMA shutdown could not be confirmed.
    #[cfg(target_arch = "arm")]
    #[must_use]
    pub unsafe fn teardown(&mut self, inactive_pad_mode: u32) -> bool {
        let config = self.0;
        // SAFETY: the public `teardown` contract guarantees valid, exclusively
        // owned GPIO, timer, RCC, and DMA1 registers for the live stream.
        unsafe {
            Self::enable_dma1_clock();
            modify(register(config.timer, TIM_DIER), |value| {
                value & !config.timer_dma_source
            });
            let stopped = self.disable_dma_stream();
            self.reset_timer();
            if let Some(mut pad) = self.pad() {
                set_pad_mode(&mut pad, inactive_pad_mode);
            }
            stopped
        }
    }

    /// Enable the DMA1 AHB1 peripheral clock atomically via Cortex-M4 bit-banding.
    ///
    /// # Safety
    ///
    /// Must execute on STM32F4 hardware where `RCC_AHB1ENR` and its bit-band
    /// alias are mapped.
    #[cfg(target_arch = "arm")]
    unsafe fn enable_dma1_clock() {
        // Re-enable DMA1 clock atomically because firmware ChibiOS may gate it
        // off once all firmware-owned streams are released (e.g. SPI driver
        // stop), then read RCC_AHB1ENR back for the RM0090 2-AHB-cycle delay.
        // SAFETY: `RCC_AHB1ENR` and bit 21 (`DMA1EN`) are valid STM32F4 RCC addresses.
        unsafe {
            write_peripheral_bit(RCC_AHB1ENR, RCC_AHB1_PERIPH_DMA1_BIT, true);
            let _ = read(RCC_AHB1ENR);
        }
    }

    /// Resolve the configured STM32 GPIO pad handle.
    ///
    /// # Safety
    ///
    /// `self.0.gpio` and `self.0.gpio_pin` must identify a valid, exclusively
    /// owned STM32F4 GPIO port and pad.
    #[cfg(target_arch = "arm")]
    unsafe fn pad(&self) -> Option<super::Stm32Pad> {
        let config = self.0;
        let gpio = ptr::without_provenance_mut::<c_void>(config.gpio);
        // SAFETY: the caller guarantees a valid, exclusively owned GPIO
        // peripheral and pad in the retained source-backed config.
        unsafe { super::Stm32Pad::from_raw_parts(gpio, config.gpio_pin) }
    }

    /// Configure the timer ARR, PWM1 channel mode, output enable, and counter.
    ///
    /// # Safety
    ///
    /// `self.0` must describe a valid, exclusively owned, clock-enabled STM32F4 timer.
    #[cfg(target_arch = "arm")]
    unsafe fn initialize_timer(&self, period: u32) {
        let config = self.0;
        // SAFETY: the caller guarantees exclusive ownership of the configured timer registers.
        unsafe {
            write(register(config.timer, TIM_ARR), period);
            modify(register(config.timer, config.timer_ccmr), |value| {
                value
                    | (TIM_PWM1 << config.timer_ccmr_shift)
                    | (TIM_PRELOAD_ENABLE << config.timer_ccmr_shift)
            });
            modify(register(config.timer, TIM_CCER), |value| {
                value | (TIM_OUTPUT_ENABLE << config.timer_ccer_shift)
            });
            modify(register(config.timer, TIM_CR1), |value| {
                value | TIM_AUTO_RELOAD_PRELOAD_ENABLE | TIM_COUNTER_ENABLE
            });
        }
    }

    /// Pulse the timer's RCC APB1 reset bit atomically via Cortex-M4 bit-banding.
    ///
    /// # Safety
    ///
    /// `self.0.rcc_apb1_peripheral` must identify the caller's exclusively owned
    /// APB1 timer reset bit on STM32F4 hardware.
    #[cfg(target_arch = "arm")]
    unsafe fn reset_timer(&self) {
        if let Some(bit) = single_bit_index(self.0.rcc_apb1_peripheral) {
            // SAFETY: the caller owns this APB1 timer reset bit, and bit-band
            // writes update only that bit without racing neighboring RCC bits.
            unsafe {
                write_peripheral_bit(RCC_APB1RSTR, bit, true);
                write_peripheral_bit(RCC_APB1RSTR, bit, false);
            }
        }
    }

    /// Clear `DMA_ENABLE` and wait for hardware to confirm the stream stopped.
    ///
    /// # Safety
    ///
    /// `self.0.dma_stream` must point to a valid, exclusively owned, clock-enabled
    /// STM32F4 DMA1 stream.
    #[cfg(target_arch = "arm")]
    unsafe fn disable_dma_stream(&self) -> bool {
        let control = register(self.0.dma_stream, DMA_STREAM_CR);
        // SAFETY: the caller guarantees exclusive ownership of this DMA1 stream.
        unsafe {
            modify(control, |value| value & !DMA_ENABLE);
            for _ in 0..1_024 {
                if read(control) & DMA_ENABLE == 0 {
                    // Synchronize subsequent CPU buffer mutation or release after DMA stops.
                    fence(Ordering::Acquire);
                    return true;
                }
            }
        }
        false
    }

    /// Clear the requested DMA1 interrupt status flags for this stream.
    ///
    /// # Safety
    ///
    /// `self.0.dma_stream` and `self.0.dma_flag_shift` must describe a valid,
    /// exclusively owned, clock-enabled STM32F4 DMA1 stream.
    #[cfg(target_arch = "arm")]
    unsafe fn clear_dma_flags(&self, flags: u32) {
        if let Some((_, ifcr)) = self.dma_interrupt_registers() {
            // SAFETY: `ifcr` is `DMA1_LIFCR` or `DMA1_HIFCR` for this stream, and
            // writing clear bits only affects this exclusively owned stream.
            unsafe { write(ifcr, flags << self.0.dma_flag_shift) };
        }
    }
}

#[cfg(any(test, target_arch = "arm"))]
const PERIPHERAL_BITBAND_BASE: usize = 0x4000_0000;
#[cfg(any(test, target_arch = "arm"))]
const PERIPHERAL_BITBAND_END: usize = 0x4010_0000;
#[cfg(any(test, target_arch = "arm"))]
const PERIPHERAL_BITBAND_ALIAS_BASE: usize = 0x4200_0000;
#[cfg(any(test, target_arch = "arm"))]
const RCC_BASE: usize = 0x4002_3800;
#[cfg(any(test, target_arch = "arm"))]
const RCC_APB1RSTR: usize = RCC_BASE + 0x20;
#[cfg(any(test, target_arch = "arm"))]
const RCC_AHB1ENR: usize = RCC_BASE + 0x30;
#[cfg(any(test, target_arch = "arm"))]
const RCC_APB1ENR: usize = RCC_BASE + 0x40;
#[cfg(any(test, target_arch = "arm"))]
const RCC_AHB1_PERIPH_DMA1: u32 = 0x0020_0000;
#[cfg(target_arch = "arm")]
const RCC_AHB1_PERIPH_DMA1_BIT: u32 = RCC_AHB1_PERIPH_DMA1.trailing_zeros();
#[cfg(any(test, target_arch = "arm"))]
const DMA1_BASE: usize = 0x4002_6000;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_LISR: usize = DMA1_BASE;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_HISR: usize = DMA1_BASE + 0x04;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_LIFCR: usize = DMA1_BASE + 0x08;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_HIFCR: usize = DMA1_BASE + 0x0c;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_STREAM0_BASE: usize = DMA1_BASE + 0x10;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_STREAM_STRIDE: usize = 0x18;
#[cfg(any(test, target_arch = "arm"))]
const DMA1_STREAM_COUNT: usize = 8;
#[cfg(target_arch = "arm")]
const DMA_STREAM_CR: usize = 0;
#[cfg(target_arch = "arm")]
const DMA_STREAM_NDTR: usize = 0x04;
#[cfg(target_arch = "arm")]
const DMA_STREAM_PAR: usize = 0x08;
#[cfg(target_arch = "arm")]
const DMA_STREAM_M0AR: usize = 0x0c;
#[cfg(target_arch = "arm")]
const DMA_STREAM_M1AR: usize = 0x10;
#[cfg(target_arch = "arm")]
const DMA_STREAM_FCR: usize = 0x14;
#[cfg(target_arch = "arm")]
const DMA_ENABLE: u32 = 1;
// Check DMEIF (bit 2) and TEIF (bit 3) only; STM32F4 sets FEIF (bit 0)
// spuriously when disabling a FIFO-enabled DMA stream during normal quiesce.
#[cfg(target_arch = "arm")]
const DMA_ERROR_FLAGS: u32 = 0x0c;
#[cfg(target_arch = "arm")]
const DMA_ALL_FLAGS: u32 = 0x3d;
#[cfg(target_arch = "arm")]
const DMA_STREAM_CONFIG: u32 = 0x0002_2c40;
#[cfg(target_arch = "arm")]
const DMA_FIFO_CONFIG: u32 = 0x23;
#[cfg(target_arch = "arm")]
const TIM_CR1: usize = 0;
#[cfg(target_arch = "arm")]
const TIM_DIER: usize = 0x0c;
#[cfg(target_arch = "arm")]
const TIM_CCER: usize = 0x20;
#[cfg(target_arch = "arm")]
const TIM_ARR: usize = 0x2c;
#[cfg(target_arch = "arm")]
const TIM_PWM1: u32 = 0x60;
#[cfg(target_arch = "arm")]
const TIM_OUTPUT_ENABLE: u32 = 1;
#[cfg(target_arch = "arm")]
const TIM_PRELOAD_ENABLE: u32 = 8;
#[cfg(target_arch = "arm")]
const TIM_AUTO_RELOAD_PRELOAD_ENABLE: u32 = 0x80;
#[cfg(target_arch = "arm")]
const TIM_COUNTER_ENABLE: u32 = 1;

#[cfg(any(test, target_arch = "arm"))]
const fn dma1_interrupt_registers(dma_stream: usize) -> Option<(usize, usize)> {
    let Some(offset) = dma_stream.checked_sub(DMA1_STREAM0_BASE) else {
        return None;
    };
    if !offset.is_multiple_of(DMA1_STREAM_STRIDE) {
        return None;
    }
    let stream_index = offset / DMA1_STREAM_STRIDE;
    if stream_index < 4 {
        Some((DMA1_LISR, DMA1_LIFCR))
    } else if stream_index < DMA1_STREAM_COUNT {
        Some((DMA1_HISR, DMA1_HIFCR))
    } else {
        None
    }
}

#[cfg(any(test, target_arch = "arm"))]
fn dma_transfer_word_count(len: usize) -> Option<u32> {
    u16::try_from(len)
        .ok()
        .filter(|&count| count != 0)
        .map(u32::from)
}

#[cfg(any(test, target_arch = "arm"))]
const fn single_bit_index(mask: u32) -> Option<u32> {
    if mask.is_power_of_two() {
        Some(mask.trailing_zeros())
    } else {
        None
    }
}

#[cfg(any(test, target_arch = "arm"))]
const fn peripheral_bitband_alias(address: usize, bit: u32) -> Option<usize> {
    if address < PERIPHERAL_BITBAND_BASE
        || address >= PERIPHERAL_BITBAND_END
        || (address & 0x3) != 0
        || bit >= 32
    {
        return None;
    }
    let byte_offset = address - PERIPHERAL_BITBAND_BASE;
    Some(PERIPHERAL_BITBAND_ALIAS_BASE + (byte_offset * 32) + ((bit as usize) * 4))
}

/// Perform one volatile 32-bit MMIO read.
///
/// # Safety
///
/// `address` must be a valid, 4-byte-aligned STM32F4 peripheral register
/// address that is safe to read in the current hardware state.
#[cfg(target_arch = "arm")]
unsafe fn read(address: usize) -> u32 {
    // SAFETY: the caller guarantees `address` is a valid, aligned MMIO register.
    unsafe { ptr::read_volatile(ptr::without_provenance(address)) }
}

/// Perform one volatile 32-bit MMIO write.
///
/// # Safety
///
/// `address` must be a valid, 4-byte-aligned STM32F4 peripheral register
/// address that the caller is permitted to write with `value`.
#[cfg(target_arch = "arm")]
unsafe fn write(address: usize, value: u32) {
    // SAFETY: the caller guarantees `address` is a valid, aligned MMIO register
    // and that writing `value` preserves hardware and memory safety.
    unsafe { ptr::write_volatile(ptr::without_provenance_mut(address), value) };
}

/// Perform a non-atomic volatile read-modify-write on an exclusively owned MMIO register.
///
/// # Safety
///
/// `address` must be a valid, 4-byte-aligned, exclusively owned STM32F4
/// peripheral register with no concurrent writers, and `update` must return a
/// valid register value.
#[cfg(target_arch = "arm")]
unsafe fn modify(address: usize, update: impl FnOnce(u32) -> u32) {
    // SAFETY: the caller guarantees exclusive ownership of the valid register.
    unsafe {
        let current = read(address);
        write(address, update(current));
    }
}

/// Atomically write a single bit of a shared STM32F4 peripheral register via
/// Cortex-M4 bit-banding.
///
/// # Safety
///
/// `address` must be a valid, 4-byte-aligned STM32F4 peripheral register in
/// `0x4000_0000..0x4010_0000`, `bit` must be `< 32`, and updating that bit must
/// be safe for hardware and concurrent owners of other bits in the register.
#[cfg(target_arch = "arm")]
unsafe fn write_peripheral_bit(address: usize, bit: u32, set: bool) {
    if let Some(alias) = peripheral_bitband_alias(address, bit) {
        // SAFETY: `peripheral_bitband_alias` maps valid peripheral bits into the
        // Cortex-M4 peripheral bit-band alias region (`0x4200_0000..0x4400_0000`).
        unsafe { write(alias, u32::from(set)) };
    }
}

#[cfg(target_arch = "arm")]
const fn register(base: usize, offset: usize) -> usize {
    base.saturating_add(offset)
}

/// Configure the electrical mode of an exclusively owned STM32 pad.
///
/// # Safety
///
/// `pad` must be exclusively owned and `mode` must be a valid STM32 pin mode.
#[cfg(target_arch = "arm")]
unsafe fn set_pad_mode(pad: &mut super::Stm32Pad, mode: u32) {
    // SAFETY: the caller guarantees exclusive pad ownership and a valid mode.
    unsafe { pad.set_mode(mode) };
}

#[cfg(test)]
mod register_tests {
    use super::{
        DMA1_HIFCR, DMA1_HISR, DMA1_LIFCR, DMA1_LISR, DMA1_STREAM_STRIDE, DMA1_STREAM0_BASE,
        PERIPHERAL_BITBAND_ALIAS_BASE, PERIPHERAL_BITBAND_BASE, PERIPHERAL_BITBAND_END,
        RCC_AHB1_PERIPH_DMA1, RCC_AHB1ENR, RCC_APB1ENR, RCC_APB1RSTR, dma_transfer_word_count,
        dma1_interrupt_registers, peripheral_bitband_alias, single_bit_index,
    };

    #[test]
    fn dma1_interrupt_registers_select_low_for_streams_0_to_3_and_high_for_4_to_7() {
        for stream in 0..4 {
            let addr = DMA1_STREAM0_BASE + stream * DMA1_STREAM_STRIDE;
            assert_eq!(
                dma1_interrupt_registers(addr),
                Some((DMA1_LISR, DMA1_LIFCR)),
                "stream {stream} must select LISR/LIFCR"
            );
        }
        for stream in 4..8 {
            let addr = DMA1_STREAM0_BASE + stream * DMA1_STREAM_STRIDE;
            assert_eq!(
                dma1_interrupt_registers(addr),
                Some((DMA1_HISR, DMA1_HIFCR)),
                "stream {stream} must select HISR/HIFCR"
            );
        }
        assert_eq!(dma1_interrupt_registers(DMA1_STREAM0_BASE - 4), None);
        assert_eq!(dma1_interrupt_registers(DMA1_STREAM0_BASE + 4), None);
        assert_eq!(
            dma1_interrupt_registers(DMA1_STREAM0_BASE + 8 * DMA1_STREAM_STRIDE),
            None
        );
    }

    #[test]
    fn dma_transfer_word_count_bounds_ndtr_to_nonzero_u16() {
        assert_eq!(dma_transfer_word_count(0), None);
        assert_eq!(dma_transfer_word_count(1), Some(1));
        assert_eq!(
            dma_transfer_word_count(usize::from(u16::MAX)),
            Some(u32::from(u16::MAX))
        );
        assert_eq!(dma_transfer_word_count(usize::from(u16::MAX) + 1), None);
    }

    #[test]
    fn peripheral_bitband_alias_matches_cortex_m4_formula_for_rcc_registers() {
        let dma1_bit = single_bit_index(RCC_AHB1_PERIPH_DMA1).expect("DMA1 single bit");
        assert_eq!(dma1_bit, 21);
        assert_eq!(
            peripheral_bitband_alias(RCC_AHB1ENR, dma1_bit),
            Some(0x4247_0654)
        );
        // TIM3 = bit 1 (0x0000_0002), TIM4 = bit 2 (0x0000_0004)
        assert_eq!(peripheral_bitband_alias(RCC_APB1ENR, 1), Some(0x4247_0804));
        assert_eq!(peripheral_bitband_alias(RCC_APB1ENR, 2), Some(0x4247_0808));
        assert_eq!(peripheral_bitband_alias(RCC_APB1RSTR, 1), Some(0x4247_0404));
        assert_eq!(peripheral_bitband_alias(RCC_APB1RSTR, 2), Some(0x4247_0408));

        // Region bounds and validation.
        assert_eq!(
            peripheral_bitband_alias(PERIPHERAL_BITBAND_BASE, 0),
            Some(PERIPHERAL_BITBAND_ALIAS_BASE)
        );
        assert_eq!(
            peripheral_bitband_alias(PERIPHERAL_BITBAND_END - 4, 31),
            Some(0x43ff_fffc)
        );
        assert_eq!(
            peripheral_bitband_alias(PERIPHERAL_BITBAND_BASE - 4, 0),
            None
        );
        assert_eq!(peripheral_bitband_alias(PERIPHERAL_BITBAND_END, 0), None);
        assert_eq!(peripheral_bitband_alias(RCC_AHB1ENR + 1, 0), None);
        assert_eq!(peripheral_bitband_alias(RCC_AHB1ENR, 32), None);
        assert_eq!(single_bit_index(0), None);
        assert_eq!(single_bit_index(0b11), None);
    }
}

#[cfg(all(test, feature = "alloc"))]
mod tests {
    use super::DmaHalfWordBuffer;
    use crate::alloc::test_heap::MockHeapGuard;

    #[test]
    fn dma_half_word_buffer_rejects_zero_and_overflow_without_calling_allocator() {
        let heap = MockHeapGuard::new(0xaa);

        assert!(DmaHalfWordBuffer::new(0).is_none());
        assert!(DmaHalfWordBuffer::new((isize::MAX as usize) / 2 + 1).is_none());
        assert!(DmaHalfWordBuffer::new(usize::MAX).is_none());
        assert_eq!(heap.alloc_calls(), 0);
        assert_eq!(heap.live_count(), 0);
    }

    #[test]
    fn dma_half_word_buffer_allocates_zeroed_aligned_half_words_and_releases_cleanly() {
        let heap = MockHeapGuard::new(0x55);

        let mut buffer = DmaHalfWordBuffer::new(4).expect("non-zero allocation succeeds");
        assert_eq!(heap.live_count(), 1);
        assert_eq!(buffer.as_slice(4), Some([0_u16; 4].as_slice()));
        assert_eq!(buffer.as_slice(5), None);
        assert_eq!(buffer.as_mut_slice(5), None);

        let words = buffer.as_mut_slice(3).expect("prefix borrow succeeds");
        words.copy_from_slice(&[10, 20, 30]);
        assert_eq!(buffer.as_slice(4), Some([10_u16, 20, 30, 0].as_slice()));

        buffer.release();
        assert_eq!(heap.live_count(), 0);
    }

    #[test]
    fn dma_half_word_buffer_preserves_pointer_address_and_mutability() {
        let heap = MockHeapGuard::new(0x33);

        let mut buffer = DmaHalfWordBuffer::new(4).expect("non-zero allocation succeeds");
        let ro_addr = buffer.as_slice(4).expect("slice").as_ptr().addr();
        let rw_words = buffer.as_mut_slice(4).expect("mutable slice");
        assert_eq!(rw_words.as_ptr().addr(), ro_addr);

        rw_words[0] = 0x1234;
        rw_words[3] = 0x5678;

        let after = buffer.as_slice(4).expect("slice after mutation");
        assert_eq!(after.as_ptr().addr(), ro_addr);
        assert_eq!(after, [0x1234_u16, 0, 0, 0x5678].as_slice());

        buffer.release();
        assert_eq!(heap.live_count(), 0);
    }
}
