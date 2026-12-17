use core::cell::Cell;

use super::{
    CustomOutputPin, DMA1_BASE, GpioPort, ONE_PULSE, OutputDrive, OutputPin,
    PAL_MODE_ALTERNATE_2_MID_SPEED, PAL_OPEN_DRAIN, PinHardware, RESET_PULSE, TIM_CCR1, TIM_CCR2,
    TIM_CCR4, TimerChannel, Ws2812DmaBuffer, Ws2812Error, Ws2812Strip, ZERO_PULSE, encode_byte,
    host_last_setup, host_quiesce_count, host_restart_count, host_retained_buffer_count,
    host_setup_count, host_teardown_count, output_mode, reset_host_state, set_host_fail_quiesce,
    set_host_fail_restart, set_host_fail_setup, set_host_fail_teardown,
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

    for (port, pin, channel, gpio, timer, ccr, dma_src, stream, dma_ch, flag_shift) in valid_routes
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
    assert!(!buffer.setup(9, |_| panic!("setup must not run while stopped"), || {}));
    assert!(buffer.teardown(|| true));
    assert!(buffer.storage.is_empty());

    assert!(buffer.setup(9, |_| true, || {}));
    assert!(!buffer.setup(9, |_| panic!("setup must not run while running"), || {}));
    assert!(buffer.teardown(|| true));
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
