//! Exclusive, checked access to the optional VESC UART peripheral.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::cell::Cell;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::BaudRate;

static UART_OWNED: AtomicBool = AtomicBool::new(false);

/// Failure returned by a UART operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum UartError {
    /// The firmware table does not expose the requested UART slot.
    Unavailable,
    /// Another package capability currently owns the global UART.
    Busy,
    /// Firmware rejected the configuration or write.
    Rejected,
    /// A write length cannot be represented by the C ABI.
    BufferTooLong,
    /// Firmware returned a value outside the byte/no-byte contract.
    InvalidRead,
}

impl_error!(UartError {
    Unavailable => "UART capability is unavailable",
    Busy => "UART is already owned by the SDK",
    Rejected => "firmware rejected the UART operation",
    BufferTooLong => "UART write exceeds the firmware ABI length",
    InvalidRead => "firmware returned an invalid UART read value",
});

/// Optional UART capability handle.
#[derive(Debug, Clone, Copy)]
pub struct Uart {
    _private: (),
}

/// Select the UART wiring mode used when taking over the peripheral.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UartDuplexMode {
    /// Use separate transmit and receive lines.
    FullDuplex,
    /// Share one line for transmit and receive.
    HalfDuplex,
}

impl UartDuplexMode {
    /// Return the raw half-duplex flag expected by the firmware ABI.
    #[must_use]
    pub const fn is_half_duplex(self) -> bool {
        match self {
            Self::FullDuplex => false,
            Self::HalfDuplex => true,
        }
    }
}

/// Exclusive SDK session for a UART peripheral taken over from the VESC app.
///
/// Dropping this session releases SDK-side exclusivity only. The firmware UART
/// setup can persist and this API cannot restore the previous VESC app.
#[must_use = "dropping UartSession immediately releases exclusive UART ownership"]
pub struct UartSession {
    _not_sync: PhantomData<Cell<()>>,
}

impl Uart {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Take over the UART and configure its baud and duplex mode.
    ///
    /// Firmware can persistently disable the current VESC app while starting
    /// UART. Dropping the returned session does not stop UART or restore that
    /// app; it only permits another SDK-side takeover attempt.
    pub fn take_over(
        &self,
        baud: BaudRate,
        mode: UartDuplexMode,
    ) -> Result<UartSession, UartError> {
        if UART_OWNED
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            return Err(UartError::Busy);
        }
        // SAFETY: `uart_start` takes scalar baud and duplex parameters with no pointers.
        let started = unsafe { crate::ffi::uart_start(baud.as_u32(), mode.is_half_duplex()) };
        match started {
            Some(true) => Ok(UartSession {
                _not_sync: PhantomData,
            }),
            Some(false) => {
                UART_OWNED.store(false, Ordering::Release);
                Err(UartError::Rejected)
            }
            None => {
                UART_OWNED.store(false, Ordering::Release);
                Err(UartError::Unavailable)
            }
        }
    }
}

impl UartSession {
    /// Write a bounded byte slice and return the number of bytes accepted.
    pub fn write(&mut self, data: &[u8]) -> Result<usize, UartError> {
        let size = u32::try_from(data.len()).map_err(|_| UartError::BufferTooLong)?;
        if data.is_empty() {
            // SAFETY: `uart_write_available` probes function-table slot presence with no pointers.
            return if unsafe { crate::ffi::uart_write_available() } {
                Ok(0)
            } else {
                Err(UartError::Unavailable)
            };
        }
        // SAFETY: `data` points to `size` readable bytes for the duration of `uart_write`.
        match unsafe { crate::ffi::uart_write(data.as_ptr(), size) } {
            None => Err(UartError::Unavailable),
            Some(true) => Ok(data.len()),
            Some(false) => Err(UartError::Rejected),
        }
    }

    /// Read one byte, returning `None` when the UART has no byte ready.
    pub fn read(&mut self) -> Result<Option<u8>, UartError> {
        // SAFETY: `uart_read` takes no pointers and returns a byte or `-1`.
        match unsafe { crate::ffi::uart_read() } {
            None => Err(UartError::Unavailable),
            Some(-1) => Ok(None),
            Some(value) => u8::try_from(value)
                .map(Some)
                .map_err(|_| UartError::InvalidRead),
        }
    }
}

#[cfg(feature = "embedded-io")]
impl embedded_io::Error for UartError {
    fn kind(&self) -> embedded_io::ErrorKind {
        match self {
            Self::Unavailable => embedded_io::ErrorKind::Unsupported,
            Self::Busy | Self::Rejected => embedded_io::ErrorKind::Other,
            Self::BufferTooLong => embedded_io::ErrorKind::InvalidInput,
            Self::InvalidRead => embedded_io::ErrorKind::InvalidData,
        }
    }
}

#[cfg(feature = "embedded-io")]
impl embedded_io::ErrorType for UartSession {
    type Error = UartError;
}

#[cfg(feature = "embedded-io")]
impl embedded_io::Read for UartSession {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            // SAFETY: `uart_read_available` probes function-table slot presence with no pointers.
            return if unsafe { crate::ffi::uart_read_available() } {
                Ok(0)
            } else {
                Err(UartError::Unavailable)
            };
        }
        let mut count = 0;
        for slot in buf.iter_mut() {
            loop {
                match Self::read(self) {
                    Ok(Some(byte)) => {
                        *slot = byte;
                        count += 1;
                        break;
                    }
                    Ok(None) if count > 0 => return Ok(count),
                    Ok(None) => {
                        #[cfg(target_arch = "arm")]
                        // SAFETY: `sleep_us` yields to ChibiOS while waiting for UART RX.
                        unsafe {
                            crate::ffi::sleep_us(100);
                        }
                        #[cfg(not(target_arch = "arm"))]
                        core::hint::spin_loop();
                    }
                    Err(error) if count > 0 => {
                        let _ = error;
                        return Ok(count);
                    }
                    Err(error) => return Err(error),
                }
            }
        }
        Ok(count)
    }
}

#[cfg(feature = "embedded-io")]
impl embedded_io::Write for UartSession {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        Self::write(self, buf)
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        Self::write(self, &[]).map(|_| ())
    }
}

impl Drop for UartSession {
    fn drop(&mut self) {
        UART_OWNED.store(false, Ordering::Release);
    }
}

impl crate::Firmware {
    /// Return the optional UART capability handle.
    #[must_use]
    pub fn uart(&self) -> Uart {
        Uart::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional UART capability handle.
    #[must_use]
    pub fn uart(&self) -> Uart {
        Uart::new()
    }
}
