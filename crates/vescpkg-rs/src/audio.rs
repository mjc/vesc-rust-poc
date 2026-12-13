//! Checked access to the optional FOC audio subsystem.
#![allow(
    clippy::missing_errors_doc,
    reason = "error variants document failures"
)]

use core::ffi::c_int;
use core::ptr::NonNull;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::{AudioChannel, Frequency, SampleRate, VescSeconds, Voltage};

#[cfg(not(target_arch = "arm"))]
static AUDIO_SAMPLE_TABLE_LEASE: AtomicBool = AtomicBool::new(false);

/// Failure returned by a FOC audio operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum FocAudioError {
    /// The loaded firmware does not expose this audio slot.
    Unavailable,
    /// Firmware rejected an otherwise well-formed command.
    Rejected,
    /// A typed value or sample payload is not valid for the ABI.
    InvalidParameter,
    /// A sample buffer length cannot be represented by the C ABI.
    BufferTooLong,
    /// Another package-owned lease already owns the firmware audio table.
    Busy,
}

impl_error!(FocAudioError {
    Unavailable => "FOC audio capability is unavailable",
    Rejected => "firmware rejected the FOC audio command",
    InvalidParameter => "FOC audio parameter is invalid",
    BufferTooLong => "FOC audio buffer exceeds the firmware ABI limit",
    Busy => "FOC audio sample table is already owned",
});

/// Select whether stopping FOC audio also resets firmware audio state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FocAudioStopMode {
    /// Stop output while preserving the firmware's audio state.
    Preserve,
    /// Stop output and reset the firmware's audio state.
    Reset,
}

impl FocAudioStopMode {
    /// Return the raw reset flag expected by the firmware ABI.
    #[must_use]
    pub const fn resets(self) -> bool {
        match self {
            Self::Preserve => false,
            Self::Reset => true,
        }
    }
}

/// Handle for the optional FOC audio entrypoints.
#[derive(Debug, Clone, Copy)]
pub struct FocAudio {
    _private: (),
}

/// Lease tracking an active static FOC audio sample table until stopped on drop.
#[must_use = "dropping FocAudioSampleTable immediately stops and clears the firmware audio table"]
pub struct FocAudioSampleTable {
    audio: FocAudio,
    #[cfg(target_arch = "arm")]
    flags: &'static crate::runtime::CallbackFlags,
    _samples: &'static [f32],
}

impl FocAudio {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Trigger a short audio beep.
    pub fn beep(
        &self,
        frequency: Frequency,
        duration: VescSeconds,
        voltage: Voltage,
    ) -> Result<(), FocAudioError> {
        let frequency = positive(frequency.as_hertz())?;
        let duration = positive(duration.as_seconds())?;
        let voltage = nonnegative(voltage.as_volts())?;
        // SAFETY: `frequency`, `duration`, and `voltage` are validated finite scalars.
        command_result(unsafe { crate::ffi::foc_beep(frequency, duration, voltage) })
    }

    /// Play a continuous tone on one of the firmware's audio channels.
    pub fn play_tone(
        &self,
        channel: AudioChannel,
        frequency: Frequency,
        voltage: Voltage,
    ) -> Result<(), FocAudioError> {
        let frequency = positive(frequency.as_hertz())?;
        let voltage = nonnegative(voltage.as_volts())?;
        // SAFETY: `channel`, `frequency`, and `voltage` are validated scalars.
        command_result(unsafe {
            crate::ffi::foc_play_tone(c_int::from(channel.as_u8()), frequency, voltage)
        })
    }

    /// Silence an active continuous FOC tone on the primary audio channel.
    ///
    /// VESC 6.05+ silences continuous tones by commanding zero voltage on
    /// channel 0 with a nominal positive frequency.
    pub fn stop_tone(&self) -> Result<(), FocAudioError> {
        self.play_tone(
            AudioChannel::FIRST,
            Frequency::from_hertz(1.0),
            Voltage::ZERO,
        )
    }

    /// Stop active FOC audio output with an explicit reset policy.
    pub fn stop(&self, mode: FocAudioStopMode) -> Result<(), FocAudioError> {
        // SAFETY: `foc_stop_audio` takes a boolean scalar with no pointer preconditions.
        unsafe { crate::ffi::foc_stop_audio(mode.resets()) }.ok_or(FocAudioError::Unavailable)
    }

    /// Play static signed 8-bit samples at a checked sample rate.
    ///
    /// Firmware plays the supplied buffer asynchronously after this call
    /// returns, so the backing slice must stay valid for `'static`.
    pub fn play_samples(
        &self,
        samples: &'static [i8],
        sample_rate: SampleRate,
        voltage: Voltage,
    ) -> Result<(), FocAudioError> {
        let length = c_int_length(samples.len())?;
        if samples.is_empty() {
            return Err(FocAudioError::InvalidParameter);
        }
        let sample_rate = positive(sample_rate.as_hertz())?;
        let voltage = nonnegative(voltage.as_volts())?;
        // SAFETY: `samples` is a non-empty `'static` slice of `length` `i8`
        // values that stays valid while firmware plays it asynchronously.
        command_result(unsafe {
            crate::ffi::foc_play_audio_samples(samples.as_ptr(), length, sample_rate, voltage)
        })
    }

    /// Install a static sample table and stop it when the returned lease is dropped.
    ///
    /// Requiring `'static` prevents dangling firmware pointers if the lease is
    /// forgotten or if stopping audio fails during drop.
    pub fn set_sample_table(
        &self,
        channel: AudioChannel,
        samples: &'static [f32],
    ) -> Result<FocAudioSampleTable, FocAudioError> {
        let length = c_int_length(samples.len())?;
        if samples.is_empty() || samples.iter().any(|sample| !sample.is_finite()) {
            return Err(FocAudioError::InvalidParameter);
        }
        // SAFETY: `foc_stop_audio_available` probes function-table slot presence with no pointers.
        if !unsafe { crate::ffi::foc_stop_audio_available() } {
            return Err(FocAudioError::Unavailable);
        }
        #[cfg(target_arch = "arm")]
        let flags = crate::runtime::current_callback_flags().ok_or(FocAudioError::Unavailable)?;
        #[cfg(target_arch = "arm")]
        let lease = &flags.audio_sample_table_lease;
        #[cfg(not(target_arch = "arm"))]
        let lease = &AUDIO_SAMPLE_TABLE_LEASE;
        if lease
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            return Err(FocAudioError::Busy);
        }
        // SAFETY: `samples` is a non-empty `'static` slice of `length` finite
        // `f32` values, and `AUDIO_SAMPLE_TABLE_LEASE` serializes table ownership.
        match unsafe {
            crate::ffi::foc_set_audio_sample_table(
                c_int::from(channel.as_u8()),
                samples.as_ptr(),
                length,
            )
        } {
            None => {
                release_sample_table(lease);
                Err(FocAudioError::Unavailable)
            }
            Some(false) => {
                release_sample_table(lease);
                Err(FocAudioError::Rejected)
            }
            Some(true) => Ok(FocAudioSampleTable {
                audio: *self,
                #[cfg(target_arch = "arm")]
                flags,
                _samples: samples,
            }),
        }
    }

    /// Return the firmware-owned table pointer for inspection.
    ///
    /// # Safety
    ///
    /// The returned pointer has no length metadata and is only valid for as
    /// long as the firmware retains the corresponding table. The caller must
    /// not dereference it after its lease is dropped or turn it into a slice
    /// without separately knowing the table length.
    #[must_use]
    pub unsafe fn sample_table_ptr(&self, channel: AudioChannel) -> Option<NonNull<f32>> {
        // SAFETY: `channel` is a validated audio channel index; the caller is
        // responsible for not dereferencing the returned pointer after its lease ends.
        unsafe { crate::ffi::foc_get_audio_sample_table(c_int::from(channel.as_u8())) }
            .and_then(|pointer| NonNull::new(pointer.cast_mut()))
    }
}

impl Drop for FocAudioSampleTable {
    fn drop(&mut self) {
        // Keep the lease bit set if firmware cannot stop and clear the active table.
        if self.audio.stop(FocAudioStopMode::Reset).is_ok() {
            #[cfg(target_arch = "arm")]
            release_sample_table(&self.flags.audio_sample_table_lease);
            #[cfg(not(target_arch = "arm"))]
            release_sample_table(&AUDIO_SAMPLE_TABLE_LEASE);
        }
    }
}

#[cfg(all(feature = "test-support", not(test)))]
pub(crate) fn reset_sample_table_lease() {
    #[cfg(not(target_arch = "arm"))]
    AUDIO_SAMPLE_TABLE_LEASE.store(false, Ordering::Release);
}

impl crate::Firmware {
    /// Return the optional FOC audio capability handle.
    #[must_use]
    pub fn audio(&self) -> FocAudio {
        FocAudio::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional FOC audio capability handle.
    #[must_use]
    pub fn audio(&self) -> FocAudio {
        FocAudio::new()
    }
}

fn positive(value: f32) -> Result<f32, FocAudioError> {
    (value.is_finite() && value > 0.0)
        .then_some(value)
        .ok_or(FocAudioError::InvalidParameter)
}

fn nonnegative(value: f32) -> Result<f32, FocAudioError> {
    (value.is_finite() && value >= 0.0)
        .then_some(value)
        .ok_or(FocAudioError::InvalidParameter)
}

fn c_int_length(length: usize) -> Result<c_int, FocAudioError> {
    c_int::try_from(length).map_err(|_| FocAudioError::BufferTooLong)
}

fn release_sample_table(lease: &AtomicBool) {
    lease.store(false, Ordering::Release);
}

fn command_result(result: Option<bool>) -> Result<(), FocAudioError> {
    match result {
        None => Err(FocAudioError::Unavailable),
        Some(true) => Ok(()),
        Some(false) => Err(FocAudioError::Rejected),
    }
}
