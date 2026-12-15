//! Target-side SDK for Rust VESC packages.
//!
//! Link this crate into native VESC package code. It wraps `vescpkg-rs-sys` with
//! lifecycle, `LispBM` extension, app-data, GPIO, and typed firmware helpers.
//!
//! Device builds stay `no_std`; package crates must opt into the `alloc`
//! feature before installing the VESC-backed global allocator.

#![doc = include_str!("compile_fail_contracts.md")]
#![no_std]
#![forbid(unused_extern_crates)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::missing_safety_doc, clippy::undocumented_unsafe_blocks)]
#![cfg_attr(
    not(test),
    deny(
        clippy::panic,
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::indexing_slicing
    )
)]
#![cfg_attr(
    test,
    allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::float_cmp,
        reason = "characterization tests intentionally compare exact firmware values and cast fixed-size fixtures"
    )
)]
#![cfg_attr(
    all(not(test), not(feature = "test-support"), not(target_arch = "arm")),
    allow(
        dead_code,
        clippy::unused_self,
        reason = "host builds type-check the firmware SDK without executing its ARM-only lifecycle"
    )
)]

#[cfg(all(target_arch = "arm", feature = "panic-halt"))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    loop {
        core::hint::spin_loop();
    }
}

#[cfg(all(target_arch = "arm", feature = "panic-halt", feature = "panic-never"))]
compile_error!("features `panic-halt` and `panic-never` cannot be enabled together on ARM");

#[cfg(all(target_arch = "arm", feature = "panic-never"))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    unsafe extern "C" {
        fn __vescpkg_panic_is_forbidden() -> !;
    }
    // SAFETY: never called at runtime; this undefined symbol makes the ARM
    // linker fail if any panic branch survives optimization.
    unsafe { __vescpkg_panic_is_forbidden() }
}

#[cfg(all(target_arch = "arm", feature = "global-allocator"))]
#[global_allocator]
static VESC_GLOBAL_ALLOCATOR: VescAllocator = VescAllocator;

#[cfg(any(
    feature = "alloc",
    test,
    all(not(target_arch = "arm"), feature = "test-support")
))]
extern crate alloc as rust_alloc;
#[cfg(test)]
extern crate std;

#[cfg(test)]
macro_rules! assert_f32_eq {
    ($left:expr, $right:expr $(,)?) => {{
        let left: f32 = $left;
        let right: f32 = $right;
        assert_eq!(left.to_bits(), right.to_bits());
    }};
}

macro_rules! impl_error {
    ($error:ident { $($variant:ident => $message:literal),+ $(,)? }) => {
        impl core::fmt::Display for $error {
            fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                formatter.write_str(match self {
                    $(Self::$variant => $message),+
                })
            }
        }

        impl core::error::Error for $error {}
    };
}

#[cfg(any(test, feature = "test-support"))]
#[allow(
    clippy::cast_precision_loss,
    reason = "firmware tick durations are represented as f32 seconds"
)]
fn tick_count_as_seconds(ticks: u32, ticks_per_second: f32) -> f32 {
    ticks as f32 / ticks_per_second
}

/// Firmware allocation helpers backed by the VESC native package allocator.
mod alloc;

#[cfg(all(target_arch = "arm", not(test)))]
mod mem;

mod advanced_foc;
#[cfg(feature = "math")]
mod ahrs;
mod audio;
mod bindings;
mod bms;
mod capabilities;
mod clock;
mod data_recorder;
mod declaration_macros;
mod eeprom;
mod encoder;
pub mod express;
mod extension;
mod fault_history;
mod firmware;
mod firmware_str;
mod gnss;
mod lifecycle_core;
mod logging;
/// Float math entrypoints backed by Rust `libm` on package and host builds.
#[cfg(feature = "math")]
mod math;
mod numeric;
mod nvm;
mod packet;
mod plot;
mod pwm;
#[cfg(feature = "math")]
pub use math::{asin, atan, atan2, cos, exp, floor, fmod, pow, round, sin, sqrt, tan, tanh};
mod runtime;
mod sample_rate_tracker;
mod settings;
/// Explicitly unsafe STM32 pad/port access, separate from leased abstract GPIO.
pub mod stm32;
mod sync;
mod terminal;
#[cfg(all(feature = "test-support", not(test)))]
mod test_ffi;
mod timer;
mod uart;

pub use firmware_str::FirmwareStr;
pub use uart::UartDuplexMode;

#[cfg(any(test, feature = "test-support"))]
pub mod test_support;
#[cfg(all(feature = "test-support", not(test)))]
pub use test_support as testing;

/// Internal ABI seam. `vescpkg-rs-sys` selects the real or test implementation.
pub(crate) mod ffi {
    #[cfg(any(test, not(feature = "test-support")))]
    pub use vescpkg_rs_sys::raw::printf_data;
    #[cfg(all(not(test), target_arch = "arm"))]
    pub use vescpkg_rs_sys::raw::vesc_if_presence;
    pub use vescpkg_rs_sys::raw::{
        CustomConfigGet, CustomConfigSet, CustomConfigXml, EepromVar, ImuReadCallback,
    };
    #[cfg(any(test, not(feature = "test-support")))]
    pub use vescpkg_rs_sys::raw::{
        app_is_output_disabled, can_get_status_msg_2_id, can_get_status_msg_3_id,
        can_get_status_msg_4_id, can_get_status_msg_5_id, can_get_status_msg_6_id,
        can_get_status_msg_id, can_ping, can_set_current, can_set_current_brake,
        can_set_current_brake_rel, can_set_current_off_delay, can_set_current_rel,
        can_set_current_rel_off_delay, can_set_duty, can_set_eid_cb, can_set_pos, can_set_rpm,
        can_set_sid_cb, can_transmit_eid, can_transmit_sid, get_ppm, get_ppm_age, get_remote_state,
        store_backup_data, timeout_has_timeout, timeout_reset, timeout_secs_since_update,
    };
    #[cfg(all(not(test), not(feature = "test-support")))]
    pub use vescpkg_rs_sys::raw::{
        clear_pad, io_get_st_pin, io_read, io_read_analog, io_set_mode, io_write, set_pad,
        set_pad_mode,
    };
    #[allow(unused_imports)]
    pub use vescpkg_rs_sys::raw::{
        lbm_enc_sym_eerror, lbm_enc_sym_merror, lbm_enc_sym_nil, lbm_enc_sym_terror,
        lbm_enc_sym_true, malloc,
    };
    pub use vescpkg_rs_sys::{AppDataHandler, LibInfo, NativeImage};

    #[cfg(all(feature = "test-support", not(test)))]
    use crate::test_ffi as selected_ffi;
    #[cfg(all(feature = "test-support", not(test)))]
    pub use crate::test_ffi::{
        app_is_output_disabled, can_get_status_msg_2_id, can_get_status_msg_3_id,
        can_get_status_msg_4_id, can_get_status_msg_5_id, can_get_status_msg_6_id,
        can_get_status_msg_id, can_ping, can_set_current, can_set_current_brake,
        can_set_current_brake_rel, can_set_current_off_delay, can_set_current_rel,
        can_set_current_rel_off_delay, can_set_duty, can_set_eid_cb, can_set_pos, can_set_rpm,
        can_set_sid_cb, can_transmit_eid, can_transmit_sid, clear_pad, get_ppm, get_ppm_age,
        get_remote_state, io_get_st_pin, io_read, io_read_analog, io_set_mode, io_write,
        printf_data, set_pad, set_pad_mode, store_backup_data, timeout_has_timeout, timeout_reset,
        timeout_secs_since_update,
    };
    #[allow(unused_imports)]
    pub use selected_ffi::{
        ahrs_get_pitch, ahrs_get_roll, ahrs_get_yaw, ahrs_init_attitude_info,
        ahrs_update_initial_orientation, ahrs_update_madgwick_imu, ahrs_update_mahony_imu,
        commands_process_packet, commands_unregister_reply_func, conf_custom_add_config,
        conf_custom_clear_configs, encoder_set_custom_callbacks, f_b, f_cons, f_float, f_i, f_i32,
        f_i64, f_lbm_array, f_sym, f_u32, f_u64, foc_beep, foc_get_audio_sample_table, foc_get_id,
        foc_get_iq, foc_get_vd, foc_get_vq, foc_play_audio_samples, foc_play_tone,
        foc_set_audio_sample_table, foc_set_fw_override, foc_set_openloop_current,
        foc_set_openloop_duty, foc_set_openloop_duty_phase, foc_set_openloop_phase, foc_stop_audio,
        foc_stop_audio_available, free, get_arg, get_cfg_float, get_cfg_int, imu_derotate,
        imu_get_accel, imu_get_accel_derotated, imu_get_calibration, imu_get_gyro,
        imu_get_gyro_derotated, imu_get_mag, imu_get_pitch, imu_get_quaternions, imu_get_roll,
        imu_get_rpy, imu_get_yaw, imu_set_read_callback, imu_set_yaw, imu_startup_done,
        lbm_add_extension, lbm_block_ctx_from_extension, lbm_car, lbm_cdr, lbm_cons,
        lbm_continue_eval, lbm_create_byte_array, lbm_dec_as_float, lbm_dec_as_i32, lbm_dec_as_u32,
        lbm_dec_char, lbm_dec_str, lbm_dec_sym, lbm_enc_char, lbm_enc_float, lbm_enc_i,
        lbm_enc_sym, lbm_enc_u32, lbm_eval_is_paused, lbm_finish_flatten, lbm_get_current_cid,
        lbm_get_symbol_by_name, lbm_is_byte_array, lbm_is_char, lbm_is_cons, lbm_is_number,
        lbm_is_symbol, lbm_list_destructive_reverse, lbm_pause_eval_with_gc, lbm_send_message,
        lbm_set_error_reason, lbm_start_flatten, lbm_unblock_ctx, lbm_unblock_ctx_unboxed,
        mc_dccal_done, mc_fault_to_string, mc_get_amp_hours, mc_get_amp_hours_charged,
        mc_get_battery_level, mc_get_distance, mc_get_distance_abs, mc_get_duty_cycle_now,
        mc_get_fault, mc_get_input_voltage_filtered, mc_get_motor_thread, mc_get_odometer,
        mc_get_pid_pos_now, mc_get_pid_pos_set, mc_get_rpm, mc_get_sampling_frequency_now,
        mc_get_speed, mc_get_tachometer_abs_value, mc_get_tachometer_value, mc_get_tot_current,
        mc_get_tot_current_directional, mc_get_tot_current_directional_filtered,
        mc_get_tot_current_filtered, mc_get_tot_current_in, mc_get_tot_current_in_filtered,
        mc_get_watt_hours, mc_get_watt_hours_charged, mc_gnss, mc_motor_now, mc_release_motor,
        mc_select_motor_thread, mc_set_brake_current, mc_set_brake_current_rel, mc_set_current,
        mc_set_current_off_delay, mc_set_current_rel, mc_set_duty, mc_set_duty_noramp,
        mc_set_handbrake, mc_set_handbrake_rel, mc_set_odometer, mc_set_pid_pos, mc_set_pid_speed,
        mc_set_pwm_callback, mc_set_tachometer_value, mc_stat_count_time, mc_stat_current_avg,
        mc_stat_current_max, mc_stat_power_avg, mc_stat_power_max, mc_stat_reset,
        mc_stat_speed_avg, mc_stat_speed_max, mc_stat_temp_mosfet_avg, mc_stat_temp_mosfet_max,
        mc_stat_temp_motor_avg, mc_stat_temp_motor_max, mc_temp_fet_filtered,
        mc_temp_motor_filtered, mc_update_pid_pos_offset, mc_wait_for_motor_release, mutex_create,
        mutex_lock, mutex_unlock, packet_init, packet_process_byte, packet_reset,
        packet_send_packet, plot_add_graph, plot_init, plot_send_points, plot_set_graph,
        read_eeprom_var, read_nvm, request_terminate, sem_create, sem_reset, sem_signal, sem_wait,
        sem_wait_to, send_app_data, set_app_data_handler, set_cfg_float, set_cfg_int,
        should_terminate, shutdown_disable, sleep_us, spawn, store_cfg, store_eeprom_var,
        system_time, system_time_ticks, terminal_register_command_callback,
        terminal_unregister_callback, thread_set_priority, timer_seconds_elapsed_since,
        timer_time_now, ts_to_age_s, uart_read, uart_read_available, uart_start, uart_write,
        uart_write_available, wipe_nvm, write_nvm,
    };
    #[cfg(test)]
    pub use selected_ffi::{clear_pad, io_get_st_pin, set_pad, set_pad_mode};
    #[cfg(any(test, not(feature = "test-support")))]
    use vescpkg_rs_sys::raw as selected_ffi;
}

#[cfg(feature = "in-place-init")]
pub use pin_init;
#[cfg(feature = "macros")]
pub use vescpkg_derive::{VescConfig, VescMessage};

/// Hidden runtime helpers called by `#[derive(VescMessage)]` and `#[derive(VescConfig)]`.
#[cfg(feature = "macros")]
#[doc(hidden)]
pub mod __wire_support {
    pub use vesc_protocol::buffer::{float32_auto_bits, saturating_round_f32_to_i16};

    /// Decode a four-byte VESC float32-auto representation.
    #[inline]
    #[must_use]
    pub fn decode_float32_auto(bytes: [u8; 4]) -> f32 {
        vesc_protocol::buffer::read_float32_auto(&bytes, &mut 0).unwrap_or(0.0)
    }

    /// Project an `Option<T>` or `Result<T, E>` decode output into `Option<T>`.
    pub trait IntoOption<T> {
        /// Convert this fallible decode result into `Option<T>`.
        fn into_option(self) -> Option<T>;
    }

    impl<T> IntoOption<T> for Option<T> {
        #[inline]
        fn into_option(self) -> Option<T> {
            self
        }
    }

    impl<T, E> IntoOption<T> for Result<T, E> {
        #[inline]
        fn into_option(self) -> Option<T> {
            self.ok()
        }
    }

    /// Normalize a fallible decode output into `Option<T>`.
    #[inline]
    pub fn into_option<T, R: IntoOption<T>>(value: R) -> Option<T> {
        value.into_option()
    }

    /// Convert `f32` to a saturating, nearest-integer `u16` (ties away from zero).
    #[must_use]
    #[inline]
    #[allow(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        clippy::cast_sign_loss
    )]
    pub fn saturating_round_f32_to_u16(value: f32) -> u16 {
        if value.is_nan() || value <= 0.0_f32 {
            return 0;
        }
        if value >= 65_535.5_f32 {
            return u16::MAX;
        }
        let truncated = value as u32;
        let rounded = if value - (truncated as f32) >= 0.5_f32 {
            truncated.saturating_add(1)
        } else {
            truncated
        };
        rounded.min(u32::from(u16::MAX)) as u16
    }

    /// Convert `f32` to a saturating, nearest-integer `u8` (ties away from zero).
    #[must_use]
    #[inline]
    #[allow(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        clippy::cast_sign_loss
    )]
    pub fn saturating_round_f32_to_u8(value: f32) -> u8 {
        if value.is_nan() || value <= 0.0_f32 {
            return 0;
        }
        if value >= 255.5_f32 {
            return u8::MAX;
        }
        let truncated = value as u32;
        let rounded = if value - (truncated as f32) >= 0.5_f32 {
            truncated.saturating_add(1)
        } else {
            truncated
        };
        rounded.min(u32::from(u8::MAX)) as u8
    }

    /// Convert `f32` to a saturating, nearest-integer `i8` (ties away from zero).
    #[must_use]
    #[inline]
    #[allow(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss
    )]
    pub fn saturating_round_f32_to_i8(value: f32) -> i8 {
        if value.is_nan() {
            return 0;
        }
        if value >= 127.5_f32 {
            return i8::MAX;
        }
        if value <= -127.5_f32 {
            return i8::MIN;
        }
        let truncated = value as i32;
        let frac = value - (truncated as f32);
        let rounded = if frac >= 0.5_f32 {
            truncated.saturating_add(1)
        } else if frac <= -0.5_f32 {
            truncated.saturating_sub(1)
        } else {
            truncated
        };
        rounded as i8
    }

    /// Convert `f32` to a saturating, nearest-integer `i32` (ties away from zero).
    #[must_use]
    #[inline]
    #[allow(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss
    )]
    pub fn saturating_round_f32_to_i32(value: f32) -> i32 {
        if value.is_nan() {
            return 0;
        }
        if value.abs() < 8_388_608.0_f32 {
            let truncated = value as i32;
            let frac = value - (truncated as f32);
            if frac >= 0.5_f32 {
                truncated.saturating_add(1)
            } else if frac <= -0.5_f32 {
                truncated.saturating_sub(1)
            } else {
                truncated
            }
        } else {
            value as i32
        }
    }

    /// Convert `f32` to a saturating, nearest-integer `u32` (ties away from zero).
    #[must_use]
    #[inline]
    #[allow(
        clippy::as_conversions,
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        clippy::cast_sign_loss
    )]
    pub fn saturating_round_f32_to_u32(value: f32) -> u32 {
        if value.is_nan() || value <= 0.0_f32 {
            return 0;
        }
        if value < 8_388_608.0_f32 {
            let truncated = value as u32;
            if value - (truncated as f32) >= 0.5_f32 {
                truncated.saturating_add(1)
            } else {
                truncated
            }
        } else {
            value as u32
        }
    }

    /// Convert `i32` to `f32` for scaled 32-bit VESC wire decoding.
    #[must_use]
    #[inline]
    #[allow(clippy::as_conversions, clippy::cast_precision_loss)]
    pub const fn i32_to_f32(value: i32) -> f32 {
        value as f32
    }

    /// Convert `u32` to `f32` for scaled 32-bit VESC wire decoding.
    #[must_use]
    #[inline]
    #[allow(clippy::as_conversions, clippy::cast_precision_loss)]
    pub const fn u32_to_f32(value: u32) -> f32 {
        value as f32
    }

    /// Read a fixed-size byte array at `offset` from a custom-config image.
    #[must_use]
    #[inline]
    pub fn read_config_bytes<const LEN: usize, const N: usize>(
        image: &crate::CustomConfigImage<LEN>,
        offset: usize,
    ) -> Option<[u8; N]> {
        let end = offset.checked_add(N)?;
        let slice = image.as_bytes().get(offset..end)?;
        <[u8; N]>::try_from(slice).ok()
    }

    /// Write a big-endian `u32` into a `CustomConfigEditor` at `offset`.
    #[must_use]
    #[inline]
    pub fn write_config_be_u32<const LEN: usize>(
        editor: &mut crate::CustomConfigEditor<'_, LEN>,
        offset: usize,
        value: u32,
    ) -> bool {
        let [b0, b1, b2, b3] = value.to_be_bytes();
        let hi = crate::CustomConfigWireU16Field::__from_generated::<LEN>(offset);
        let Some(offset_lo) = offset.checked_add(2) else {
            return false;
        };
        let lo = crate::CustomConfigWireU16Field::__from_generated::<LEN>(offset_lo);
        editor.set(hi, u16::from_be_bytes([b0, b1])) && editor.set(lo, u16::from_be_bytes([b2, b3]))
    }

    /// Write a byte slice into a `CustomConfigEditor` starting at `offset`.
    #[must_use]
    #[inline]
    pub fn write_config_bytes<const LEN: usize>(
        editor: &mut crate::CustomConfigEditor<'_, LEN>,
        offset: usize,
        bytes: &[u8],
    ) -> bool {
        let Some(end) = offset.checked_add(bytes.len()) else {
            return false;
        };
        if end > LEN {
            return false;
        }
        let mut cursor = offset;
        for &byte in bytes {
            let field = crate::CustomConfigWireByteField::__from_generated::<LEN>(cursor);
            if !editor.set(field, crate::WireByte::new(byte)) {
                return false;
            }
            cursor = cursor.saturating_add(1);
        }
        true
    }
}

/// Capability-safe ABI inspection for loaders and host fixtures.
pub use capabilities::FirmwareCapabilities;
pub use clock::{FirmwareClock, TimerInstant};
pub use data_recorder::{
    DataRecorder, DataRecorderFlags, DataRecorderProtocol, DataRecorderReply, DecimatedRecordRing,
    FirmwareDataRecorderBuffer, FirmwareDataRecorderDescriptor,
    FirmwareDataRecorderDescriptorError, FirmwareDataRecorderVersion, FixedRecordRing,
    FixedRecordStorage, RecordingWindow, RecordingWindowError, RingCursor,
};
pub use settings::{
    FirmwareFloatSetting, FirmwareIntSetting, FirmwareSettings, SettingsError, SettingsMut,
};
pub use vesc_protocol::app_data as protocol_app_data;
pub use vesc_protocol::buffer as protocol_buffer;
pub use vesc_protocol::{UnknownWireId, wire_enum};
pub use vescpkg_rs_sys::{AbiError, Stm32AbiRevision, VescIfPresence};
use vescpkg_rs_units as units;
pub use vescpkg_rs_units::{
    Acceleration, AccelerationG, Angle, AngularVelocity, BoundedUnitError, Charge, Current,
    DeciampCurrent, Distance, DistancePerEnergy, Energy, EnergyPerDistance, FluxLinkage, Frequency,
    Height, Inductance, Latitude, Longitude, MagneticFluxDensity, Percent, Power, PropulsionGain,
    PropulsionGainError, Ratio, Resistance, Rpm, RpmPerSecond, STANDARD_GRAVITY_MPS2,
    SYSTEM_TICK_RATE_HZ, SampleRate, SignedRatio, Speed, SystemTicks, TachometerSteps, Temperature,
    TimestampTicks, Torque, VescSeconds, Voltage,
};

#[cfg(feature = "alloc")]
pub use alloc::{FallibleArc, FallibleBox, VescAllocator};
pub use can_bus::{
    CanBus, CanError, CanHardwareType, CanReceiverCallback, CanReceiverGuard, CanReceiverHandler,
    CanReceiverId, CanRemoteMotor, CanStatus, CanStatus2, CanStatus3, CanStatus4, CanStatus5,
    CanStatus6, CanStatusStore,
};
pub use eeprom::{
    BeginRead, BeginWrite, BlockReason, CustomEeprom, DeferredPersistence,
    DeferredPersistenceStatus, Eeprom, EepromAddress, EepromError, EepromRange, EepromRangeError,
    EepromWord, EepromWordOffset, PersistedLoadOutcome, PersistedValue, ReadToken, StaleReadToken,
    StaleWriteToken, WriteOutcome, WriteToken,
};
pub use encoder::{Encoder, EncoderError, EncoderHandler, EncoderRegistration};
pub use extension::{ExtensionDescriptor, ExtensionName, ExtensionRegistration};
pub use extension::{
    FromLispArgs, FromLispValue, IntoLispValue, LbmExtension, LispArgs, LispContextId, LispCtx,
    LispFlatValue, LispFlatValueBuilder, LispFlatValueError, LispIntegerError, LispList,
    LispListError, LispMessageError, LispProcess, LispSymbol, LispValue, StatefulLbmExtension,
};
pub use fault_history::{FIRMWARE_FAULT_ALERT_ID, FirmwareFaultHistory, FirmwareFaultRecord};
#[allow(deprecated)]
pub use input::{ControllerInput, RemoteInput};
pub use inputs::{
    FirmwareInputs, InputError, InputsEffects, PpmSnapshot, RemoteInputSnapshot, ShutdownInhibit,
    TimeoutSnapshot,
};
pub use logging::{FirmwareLog, LogError};
#[cfg(feature = "math")]
pub use numeric::BiquadLowPass;
#[cfg(feature = "math")]
pub use numeric::MotorKinematicsConfig;
pub use numeric::{
    FilteredSlew, FilteredSlewConfig, FilteredSlewMultiplier, FixedRingIndex, MotorKinematics,
    SmoothSetpoint, SmoothSetpointConfig, SmoothSetpointDirection, SmoothSetpointMultiplier,
    SmoothedAngleSlew, WrappedAngleMotion, angle_step, ema_alpha, ema_alpha_elapsed, slew_toward,
};

// Exported macros need public implementation hooks after downstream expansion.
// Keep those hooks in one hidden namespace instead of the package-author root.
// The functions retain their existing definitions and generated symbols.
// Only macro expansion should name this module.
#[doc(hidden)]
pub mod __macro_support;

#[cfg(feature = "math")]
pub use ahrs::{
    Ahrs, AhrsParameterError, AttitudeEstimate, AttitudeStep, AxisMahony, CentripetalAttitude,
    Madgwick,
};
pub use audio::{FocAudio, FocAudioError, FocAudioSampleTable, FocAudioStopMode};
pub use bms::{
    BmsFaults, BmsMonitor, BmsMonitoring, BmsPolicy, BmsPolicyError, BmsSample, BmsStartupGrace,
    BmsTemperature, BmsTemperaturePolicy, BmsThresholds, BmsThresholdsError,
};
pub use firmware::{
    AppDataHandler, AppDataPacket, AppDataReply, AppDataReplyError, AppDataReplyOutcome,
    ConfigBytes, ConfigXml, FirmwareEffects, MAX_APP_DATA_PAYLOAD_LEN, PacketWriter,
    StatefulCallbackContext, StatefulCustomConfigCallback,
};
pub(crate) use firmware::{firmware_array, loader_info_mut};
pub use gnss::{Gnss, GnssError, GnssSnapshot};
pub use haptic::{
    HapticBeatDuration, HapticPlayback, HapticPulsePattern, HapticPulsePlayer, HapticStrengthCurve,
    HapticStrengthCurveError, haptic_strength_scale,
};
pub use imu::{
    FirmwareAhrs, FirmwareAhrsError, FirmwareAhrsParameters, FirmwareAhrsSnapshot, FirmwareImu,
    Imu, ImuCalibration, ImuCalibrationError, ImuReadCallback, ImuReadCallbackError,
    ImuReadCallbackLease, ImuReadHandler, ImuReadiness, ReadyFirmwareImu,
    register_imu_read_callback,
};
pub use init::{PackageStart, PackageStartError, ServiceStatus, StatefulPackageStart, VescPackage};
pub use motor::{
    DirectionalCurrentLimits, FirmwareMotorOutput, FirmwareMotorTelemetry, MotorCommandError,
    MotorCommandSession, MotorOutput, MotorReleaseOutcome, MotorSessionError, MotorTelemetry,
    current_limit_saturation,
};
pub use nvm::{Nvm, NvmCapacity, NvmEffects, NvmError, NvmOffset};
#[cfg(feature = "alloc")]
pub use packet::OwnedPacketRegistration;
pub use packet::{PacketCodec, PacketError, PacketHandler, PacketRegistration};
pub use plot::{FinitePlotPoint, GraphHandle, InitializedPlot, Plot, PlotError, SelectedGraph};
pub use runtime::{
    MAX_RETAINED_TOMBSTONE_GENERATIONS, PackageRuntimeState, PackageStateAccess, PackageStateStore,
    PackageStopDisposition,
};
pub use sample_rate_tracker::{
    SampleRateTracker, SampleRateTrackingPolicy, SampleRateTrackingPolicyError,
};
pub use sample_time::{SampleFreshness, SampleTime, SampleUpdate, TimedSnapshot};
pub use sync::{FirmwareMutex, FirmwareSemaphore, SemaphoreWaitOutcome};
pub use terminal::{
    StatefulTerminalHandler, StatefulTerminalRegistration, Terminal, TerminalArgs, TerminalError,
    TerminalHandler, TerminalRegistration,
};
pub use thread::{
    Firmware, FirmwareThread, FirmwareThreadControl, FirmwareThreads, SpawnThreadSpec,
    StatefulThread, StatelessFirmwareThread, StatelessThread, StatelessThreadContext,
    ThreadContext, ThreadError, ThreadName, ThreadSpec, ThreadSpecGroup, ThreadWorkingAreaSize,
    ThreadWorkingAreaSizeError, TypedThreadSpec, Worker, WorkerThread,
};
pub use timer::{
    FixedRateLoopTiming, WrappingTimer, expire_timer_whole_seconds, timer_older,
    timer_older_whole_seconds,
};
pub use uart::{Uart, UartError, UartSession};

/// CAN transport and status snapshot helpers for package code.
mod can_bus;
/// Command packet processing and scoped reply callbacks.
mod commands;
/// GPIO bindings and convenience wrappers for package code.
mod gpio;
/// Allocation-free haptic pulse sequencing and strength scaling.
mod haptic;
/// IMU bindings and convenience wrappers for package code.
mod imu;
/// Device package entrypoint and loader-hook helpers.
mod init;
/// Compatibility controller-input view used by older package ports.
mod input;
/// Typed controller input and output-safety helpers for package code.
mod inputs;
/// Motor telemetry bindings and convenience wrappers for package code.
mod motor;
/// Allocation-free sample timing and provenance wrappers for telemetry snapshots.
mod sample_time;
/// Firmware thread bindings and convenience wrappers for package code.
mod thread;

pub use advanced_foc::{AdvancedFoc, AdvancedFocError};
pub use commands::{CommandError, CommandReplyHandler, CommandReplyLease, Commands};
pub use gpio::{
    AnalogGpioLease, AnalogPin, DigitalGpioLease, DigitalOutputLevel, DigitalPin, Gpio, GpioError,
    GpioMode, Input, Output, Unconfigured,
};
pub use pwm::{
    PwmCallback, PwmCallbackError, PwmCallbackHandler, PwmCallbackLease, TypedPwmCallbackLease,
};
/// VESC-domain semantic types re-exported at the crate root.
pub use types::*;

/// Curated imports for native VESC package code.
pub mod prelude {
    pub use crate::haptic::haptic_strength_scale;
    pub use crate::types::*;
    pub use crate::units::{
        Acceleration, AccelerationG, Angle, AngularVelocity, Current, Distance, FluxLinkage,
        Frequency, Percent, PropulsionGain, Ratio, Resistance, Rpm, STANDARD_GRAVITY_MPS2,
        SYSTEM_TICK_RATE_HZ, SampleRate, SignedRatio, Speed, SystemTicks, Temperature,
        TimestampTicks, Torque, VescSeconds, Voltage,
    };
    #[cfg(feature = "math")]
    pub use crate::{Ahrs, AxisMahony, BiquadLowPass, CentripetalAttitude};
    pub use crate::{
        AppDataHandler, AppDataPacket, AppDataReply, BeginRead, BeginWrite, BlockReason, BmsFaults,
        BmsMonitor, BmsMonitoring, BmsPolicy, BmsPolicyError, BmsSample, BmsStartupGrace,
        BmsTemperature, BmsTemperaturePolicy, BmsThresholds, BmsThresholdsError, CustomEeprom,
        DataRecorder, DeferredPersistence, DeferredPersistenceStatus, Eeprom, EepromAddress,
        EepromError, EepromRange, EepromRangeError, EepromWord, EepromWordOffset,
        ExtensionDescriptor, ExtensionName, ExtensionRegistration, FinitePlotPoint, Firmware,
        FirmwareClock, FirmwareEffects, FirmwareImu, FirmwareMutex, FirmwareSemaphore,
        FirmwareThread, FirmwareThreadControl, FirmwareThreads, FromLispArgs, FromLispValue,
        GraphHandle, HapticBeatDuration, HapticPlayback, HapticPulsePattern, HapticPulsePlayer,
        HapticStrengthCurve, HapticStrengthCurveError, Imu, InitializedPlot, InputsEffects,
        IntoLispValue, LbmExtension, LispArgs, LispCtx, LispValue, MotorCommandError,
        MotorCommandSession, MotorOutput, MotorReleaseOutcome, MotorSessionError, MotorTelemetry,
        NvmEffects, PackageStart, PackageStartError, PackageStopDisposition, PacketWriter,
        PersistedLoadOutcome, PersistedValue, Plot, PlotError, ReadToken, RecordingWindow,
        RecordingWindowError, SampleFreshness, SampleRateTracker, SampleRateTrackingPolicy,
        SampleRateTrackingPolicyError, SampleTime, SampleUpdate, SelectedGraph,
        SemaphoreWaitOutcome, ServiceStatus, SettingsMut, SpawnThreadSpec, StaleReadToken,
        StaleWriteToken, StatefulCallbackContext, StatefulCustomConfigCallback,
        StatefulLbmExtension, StatefulPackageStart, StatefulTerminalHandler,
        StatefulTerminalRegistration, StatefulThread, StatelessFirmwareThread, StatelessThread,
        StatelessThreadContext, ThreadContext, ThreadName, ThreadSpec, ThreadWorkingAreaSize,
        TimedSnapshot, TypedThreadSpec, VescPackage, Worker, WorkerThread, WriteOutcome,
        WriteToken,
    };
    #[cfg(feature = "alloc")]
    pub use crate::{FallibleArc, FallibleBox, VescAllocator};
    #[cfg(feature = "macros")]
    pub use crate::{VescConfig, VescMessage};
}

/// VESC-domain semantic wrappers over generic embedded units.
mod types;
pub(crate) use types::loader::{LoaderInfo, PackageProgramAddress};

/// Define package data retained in a named firmware image section.
#[macro_export]
macro_rules! firmware_section_static {
    ($section:literal, $visibility:vis static $name:ident: $type:ty = $value:expr) => {
        #[cfg_attr(
            all(not(test), target_arch = "arm"),
            unsafe(link_section = $section)
        )]
        #[used]
        $visibility static $name: $type = $value;
    };
}

#[cfg(test)]
mod tests {
    use crate::types::{
        AdcDecodedLevel, AdcVoltage, AudioChannel, AveragePower, BatteryCellCount, BatteryCurrent,
        BatteryVoltage, BaudRate, BrakeCurrentRelative, BrakeLeverLevel, BrakeSwitch,
        CanControllerId, CanPayloadLen, CurrentRelative, DVoltage, DirectionalMotorCurrent,
        DutyCycle, ElectricalSpeed, GearRatio, GnssHdop, HandbrakeRelative, ImuAcceleration,
        ImuAngularRate, ImuAttitude, ImuOrientation, ImuQuaternion, ImuQuaternionW, ImuQuaternionX,
        ImuQuaternionY, ImuQuaternionZ, JoystickX, JoystickY, MechanicalSpeed, MotorCurrent,
        MotorPoleCount, OpenLoopPhase, PacketLength, PeakPower, PidPosition, PpmAge, PpmInput, Pwm,
        QVoltage, RemoteAge, ThreadPriority, TotalMotorCurrent, TripDistance, VehicleSpeed,
        WattHoursDischarged,
    };
    use vesc_protocol::app_data::parse_app_data_header;
    use vesc_protocol::buffer::{BeReader, BeWriter};
    use vescpkg_rs_units::{
        AccelerationG, Angle, AngularVelocity, Current, Distance, Energy, FluxLinkage, Frequency,
        Inductance, Latitude, Longitude, Power, Ratio, Resistance, Rpm, SampleRate, SignedRatio,
        Speed, SystemTicks, TimestampTicks, VescSeconds, Voltage,
    };

    use crate::types::{
        ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRatePitch,
        ImuAngularRateRoll, ImuAngularRateYaw,
    };

    #[test]
    fn device_side_can_use_the_shared_protocol_crate() {
        let mut wire = [0_u8; 6];
        let mut writer = BeWriter::new(&mut wire);
        writer.write_u8(101).expect("package id");
        writer.write_u8(7).expect("command id");
        writer.write_u32(0x1234_5678).expect("payload");

        let payload = parse_app_data_header(&wire, 101, 7).expect("app-data header");
        let mut reader = BeReader::new(payload);
        assert_eq!(reader.read_u32(), Ok(0x1234_5678));
        assert!(reader.is_empty());
    }

    #[test]
    fn package_author_prelude_exports_runtime_surface() {
        use crate::prelude::*;
        use crate::{
            BrakeSwitch, ConfigBytes, ConfigXml, CustomConfigScaledField, CustomEeprom,
            DataRecorder, DirectionalCurrentLimits, EepromWord, EepromWordOffset,
            FirmwareFaultHistory, FirmwareInputs, FirmwareLog, FirmwareMotorOutput,
            FirmwareMotorTelemetry, FixedRateLoopTiming, FocAudio, FocAudioError,
            FocAudioSampleTable, GpioError, GpioMode, InputError, LispContextId, LispFlatValue,
            LispMessageError, LispProcess, LispSymbol, MotorCommandError, MotorCurrentLimit,
            PackageRuntimeState, PackageStateStore, PacketHandler, PacketRegistration, PpmSnapshot,
            RemoteInputSnapshot, SampleRateTracker, ShutdownInhibit, TimeoutSnapshot,
            UartDuplexMode, WrappingTimer,
        };

        struct DummyState;
        static DUMMY_STATE: PackageStateStore<DummyState> = PackageStateStore::new();
        impl PackageRuntimeState for DummyState {
            fn runtime_store() -> &'static PackageStateStore<Self> {
                &DUMMY_STATE
            }
        }
        struct DummyPacketHandler;
        impl PacketHandler for DummyPacketHandler {
            fn send(_data: &[u8]) {}
            fn process(_data: &[u8]) {}
        }

        let switch = BrakeSwitch::Released;
        let _: Option<FirmwareInputs> = None;
        let _offset = EepromWordOffset::from_index(0);
        let _word = EepromWord::from_u32(1);
        let _eeprom = CustomEeprom::new();
        let _: Option<LispContextId> = None;
        let _: Option<LispFlatValue> = None;
        let _: Option<LispMessageError> = None;
        let _: Option<LispProcess> = None;
        let _: Option<LispSymbol> = None;
        let _: Option<FocAudio> = None;
        let _: Option<FocAudioError> = None;
        let _: Option<FocAudioSampleTable> = None;
        let _: Option<FirmwareLog<32>> = None;
        let _: Option<InputError> = None;
        let _: Option<PpmSnapshot> = None;
        let _: Option<RemoteInputSnapshot> = None;
        let _: Option<ShutdownInhibit> = None;
        let _: Option<TimeoutSnapshot> = None;
        let _: Option<crate::FirmwareStr<'_>> = None;
        let _: Option<UartDuplexMode> = None;
        let _: Option<crate::FirmwareCapabilities> = None;
        let _: Option<FirmwareEffects> = None;
        let _: Option<AppDataPacket<'_>> = None;
        let _: Option<AppDataReply<'_>> = None;
        let _: Option<fn(&mut StatefulCallbackContext<'_, DummyState>)> = None;
        let _: Option<PackageStart<'_>> = None;
        let _: Option<StatefulPackageStart<'_, DummyState>> = None;
        let _: Option<Eeprom<'_>> = None;
        let _: Option<SettingsMut<'_>> = None;
        let _: Option<NvmEffects<'_>> = None;
        let _: Option<InputsEffects<'_>> = None;
        let _: Option<FirmwareImu> = None;
        let _: Option<FirmwareMotorTelemetry> = None;
        let _: Option<FirmwareMotorOutput> = None;
        let _: Option<FirmwareThreadControl> = None;
        let _: Option<PackageStopDisposition> = None;
        let _: Option<WrappingTimer> = None;
        let _: Option<FixedRateLoopTiming> = None;
        let _: Option<GpioError> = None;
        let _: Option<GpioMode> = None;
        let _: Option<crate::PwmCallback> = None;
        let _: Option<fn(PacketRegistration<'_, DummyPacketHandler>)> = None;
        let _: Option<DirectionalCurrentLimits<MotorCurrentLimit>> = None;
        let _: Option<MotorCommandError> = None;
        let _: Option<FirmwareFaultHistory<8>> = None;
        let _: Option<crate::BmsMonitor> = None;
        let _: Option<DataRecorder<(), 8>> = None;
        let _: Option<SampleRateTracker> = None;
        let _: Option<CustomConfigScaledField<Angle>> = None;
        let _: Option<ConfigBytes<'_, 1>> = None;
        let _: Option<ConfigXml<'_>> = None;
        let _: Option<MotorCommandSession> = None;
        let _: Option<MotorSessionError> = None;
        let _: Option<MotorReleaseOutcome> = None;
        let _: Option<ServiceStatus<(), ()>> = None;

        assert_eq!(switch, BrakeSwitch::Released);
    }

    #[test]
    fn config_bytes_are_a_regular_borrowed_value() {
        use crate::{ConfigBytes, ConfigXml};

        let config: ConfigBytes<'_, 6> = ConfigBytes::new(b"config");
        let xml = ConfigXml::new(b"<config/>");

        assert_eq!(config.as_bytes(), b"config");
        assert_eq!(xml.as_bytes(), b"<config/>");
    }

    #[test]
    fn semantic_current_types_are_not_interchangeable() {
        let motor = MotorCurrent::new(Current::from_amps(10.0));
        let battery = BatteryCurrent::new(Current::from_amps(6.0));

        assert_eq!(motor.current().as_amps(), 10.0);
        assert_eq!(battery.current().as_amps(), 6.0);
    }

    #[test]
    fn semantic_current_types_support_same_domain_arithmetic() {
        let command = MotorCurrent::new(Current::from_amps(10.0))
            + MotorCurrent::new(Current::from_amps(2.0));
        let filtered = command * 0.25 - MotorCurrent::new(Current::from_amps(1.0));

        assert_eq!(command.current().as_amps(), 12.0);
        assert_eq!(filtered.current().as_amps(), 2.0);
        assert_eq!((-filtered).current().as_amps(), -2.0);
    }

    #[test]
    fn semantic_voltage_energy_and_aggregate_current_types_wrap_units() {
        let total = TotalMotorCurrent::new(Current::from_amps(18.0));
        let directional = DirectionalMotorCurrent::new(Current::from_amps(-2.0));
        let battery_voltage = BatteryVoltage::new(Voltage::from_volts(50.4));
        let discharged = WattHoursDischarged::new(Energy::from_watt_hours(42.0));
        let d_voltage = DVoltage::new(Voltage::from_volts(1.25));
        let q_voltage = QVoltage::new(Voltage::from_volts(2.5));
        let audio_voltage = Voltage::from_volts(0.75);
        let average_power = AveragePower::new(Power::from_watts(420.0));
        let peak_power = PeakPower::new(Power::from_watts(900.0));

        assert_eq!(total.current().as_amps(), 18.0);
        assert_eq!(directional.current().as_amps(), -2.0);
        assert_eq!(battery_voltage.voltage().as_volts(), 50.4);
        assert_eq!(discharged.energy().as_watt_hours(), 42.0);
        assert_eq!(d_voltage.voltage().as_volts(), 1.25);
        assert_eq!(q_voltage.voltage().as_volts(), 2.5);
        assert_eq!(audio_voltage.as_volts(), 0.75);
        assert_eq!(average_power.power().as_watts(), 420.0);
        assert_eq!(peak_power.power().as_watts(), 900.0);
    }

    #[test]
    fn semantic_motion_and_gnss_types_wrap_units() {
        let speed = VehicleSpeed::new(Speed::from_meters_per_second(4.0));
        let trip = TripDistance::new(Distance::from_meters(123.0));
        let mechanical = MechanicalSpeed::new(Rpm::from_revolutions_per_minute(3000.0));
        let latitude = Latitude::from_degrees(40.015);
        let longitude = Longitude::from_degrees(-105.2705);
        let gnss_speed = Speed::from_meters_per_second(3.5);
        let hdop = GnssHdop::from_unitless(0.9);
        let accuracy = Distance::from_meters(1.8);

        assert_eq!(speed.speed().as_meters_per_second(), 4.0);
        assert_eq!(trip.distance().as_meters(), 123.0);
        assert_eq!(mechanical.rpm().as_revolutions_per_minute(), 3000.0);
        assert_eq!(latitude.as_degrees(), 40.015);
        assert_eq!(longitude.as_degrees(), -105.2705);
        assert_eq!(gnss_speed.as_meters_per_second(), 3.5);
        assert_eq!(hdop.as_unitless(), 0.9);
        assert_eq!(accuracy.as_meters(), 1.8);
    }

    #[test]
    fn semantic_rpm_types_wrap_generic_rpm_without_interchangeability() {
        fn mechanical_command(speed: MechanicalSpeed) -> Rpm {
            speed.rpm()
        }

        fn electrical_command(speed: ElectricalSpeed) -> Rpm {
            speed.rpm()
        }

        let mechanical = MechanicalSpeed::new(Rpm::from_revolutions_per_minute(3000.0));
        let electrical = ElectricalSpeed::new(Rpm::from_revolutions_per_minute(21_000.0));

        assert_eq!(
            mechanical_command(mechanical).as_revolutions_per_minute(),
            3000.0
        );
        assert_eq!(
            electrical_command(electrical).as_revolutions_per_minute(),
            21_000.0
        );
    }

    #[test]
    fn semantic_package_inputs_follow_vesc_c_if_angle_and_audio_units() {
        let channel = AudioChannel::try_new(3).expect("last valid audio channel");
        let position = PidPosition::new(Angle::from_degrees(90.0));
        let phase = OpenLoopPhase::new(Angle::from_degrees(180.0));
        let audio_frequency = Frequency::from_hertz(440.0);
        let audio_sample_rate = SampleRate::from_hertz(22_050.0);
        let audio_duration = VescSeconds::from_seconds(0.25);

        assert_eq!(channel.as_u8(), 3);
        assert_eq!(AudioChannel::try_new(0).expect("first channel").as_u8(), 0);
        assert_eq!(AudioChannel::try_new(4).expect_err("too high").value(), 4);
        assert_eq!(position.angle().as_degrees(), 90.0);
        assert_eq!(phase.angle().as_degrees(), 180.0);
        assert_eq!(audio_frequency.as_hertz(), 440.0);
        assert_eq!(audio_sample_rate.as_hertz(), 22_050.0);
        assert_eq!(audio_duration.as_seconds(), 0.25);
    }

    #[test]
    fn semantic_config_types_wrap_units_and_checked_scalars() {
        let poles = MotorPoleCount::try_new(14).expect("valid pole count");
        let cells = BatteryCellCount::try_new(12).expect("valid cell count");
        let gear_ratio = GearRatio::try_new(2.6).expect("valid gear ratio");
        let wheel = Distance::from_meters(0.165);
        let motor_r = Resistance::from_ohms(0.03);
        let motor_l = Inductance::from_henries(0.000_012);
        let flux = FluxLinkage::from_webers(0.004);

        assert_eq!(poles.as_u16(), 14);
        assert_eq!(cells.as_u16(), 12);
        assert_eq!(gear_ratio.as_f32(), 2.6);
        assert_eq!(wheel.as_meters(), 0.165);
        assert_eq!(motor_r.as_ohms(), 0.03);
        assert_eq!(motor_l.as_henries(), 0.000_012);
        assert_eq!(flux.as_webers(), 0.004);
        assert!(MotorPoleCount::try_new(0).is_err());
        assert!(BatteryCellCount::try_new(0).is_err());
        assert!(GearRatio::try_new(0.0).is_err());
    }

    #[test]
    fn semantic_time_types_wrap_fugit_and_tick_units() {
        let ticks = SystemTicks::from_ticks(25_000);
        let seconds = VescSeconds::from_seconds(2.5);
        let timestamp = TimestampTicks::from_ticks(123_456);
        let remote_age = RemoteAge::new(seconds);
        let ppm_age = PpmAge::new(seconds);

        assert_eq!(timestamp.as_ticks(), 123_456);
        assert_eq!(ticks.as_ticks(), 25_000);
        assert_eq!(seconds.as_seconds(), 2.5);
        assert_eq!(remote_age.duration().as_seconds(), 2.5);
        assert_eq!(ppm_age.duration().as_seconds(), 2.5);
    }

    #[test]
    fn semantic_raw_tokens_require_explicit_checked_construction() {
        let controller = CanControllerId::new(42);
        let priority = ThreadPriority::try_new(5).expect("valid priority");
        let baud = BaudRate::try_new(115_200).expect("valid baud rate");
        let packet_len = PacketLength::try_new(512).expect("valid packet length");
        let payload_len = CanPayloadLen::try_new(8).expect("valid CAN payload length");

        assert_eq!(controller.as_u8(), 42);
        assert_eq!(priority.as_i8(), 5);
        assert_eq!(baud.as_u32(), 115_200);
        assert_eq!(packet_len.as_u32(), 512);
        assert_eq!(payload_len.as_u8(), 8);
        assert!(ThreadPriority::try_new(6).is_err());
        assert!(ThreadPriority::try_new(-6).is_err());
        assert!(BaudRate::try_new(0).is_err());
        assert!(PacketLength::try_new(0).is_err());
        assert!(CanPayloadLen::try_new(9).is_err());
    }

    #[test]
    fn semantic_package_inputs_follow_vesc_c_if_signed_ratio_ranges() {
        let duty = DutyCycle::new(SignedRatio::from_ratio(-0.25).expect("signed duty"));
        let pwm = Pwm::new(Ratio::from_ratio(0.75).expect("normalized PWM"));
        let current_rel =
            CurrentRelative::new(SignedRatio::from_ratio(-0.5).expect("signed current command"));
        let brake_rel = BrakeCurrentRelative::new(Ratio::from_ratio(0.75).expect("brake ratio"));
        let handbrake_rel =
            HandbrakeRelative::new(Ratio::from_ratio(0.5).expect("handbrake ratio"));
        let ppm = PpmInput::new(SignedRatio::from_ratio(-1.0).expect("decoded PPM"));
        let joystick_x = JoystickX::new(SignedRatio::from_ratio(-0.2).expect("joystick X"));
        let joystick_y = JoystickY::new(SignedRatio::from_ratio(0.8).expect("joystick Y"));

        assert_eq!(duty.ratio().as_ratio(), -0.25);
        assert_eq!(pwm.ratio().as_ratio(), 0.75);
        assert_eq!(current_rel.ratio().as_ratio(), -0.5);
        assert_eq!(brake_rel.ratio().as_ratio(), 0.75);
        assert_eq!(handbrake_rel.ratio().as_ratio(), 0.5);
        assert_eq!(ppm.ratio().as_ratio(), -1.0);
        assert_eq!(joystick_x.ratio().as_ratio(), -0.2);
        assert_eq!(joystick_y.ratio().as_ratio(), 0.8);
    }

    #[test]
    fn semantic_adc_and_proven_imu_types_wrap_firmware_units() {
        let adc_voltage = AdcVoltage::new(Voltage::from_volts(1.65));
        let adc_level = AdcDecodedLevel::new(Ratio::from_ratio(0.5).expect("normalized level"));
        let brake_lever = BrakeLeverLevel::new(Ratio::from_ratio(0.35).expect("brake lever level"));
        let brake_switch = BrakeSwitch::Pressed;
        let roll = Angle::from_radians(0.25);
        let pitch = Angle::from_radians(-0.125);
        let yaw = Angle::from_radians(1.0);
        let accel = ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        );
        let gyro = ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(1.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(2.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(3.0)),
        );
        let attitude = ImuAttitude::new(roll, pitch, yaw);
        let orientation = ImuOrientation::from_quaternion(ImuQuaternion::from_components(
            ImuQuaternionW::new(1.0),
            ImuQuaternionX::new(0.0),
            ImuQuaternionY::new(0.0),
            ImuQuaternionZ::new(0.0),
        ));

        assert_eq!(adc_voltage.voltage().as_volts(), 1.65);
        assert_eq!(adc_level.ratio().as_ratio(), 0.5);
        assert_eq!(brake_lever.ratio().as_ratio(), 0.35);
        assert_eq!(brake_switch, BrakeSwitch::Pressed);
        assert!((roll.as_radians() - 0.25).abs() <= 2.0 * f32::EPSILON);
        assert!((pitch.as_radians() + 0.125).abs() <= 2.0 * f32::EPSILON);
        assert!((yaw.as_radians() - 1.0).abs() <= 2.0 * f32::EPSILON);
        accel.map_axes(|_, _, z| assert_eq!(z.acceleration().as_g(), 1.0));
        gyro.map_axes(|_, pitch, yaw| {
            assert_eq!(pitch.angular_velocity().as_degrees_per_second(), 2.0);
            assert_eq!(yaw.angular_velocity().as_degrees_per_second(), 3.0);
        });
        assert_eq!(gyro.pitch().as_degrees_per_second(), 2.0);
        assert_eq!(gyro.yaw().as_degrees_per_second(), 3.0);
        assert_eq!(attitude.roll(), roll);
        assert_eq!(attitude.pitch(), pitch);
        assert_eq!(attitude.yaw(), yaw);
        let quaternion = orientation.quaternion();
        assert_eq!(quaternion.w(), ImuQuaternionW::new(1.0));
        assert_eq!(quaternion.x(), ImuQuaternionX::new(0.0));
        assert_eq!(quaternion.y(), ImuQuaternionY::new(0.0));
        assert_eq!(quaternion.z(), ImuQuaternionZ::new(0.0));
    }
}

#[cfg(all(test, feature = "test-support"))]
mod lifecycle_tests;
