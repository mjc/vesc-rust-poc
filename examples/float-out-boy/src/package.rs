//! Float Out Boy package app-data boundary.
//!
//! Float Out Boy `v1.2.1` (`0ef6e99d8701`) anchors:
//! - `third_party/float-out-boy/src/main.c:2143-2295` handles incoming app-data commands.
//! - `third_party/float-out-boy/src/main.c:2334-2403` owns custom config get/set/XML and stop cleanup.
//! - `third_party/float-out-boy/src/main.c:2456-2457` registers custom config and app-data handlers.
//!
//! The Rust state here is still a narrow `FloatOutBoyPackageState`, not upstream's
//! full `Data`; upstream shares `Data *` through `ARG` for app-data, custom
//! config, BMS, threads, and stop cleanup.

mod callbacks;
mod custom_config;
mod imu_callback;
pub(crate) mod motor_control;
mod startup;
mod state;
mod threads;

pub use self::custom_config::FloatOutBoyCustomConfig;
pub use self::state::FloatOutBoyPackageState;
#[cfg(test)]
pub(crate) use self::state::bms_runtime::REFLOAT_BMS_POLICY;
#[cfg(test)]
pub(crate) use self::test_support::set_float_out_boy_custom_config_for_test;

pub(crate) fn stop(state: &mut FloatOutBoyPackageState) -> vescpkg_rs::PackageStopDisposition {
    stop_with(state, FloatOutBoyPackageState::destroy_internal_leds)
}

fn stop_with(
    state: &mut FloatOutBoyPackageState,
    destroy_internal_leds: impl FnOnce(&mut FloatOutBoyPackageState) -> bool,
) -> vescpkg_rs::PackageStopDisposition {
    state.stop_data_recorder();
    if destroy_internal_leds(state) {
        vescpkg_rs::PackageStopDisposition::Drop
    } else {
        vescpkg_rs::PackageStopDisposition::Retain
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn start(
    start: vescpkg_rs::PackageStart<'_>,
) -> Result<
    vescpkg_rs::StatefulPackageStart<'_, FloatOutBoyPackageState>,
    vescpkg_rs::PackageStartError,
> {
    // C map: package init allocates Data, refreshes motor config, installs stop
    // state, spawns main/aux threads, registers callbacks, and adds loader
    // extensions at `third_party/float-out-boy/src/main.c:2419-2461`.
    // VESC calls native init at `base + 4 | 1` without relocating data words at
    // `third_party/vesc/lispBM/lispif_c_lib.c:1087-1100`, so keep this as direct calls;
    // a function-pointer table would contain image-relative addresses.
    // Best-effort tail: upstream registers IMU, config/app-data, and extensions
    // at `third_party/float-out-boy/src/main.c:2454-2459` without failing init.
    let mut started = startup::install_float_out_boy_package_state(start)?;
    startup::seed_startup_config_from_eeprom(&mut started);
    threads::start_float_out_boy_runtime_threads(&mut started)?;
    let _ = imu_callback::register_float_out_boy_imu_callback(&mut started);
    let _ = custom_config::register_float_out_boy_callbacks(&mut started);
    let _ = crate::extensions::register_float_out_boy_loader_extensions(&mut started);
    Ok(started)
}

#[cfg(test)]
mod tests;

#[cfg(test)]
pub(crate) mod test_support;
