//! `LispBM` extensions required by Float Out Boy's package loader.
//!
//! Float Out Boy `v1.2.1` (`0ef6e99d8701`) defines `ext_bms` in
//! `third_party/float-out-boy/src/main.c:2315-2331` and registers it in
//! `third_party/float-out-boy/src/main.c:2459`. The Lisp loader calls it
//! immediately after native load in `third_party/float-out-boy/lisp/package.lisp:8-17`.

use crate::package::FloatOutBoyPackageState;

use vescpkg_rs::{BmsSample, ExtensionDescriptor, LispArgs, LispValue};

fn float_out_boy_bms_sample_from_lisp_args(args: LispArgs<'_>) -> Option<BmsSample> {
    let (v_cell_min, v_cell_max, temp_cell_min, temp_cell_max, temp_bms, msg_age) =
        args.extract_prefix::<(f32, f32, i32, i32, i32, f32)>()?;
    BmsSample::try_from_telemetry(
        v_cell_min,
        v_cell_max,
        temp_cell_min,
        temp_cell_max,
        temp_bms,
        msg_age,
    )
}

/// Called from Float Out Boy's Lisp loader and BMS polling loop.
///
/// Upstream returns `d->float_conf.bms.enabled` at
/// `third_party/float-out-boy/src/main.c:2319-2331`.
pub(crate) fn ext_bms(state: &mut FloatOutBoyPackageState, args: LispArgs<'_>) -> LispValue {
    let enabled = state.bms_enabled();
    if enabled && let Some(sample) = float_out_boy_bms_sample_from_lisp_args(args) {
        state.record_bms_sample(sample);
    }
    LispValue::from(enabled)
}

pub(crate) struct ExtSetRegenCut;

impl vescpkg_rs::StatefulLbmExtension for ExtSetRegenCut {
    type State = FloatOutBoyPackageState;

    fn call(state: &mut Self::State, args: LispArgs<'_>) -> LispValue {
        if let Some((start_v, end_v)) = args.extract_prefix::<(f32, f32)>() {
            state.record_regen_cut_thresholds(
                vescpkg_rs::prelude::Voltage::from_volts(start_v),
                vescpkg_rs::prelude::Voltage::from_volts(end_v),
            );
        }
        LispValue::true_value()
    }
}

/// Return the native extension descriptors required by `code.lisp`.
fn package_extension_descriptors() -> [ExtensionDescriptor<FloatOutBoyPackageState>; 2] {
    [
        ExtensionDescriptor::stateful_fn(vescpkg_rs::extension_name!("ext-bms"), ext_bms),
        ExtensionDescriptor::stateful::<ExtSetRegenCut>(vescpkg_rs::extension_name!(
            "ext-set-regen-cut"
        )),
    ]
}

/// Register Float Out Boy's loader extensions with runtime names and handlers.
///
/// Upstream reaches this after custom config and app-data setup in
/// `third_party/float-out-boy/src/main.c:2456-2459`; Rust package init
/// reaches this after state install and runtime thread startup.
///
/// # Errors
///
/// Returns [`vescpkg_rs::PackageStartError`] if the firmware cannot register
/// the package's extension descriptors.
///
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn register_float_out_boy_loader_extensions(
    start: &mut vescpkg_rs::StatefulPackageStart<'_, FloatOutBoyPackageState>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    // C map: Float Out Boy registers loader extensions from the loaded package image at
    // `third_party/float-out-boy/src/main.c:2458-2459`; VESC stores that image base in loader
    // metadata before calling init at `third_party/vesc/lispBM/lispif_c_lib.c:1087-1100`.
    start.register_extensions(package_extension_descriptors())
}

#[cfg(test)]
mod bms_tests;
#[cfg(test)]
mod tests;
