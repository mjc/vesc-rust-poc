use super::FloatOutBoyPackageState;
use vescpkg_rs::PackageStart;

/// Allocate and install Float Out Boy startup state using firmware memory.
///
/// Upstream uses firmware `malloc(sizeof(Data))` at `third_party/float-out-boy/src/main.c:2419`,
/// reads config in `data_init` at `third_party/float-out-boy/src/main.c:2424`, and stores the same
/// pointer in `info->arg` at `third_party/float-out-boy/src/main.c:2432`. Rust defers the EEPROM read
/// to the main-thread entry so the loader call chain stays within VESC's 2048-byte evaluator stack.
pub fn install_float_out_boy_package_state(
    start: &mut PackageStart,
) -> Result<(), vescpkg_rs::PackageStartError> {
    start.install_runtime_state_in_place(FloatOutBoyPackageState::default_in_place())?;
    let buffer = start.take_data_recorder_buffer();
    #[cfg(not(test))]
    {
        start
            .with_runtime_state::<FloatOutBoyPackageState, _>(|state| {
                state.initialize_data_recorder(buffer);
            })
            .ok_or(vescpkg_rs::PackageStartError::StateTypeMismatch)
    }
    #[cfg(test)]
    {
        let _ = buffer;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
