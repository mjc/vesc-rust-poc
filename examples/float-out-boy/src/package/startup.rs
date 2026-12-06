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

/// Seed serialized config from EEPROM during native-lib init without large stack buffers,
/// so `LispBM` `(ext-bms)` sees persisted config right after `(load-native-lib)` returns.
pub(super) fn seed_startup_config_from_eeprom(start: &mut PackageStart) {
    let sig_word = start.with_effects(|effects| {
        effects
            .eeprom()
            .read_at(effects, vescpkg_rs::EepromWordOffset::from_index(0))
    });
    let Some(sig_word) = sig_word else {
        return;
    };
    if sig_word.to_ne_bytes() != crate::config::FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES {
        return;
    }

    let word_count =
        crate::config::FLOAT_OUT_BOY_CONFIG_LEN.div_ceil(vescpkg_rs::EepromWord::BYTE_LEN);
    let mut read_ok = true;
    for word_idx in 0..word_count {
        let Some(word) = start.with_effects(|effects| {
            effects
                .eeprom()
                .read_at(effects, vescpkg_rs::EepromWordOffset::from_index(word_idx))
        }) else {
            read_ok = false;
            break;
        };
        let _ = start.with_runtime_state::<FloatOutBoyPackageState, _>(|state| {
            let offset = word_idx.saturating_mul(vescpkg_rs::EepromWord::BYTE_LEN);
            let bytes = state.serialized_config.as_mut_bytes();
            let word_bytes = word.to_ne_bytes();
            let end = offset
                .saturating_add(vescpkg_rs::EepromWord::BYTE_LEN)
                .min(bytes.len());
            if let Some(dst) = bytes.get_mut(offset..end)
                && let Some(src) = word_bytes.get(..dst.len())
            {
                dst.copy_from_slice(src);
            }
        });
    }

    let _ = start.with_runtime_state::<FloatOutBoyPackageState, _>(|state| {
        if !read_ok
            || !state
                .serialized_config
                .has_valid_startup_signature_and_semantics()
        {
            state.serialized_config.reset_to_defaults_in_place();
        }
    });
}

#[cfg(test)]
mod tests;
