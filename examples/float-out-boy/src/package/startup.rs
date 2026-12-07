use super::FloatOutBoyPackageState;
use vescpkg_rs::{PackageStart, StatefulPackageStart};

/// Allocate and install Float Out Boy startup state using firmware memory.
///
/// Upstream uses firmware `malloc(sizeof(Data))` at `third_party/float-out-boy/src/main.c:2419`,
/// reads config in `data_init` at `third_party/float-out-boy/src/main.c:2424`, and stores the same
/// pointer in `info->arg` at `third_party/float-out-boy/src/main.c:2432`. Rust defers the EEPROM read
/// to the main-thread entry so the loader call chain stays within VESC's 2048-byte evaluator stack.
#[cfg_attr(target_arch = "arm", inline(never))]
pub fn install_float_out_boy_package_state(
    start: PackageStart<'_>,
) -> Result<StatefulPackageStart<'_, FloatOutBoyPackageState>, vescpkg_rs::PackageStartError> {
    let mut started =
        start.install_runtime_state_in_place(FloatOutBoyPackageState::default_in_place())?;
    let buffer = started.take_data_recorder_buffer();
    started.with_runtime_state_mut(|state| {
        state.initialize_data_recorder(buffer);
    });
    Ok(started)
}

/// Seed serialized config from EEPROM during native-lib init without large stack buffers,
/// so `LispBM` `(ext-bms)` sees persisted config right after `(load-native-lib)` returns.
#[cfg_attr(target_arch = "arm", inline(never))]
pub(super) fn seed_startup_config_from_eeprom(
    start: &mut StatefulPackageStart<'_, FloatOutBoyPackageState>,
) {
    let sig_word = start.with_effects(|effects| {
        effects
            .eeprom()
            .read(vescpkg_rs::EepromWordOffset::from_index(0))
    });
    let Some(sig_word) = sig_word else {
        return;
    };
    if sig_word.to_le_bytes() != crate::config::FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES {
        return;
    }

    let tag_word_index =
        super::state::FLOAT_OUT_BOY_EEPROM_TAG_OFFSET / vescpkg_rs::EepromWord::BYTE_LEN;
    let Some(tag_word) = start.with_effects(|effects| {
        effects
            .eeprom()
            .read(vescpkg_rs::EepromWordOffset::from_index(tag_word_index))
    }) else {
        return;
    };
    if tag_word.to_le_bytes() != super::state::FLOAT_OUT_BOY_EEPROM_TAG {
        return;
    }

    let word_count =
        crate::config::FLOAT_OUT_BOY_CONFIG_LEN.div_ceil(vescpkg_rs::EepromWord::BYTE_LEN);
    let mut read_ok = true;
    for word_idx in 1..word_count {
        let Some(word) = start.with_effects(|effects| {
            effects
                .eeprom()
                .read(vescpkg_rs::EepromWordOffset::from_index(word_idx))
        }) else {
            read_ok = false;
            break;
        };
        start.with_runtime_state_mut(|state| {
            let offset = word_idx.saturating_mul(vescpkg_rs::EepromWord::BYTE_LEN);
            let word_bytes = word.to_le_bytes();
            let remaining = crate::config::FLOAT_OUT_BOY_CONFIG_LEN.saturating_sub(offset);
            let len = vescpkg_rs::EepromWord::BYTE_LEN.min(remaining);
            if let Some(src) = word_bytes.get(..len) {
                let _ = state.serialized_config.write_payload_bytes(offset, src);
            }
        });
    }

    start.with_runtime_state_mut(|state| {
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
