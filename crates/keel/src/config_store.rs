//! Keel-owned persistent configuration image. This format is deliberately
//! independent of firmware and other packages' EEPROM layouts.

use super::settings::{
    ConfigParseError, KeelSettings, LoadedSettings, RawElectricalLimits, SettingsSource,
};
use keel_core::ride::{EquilibriumMode, RawBoardParams};
use vescpkg_rs::{
    ConfigBytes, ConfigXml, EepromWordOffset, Firmware, FirmwareEffects, StatefulCallbackContext,
    StatefulCustomConfigCallback, VescConfig,
};

const IMAGE_LEN: usize = 64;
pub(crate) const VESC_TOOL_CONFIG_LEN: usize = 55;
const KEEL_EEPROM_START: EepromWordOffset = EepromWordOffset::from_index(112);
const VESC_TOOL_SIGNATURE_INPUT: &[u8] = b"equilibrium_mode40PhysicalIntegralpole_pairs23radius_m19kt_nm_per_a19mass_kg19wheel_inertia_kg_m219posture_gain_deg_per_grade19drive_a19brake_a19discharge_a19charge_a19min_v19max_v19resistance_ohm19";

#[derive(Clone, Copy)]
pub(crate) struct VescToolConfigBytes(pub(crate) [u8; VESC_TOOL_CONFIG_LEN]);

impl VescToolConfigBytes {
    pub(crate) const fn as_bytes(&self) -> &[u8; VESC_TOOL_CONFIG_LEN] {
        &self.0
    }
}

impl Default for VescToolConfigBytes {
    fn default() -> Self {
        Self(VESC_TOOL_DEFAULT_CONFIG)
    }
}

const VESC_TOOL_SIGNATURE: u32 = crc32c(VESC_TOOL_SIGNATURE_INPUT);
pub(crate) const VESC_TOOL_DEFAULT_CONFIG: [u8; VESC_TOOL_CONFIG_LEN] =
    encode_vesc_tool_config(KeelSettings::DEFAULT);

pub(crate) const fn encode_vesc_tool_config(settings: KeelSettings) -> [u8; VESC_TOOL_CONFIG_LEN] {
    let board = settings.board();
    let mut bytes = [0; VESC_TOOL_CONFIG_LEN];
    write_u32_be(&mut bytes, 0, VESC_TOOL_SIGNATURE);
    write_byte(
        &mut bytes,
        4,
        match board.mode() {
            EquilibriumMode::Physical => 0,
            EquilibriumMode::Integral => 1,
        },
    );
    write_u16_be(&mut bytes, 5, board.pole_pairs());
    let values = [
        board.radius_m(),
        board.kt_nm_per_a(),
        board.mass_kg(),
        board.wheel_inertia_kg_m2(),
        board.posture_gain_deg_per_grade(),
        settings.drive_a(),
        settings.brake_a(),
        settings.discharge_a(),
        settings.charge_a(),
        settings.min_v(),
        settings.max_v(),
        settings.resistance_ohm(),
    ];
    let mut i = 0;
    let mut remaining: &[f32] = &values;
    while let Some((&value, tail)) = remaining.split_first() {
        write_u32_be(
            &mut bytes,
            7 + i * 4,
            vesc_protocol::buffer::float32_auto_bits(value),
        );
        i += 1;
        remaining = tail;
    }
    bytes
}

pub(crate) fn decode_vesc_tool_config(
    bytes: &[u8; VESC_TOOL_CONFIG_LEN],
) -> Result<KeelSettings, ConfigParseError> {
    let sig_bytes: [u8; 4] = bytes
        .get(0..4)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    if u32::from_be_bytes(sig_bytes) != VESC_TOOL_SIGNATURE {
        return Err(ConfigParseError::InvalidSignature);
    }
    let mode_byte = *bytes.get(4).ok_or(ConfigParseError::InvalidLength)?;
    let mode = KeelSettings::parse_equilibrium_mode(mode_byte)?;
    let pole_bytes: [u8; 2] = bytes
        .get(5..7)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    let pole_pairs = u16::from_be_bytes(pole_bytes);
    let mut idx = 7;
    let mut values = [0.0_f32; 12];
    for value in &mut values {
        *value = vesc_protocol::buffer::read_float32_auto(bytes, &mut idx)
            .ok_or(ConfigParseError::TruncatedFloat)?;
    }
    let [
        radius_m,
        kt_nm_per_a,
        mass_kg,
        wheel_inertia_kg_m2,
        posture_gain_deg_per_grade,
        drive_a,
        brake_a,
        discharge_a,
        charge_a,
        min_v,
        max_v,
        resistance_ohm,
    ] = values;
    let board = RawBoardParams {
        radius_m,
        kt_nm_per_a,
        mass_kg,
        wheel_inertia_kg_m2,
        posture_gain_deg_per_grade,
        pole_pairs,
        mode,
    };
    KeelSettings::parse_stored(
        board,
        RawElectricalLimits {
            drive_a,
            brake_a,
            discharge_a,
            charge_a,
            min_v,
            max_v,
        },
        resistance_ohm,
    )
}

/// Typed description of the Keel-owned `KL02` settings image.
#[derive(Clone, Copy, VescConfig)]
#[vesc_config(len = 64, signature = [b'K', b'L', b'0', b'2'], image = KeelConfigImage)]
pub(crate) struct KeelConfigSchema {
    #[vesc_config(offset = 4)]
    pub version: u8,
    #[vesc_config(offset = 5)]
    pub equilibrium_mode: u8,
    #[vesc_config(offset = 6)]
    pub pole_pairs: u16,
    #[vesc_config(offset = 8)]
    pub radius_m: f32,
    #[vesc_config(offset = 12)]
    pub kt_nm_per_a: f32,
    #[vesc_config(offset = 16)]
    pub mass_kg: f32,
    #[vesc_config(offset = 20)]
    pub wheel_inertia_kg_m2: f32,
    #[vesc_config(offset = 24)]
    pub posture_gain_deg_per_grade: f32,
    #[vesc_config(offset = 28)]
    pub drive_a: f32,
    #[vesc_config(offset = 32)]
    pub brake_a: f32,
    #[vesc_config(offset = 36)]
    pub discharge_a: f32,
    #[vesc_config(offset = 40)]
    pub charge_a: f32,
    #[vesc_config(offset = 44)]
    pub min_v: f32,
    #[vesc_config(offset = 48)]
    pub max_v: f32,
    #[vesc_config(offset = 52)]
    pub resistance_ohm: f32,
}

pub(crate) const fn encode_image(settings: KeelSettings) -> [u8; IMAGE_LEN] {
    let board = settings.board();
    let mut image = [0; IMAGE_LEN];
    write_byte(&mut image, 0, b'K');
    write_byte(&mut image, 1, b'L');
    write_byte(&mut image, 2, b'0');
    write_byte(&mut image, 3, b'2');
    write_byte(&mut image, 4, 1);
    write_byte(
        &mut image,
        5,
        match board.mode() {
            EquilibriumMode::Physical => 0,
            EquilibriumMode::Integral => 1,
        },
    );
    write_u16_le(&mut image, 6, board.pole_pairs());
    let values = [
        board.radius_m(),
        board.kt_nm_per_a(),
        board.mass_kg(),
        board.wheel_inertia_kg_m2(),
        board.posture_gain_deg_per_grade(),
        settings.drive_a(),
        settings.brake_a(),
        settings.discharge_a(),
        settings.charge_a(),
        settings.min_v(),
        settings.max_v(),
        settings.resistance_ohm(),
    ];
    let mut index = 0;
    let mut remaining: &[f32] = &values;
    while let Some((&value, tail)) = remaining.split_first() {
        write_u32_le(&mut image, 8 + index * 4, value.to_bits());
        index += 1;
        remaining = tail;
    }
    let crc = crc32_image_prefix(&image);
    write_u32_le(&mut image, 60, crc);
    image
}

pub(crate) fn decode_image(bytes: &[u8; IMAGE_LEN]) -> Result<KeelSettings, ConfigParseError> {
    if bytes.get(..4) != Some(b"KL02".as_slice()) {
        return Err(ConfigParseError::InvalidSignature);
    }
    if bytes.get(4) != Some(&1) {
        return Err(ConfigParseError::UnsupportedVersion);
    }
    if bytes.get(56..60) != Some([0; 4].as_slice()) {
        return Err(ConfigParseError::NonZeroReserved);
    }
    let prefix = bytes.get(..60).ok_or(ConfigParseError::InvalidLength)?;
    let stored_crc_bytes: [u8; 4] = bytes
        .get(60..64)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    if crc32(prefix) != u32::from_le_bytes(stored_crc_bytes) {
        return Err(ConfigParseError::ChecksumMismatch);
    }
    let mode_byte = *bytes.get(5).ok_or(ConfigParseError::InvalidLength)?;
    let mode = KeelSettings::parse_equilibrium_mode(mode_byte)?;
    let pole_bytes: [u8; 2] = bytes
        .get(6..8)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::InvalidLength)?;
    let pole_pairs = u16::from_le_bytes(pole_bytes);
    let board = RawBoardParams {
        radius_m: read_f32(bytes, 8)?,
        kt_nm_per_a: read_f32(bytes, 12)?,
        mass_kg: read_f32(bytes, 16)?,
        wheel_inertia_kg_m2: read_f32(bytes, 20)?,
        posture_gain_deg_per_grade: read_f32(bytes, 24)?,
        pole_pairs,
        mode,
    };
    KeelSettings::parse_stored(
        board,
        RawElectricalLimits {
            drive_a: read_f32(bytes, 28)?,
            brake_a: read_f32(bytes, 32)?,
            discharge_a: read_f32(bytes, 36)?,
            charge_a: read_f32(bytes, 40)?,
            min_v: read_f32(bytes, 44)?,
            max_v: read_f32(bytes, 48)?,
        },
        read_f32(bytes, 52)?,
    )
}

fn read_f32(bytes: &[u8; IMAGE_LEN], offset: usize) -> Result<f32, ConfigParseError> {
    let raw: [u8; 4] = bytes
        .get(offset..offset + 4)
        .and_then(|slice| slice.try_into().ok())
        .ok_or(ConfigParseError::TruncatedFloat)?;
    Ok(f32::from_le_bytes(raw))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn load_or_calibrate(fw: Firmware, effects: &FirmwareEffects) -> LoadedSettings {
    if let Ok(image) = fw
        .eeprom()
        .with_effects(effects)
        .read_image_at::<IMAGE_LEN>(KEEL_EEPROM_START)
        && let Ok(settings) = decode_image(&image)
    {
        return LoadedSettings {
            settings,
            source: SettingsSource::Persisted,
        };
    }
    LoadedSettings {
        settings: KeelSettings::calibrate_from_firmware(fw.settings()),
        source: SettingsSource::Calibrated,
    }
}

pub(crate) fn persist(fw: Firmware, effects: &FirmwareEffects, settings: KeelSettings) -> bool {
    let image = encode_image(settings);
    fw.eeprom()
        .with_effects(effects)
        .write_signature_committed_image_at(KEEL_EEPROM_START, &image)
        .is_ok()
}

/// VESC Tool settings bridge for the active Keel session.
pub(crate) struct KeelCustomConfig;

impl StatefulCustomConfigCallback<VESC_TOOL_CONFIG_LEN> for KeelCustomConfig {
    type State = super::Session;
    type Error = ();

    fn default_config() -> ConfigBytes<'static, VESC_TOOL_CONFIG_LEN> {
        ConfigBytes::new(&VESC_TOOL_DEFAULT_CONFIG)
    }

    fn current_config(state: &Self::State) -> ConfigBytes<'_, VESC_TOOL_CONFIG_LEN> {
        ConfigBytes::new(state.vesc_tool_config.as_bytes())
    }

    fn set_config(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        config: ConfigBytes<'_, VESC_TOOL_CONFIG_LEN>,
    ) -> Result<(), Self::Error> {
        let settings = decode_vesc_tool_config(config.as_bytes()).map_err(|_| ())?;
        context.with_state_mut(|state| state.apply_settings(settings).map_err(|_| ()))
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(include_bytes!("config_xml.dat"))
    }
}

impl Default for KeelConfigImage {
    fn default() -> Self {
        Self::from_raw_bytes(encode_image(KeelSettings::DEFAULT))
    }
}

const fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0_u32;
    let mut remaining = bytes;
    while let Some((&byte, tail)) = remaining.split_first() {
        crc ^= byte as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0_u32.wrapping_sub(crc & 1));
            bit += 1;
        }
        remaining = tail;
    }
    !crc
}

const fn crc32c(bytes: &[u8]) -> u32 {
    let mut crc = !0_u32;
    let mut remaining = bytes;
    while let Some((&byte, tail)) = remaining.split_first() {
        crc ^= byte as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc >> 1) ^ (0x82f6_3b78 & 0_u32.wrapping_sub(crc & 1));
            bit += 1;
        }
        remaining = tail;
    }
    !crc
}

const fn write_byte<const N: usize>(bytes: &mut [u8; N], index: usize, value: u8) {
    let mut remaining: &mut [u8] = bytes;
    let mut offset = 0;
    while offset < index {
        let Some((_, tail)) = remaining.split_first_mut() else {
            return;
        };
        remaining = tail;
        offset += 1;
    }
    if let Some((byte, _)) = remaining.split_first_mut() {
        *byte = value;
    }
}

const fn write_u16_be<const N: usize>(bytes: &mut [u8; N], index: usize, value: u16) {
    let [first, second] = value.to_be_bytes();
    write_byte(bytes, index, first);
    write_byte(bytes, index + 1, second);
}

const fn write_u16_le<const N: usize>(bytes: &mut [u8; N], index: usize, value: u16) {
    let [first, second] = value.to_le_bytes();
    write_byte(bytes, index, first);
    write_byte(bytes, index + 1, second);
}

const fn write_u32_be<const N: usize>(bytes: &mut [u8; N], index: usize, value: u32) {
    write_u32_bytes(bytes, index, value.to_be_bytes());
}

const fn write_u32_le<const N: usize>(bytes: &mut [u8; N], index: usize, value: u32) {
    write_u32_bytes(bytes, index, value.to_le_bytes());
}

const fn write_u32_bytes<const N: usize>(bytes: &mut [u8; N], index: usize, encoded: [u8; 4]) {
    let mut remaining: &[u8] = &encoded;
    let mut offset = 0;
    while let Some((&byte, tail)) = remaining.split_first() {
        write_byte(bytes, index + offset, byte);
        offset += 1;
        remaining = tail;
    }
}

const fn crc32_image_prefix(image: &[u8; IMAGE_LEN]) -> u32 {
    let mut crc = !0_u32;
    let mut index = 0;
    let mut remaining: &[u8] = image;
    while index < 60 {
        let Some((&byte, tail)) = remaining.split_first() else {
            break;
        };
        crc ^= byte as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0_u32.wrapping_sub(crc & 1));
            bit += 1;
        }
        index += 1;
        remaining = tail;
    }
    !crc
}

#[cfg(test)]
mod tests;
