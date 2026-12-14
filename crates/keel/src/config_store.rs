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
mod tests {
    extern crate alloc;

    use super::super::settings::{
        ConfigParseError, ElectricalLimits, KeelSettings, RawElectricalLimits, SettingsSource,
    };
    use super::{
        IMAGE_LEN, KeelConfigImage, KeelConfigSchema, KeelCustomConfig, VESC_TOOL_CONFIG_LEN,
        VESC_TOOL_DEFAULT_CONFIG, crc32, decode_image, decode_vesc_tool_config, encode_image,
        encode_vesc_tool_config, load_or_calibrate, persist,
    };
    use alloc::format;
    use keel_core::ride::BoardParams;
    use vescpkg_rs::{
        BatteryCellCount, Current, EepromWord, EepromWordOffset, InputCurrentLimit, InputVoltage,
        MotorCurrentLimit, StatefulCustomConfigCallback, Voltage, test_support::FirmwareTest,
    };

    fn default_raw_limits() -> RawElectricalLimits {
        RawElectricalLimits {
            drive_a: ElectricalLimits::DEFAULT.drive_a(),
            brake_a: ElectricalLimits::DEFAULT.brake_a(),
            discharge_a: ElectricalLimits::DEFAULT.discharge_a(),
            charge_a: ElectricalLimits::DEFAULT.charge_a(),
            min_v: ElectricalLimits::DEFAULT.min_v(),
            max_v: ElectricalLimits::DEFAULT.max_v(),
        }
    }

    fn settings_with(electrical: RawElectricalLimits, resistance_ohm: f32) -> KeelSettings {
        KeelSettings::parse_stored(BoardParams::pint().to_raw(), electrical, resistance_ohm)
            .expect("valid test settings")
    }

    fn patch_kl02_float(base: &[u8; IMAGE_LEN], offset: usize, value: f32) -> [u8; IMAGE_LEN] {
        let mut image = *base;
        image[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        let checksum = crc32(&image[..60]);
        image[60..64].copy_from_slice(&checksum.to_le_bytes());
        image
    }

    fn patch_vesc_tool_float(
        base: &[u8; VESC_TOOL_CONFIG_LEN],
        offset: usize,
        value: f32,
    ) -> [u8; VESC_TOOL_CONFIG_LEN] {
        let mut bytes = *base;
        let bits = vesc_protocol::buffer::float32_auto_bits(value);
        bytes[offset..offset + 4].copy_from_slice(&bits.to_be_bytes());
        bytes
    }

    fn set_pack_settings(
        fw: FirmwareTest,
        cells: u16,
        cut_end_v: f32,
        input_max_v: f32,
    ) -> FirmwareTest {
        let fw =
            fw.with_battery_cell_count(BatteryCellCount::try_new(cells).expect("valid cell count"));
        fw.with_effects(|effects| {
            let settings = fw.firmware().settings().with_effects(effects);
            settings
                .set_battery_cut_end_voltage(InputVoltage::new(Voltage::from_volts(cut_end_v)))
                .expect("set cut end voltage");
            settings
                .set_input_voltage_max(InputVoltage::new(Voltage::from_volts(input_max_v)))
                .expect("set input maximum voltage");
        });
        fw
    }

    #[test]
    fn firmware_settings_calibrate_pack_voltage_and_current_limits() {
        let fw = set_pack_settings(FirmwareTest::new(), 20, 62.0, 88.0)
            .with_motor_current_limits(
                MotorCurrentLimit::new(Current::from_amps(90.0)),
                MotorCurrentLimit::new(Current::from_amps(-80.0)),
            )
            .with_input_current_limits(
                InputCurrentLimit::new(Current::from_amps(75.0)),
                InputCurrentLimit::new(Current::from_amps(-12.0)),
            );
        let loaded = load_or_calibrate(*fw.firmware(), fw.effects());
        assert_eq!(loaded.source, SettingsSource::Calibrated);
        let config = loaded.settings;
        assert!((config.min_v() - 62.0).abs() < 1e-6);
        assert!((config.max_v() - 88.0).abs() < 1e-6);
        assert!((config.drive_a() - 60.0).abs() < 1e-6);
        assert!((config.brake_a() - 60.0).abs() < 1e-6);
        assert!((config.discharge_a() - 75.0).abs() < 1e-6);
        assert!((config.charge_a() - 12.0).abs() < 1e-6);
        assert!(config.drive_a() <= 60.0 && config.brake_a() <= 60.0);
    }

    #[test]
    fn firmware_settings_scale_a_15s_pack() {
        let fw = set_pack_settings(FirmwareTest::new(), 15, 46.0, 65.0);
        let loaded = load_or_calibrate(*fw.firmware(), fw.effects());
        assert_eq!(loaded.source, SettingsSource::Calibrated);
        assert!((loaded.settings.min_v() - 46.0).abs() < 1e-6);
        assert!((loaded.settings.max_v() - 65.0).abs() < 1e-6);
    }

    #[test]
    fn stored_keel_image_takes_precedence_over_firmware_calibration() {
        let fw = FirmwareTest::new();
        let stored = settings_with(
            RawElectricalLimits {
                min_v: 50.0,
                max_v: 70.0,
                drive_a: 30.0,
                ..default_raw_limits()
            },
            0.05,
        );
        assert!(persist(*fw.firmware(), fw.effects(), stored));
        let fw = set_pack_settings(fw, 20, 62.0, 88.0).with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(90.0)),
            MotorCurrentLimit::new(Current::from_amps(-80.0)),
        );
        let loaded = load_or_calibrate(*fw.firmware(), fw.effects());
        assert_eq!(loaded.source, SettingsSource::Persisted);
        assert!((loaded.settings.min_v() - 50.0).abs() < 1e-6);
        assert!((loaded.settings.max_v() - 70.0).abs() < 1e-6);
        assert!((loaded.settings.drive_a() - 30.0).abs() < 1e-6);
    }

    #[test]
    fn keel_image_round_trips_and_foreign_images_are_ignored() {
        let cfg = settings_with(default_raw_limits(), 0.073);
        let image = encode_image(cfg);
        let decoded = decode_image(&image).expect("valid KL02 image");
        assert_eq!(decoded.drive_a().to_bits(), cfg.drive_a().to_bits());
        assert!((decoded.resistance_ohm() - 0.073).abs() < f32::EPSILON);
        let mut foreign = image;
        foreign[..4].copy_from_slice(b"FOB1");
        assert_eq!(
            decode_image(&foreign),
            Err(ConfigParseError::InvalidSignature)
        );
    }

    #[test]
    fn keel_image_round_trips_zero_and_vesc_charge_limits() {
        for charge_a in [0.0, 0.5, 40.0] {
            let config = settings_with(
                RawElectricalLimits {
                    charge_a,
                    drive_a: 41.0,
                    min_v: 46.5,
                    ..default_raw_limits()
                },
                0.05,
            );
            let image = encode_image(config);
            let decoded = decode_image(&image)
                .expect("every runtime-accepted charge limit must survive a restart");
            assert_eq!(decoded.charge_a().to_bits(), charge_a.to_bits());
            assert_eq!(decoded.drive_a().to_bits(), 41.0_f32.to_bits());
            assert_eq!(decoded.min_v().to_bits(), 46.5_f32.to_bits());

            let fw = FirmwareTest::new();
            assert!(persist(*fw.firmware(), fw.effects(), config));
            let loaded = load_or_calibrate(*fw.firmware(), fw.effects());
            assert_eq!(loaded.source, SettingsSource::Persisted);
            assert_eq!(loaded.settings.charge_a().to_bits(), charge_a.to_bits());
            assert_eq!(loaded.settings.drive_a().to_bits(), 41.0_f32.to_bits());
            assert_eq!(loaded.settings.min_v().to_bits(), 46.5_f32.to_bits());
        }
    }

    #[test]
    fn charge_limits_reject_corrupt_nan_and_negative_values_in_both_images() {
        let base_kl02 = encode_image(KeelSettings::DEFAULT);
        let mut corrupt = base_kl02;
        corrupt[60] ^= 1;
        assert_eq!(
            decode_image(&corrupt),
            Err(ConfigParseError::ChecksumMismatch)
        );

        let base_tool = encode_vesc_tool_config(KeelSettings::DEFAULT);
        for charge_a in [f32::NAN, -0.5] {
            let bad_kl02 = patch_kl02_float(&base_kl02, 40, charge_a);
            assert_eq!(
                decode_image(&bad_kl02),
                Err(ConfigParseError::ChargeCurrentOutOfRange)
            );
            let bad_tool = patch_vesc_tool_float(&base_tool, 39, charge_a);
            assert_eq!(
                decode_vesc_tool_config(&bad_tool),
                Err(ConfigParseError::ChargeCurrentOutOfRange)
            );
        }

        for charge_a in [0.0, 0.5] {
            let config = settings_with(
                RawElectricalLimits {
                    charge_a,
                    ..default_raw_limits()
                },
                0.05,
            );
            let image = encode_image(config);
            assert_eq!(
                decode_image(&image).unwrap().charge_a().to_bits(),
                charge_a.to_bits()
            );
            let tool = encode_vesc_tool_config(config);
            assert_eq!(
                decode_vesc_tool_config(&tool).unwrap().charge_a().to_bits(),
                charge_a.to_bits()
            );
        }
    }

    #[test]
    fn default_image_is_a_valid_keel_configuration() {
        let bytes = KeelCustomConfig::default_config().as_bytes();
        assert_eq!(&bytes[..4], &VESC_TOOL_DEFAULT_CONFIG[..4]);
        let config = super::decode_vesc_tool_config(bytes).expect("valid defaults");
        assert_eq!(config.drive_a().to_bits(), 55.0_f32.to_bits());
        assert_eq!(config.resistance_ohm().to_bits(), 0.05_f32.to_bits());
    }

    #[test]
    fn vesc_tool_default_bytes_match_encoder_and_round_trip() {
        assert_eq!(
            KeelCustomConfig::default_config().as_bytes(),
            &encode_vesc_tool_config(KeelSettings::DEFAULT)
        );

        let config = settings_with(
            RawElectricalLimits {
                drive_a: 42.0,
                min_v: 48.0,
                max_v: 72.0,
                ..default_raw_limits()
            },
            0.073,
        );
        let bytes = encode_vesc_tool_config(config);
        let decoded = decode_vesc_tool_config(&bytes).expect("valid config");
        assert_eq!(decoded.drive_a().to_bits(), config.drive_a().to_bits());
        assert_eq!(decoded.min_v().to_bits(), config.min_v().to_bits());
        assert_eq!(decoded.max_v().to_bits(), config.max_v().to_bits());
        assert_eq!(decoded.resistance_ohm().to_bits(), 0.073_f32.to_bits());

        let mut wrong_signature = bytes;
        wrong_signature[0] ^= 1;
        assert_eq!(
            decode_vesc_tool_config(&wrong_signature),
            Err(ConfigParseError::InvalidSignature)
        );

        let out_of_range = patch_vesc_tool_float(&bytes, 27, 201.0);
        assert_eq!(
            decode_vesc_tool_config(&out_of_range),
            Err(ConfigParseError::DriveCurrentOutOfRange)
        );
    }

    #[test]
    fn xml_boundary_values_round_trip_through_both_formats() {
        let config = settings_with(
            RawElectricalLimits {
                drive_a: 1.0,
                brake_a: 1.0,
                discharge_a: 1.0,
                charge_a: 1.0,
                min_v: 50.0,
                max_v: 54.0,
            },
            0.005,
        );

        let image_config = decode_image(&encode_image(config)).expect("valid KL02 boundaries");
        let tool_bytes = encode_vesc_tool_config(config);
        let tool_config = decode_vesc_tool_config(&tool_bytes).expect("valid VESC Tool boundaries");

        assert_eq!(image_config, config);
        assert_eq!(tool_config, config);
    }

    #[test]
    fn compressed_config_xml_matches_source_and_vesc_tool_schema() {
        let compressed = KeelCustomConfig::config_xml();
        let bytes = compressed.as_bytes();
        let source = include_bytes!("config_xml.xml");
        assert_eq!(
            u32::from_be_bytes(bytes[..4].try_into().unwrap()) as usize,
            source.len()
        );
        assert_eq!(bytes[4], 0x78);

        let xml = core::str::from_utf8(source).unwrap();
        for marker in ["<SerOrder>", "<type>4</type>", "<vTx>9</vTx>"] {
            assert!(xml.contains(marker), "missing schema marker {marker}");
        }
        for name in [
            "equilibrium_mode",
            "pole_pairs",
            "radius_m",
            "kt_nm_per_a",
            "mass_kg",
            "wheel_inertia_kg_m2",
            "posture_gain_deg_per_grade",
            "drive_a",
            "brake_a",
            "discharge_a",
            "charge_a",
            "min_v",
            "max_v",
            "resistance_ohm",
        ] {
            assert!(
                xml.contains(&format!("<{name}>")),
                "missing parameter {name}"
            );
        }
        assert!(
            xml.contains("<charge_a><longName>Charge Current</longName><type>1</type><transmittable>1</transmittable><valDouble>6</valDouble><minDouble>0</minDouble>"),
            "VESC Tool must allow disabling regenerative charge current"
        );
        assert_eq!(VESC_TOOL_DEFAULT_CONFIG.len(), VESC_TOOL_CONFIG_LEN);
    }

    #[test]
    fn keel_eeprom_offset_112_preserves_word_zero() {
        let fw = FirmwareTest::new();
        let sentinel = EepromWord::from_u32(0x464f_4231);
        let zero = EepromWordOffset::from_index(0);
        fw.with_effects(|effects| {
            fw.firmware()
                .eeprom()
                .with_effects(effects)
                .write(zero, sentinel)
                .expect("write sentinel word");
        });
        let stored = settings_with(
            RawElectricalLimits {
                drive_a: 41.0,
                min_v: 50.0,
                max_v: 75.0,
                ..default_raw_limits()
            },
            0.061,
        );
        assert!(persist(*fw.firmware(), fw.effects(), stored));
        fw.with_effects(|effects| {
            assert_eq!(
                fw.firmware().eeprom().with_effects(effects).read(zero),
                Some(sentinel)
            );
        });
        let loaded = load_or_calibrate(*fw.firmware(), fw.effects());
        assert_eq!(loaded.source, SettingsSource::Persisted);
        assert_eq!(loaded.settings, stored);
    }

    #[test]
    fn image_reads_and_writes_are_zero_copy() {
        let mut image = KeelConfigImage::from_raw_bytes([0; 64]);
        let source = image.as_bytes().as_ptr();
        {
            let mut editor = KeelConfigSchema::edit(image.inner_mut());
            editor.set_version(0x5a);
        }
        assert_eq!(image.as_bytes().as_ptr(), source);
        assert_eq!(image.as_bytes()[4], 0x5a);
    }

    #[test]
    fn config_xml_describes_the_schema_and_is_well_formed() {
        let xml = core::str::from_utf8(include_bytes!("config_xml.xml")).unwrap();
        assert!(xml.starts_with("<?xml"));
        for tag in ["ConfigParams", "Params", "SerOrder", "Grouping"] {
            assert!(xml.contains(&format!("<{tag}>")));
            assert!(xml.contains(&format!("</{tag}>")));
        }
        for name in [
            "equilibrium_mode",
            "pole_pairs",
            "radius_m",
            "kt_nm_per_a",
            "mass_kg",
            "wheel_inertia_kg_m2",
            "posture_gain_deg_per_grade",
            "drive_a",
            "brake_a",
            "discharge_a",
            "charge_a",
            "min_v",
            "max_v",
            "resistance_ohm",
        ] {
            assert!(
                xml.contains(&format!("<{name}>")),
                "missing parameter {name}"
            );
        }
        let (): () = {
            let _: Option<KeelConfigSchema> = None;
        };
        assert!(xml.contains("KeelBalanceConfig"));
        assert!(xml.contains("Keel Balance"));
    }

    #[test]
    fn out_of_range_values_are_rejected() {
        let base = encode_image(KeelSettings::DEFAULT);
        let bad_drive = patch_kl02_float(&base, 28, 201.0);
        assert_eq!(
            decode_image(&bad_drive),
            Err(ConfigParseError::DriveCurrentOutOfRange)
        );
    }
}
