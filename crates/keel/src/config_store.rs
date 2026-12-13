//! Keel-owned persistent configuration image. This format is deliberately
//! independent of firmware and other packages' EEPROM layouts.

use keel_core::ride::{BoardParams, EquilibriumMode};
use vescpkg_rs::{
    ConfigBytes, ConfigXml, EepromWordOffset, Firmware, FirmwareEffects, StatefulCallbackContext,
    StatefulCustomConfigCallback, VescConfig,
};

const IMAGE_LEN: usize = 64;
pub(crate) const VESC_TOOL_CONFIG_LEN: usize = 55;
const KEEL_EEPROM_START: EepromWordOffset = EepromWordOffset::from_index(112);
const DEFAULT_RESISTANCE_OHM: f32 = 0.05;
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
    encode_vesc_tool_config(super::Config::DEFAULT, DEFAULT_RESISTANCE_OHM);

pub(crate) const fn encode_vesc_tool_config(
    config: super::Config,
    resistance_ohm: f32,
) -> [u8; VESC_TOOL_CONFIG_LEN] {
    let mut bytes = [0; VESC_TOOL_CONFIG_LEN];
    write_u32_be(&mut bytes, 0, VESC_TOOL_SIGNATURE);
    write_byte(
        &mut bytes,
        4,
        match config.board.mode {
            EquilibriumMode::Physical => 0,
            EquilibriumMode::Integral => 1,
        },
    );
    write_u16_be(&mut bytes, 5, config.board.pole_pairs);
    let values = [
        config.board.radius_m,
        config.board.kt_nm_per_a,
        config.board.mass_kg,
        config.board.wheel_inertia_kg_m2,
        config.board.posture_gain_deg_per_grade,
        config.drive_a,
        config.brake_a,
        config.discharge_a,
        config.charge_a,
        config.min_v,
        config.max_v,
        resistance_ohm,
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
) -> Option<(super::Config, f32)> {
    if u32::from_be_bytes(bytes.get(0..4)?.try_into().ok()?) != VESC_TOOL_SIGNATURE {
        return None;
    }
    let mode = match *bytes.get(4)? {
        0 => EquilibriumMode::Physical,
        1 => EquilibriumMode::Integral,
        _ => return None,
    };
    let pole_pairs = u16::from_be_bytes(bytes.get(5..7)?.try_into().ok()?);
    let mut idx = 7;
    let mut values = [0.0_f32; 12];
    for value in &mut values {
        *value = vesc_protocol::buffer::read_float32_auto(bytes, &mut idx)?;
        if !value.is_finite() {
            return None;
        }
    }
    let board = BoardParams {
        radius_m: values[0],
        kt_nm_per_a: values[1],
        mass_kg: values[2],
        wheel_inertia_kg_m2: values[3],
        posture_gain_deg_per_grade: values[4],
        pole_pairs,
        mode,
    };
    validate_config(
        super::Config {
            board,
            drive_a: values[5],
            brake_a: values[6],
            discharge_a: values[7],
            charge_a: values[8],
            min_v: values[9],
            max_v: values[10],
        },
        values[11],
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

pub(crate) const fn encode_image(config: super::Config, resistance_ohm: f32) -> [u8; IMAGE_LEN] {
    let mut image = [0; IMAGE_LEN];
    write_byte(&mut image, 0, b'K');
    write_byte(&mut image, 1, b'L');
    write_byte(&mut image, 2, b'0');
    write_byte(&mut image, 3, b'2');
    write_byte(&mut image, 4, 1);
    write_byte(
        &mut image,
        5,
        match config.board.mode {
            EquilibriumMode::Physical => 0,
            EquilibriumMode::Integral => 1,
        },
    );
    write_u16_le(&mut image, 6, config.board.pole_pairs);
    let values = [
        config.board.radius_m,
        config.board.kt_nm_per_a,
        config.board.mass_kg,
        config.board.wheel_inertia_kg_m2,
        config.board.posture_gain_deg_per_grade,
        config.drive_a,
        config.brake_a,
        config.discharge_a,
        config.charge_a,
        config.min_v,
        config.max_v,
        resistance_ohm,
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

pub(crate) fn decode_image(bytes: &[u8; IMAGE_LEN]) -> Option<(super::Config, f32)> {
    if &bytes[..4] != b"KL02"
        || bytes[4] != 1
        || bytes[56..60] != [0; 4]
        || crc32(&bytes[..60]) != u32::from_le_bytes(bytes[60..64].try_into().ok()?)
    {
        return None;
    }
    let mode = match bytes[5] {
        0 => EquilibriumMode::Physical,
        1 => EquilibriumMode::Integral,
        _ => return None,
    };
    let pole_pairs = u16::from_le_bytes(bytes[6..8].try_into().ok()?);
    let radius_m = read_f32(bytes, 8)?;
    let kt_nm_per_a = read_f32(bytes, 12)?;
    let mass_kg = read_f32(bytes, 16)?;
    let wheel_inertia_kg_m2 = read_f32(bytes, 20)?;
    let posture_gain_deg_per_grade = read_f32(bytes, 24)?;
    let board = BoardParams {
        radius_m,
        kt_nm_per_a,
        mass_kg,
        wheel_inertia_kg_m2,
        posture_gain_deg_per_grade,
        pole_pairs,
        mode,
    };
    let drive_a = read_f32(bytes, 28)?;
    let brake_a = read_f32(bytes, 32)?;
    let discharge_a = read_f32(bytes, 36)?;
    let charge_a = read_f32(bytes, 40)?;
    let min_v = read_f32(bytes, 44)?;
    let max_v = read_f32(bytes, 48)?;
    let resistance = read_f32(bytes, 52)?;
    validate_config(
        super::Config {
            board,
            drive_a,
            brake_a,
            discharge_a,
            charge_a,
            min_v,
            max_v,
        },
        resistance,
    )
}

fn validate_config(mut config: super::Config, resistance_ohm: f32) -> Option<(super::Config, f32)> {
    config.board = config.board.validate()?;
    if !valid(config.drive_a, 1.0, 200.0)
        || !valid(config.brake_a, 1.0, 200.0)
        || !valid(config.discharge_a, 1.0, 200.0)
        || !valid(config.charge_a, 0.0, 200.0)
        || !valid(config.min_v, 1.0, 150.0)
        || !valid(config.max_v, 1.0, 150.0)
        || config.min_v >= config.max_v
        || !valid(resistance_ohm, 0.005, 0.5)
    {
        return None;
    }
    Some((config, resistance_ohm))
}

fn read_f32(bytes: &[u8; IMAGE_LEN], offset: usize) -> Option<f32> {
    Some(f32::from_le_bytes(
        bytes.get(offset..offset + 4)?.try_into().ok()?,
    ))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn load_or_calibrate(
    fw: Firmware,
    effects: &FirmwareEffects,
) -> (super::Config, f32, bool) {
    if let Ok(image) = fw
        .eeprom()
        .with_effects(effects)
        .read_image_at::<IMAGE_LEN>(KEEL_EEPROM_START)
        && let Some(config) = decode_image(&image)
    {
        return (config.0, config.1, true);
    }
    let mut config = super::Config::default();
    let mut resistance = 0.05;
    let settings = fw.settings();
    let radius = settings.wheel_diameter().as_meters() * 0.5;
    if valid(radius, 0.05, 0.50) {
        config.board.radius_m = radius;
    }
    if let Ok(poles) = settings.motor_pole_count() {
        let poles = poles.as_u16();
        if poles % 2 == 0 && (4..=60).contains(&(poles / 2)) {
            config.board.pole_pairs = poles / 2;
        }
    }
    let kt =
        1.5 * f32::from(config.board.pole_pairs) * settings.foc_motor_flux_linkage().as_webers();
    if valid(kt, 0.1, 3.0) {
        config.board.kt_nm_per_a = kt;
    }
    let measured_resistance = settings.foc_motor_resistance().as_ohms();
    if valid(measured_resistance, 0.005, 0.5) {
        resistance = measured_resistance;
    }
    if let Ok(cells) = settings.battery_cell_count()
        && (6..=32).contains(&cells.as_u16())
    {
        let cell_count = f32::from(cells.as_u16());
        let mut min_v = cell_count * 3.0;
        let cut_end_v = settings.battery_cut_end_voltage().voltage().as_volts();
        if cut_end_v.is_finite() && cut_end_v > cell_count * 2.5 && cut_end_v <= cell_count * 3.5 {
            min_v = cut_end_v;
        }
        let mut max_v = (cell_count * 4.4).min(150.0);
        let input_max_v = settings.input_voltage_max().voltage().as_volts();
        if input_max_v.is_finite() && input_max_v > cell_count * 4.2 {
            max_v = max_v.min(input_max_v);
        }
        if valid(min_v, 1.0, 150.0) && valid(max_v, 1.0, 150.0) && min_v + 4.0 < max_v {
            config.min_v = min_v;
            config.max_v = max_v;
        }
    }
    let drive_a = settings.motor_current_max().as_amps().abs();
    if drive_a.is_finite() && drive_a > 5.0 {
        config.drive_a = drive_a.min(60.0);
    }
    let brake_a = settings.motor_current_min().as_amps().abs();
    if brake_a.is_finite() && brake_a > 5.0 {
        config.brake_a = brake_a.min(60.0);
    }
    let discharge_a = settings.input_current_max().as_amps().abs();
    if discharge_a.is_finite() && (2.0..=200.0).contains(&discharge_a) && discharge_a > 2.0 {
        config.discharge_a = discharge_a;
    }
    let charge_a = settings.input_current_min().as_amps().abs();
    if charge_a.is_finite() && (1.0..=200.0).contains(&charge_a) && charge_a > 1.0 {
        config.charge_a = charge_a;
    }
    if let Some(board) = config.board.validate() {
        config.board = board;
    } else {
        config.board = BoardParams::pint();
    }
    (config, resistance, false)
}

pub(crate) fn persist(
    fw: Firmware,
    effects: &FirmwareEffects,
    config: super::Config,
    resistance_ohm: f32,
) -> bool {
    let image = encode_image(config, resistance_ohm);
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
        let Some((cfg, resistance)) = decode_vesc_tool_config(config.as_bytes()) else {
            return Err(());
        };
        context.with_state_mut(|state| {
            if state.driving {
                return Err(());
            }
            state.config = cfg;
            state.resistance_ohm = resistance;
            state.sync_config_image();
            state.generation = state.generation.wrapping_add(1);
            state.config_revision = state.config_revision.wrapping_add(1);
            state.challenge = None;
            let _ = state.eeprom_persist.request((cfg, resistance), false);
            Ok(())
        })
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(include_bytes!("config_xml.dat"))
    }
}

impl Default for KeelConfigImage {
    fn default() -> Self {
        Self::from_raw_bytes(encode_image(super::Config::DEFAULT, DEFAULT_RESISTANCE_OHM))
    }
}

fn valid(value: f32, min: f32, max: f32) -> bool {
    value.is_finite() && (min..=max).contains(&value)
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

    use super::{
        KeelConfigImage, KeelConfigSchema, KeelCustomConfig, VESC_TOOL_CONFIG_LEN,
        VESC_TOOL_DEFAULT_CONFIG, decode_image, decode_vesc_tool_config, encode_image,
        encode_vesc_tool_config, load_or_calibrate, persist,
    };
    use alloc::format;
    use vescpkg_rs::{
        BatteryCellCount, Current, EepromWord, EepromWordOffset, InputCurrentLimit, InputVoltage,
        MotorCurrentLimit, StatefulCustomConfigCallback, Voltage, test_support::FirmwareTest,
    };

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
        let (config, _, _) = load_or_calibrate(*fw.firmware(), fw.effects());
        assert!((config.min_v - 62.0).abs() < 1e-6);
        assert!((config.max_v - 88.0).abs() < 1e-6);
        assert!((config.drive_a - 60.0).abs() < 1e-6);
        assert!((config.brake_a - 60.0).abs() < 1e-6);
        assert!((config.discharge_a - 75.0).abs() < 1e-6);
        assert!((config.charge_a - 12.0).abs() < 1e-6);
        assert!(config.drive_a <= 60.0 && config.brake_a <= 60.0);
    }

    #[test]
    fn firmware_settings_scale_a_15s_pack() {
        let fw = set_pack_settings(FirmwareTest::new(), 15, 46.0, 65.0);
        let (config, _, _) = load_or_calibrate(*fw.firmware(), fw.effects());
        assert!((config.min_v - 46.0).abs() < 1e-6);
        assert!((config.max_v - 65.0).abs() < 1e-6);
    }

    #[test]
    fn stored_keel_image_takes_precedence_over_firmware_calibration() {
        let fw = FirmwareTest::new();
        let stored = super::super::Config {
            min_v: 50.0,
            max_v: 70.0,
            drive_a: 30.0,
            ..super::super::Config::default()
        };
        assert!(persist(*fw.firmware(), fw.effects(), stored, 0.05));
        let fw = set_pack_settings(fw, 20, 62.0, 88.0).with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(90.0)),
            MotorCurrentLimit::new(Current::from_amps(-80.0)),
        );
        let (config, _, _) = load_or_calibrate(*fw.firmware(), fw.effects());
        assert!((config.min_v - 50.0).abs() < 1e-6);
        assert!((config.max_v - 70.0).abs() < 1e-6);
        assert!((config.drive_a - 30.0).abs() < 1e-6);
    }

    #[test]
    fn keel_image_round_trips_and_foreign_images_are_ignored() {
        let cfg = super::super::Config::default();
        let image = encode_image(cfg, 0.073);
        let (decoded, resistance) = decode_image(&image).unwrap();
        assert_eq!(decoded.drive_a.to_bits(), cfg.drive_a.to_bits());
        assert!((resistance - 0.073).abs() < f32::EPSILON);
        let mut foreign = image;
        foreign[..4].copy_from_slice(b"FOB1");
        assert!(decode_image(&foreign).is_none());
    }

    #[test]
    fn keel_image_round_trips_zero_and_vesc_charge_limits() {
        for charge_a in [0.0, 0.5, 40.0] {
            let config = super::super::Config {
                charge_a,
                drive_a: 41.0,
                min_v: 46.5,
                ..super::super::Config::default()
            };
            let image = encode_image(config, 0.05);
            let (decoded, _) = decode_image(&image)
                .expect("every runtime-accepted charge limit must survive a restart");
            assert_eq!(decoded.charge_a.to_bits(), charge_a.to_bits());
            assert_eq!(decoded.drive_a.to_bits(), 41.0_f32.to_bits());
            assert_eq!(decoded.min_v.to_bits(), 46.5_f32.to_bits());

            let fw = FirmwareTest::new();
            assert!(persist(*fw.firmware(), fw.effects(), config, 0.05));
            let (restored, _, persisted) = load_or_calibrate(*fw.firmware(), fw.effects());
            assert!(persisted);
            assert_eq!(restored.charge_a.to_bits(), charge_a.to_bits());
            assert_eq!(restored.drive_a.to_bits(), 41.0_f32.to_bits());
            assert_eq!(restored.min_v.to_bits(), 46.5_f32.to_bits());
        }
    }

    #[test]
    fn charge_limits_reject_corrupt_nan_and_negative_values_in_both_images() {
        let mut corrupt = encode_image(super::super::Config::default(), 0.05);
        corrupt[60] ^= 1;
        assert!(decode_image(&corrupt).is_none());

        for charge_a in [f32::NAN, -0.5] {
            let config = super::super::Config {
                charge_a,
                ..super::super::Config::default()
            };
            assert!(decode_image(&encode_image(config, 0.05)).is_none());
            assert!(decode_vesc_tool_config(&encode_vesc_tool_config(config, 0.05)).is_none());
        }

        for charge_a in [0.0, 0.5] {
            let config = super::super::Config {
                charge_a,
                ..super::super::Config::default()
            };
            let image = encode_image(config, 0.05);
            assert_eq!(
                decode_image(&image).unwrap().0.charge_a.to_bits(),
                charge_a.to_bits()
            );
            let tool = encode_vesc_tool_config(config, 0.05);
            assert_eq!(
                decode_vesc_tool_config(&tool).unwrap().0.charge_a.to_bits(),
                charge_a.to_bits()
            );
        }
    }

    #[test]
    fn default_image_is_a_valid_keel_configuration() {
        let bytes = KeelCustomConfig::default_config().as_bytes();
        assert_eq!(&bytes[..4], &VESC_TOOL_DEFAULT_CONFIG[..4]);
        let (config, resistance) = super::decode_vesc_tool_config(bytes).expect("valid defaults");
        assert_eq!(config.drive_a.to_bits(), 55.0_f32.to_bits());
        assert_eq!(resistance.to_bits(), 0.05_f32.to_bits());
    }

    #[test]
    fn vesc_tool_default_bytes_match_encoder_and_round_trip() {
        assert_eq!(
            KeelCustomConfig::default_config().as_bytes(),
            &encode_vesc_tool_config(super::super::Config::default(), 0.05)
        );

        let config = super::super::Config {
            drive_a: 42.0,
            min_v: 48.0,
            max_v: 72.0,
            ..super::super::Config::default()
        };
        let bytes = encode_vesc_tool_config(config, 0.073);
        let (decoded, resistance) = decode_vesc_tool_config(&bytes).expect("valid config");
        assert_eq!(decoded.drive_a.to_bits(), config.drive_a.to_bits());
        assert_eq!(decoded.min_v.to_bits(), config.min_v.to_bits());
        assert_eq!(decoded.max_v.to_bits(), config.max_v.to_bits());
        assert_eq!(resistance.to_bits(), 0.073_f32.to_bits());

        let mut wrong_signature = bytes;
        wrong_signature[0] ^= 1;
        assert!(decode_vesc_tool_config(&wrong_signature).is_none());

        let out_of_range = encode_vesc_tool_config(
            super::super::Config {
                drive_a: 201.0,
                ..super::super::Config::default()
            },
            0.05,
        );
        assert!(decode_vesc_tool_config(&out_of_range).is_none());
    }

    #[test]
    fn xml_boundary_values_round_trip_through_both_formats() {
        let config = super::super::Config {
            drive_a: 1.0,
            brake_a: 1.0,
            discharge_a: 1.0,
            charge_a: 1.0,
            min_v: 50.0,
            max_v: 54.0,
            ..super::super::Config::default()
        };
        let resistance = 0.005;

        let (image_config, image_resistance) =
            decode_image(&encode_image(config, resistance)).expect("valid KL02 boundaries");
        let tool_bytes = encode_vesc_tool_config(config, resistance);
        let (tool_config, tool_resistance) =
            decode_vesc_tool_config(&tool_bytes).expect("valid VESC Tool boundaries");

        assert!(image_config == config);
        assert!(tool_config == config);
        assert_eq!(image_resistance.to_bits(), resistance.to_bits());
        assert_eq!(tool_resistance.to_bits(), resistance.to_bits());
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
        let stored = super::super::Config {
            drive_a: 41.0,
            min_v: 50.0,
            max_v: 75.0,
            ..super::super::Config::default()
        };
        assert!(persist(*fw.firmware(), fw.effects(), stored, 0.061));
        fw.with_effects(|effects| {
            assert_eq!(
                fw.firmware().eeprom().with_effects(effects).read(zero),
                Some(sentinel)
            );
        });
        let (loaded, resistance, persisted) = load_or_calibrate(*fw.firmware(), fw.effects());
        assert!(persisted);
        assert_eq!(loaded.drive_a.to_bits(), stored.drive_a.to_bits());
        assert_eq!(loaded.min_v.to_bits(), stored.min_v.to_bits());
        assert_eq!(loaded.max_v.to_bits(), stored.max_v.to_bits());
        assert_eq!(resistance.to_bits(), 0.061_f32.to_bits());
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
        let config = super::super::Config {
            drive_a: 201.0,
            ..super::super::Config::default()
        };
        assert!(decode_image(&encode_image(config, 0.05)).is_none());
    }
}
