//! Keel-owned persistent configuration image. This format is deliberately
//! independent of firmware and other packages' EEPROM layouts.

use keel_core::ride::{BoardParams, EquilibriumMode};
use vescpkg_rs::{Firmware, FirmwareEffects};

const IMAGE_LEN: usize = 64;

pub(crate) fn encode_image(config: super::Config, resistance_ohm: f32) -> [u8; IMAGE_LEN] {
    let mut image = [0; IMAGE_LEN];
    image[..4].copy_from_slice(b"KL02");
    image[4] = 1;
    image[5] = match config.board.mode {
        EquilibriumMode::Physical => 0,
        EquilibriumMode::Integral => 1,
    };
    image[6..8].copy_from_slice(&config.board.pole_pairs.to_le_bytes());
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
    for (index, value) in values.into_iter().enumerate() {
        let offset = 8 + index * 4;
        image[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }
    let crc = crc32(&image[..60]);
    image[60..64].copy_from_slice(&crc.to_le_bytes());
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
    let mut values = [0_f32; 12];
    for (index, value) in values.iter_mut().enumerate() {
        let offset = 8 + index * 4;
        *value = f32::from_le_bytes(bytes[offset..offset + 4].try_into().ok()?);
    }
    let board = BoardParams {
        radius_m: values[0],
        kt_nm_per_a: values[1],
        mass_kg: values[2],
        wheel_inertia_kg_m2: values[3],
        posture_gain_deg_per_grade: values[4],
        pole_pairs,
        mode,
    }
    .validate()?;
    let (drive_a, brake_a, discharge_a, charge_a, min_v, max_v, resistance) = (
        values[5], values[6], values[7], values[8], values[9], values[10], values[11],
    );
    if !valid(drive_a, 0.0, 200.0)
        || !valid(brake_a, 0.0, 200.0)
        || !valid(discharge_a, 0.0, 200.0)
        || !valid(charge_a, 0.0, 200.0)
        || !valid(min_v, 1.0, 150.0)
        || !valid(max_v, 1.0, 150.0)
        || min_v >= max_v
        || !valid(resistance, 0.005, 0.5)
    {
        return None;
    }
    Some((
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
    ))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub(crate) fn load_or_calibrate(fw: Firmware, effects: &FirmwareEffects) -> (super::Config, f32) {
    if let Ok(image) = fw.eeprom().with_effects(effects).read_image::<IMAGE_LEN>()
        && let Some(config) = decode_image(&image)
    {
        return config;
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
    if let Some(board) = config.board.validate() {
        config.board = board;
    } else {
        config.board = BoardParams::pint();
    }
    (config, resistance)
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
        .write_signature_committed_image(&image)
        .is_ok()
}

fn valid(value: f32, min: f32, max: f32) -> bool {
    value.is_finite() && value > min && value <= max
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0_u32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0_u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::{decode_image, encode_image};

    #[test]
    fn keel_image_round_trips_and_foreign_images_are_ignored() {
        let cfg = super::super::Config::default();
        let image = encode_image(cfg, 0.073);
        let (decoded, resistance) = decode_image(&image).unwrap();
        assert_eq!(decoded.drive_a, cfg.drive_a);
        assert!((resistance - 0.073).abs() < f32::EPSILON);
        let mut foreign = image;
        foreign[..4].copy_from_slice(b"FOB1");
        assert!(decode_image(&foreign).is_none());
    }
}
