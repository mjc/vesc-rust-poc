use super::*;

extern crate alloc;
extern crate std;

use super::super::settings::{
    ConfigParseError, ElectricalLimits, KeelSettings, RawElectricalLimits, SettingsSource,
    VESC_TOOL_SIGNATURE_INPUT,
};
use alloc::{format, vec::Vec};
use keel_core::ride::BoardParams;
use std::io::Read as _;
use vescpkg_rs::{
    BatteryCellCount, Current, InputCurrentLimit, InputVoltage, MotorCurrentLimit,
    StatefulCustomConfigCallback, Voltage, test_support::FirmwareTest,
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
    let source = include_bytes!(concat!(env!("OUT_DIR"), "/config_xml.xml"));
    assert!(bytes.len() >= 4);
    assert_eq!(
        u32::from_be_bytes(bytes[..4].try_into().unwrap()),
        u32::try_from(source.len()).unwrap()
    );
    assert_eq!(bytes[4], 0x78);

    let mut decompressed = Vec::new();
    flate2::read::ZlibDecoder::new(&bytes[4..])
        .read_to_end(&mut decompressed)
        .expect("valid zlib config_xml stream");
    assert_eq!(decompressed, source);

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
    let field_order = [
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
    ];
    assert_eq!(crate::settings::VESC_TOOL_FIELD_NAMES, field_order);
    let mut cursor = 0;
    for name in field_order {
        let token = format!("<ser>{name}</ser>");
        let start = xml[cursor..]
            .find(&token)
            .expect("field appears in generated serialization order");
        cursor += start + token.len();
    }
    assert!(xml.contains("<wheel_inertia_kg_m2><longName>Wheel Inertia</longName><type>1</type><transmittable>1</transmittable><valDouble>0.06</valDouble>"));
    assert_eq!(VESC_TOOL_SIGNATURE_INPUT, b"equilibrium_mode40PhysicalIntegralpole_pairs23radius_m19kt_nm_per_a19mass_kg19wheel_inertia_kg_m219posture_gain_deg_per_grade19drive_a19brake_a19discharge_a19charge_a19min_v19max_v19resistance_ohm19");
    for expected_default in [
        "<equilibrium_mode><longName>Equilibrium Mode</longName><type>4</type><transmittable>1</transmittable><valInt>0</valInt>",
        "<pole_pairs><longName>Pole Pairs</longName><type>2</type><transmittable>1</transmittable><valInt>15</valInt>",
        "<radius_m><longName>Wheel Radius</longName><type>1</type><transmittable>1</transmittable><valDouble>0.1325</valDouble>",
        "<kt_nm_per_a><longName>Motor Torque Constant</longName><type>1</type><transmittable>1</transmittable><valDouble>0.62775</valDouble>",
        "<mass_kg><longName>Board Mass</longName><type>1</type><transmittable>1</transmittable><valDouble>80.28585</valDouble>",
        "<wheel_inertia_kg_m2><longName>Wheel Inertia</longName><type>1</type><transmittable>1</transmittable><valDouble>0.06</valDouble>",
        "<posture_gain_deg_per_grade><longName>Posture Gain</longName><type>1</type><transmittable>1</transmittable><valDouble>0</valDouble>",
        "<drive_a><longName>Drive Current</longName><type>1</type><transmittable>1</transmittable><valDouble>55</valDouble>",
        "<brake_a><longName>Brake Current</longName><type>1</type><transmittable>1</transmittable><valDouble>35</valDouble>",
        "<discharge_a><longName>Discharge Current</longName><type>1</type><transmittable>1</transmittable><valDouble>22</valDouble>",
        "<charge_a><longName>Charge Current</longName><type>1</type><transmittable>1</transmittable><valDouble>6</valDouble>",
        "<min_v><longName>Minimum Voltage</longName><type>1</type><transmittable>1</transmittable><valDouble>45</valDouble>",
        "<max_v><longName>Maximum Voltage</longName><type>1</type><transmittable>1</transmittable><valDouble>66</valDouble>",
        "<resistance_ohm><longName>Motor Resistance</longName><type>1</type><transmittable>1</transmittable><valDouble>0.05</valDouble>",
    ] {
        assert!(
            xml.contains(expected_default),
            "missing generated default {expected_default}"
        );
    }
}

#[test]
fn default_tool_and_kl02_images_match_independent_golden_records() {
    const TOOL_GOLDEN: &str = "4f6e696c00000f3e07ae143f20b43942a0925b3d75c28f00000000425c0000420c000041b0000040c0000042340000428400003d4ccccd";
    const KL02_GOLDEN: &str = "4b4c303201000f0014ae073e39b4203f5b92a0428fc2753d0000000000005c4200000c420000b0410000c0400000344200008442cdcc4c3d00000000c6e1c210";
    let tool = encode_vesc_tool_config(KeelSettings::DEFAULT);
    let kl02 = encode_image(KeelSettings::DEFAULT);
    assert_eq!(tool.as_slice(), decode_hex(TOOL_GOLDEN));
    assert_eq!(kl02.as_slice(), decode_hex(KL02_GOLDEN));
}

fn decode_hex(value: &str) -> Vec<u8> {
    value
        .as_bytes()
        .chunks_exact(2)
        .map(|pair| {
            let high = char::from(pair[0]).to_digit(16).expect("golden hex");
            let low = char::from(pair[1]).to_digit(16).expect("golden hex");
            u8::try_from(high * 16 + low).expect("golden byte")
        })
        .collect()
}

#[test]
fn interrupted_keel_saves_preserve_other_packages_and_firmware_settings() {
    // Float Out Boy uses the first 320 bytes. Protect the full prefix before
    // KL02 as well, so moving either end of the reserved region is visible.
    let prefix: [u8; 448] = core::array::from_fn(|i| i.to_le_bytes()[0].wrapping_add(37));
    let previous = settings_with(
        RawElectricalLimits {
            drive_a: 41.0,
            min_v: 50.0,
            max_v: 75.0,
            ..default_raw_limits()
        },
        0.061,
    );
    let next = settings_with(default_raw_limits(), 0.091);
    for failed_write in 0..=16 {
        let fw = set_pack_settings(FirmwareTest::new(), 15, 46.0, 65.0);
        fw.set_raw_float_setting(vescpkg_rs::FirmwareFloatSetting::ImuRotationPitch, 2.5);
        fw.clear_settings_write_observations();
        let read_settings = || {
            let settings = fw.settings();
            (
                settings.imu_rotation_pitch(),
                settings.battery_cut_end_voltage(),
                settings.input_voltage_max(),
            )
        };
        let original = read_settings();
        let storage = fw.eeprom().with_effects(fw.effects());
        storage.write_image(&prefix).unwrap();
        assert!(persist(*fw.firmware(), fw.effects(), previous));
        assert_eq!(storage.read_image::<448>().unwrap(), prefix);

        // One invalidation, fifteen payload writes, then the signature.
        fw.fail_eeprom_write_after(failed_write);
        assert!(!persist(*fw.firmware(), fw.effects(), next));
        let cold = load_or_calibrate(*fw.firmware(), fw.effects());
        if failed_write == 0 {
            assert_eq!(cold.source, SettingsSource::Persisted);
            assert_eq!(cold.settings, previous);
        } else {
            assert_eq!(cold.source, SettingsSource::Calibrated);
        }
        assert_eq!(storage.read_image::<448>().unwrap(), prefix);

        assert!(persist(*fw.firmware(), fw.effects(), next));
        let recovered = load_or_calibrate(*fw.firmware(), fw.effects());
        assert_eq!(recovered.source, SettingsSource::Persisted);
        assert_eq!(recovered.settings, next);
        assert_eq!(storage.read_image::<448>().unwrap(), prefix);
        assert_eq!(read_settings(), original);
        assert_eq!(fw.float_setting_write_count(), 0);
        assert_eq!(fw.settings_store_count(), 0);
    }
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
    let xml =
        core::str::from_utf8(include_bytes!(concat!(env!("OUT_DIR"), "/config_xml.xml"))).unwrap();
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
