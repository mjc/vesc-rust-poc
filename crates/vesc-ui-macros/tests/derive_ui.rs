//! Integration tests for `ConfigUi` and `RealtimeUi` derive macros.

#![allow(dead_code)]

use vesc_ui_macros::{ConfigUi, RealtimeUi};
use vesc_ui_schema::{
    ConfigUiSchema, Endianness, ProtocolSpec, RealtimeUiSchema, UI_SCHEMA_VERSION, UiMetadata,
    UiPackage, UiScreen, UiSection, UiWidget,
};

#[derive(ConfigUi)]
#[vesc_ui(read_id = 10, write_id = 11, endian = "le")]
struct Settings {
    #[vesc_ui(default = true)]
    enabled: bool,
    #[vesc_ui(
        label = "Top Speed",
        unit = "kph",
        min = 0,
        max = 80,
        step = 0.5,
        default = 42
    )]
    max_speed_kph: u8,
    #[vesc_ui(scale = 10.0, min = -10, max = 10, default = 1.5)]
    offset: i16,
    temperature: f32,
    #[vesc_ui(enum_variants = "Off,Normal,Sport", default = 1)]
    mode: u8,
    #[vesc_ui(help = "Active braking")]
    brake: bool,
}

#[derive(RealtimeUi)]
#[vesc_ui(id = 20, poll_ms = 250)]
struct Telemetry {
    #[vesc_ui(unit = "V", decimals = 2, min = 0, max = 100)]
    voltage: f32,
    #[vesc_ui(scale = 100.0, decimals = 1)]
    speed: i16,
    #[vesc_ui(enum_variants = "Idle,Running")]
    state: u8,
}

#[test]
fn config_ui_derives_exact_packed_protocol() {
    let protocol = Settings::config_protocol();
    assert_eq!(protocol.read_command_id, 10);
    assert_eq!(protocol.write_command_id, 11);
    assert_eq!(protocol.endianness, Endianness::Little);
    assert_eq!(protocol.payload_len, 10);
    assert_eq!(
        protocol
            .fields
            .iter()
            .map(|field| field.offset)
            .collect::<Vec<_>>(),
        [0, 1, 2, 4, 8, 9]
    );
    assert_eq!(protocol.fields[0].wire_type, vesc_ui_schema::WireType::Bool);
    assert_eq!(protocol.fields[1].wire_type, vesc_ui_schema::WireType::U8);
    assert_eq!(protocol.fields[1].label, "Top Speed");
    assert_eq!(protocol.fields[1].unit.as_deref(), Some("kph"));
    assert_eq!(
        protocol.fields[1]
            .range
            .as_ref()
            .and_then(|range| range.step),
        Some(0.5)
    );
    assert_eq!(
        protocol.fields[2].wire_type,
        vesc_ui_schema::WireType::ScaledI16 { scale: 10.0 }
    );
    assert_eq!(protocol.fields[3].wire_type, vesc_ui_schema::WireType::F32);
    assert_eq!(
        protocol.fields[4].wire_type,
        vesc_ui_schema::WireType::Enum {
            variants: vec![
                vesc_ui_schema::EnumVariant {
                    value: 0,
                    id: "off".into(),
                    label: "Off".into()
                },
                vesc_ui_schema::EnumVariant {
                    value: 1,
                    id: "normal".into(),
                    label: "Normal".into()
                },
                vesc_ui_schema::EnumVariant {
                    value: 2,
                    id: "sport".into(),
                    label: "Sport".into()
                },
            ]
        }
    );
    assert_eq!(protocol.fields[5].help.as_deref(), Some("Active braking"));
}

#[test]
fn realtime_ui_derives_and_validates_package() {
    let config = Settings::config_protocol();
    let realtime = Telemetry::realtime_protocol();
    assert_eq!(realtime.command_id, 20);
    assert_eq!(realtime.poll_interval_ms, 250);
    assert_eq!(realtime.payload_len, 7);
    assert_eq!(
        realtime
            .fields
            .iter()
            .map(|field| field.offset)
            .collect::<Vec<_>>(),
        [0, 4, 6]
    );
    assert_eq!(
        realtime.fields[1].wire_type,
        vesc_ui_schema::WireType::ScaledI16 { scale: 100.0 }
    );
    assert_eq!(realtime.fields[1].decimals, Some(1));
    assert!(
        UiPackage {
            schema_version: UI_SCHEMA_VERSION,
            metadata: UiMetadata {
                package_id: "demo".into(),
                title: "Demo".into(),
                version: "1".into(),
                fullscreen: false,
                description: None
            },
            protocol: ProtocolSpec {
                app_magic: None,
                config: Some(config),
                realtime: Some(realtime)
            },
            screens: vec![UiScreen {
                id: "main".into(),
                title: "Main".into(),
                sections: vec![UiSection {
                    id: "settings".into(),
                    title: "Settings".into(),
                    widgets: vec![
                        UiWidget::Toggle {
                            id: "enabled_control".into(),
                            field: "enabled".into(),
                            label: None
                        },
                        UiWidget::Slider {
                            id: "speed_control".into(),
                            field: "max_speed_kph".into(),
                            label: None,
                            min: 0.0,
                            max: 80.0,
                            step: 0.5,
                            unit: Some("kph".into())
                        },
                        UiWidget::Readout {
                            id: "voltage_readout".into(),
                            field: "voltage".into(),
                            label: None,
                            unit: Some("V".into()),
                            decimals: Some(2)
                        },
                    ]
                }]
            }],
        }
        .validate()
        .is_ok()
    );
}
