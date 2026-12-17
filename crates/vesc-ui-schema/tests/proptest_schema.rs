//! Generated packages exercise the public validation boundary.
use proptest::prelude::*;
use vesc_ui_schema::{
    ConfigField, ConfigProtocol, Endianness, ProtocolSpec, SchemaError, UI_SCHEMA_VERSION,
    UiMetadata, UiPackage, UiScreen, UiSection, UiWidget, ValidatedUiPackage, WireType,
};

fn packages() -> impl Strategy<Value = UiPackage> {
    (
        "[a-zA-Z_][a-zA-Z_0-9]{0,24}",
        any::<bool>(),
        any::<bool>(),
        0usize..1024,
        1u16..=255,
        proptest::collection::vec(any::<u8>(), 0..32),
    )
        .prop_map(|(id, fullscreen, big, offset, limit, magic)| {
            let field = |name: &str, wire_type, offset| ConfigField {
                id: name.into(),
                label: name.into(),
                wire_type,
                offset,
                unit: None,
                range: None,
                default_value: None,
                help: None,
            };
            let config = ConfigProtocol {
                read_command_id: 0,
                write_command_id: 1,
                endianness: if big {
                    Endianness::Big
                } else {
                    Endianness::Little
                },
                payload_len: offset + 5,
                fields: vec![
                    field("number", WireType::U32, offset),
                    field("flag", WireType::Bool, offset + 4),
                ],
            };
            let slider = UiWidget::Slider {
                id: "slider".into(),
                field: "number".into(),
                label: None,
                min: 0.0,
                max: f64::from(limit),
                step: 0.5,
                unit: None,
            };
            UiPackage {
                schema_version: UI_SCHEMA_VERSION,
                metadata: UiMetadata {
                    package_id: id,
                    title: "Settings".into(),
                    version: "1".into(),
                    fullscreen,
                    description: None,
                },
                protocol: ProtocolSpec {
                    app_magic: Some(magic),
                    config: Some(config),
                    realtime: None,
                },
                screens: vec![UiScreen {
                    id: "settings".into(),
                    title: "Settings".into(),
                    sections: vec![UiSection {
                        id: "controls".into(),
                        title: "Controls".into(),
                        widgets: vec![slider],
                    }],
                }],
            }
        })
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 128,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    #[test]
    fn valid_round_trip(package in packages()) {
        let checked = package.clone().validate().unwrap();
        let json = checked.to_json_pretty().unwrap();
        let loaded = ValidatedUiPackage::from_json_str(&json).unwrap();
        prop_assert_eq!(loaded.package(), &package);
    }

    #[test]
    fn overlapping_bytes(mut package in packages(), delta in 0usize..4) {
        let config = package.protocol.config.as_mut().unwrap();
        config.fields[1].offset = config.fields[0].offset + delta;
        prop_assert!(matches!(package.validate(), Err(SchemaError::OverlappingFields(..))));
    }

    #[test]
    fn truncated_payload(mut package in packages(), length in any::<usize>()) {
        let config = package.protocol.config.as_mut().unwrap();
        config.payload_len = length % config.payload_len;
        prop_assert!(matches!(package.validate(), Err(SchemaError::FieldOutOfBounds(_))));
    }

    #[test]
    fn wrong_widget_type(mut package in packages(), kind in 0..3u8) {
        let widget = &mut package.screens[0].sections[0].widgets[0];
        match kind {
            0 => if let UiWidget::Slider { field, .. } = widget {
                *field = "flag".into();
            },
            1 => *widget = UiWidget::Toggle {
                id: "toggle".into(), field: "number".into(), label: None,
            },
            _ => *widget = UiWidget::Choice {
                id: "choice".into(), field: "flag".into(), label: None,
            },
        }
        prop_assert!(matches!(package.validate(), Err(SchemaError::IncompatibleBinding(_))));
    }

    #[test]
    fn malformed_identifier(
        mut package in packages(),
        bad in prop_oneof![
            Just(String::new()),
            "[0-9][A-Za-z0-9_]{0,10}",
            "[a-z]{0,8}[ .!?-][a-z]{0,8}"
        ]
    ) {
        package.metadata.package_id = bad.clone();
        prop_assert_eq!(package.validate(), Err(SchemaError::InvalidIdentifier(bad)));
    }
}
