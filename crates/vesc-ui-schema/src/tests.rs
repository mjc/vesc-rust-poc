use super::*;
use SchemaError as E;

fn mode() -> WireType {
    WireType::Enum {
        variants: vec![
            EnumVariant {
                value: 0,
                id: "eco".into(),
                label: "Eco".into(),
            },
            EnumVariant {
                value: 1,
                id: "sport".into(),
                label: "Sport".into(),
            },
        ],
    }
}

fn setting(id: &str, offset: usize, wire_type: WireType, value: FieldDefault) -> ConfigField {
    ConfigField {
        id: id.into(),
        label: id.into(),
        wire_type,
        offset,
        unit: None,
        range: None,
        default_value: Some(value),
        help: None,
    }
}

fn package() -> UiPackage {
    let mut limit = setting(
        "limit",
        0,
        WireType::ScaledI16 { scale: 10.0 },
        FieldDefault::Float(2.5),
    );
    limit.range = Some(NumericRange {
        min: 0.0,
        max: 10.0,
        step: Some(0.5),
    });
    let config = ConfigProtocol {
        read_command_id: 1,
        write_command_id: 2,
        endianness: Endianness::Big,
        payload_len: 5,
        fields: vec![
            limit,
            setting("enabled", 2, WireType::Bool, FieldDefault::Bool(true)),
            setting("mode", 3, mode(), FieldDefault::Enum(1)),
            setting("count", 4, WireType::U8, FieldDefault::Int(255)),
        ],
    };
    let realtime = RealtimeProtocol {
        command_id: 1,
        poll_interval_ms: 20,
        endianness: Endianness::Little,
        payload_len: 5,
        fields: vec![
            RealtimeField {
                id: "speed".into(),
                label: "Speed".into(),
                wire_type: WireType::F32,
                offset: 0,
                unit: Some("km/h".into()),
                range: None,
                decimals: Some(1),
            },
            RealtimeField {
                id: "enabled".into(),
                label: "Running".into(),
                wire_type: WireType::Bool,
                offset: 4,
                unit: None,
                range: None,
                decimals: None,
            },
        ],
    };
    UiPackage {
        schema_version: UI_SCHEMA_VERSION,
        metadata: UiMetadata {
            package_id: "_drive2".into(),
            title: "Drive".into(),
            version: "1".into(),
            fullscreen: false,
            description: None,
        },
        protocol: ProtocolSpec {
            app_magic: Some(vec![0, 255]),
            config: Some(config),
            realtime: Some(realtime),
        },
        screens: vec![UiScreen {
            id: "main".into(),
            title: "Main".into(),
            sections: vec![UiSection {
                id: "drive".into(),
                title: "Drive".into(),
                widgets: sample_widgets(),
            }],
        }],
    }
}

fn config(p: &mut UiPackage) -> &mut ConfigProtocol {
    p.protocol.config.as_mut().unwrap()
}
fn realtime(p: &mut UiPackage) -> &mut RealtimeProtocol {
    p.protocol.realtime.as_mut().unwrap()
}
fn widgets(p: &mut UiPackage) -> &mut Vec<UiWidget> {
    &mut p.screens[0].sections[0].widgets
}
fn rejects(change: impl FnOnce(&mut UiPackage)) -> E {
    let mut p = package();
    change(&mut p);
    p.validate().unwrap_err()
}

#[test]
fn full_json_round_trip() {
    let raw = package();
    let checked = ValidatedUiPackage::try_from(raw.clone()).unwrap();
    assert_eq!(checked.package(), &raw);
    let json = checked.to_json_pretty().unwrap();
    assert_eq!(UiPackage::validate_json(&json).unwrap(), checked);
    assert!(matches!(
        ValidatedUiPackage::from_json_str("{"),
        Err(SchemaLoadError::Json(_))
    ));
    let mut invalid = raw;
    invalid.screens.clear();
    assert!(matches!(
        UiPackage::validate_json(&serde_json::to_string(&invalid).unwrap()),
        Err(SchemaLoadError::Validation(E::EmptyScreens))
    ));
}

#[test]
fn hierarchy() {
    assert_eq!(rejects(|p| p.schema_version = 2), E::UnsupportedVersion(2));
    assert_eq!(rejects(|p| p.screens.clear()), E::EmptyScreens);
    assert!(matches!(
        rejects(|p| p.screens[0].sections.clear()),
        E::EmptySections(_)
    ));
    assert!(matches!(
        rejects(|p| widgets(p).clear()),
        E::EmptyWidgets(_)
    ));
    assert!(matches!(
        rejects(|p| p.screens.push(p.screens[0].clone())),
        E::DuplicateScreen(_)
    ));
    assert!(matches!(
        rejects(|p| {
            let sections = &mut p.screens[0].sections;
            sections.push(sections[0].clone());
        }),
        E::DuplicateSection(_)
    ));
    assert!(matches!(
        rejects(|p| {
            let mut other = p.screens[0].clone();
            other.id = "other".into();
            p.screens.push(other);
        }),
        E::DuplicateWidget(_)
    ));
}

#[test]
fn names_and_labels() {
    for bad in ["", "2fast", "a b", "a-b", "é"] {
        assert!(matches!(
            rejects(|p| p.metadata.package_id = bad.into()),
            E::InvalidIdentifier(_)
        ));
    }
    assert!(matches!(
        rejects(|p| p.screens[0].id.clear()),
        E::InvalidIdentifier(_)
    ));
    assert!(matches!(
        rejects(|p| p.screens[0].sections[0].id.clear()),
        E::InvalidIdentifier(_)
    ));
    assert!(matches!(
        rejects(|p| config(p).fields[0].id.clear()),
        E::InvalidIdentifier(_)
    ));
    assert!(matches!(
        rejects(|p| p.metadata.title = "  ".into()),
        E::EmptyText(_)
    ));
    assert!(matches!(
        rejects(|p| realtime(p).fields[0].label.clear()),
        E::EmptyText(_)
    ));
    assert!(matches!(
        rejects(
            |p| if let UiWidget::Toggle { label, .. } = &mut widgets(p)[1] {
                *label = Some(String::new());
            }
        ),
        E::EmptyText(_)
    ));
    assert!(matches!(
        rejects(
            |p| if let UiWidget::StatusBanner { title, .. } = &mut widgets(p)[5] {
                title.clear();
            }
        ),
        E::EmptyText(_)
    ));
    assert!(matches!(
        rejects(
            |p| if let UiWidget::StatusBanner { id, .. } = &mut widgets(p)[5] {
                id.clear();
            }
        ),
        E::InvalidIdentifier(_)
    ));
}

#[test]
fn commands_and_layouts() {
    assert_eq!(
        rejects(|p| config(p).read_command_id = 2),
        E::CommandCollision(2)
    );
    assert_eq!(
        rejects(|p| realtime(p).command_id = 2),
        E::CommandCollision(2)
    );
    for ms in [0, 19, 60_001, u16::MAX] {
        assert_eq!(
            rejects(|p| realtime(p).poll_interval_ms = ms),
            E::InvalidPollInterval(ms)
        );
    }
    assert!(matches!(
        rejects(|p| config(p).fields[1].id = "limit".into()),
        E::DuplicateConfigField(_)
    ));
    assert!(matches!(
        rejects(|p| realtime(p).fields[1].id = "speed".into()),
        E::DuplicateRealtimeField(_)
    ));
    assert!(matches!(
        rejects(|p| config(p).fields[1].offset = 1),
        E::OverlappingFields(..)
    ));
    assert!(matches!(
        rejects(|p| realtime(p).fields[1].offset = 3),
        E::OverlappingFields(..)
    ));
    assert!(matches!(
        rejects(|p| config(p).fields[0].offset = usize::MAX),
        E::FieldOutOfBounds(_)
    ));
    assert!(matches!(
        rejects(|p| realtime(p).payload_len = 4),
        E::FieldOutOfBounds(_)
    ));
}

fn bad_enum(change: impl FnOnce(&mut Vec<EnumVariant>)) -> E {
    rejects(|p| {
        if let WireType::Enum { variants } = &mut config(p).fields[2].wire_type {
            change(variants);
        }
    })
}
#[test]
fn enum_domain() {
    assert!(matches!(bad_enum(Vec::clear), E::InvalidEnumSize(_)));
    assert!(matches!(
        bad_enum(|v| v.resize(256, v[0].clone())),
        E::InvalidEnumSize(_)
    ));
    assert!(matches!(
        bad_enum(|v| v[0].value = 1),
        E::DuplicateEnumValue(_)
    ));
    assert!(matches!(
        bad_enum(|v| v[1].value = 2),
        E::InvalidEnumValue(_)
    ));
    assert!(matches!(
        bad_enum(|v| v[0].id = "sport".into()),
        E::DuplicateEnumId(_)
    ));
    assert!(matches!(
        bad_enum(|v| v[0].id.clear()),
        E::InvalidIdentifier(_)
    ));
    assert!(matches!(bad_enum(|v| v[0].label.clear()), E::EmptyText(_)));
}

#[test]
fn defaults_and_scales() {
    for scale in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for ty in [WireType::ScaledI16 { scale }, WireType::ScaledI32 { scale }] {
            assert!(matches!(
                rejects(|p| config(p).fields[0].wire_type = ty),
                E::InvalidScale(_)
            ));
        }
    }
    for (index, value) in [
        (0, FieldDefault::Float(11.0)),
        (0, FieldDefault::Float(f64::NAN)),
        (0, FieldDefault::Int(1)),
        (1, FieldDefault::Int(0)),
        (2, FieldDefault::Enum(2)),
        (3, FieldDefault::Int(-1)),
        (3, FieldDefault::Int(256)),
        (3, FieldDefault::Bool(true)),
    ] {
        assert!(matches!(
            rejects(|p| config(p).fields[index].default_value = Some(value)),
            E::InvalidDefault(_)
        ));
    }
}

#[test]
fn numeric_constraints() {
    for (min, max, step) in [
        (0.0, 0.0, 1.0),
        (2.0, 1.0, 1.0),
        (f64::NAN, 1.0, 1.0),
        (0.0, f64::INFINITY, 1.0),
        (0.0, 1.0, 0.0),
        (0.0, 1.0, 2.0),
        (0.0, 1.0, f64::NAN),
    ] {
        assert!(matches!(
            rejects(|p| config(p).fields[0].range = Some(NumericRange {
                min,
                max,
                step: Some(step)
            })),
            E::InvalidRange(_)
        ));
        assert!(matches!(
            rejects(|p| {
                if let UiWidget::Slider {
                    min: a,
                    max: b,
                    step: c,
                    ..
                } = &mut widgets(p)[0]
                {
                    (*a, *b, *c) = (min, max, step);
                }
            }),
            E::InvalidRange(_)
        ));
    }
    assert!(matches!(
        rejects(
            |p| if let UiWidget::Slider { max, .. } = &mut widgets(p)[0] {
                *max = 11.0;
            }
        ),
        E::SliderOutOfRange(_)
    ));
    assert!(matches!(
        rejects(
            |p| if let UiWidget::BarGauge { min, .. } = &mut widgets(p)[4] {
                *min = 30.0;
            }
        ),
        E::InvalidRange(_)
    ));
    for threshold in [f64::NAN, -1.0, 31.0] {
        assert!(matches!(
            rejects(
                |p| if let UiWidget::BarGauge { warn_above, .. } = &mut widgets(p)[4] {
                    *warn_above = Some(threshold);
                }
            ),
            E::InvalidWarning(_)
        ));
    }
}

#[test]
fn binding_targets() {
    assert!(matches!(
        rejects(|p| p.protocol.config = None),
        E::UnknownConfigField(_)
    ));
    assert!(matches!(
        rejects(|p| p.protocol.realtime = None),
        E::UnknownRealtimeField(_)
    ));
    for (index, target) in [(0, "enabled"), (1, "mode"), (2, "limit"), (4, "enabled")] {
        assert!(matches!(
            rejects(|p| match &mut widgets(p)[index] {
                UiWidget::Slider { field, .. }
                | UiWidget::Toggle { field, .. }
                | UiWidget::Choice { field, .. }
                | UiWidget::BarGauge { field, .. } => *field = target.into(),
                _ => panic!("unexpected fixture widget"),
            }),
            E::IncompatibleBinding(_)
        ));
    }
}

fn sample_widgets() -> Vec<UiWidget> {
    vec![
        UiWidget::Slider {
            id: "set_limit".into(),
            field: "limit".into(),
            label: None,
            min: 0.0,
            max: 10.0,
            step: 0.5,
            unit: None,
        },
        UiWidget::Toggle {
            id: "switch".into(),
            field: "enabled".into(),
            label: Some("Enable".into()),
        },
        UiWidget::Choice {
            id: "select".into(),
            field: "mode".into(),
            label: None,
        },
        UiWidget::Readout {
            id: "state".into(),
            field: "enabled".into(),
            label: None,
            unit: None,
            decimals: None,
        },
        UiWidget::BarGauge {
            id: "gauge".into(),
            field: "speed".into(),
            label: None,
            min: 0.0,
            max: 30.0,
            warn_above: Some(25.0),
            unit: None,
        },
        UiWidget::StatusBanner {
            id: "info".into(),
            title: "Ready".into(),
            subtitle: None,
        },
    ]
}
