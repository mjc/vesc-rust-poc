use crate::{ProtocolSpec, UiPackage, UiWidget, WireType};
use qml_components::{ComponentKind as Kind, component_spec};
use std::{collections::BTreeMap, fmt::Write as _};

type Components = BTreeMap<String, String>;
type Result<T> = std::result::Result<T, serde_json::Error>;

pub(super) fn quote(text: &str) -> Result<String> {
    Ok(serde_json::to_string(text)?
        .replace('\u{2028}', "\\u2028")
        .replace('\u{2029}', "\\u2029"))
}

fn options(wire: &WireType) -> Result<String> {
    let mut labels = Vec::new();
    if let WireType::Enum { variants } = wire {
        let mut sorted = variants.iter().collect::<Vec<_>>();
        sorted.sort_by_key(|v| v.value);
        for variant in sorted {
            labels.push(quote(&variant.label)?);
        }
    }
    Ok(format!("[{}]", labels.join(", ")))
}

fn config<'a>(spec: &'a ProtocolSpec, field: &str) -> Option<&'a crate::ConfigField> {
    spec.config.as_ref()?.fields.iter().find(|f| f.id == field)
}
fn sample<'a>(spec: &'a ProtocolSpec, field: &str) -> Option<&'a crate::RealtimeField> {
    spec.realtime
        .as_ref()?
        .fields
        .iter()
        .find(|f| f.id == field)
}
fn setting_label(spec: &ProtocolSpec, field: &str, label: Option<&str>) -> Result<String> {
    quote(
        label
            .or_else(|| config(spec, field).map(|f| f.label.as_str()))
            .unwrap_or(field),
    )
}
fn telemetry(
    spec: &ProtocolSpec,
    field: &str,
    label: Option<&str>,
    unit: Option<&str>,
) -> Result<String> {
    let target = sample(spec, field);
    let name = quote(
        label
            .or_else(|| target.map(|f| f.label.as_str()))
            .unwrap_or(field),
    )?;
    let suffix = quote(
        unit.or_else(|| target.and_then(|f| f.unit.as_deref()))
            .unwrap_or_default(),
    )?;
    Ok(format!("label: {name}; unit: {suffix}"))
}
fn slider_props(
    spec: &ProtocolSpec,
    field: &str,
    label: Option<&str>,
    unit: Option<&str>,
    min: f64,
    max: f64,
    step: f64,
) -> Result<String> {
    let name = setting_label(spec, field, label)?;
    let unit = quote(
        unit.or_else(|| config(spec, field).and_then(|f| f.unit.as_deref()))
            .unwrap_or_default(),
    )?;
    let digits = step
        .to_string()
        .split_once('.')
        .map_or(0, |(_, s)| s.len().min(10));
    let key = quote(field)?;
    Ok(format!(
        "enabled: ui.loaded; label: {name}; unit: {unit}; minValue: {min}; maxValue: {max}; stepSize: {step}; decimals: {digits}; value: ui.loaded ? ui.configState[{key}] : {min}; onEdited: function(v) {{ ui.edit({key}, v) }}"
    ))
}

fn widget(w: &UiWidget, spec: &ProtocolSpec) -> Result<(Kind, String)> {
    Ok(match w {
        UiWidget::Slider {
            field,
            label,
            unit,
            min,
            max,
            step,
            ..
        } => (
            Kind::SliderRow,
            slider_props(
                spec,
                field,
                label.as_deref(),
                unit.as_deref(),
                *min,
                *max,
                *step,
            )?,
        ),
        UiWidget::Toggle { field, label, .. } => {
            let name = setting_label(spec, field, label.as_deref())?;
            let key = quote(field)?;
            (
                Kind::ToggleRow,
                format!(
                    "enabled: ui.loaded; label: {name}; checked: ui.loaded && ui.configState[{key}]; onToggled: function(v) {{ ui.edit({key}, v) }}"
                ),
            )
        }
        UiWidget::Choice { field, label, .. } => {
            let name = setting_label(spec, field, label.as_deref())?;
            let labels = config(spec, field)
                .map(|f| options(&f.wire_type))
                .transpose()?
                .unwrap_or_default();
            let key = quote(field)?;
            (
                Kind::ChoiceRow,
                format!(
                    "enabled: ui.loaded; label: {name}; options: {labels}; currentIndex: ui.loaded ? ui.configState[{key}] : -1; onSelected: function(v) {{ ui.edit({key}, v) }}"
                ),
            )
        }
        UiWidget::Readout {
            field,
            label,
            unit,
            decimals,
            ..
        } => {
            let props = telemetry(spec, field, label.as_deref(), unit.as_deref())?;
            let target = sample(spec, field);
            let digits = decimals.or_else(|| target.and_then(|f| f.decimals));
            let value = format!("ui.realtimeState[{}]", quote(field)?);
            let text = match (target.map(|f| &f.wire_type), digits) {
                (Some(wire @ WireType::Enum { .. }), _) => format!("{}[{value}]", options(wire)?),
                (Some(wire), Some(n)) if wire.is_numeric() => {
                    format!("Number({value}).toFixed({})", n.min(20))
                }
                _ => format!("String({value})"),
            };
            (
                Kind::ReadoutTile,
                format!("{props}; valueText: ui.realtimeState ? {text} : \"--\""),
            )
        }
        UiWidget::BarGauge {
            field,
            label,
            unit,
            min,
            max,
            warn_above,
            ..
        } => {
            let props = telemetry(spec, field, label.as_deref(), unit.as_deref())?;
            let key = quote(field)?;
            let warn = warn_above.map_or_else(|| "NaN".into(), |n| n.to_string());
            (
                Kind::BarGauge,
                format!(
                    "{props}; minValue: {min}; maxValue: {max}; warnAbove: {warn}; value: ui.realtimeState ? ui.realtimeState[{key}] : NaN"
                ),
            )
        }
        UiWidget::StatusBanner {
            title, subtitle, ..
        } => (
            Kind::StatusBanner,
            format!(
                "title: {}; subtitle: {}",
                quote(title)?,
                quote(subtitle.as_deref().unwrap_or_default())?
            ),
        ),
    })
}

const HEADER: &str = r#"import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import "components" as Components
import "protocol.js" as Protocol

Item {
    id: ui
    anchors.fill: parent
"#;
const CONFIG: &str = r"    property var configState: null
    readonly property bool loaded: configState !== null
    function edit(key, value) {
        var next = Object.create(null)
        Object.keys(configState).forEach(function(k) { next[k] = configState[k] })
        next[key] = value
        configState = next
    }
    function readConfig() { mCommands.sendCustomAppData(Protocol.encodeConfigRead().buffer) }
    Component.onCompleted: readConfig()
";

fn transport(out: &mut String, spec: &ProtocolSpec) {
    if spec.config.is_none() && spec.realtime.is_none() {
        return;
    }
    out.push_str("    property var mCommands: VescIf.commands()\n");
    if spec.config.is_some() {
        out.push_str(CONFIG);
    }
    if let Some(rt) = &spec.realtime {
        let _ = writeln!(
            out,
            "    property var realtimeState: null
    Timer {{
        interval: {}
        repeat: true
        running: ui.visible
        triggeredOnStart: true
        onTriggered: ui.mCommands.sendCustomAppData(Protocol.encodeRealtimeRequest().buffer)
    }}",
            rt.poll_interval_ms
        );
    }
    out.push_str(
        "    Connections {
        target: mCommands
        function onCustomAppDataReceived(data) {
            var bytes = new Uint8Array(data)\n",
    );
    if spec.config.is_some() {
        out.push_str(
            "            var cfg = Protocol.decodeConfigReply(bytes)
            if (cfg) ui.configState = cfg\n",
        );
    }
    if spec.realtime.is_some() {
        out.push_str(
            "            var sample = Protocol.decodeRealtimeReply(bytes)
            if (sample) ui.realtimeState = sample\n",
        );
    }
    out.push_str("        }\n    }\n");
}

fn use_component(map: &mut Components, kind: Kind) -> &'static str {
    let spec = component_spec(kind);
    map.entry(spec.file_name.into())
        .or_insert_with(|| spec.source.into());
    spec.qml_type
}

pub(super) fn render(package: &UiPackage) -> Result<(String, Components)> {
    let mut components = Components::new();
    let mut out = HEADER.to_owned();
    transport(&mut out, &package.protocol);
    out.push_str(
        "    ColumnLayout {
        anchors.fill: parent
        TabBar {
            id: tabs
            Layout.fillWidth: true\n",
    );
    for screen in &package.screens {
        let _ = writeln!(
            out,
            "            TabButton {{ text: {} }}",
            quote(&screen.title)?
        );
    }
    out.push_str(
        "        }
        StackLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            currentIndex: tabs.currentIndex\n",
    );
    for screen in &package.screens {
        out.push_str(
            "            ScrollView {
                clip: true
                ColumnLayout {
                    width: parent.width\n",
        );
        for section in &screen.sections {
            let card = use_component(&mut components, Kind::SectionCard);
            let _ = writeln!(
                out,
                "                    Components.{card} {{\n                        title: {}",
                quote(&section.title)?
            );
            for item in &section.widgets {
                let (kind, props) = widget(item, &package.protocol)?;
                let name = use_component(&mut components, kind);
                let _ = writeln!(
                    out,
                    "                        Components.{name} {{ {props} }}"
                );
            }
            out.push_str("                    }\n");
        }
        out.push_str("                }\n            }\n");
    }
    out.push_str("        }\n");
    if package.protocol.config.is_some() {
        out.push_str(r#"        RowLayout {
            Button { text: "Read"; onClicked: ui.readConfig() }
            Button {
                text: "Apply"
                enabled: ui.loaded
                onClicked: ui.mCommands.sendCustomAppData(Protocol.encodeConfigWrite(ui.configState).buffer)
            }
        }
"#);
    }
    out.push_str("    }\n}\n");
    Ok((out, components))
}
