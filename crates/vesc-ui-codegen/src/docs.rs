use crate::{NumericRange, UiPackage, UiWidget, WireType};
use std::fmt::Write as _;

fn cell(text: &str) -> String {
    text.replace('\\', "\\\\")
        .replace('|', "\\|")
        .replace(['\r', '\n'], " ")
}

fn row(
    out: &mut String,
    offset: usize,
    id: &str,
    label: &str,
    wire: &WireType,
    unit: Option<&str>,
    range: Option<NumericRange>,
) {
    let (kind, scale) = match wire {
        WireType::ScaledI16 { scale } => ("ScaledI16".into(), scale.to_string()),
        WireType::ScaledI32 { scale } => ("ScaledI32".into(), scale.to_string()),
        WireType::Enum { variants } => {
            let labels = variants
                .iter()
                .map(|v| format!("{} = {}", v.value, cell(&v.label)))
                .collect::<Vec<_>>()
                .join(", ");
            (format!("Enum ({labels})"), String::new())
        }
        _ => (format!("{wire:?}"), String::new()),
    };
    let bounds = range.map_or_else(String::new, |r| {
        let mut text = format!("{} to {}", r.min, r.max);
        if let Some(step) = r.step {
            let _ = write!(text, ", step {step}");
        }
        text
    });
    let _ = writeln!(
        out,
        "| {offset} | `{id}` | {} | {kind} | {} | {scale} | {} | {bounds} |",
        cell(label),
        wire.byte_len(),
        cell(unit.unwrap_or_default())
    );
}

const TABLE: &str = "| Offset | Field | Label | Wire type | Bytes | Scale | Unit | Range |
|---:|---|---|---|---:|---:|---|---|\n";

pub(super) fn render(package: &UiPackage) -> String {
    let meta = &package.metadata;
    let mut out = format!("# {}\n\nVersion {}\n\n", meta.title, meta.version);
    if let Some(description) = &meta.description {
        let _ = writeln!(out, "{description}\n");
    }
    for screen in &package.screens {
        let _ = writeln!(out, "## {}\n", screen.title);
        for section in &screen.sections {
            let _ = writeln!(out, "### {}\n", section.title);
            for widget in &section.widgets {
                let (name, field) = match widget {
                    UiWidget::Slider { field, .. } => ("Slider", field),
                    UiWidget::Toggle { field, .. } => ("Toggle", field),
                    UiWidget::Choice { field, .. } => ("Choice", field),
                    UiWidget::Readout { field, .. } => ("Readout", field),
                    UiWidget::BarGauge { field, .. } => ("Bar gauge", field),
                    UiWidget::StatusBanner {
                        title, subtitle, ..
                    } => {
                        let _ = writeln!(
                            out,
                            "- {title}{}",
                            subtitle
                                .as_ref()
                                .map_or_else(String::new, |s| format!(" — {s}"))
                        );
                        continue;
                    }
                };
                let _ = writeln!(out, "- {name} for `{field}`");
            }
            out.push('\n');
        }
    }
    let spec = &package.protocol;
    if spec.config.is_some() || spec.realtime.is_some() {
        out.push_str("## Wire protocol\n\n");
        if let Some(bytes) = &spec.app_magic {
            let _ = writeln!(
                out,
                "Each packet starts with `{bytes:02X?}` in hexadecimal.\n"
            );
        }
        out.push_str("Offsets count bytes from the first payload byte after the command. Divide scaled integers by their scale to get the displayed value.\n\n");
    }
    if let Some(c) = &spec.config {
        let _ = writeln!(
            out,
            "### Configuration\n\nRead command `0x{:02X}` and write command `0x{:02X}` use a {}-byte payload for replies and writes. {:?}-endian byte order.\n",
            c.read_command_id, c.write_command_id, c.payload_len, c.endianness
        );
        out.push_str(TABLE);
        for f in &c.fields {
            row(
                &mut out,
                f.offset,
                &f.id,
                &f.label,
                &f.wire_type,
                f.unit.as_deref(),
                f.range,
            );
        }
        out.push('\n');
    }
    if let Some(r) = &spec.realtime {
        let _ = writeln!(
            out,
            "### Telemetry\n\nSend command `0x{:02X}` every {} ms. Replies contain a {}-byte payload. {:?}-endian byte order.\n",
            r.command_id, r.poll_interval_ms, r.payload_len, r.endianness
        );
        out.push_str(TABLE);
        for f in &r.fields {
            row(
                &mut out,
                f.offset,
                &f.id,
                &f.label,
                &f.wire_type,
                f.unit.as_deref(),
                f.range,
            );
        }
    }
    out
}
