use crate::{Endianness, ProtocolSpec, WireType};
use std::fmt::Write as _;

const FRAMING: &str = r"
function packet(command, length) {
    var bytes = new Uint8Array(APP_MAGIC.length + 1 + length);
    bytes.set(APP_MAGIC);
    bytes[APP_MAGIC.length] = command;
    return bytes;
}
function payload(bytes, command, length) {
    if (!bytes || bytes.length !== APP_MAGIC.length + 1 + length) return null;
    for (var i = 0; i < APP_MAGIC.length; i++) {
        if (bytes[i] !== APP_MAGIC[i]) return null;
    }
    if (bytes[APP_MAGIC.length] !== command) return null;
    if (!(bytes instanceof Uint8Array)) bytes = new Uint8Array(bytes);
    return new DataView(bytes.buffer, bytes.byteOffset + APP_MAGIC.length + 1, length);
}
";

fn suffix(wire: &WireType) -> &'static str {
    match wire {
        WireType::Bool | WireType::U8 | WireType::Enum { .. } => "Uint8",
        WireType::I8 => "Int8",
        WireType::U16 => "Uint16",
        WireType::I16 | WireType::ScaledI16 { .. } => "Int16",
        WireType::U32 => "Uint32",
        WireType::I32 | WireType::ScaledI32 { .. } => "Int32",
        WireType::F32 => "Float32",
    }
}

fn decoder<'a>(
    out: &mut String,
    name: &str,
    command: &str,
    length: &str,
    endian: Endianness,
    fields: impl Iterator<Item = (&'a str, usize, &'a WireType)>,
) {
    let little = endian == Endianness::Little;
    let _ = writeln!(
        out,
        "function decode{name}Reply(bytes) {{
    var view = payload(bytes, {command}, {length});
    if (!view) return null;
    var result = Object.create(null);
    var value;"
    );
    for (id, offset, wire) in fields {
        let _ = writeln!(
            out,
            "    value = view.get{}({offset}, {little});",
            suffix(wire)
        );
        match wire {
            WireType::Bool => {
                out.push_str("    if (value > 1) return null;\n    value = value === 1;\n");
            }
            WireType::Enum { variants } => {
                let _ = writeln!(out, "    if (value >= {}) return null;", variants.len());
            }
            WireType::ScaledI16 { scale } | WireType::ScaledI32 { scale } => {
                let _ = writeln!(out, "    value /= {scale};");
            }
            _ => {}
        }
        let _ = writeln!(out, "    result['{id}'] = value;");
    }
    out.push_str("    return result;\n}\n");
}

fn encoder(out: &mut String, cfg: &crate::ConfigProtocol) {
    out.push_str(
        "function encodeConfigWrite(cfg) {
    var bytes = packet(CONFIG_WRITE_CMD, CONFIG_PAYLOAD_LEN);
    var view = new DataView(bytes.buffer, APP_MAGIC.length + 1);
    var value;\n",
    );
    let little = cfg.endianness == Endianness::Little;
    for field in &cfg.fields {
        let _ = writeln!(out, "    value = cfg['{}'];", field.id);
        match &field.wire_type {
            WireType::Bool => out.push_str("    value = value ? 1 : 0;\n"),
            WireType::Enum { variants } => {
                let _ = writeln!(
                    out,
                    "    if (value !== Math.floor(value) || value < 0 || value >= {}) throw new RangeError('Invalid {}');",
                    variants.len(),
                    field.id
                );
            }
            WireType::ScaledI16 { scale } => {
                let _ = writeln!(
                    out,
                    "    value = Math.max(-32768, Math.min(32767, Math.round(value * {scale})));"
                );
            }
            WireType::ScaledI32 { scale } => {
                let _ = writeln!(
                    out,
                    "    value = Math.max(-2147483648, Math.min(2147483647, Math.round(value * {scale})));"
                );
            }
            _ => {}
        }
        let _ = writeln!(
            out,
            "    view.set{}({}, value, {little});",
            suffix(&field.wire_type),
            field.offset
        );
    }
    out.push_str("    return bytes;\n}\n");
}

pub(super) fn render(spec: &ProtocolSpec) -> Result<String, serde_json::Error> {
    let magic = serde_json::to_string(spec.app_magic.as_deref().unwrap_or_default())?;
    let mut out = format!(".pragma library\nvar APP_MAGIC = {magic};\n{FRAMING}");
    let mut exports = vec!["APP_MAGIC"];
    if let Some(c) = &spec.config {
        let _ = writeln!(
            out,
            "var CONFIG_READ_CMD = {};
var CONFIG_WRITE_CMD = {};
var CONFIG_PAYLOAD_LEN = {};
function encodeConfigRead() {{ return packet(CONFIG_READ_CMD, 0); }}",
            c.read_command_id, c.write_command_id, c.payload_len
        );
        encoder(&mut out, c);
        decoder(
            &mut out,
            "Config",
            "CONFIG_READ_CMD",
            "CONFIG_PAYLOAD_LEN",
            c.endianness,
            c.fields
                .iter()
                .map(|f| (f.id.as_str(), f.offset, &f.wire_type)),
        );
        exports.extend([
            "CONFIG_READ_CMD",
            "CONFIG_WRITE_CMD",
            "CONFIG_PAYLOAD_LEN",
            "encodeConfigRead",
            "encodeConfigWrite",
            "decodeConfigReply",
        ]);
    }
    if let Some(r) = &spec.realtime {
        let _ = writeln!(
            out,
            "var REALTIME_CMD = {};
var REALTIME_PAYLOAD_LEN = {};
function encodeRealtimeRequest() {{ return packet(REALTIME_CMD, 0); }}",
            r.command_id, r.payload_len
        );
        decoder(
            &mut out,
            "Realtime",
            "REALTIME_CMD",
            "REALTIME_PAYLOAD_LEN",
            r.endianness,
            r.fields
                .iter()
                .map(|f| (f.id.as_str(), f.offset, &f.wire_type)),
        );
        exports.extend([
            "REALTIME_CMD",
            "REALTIME_PAYLOAD_LEN",
            "encodeRealtimeRequest",
            "decodeRealtimeReply",
        ]);
    }
    out.push_str(
        "if (typeof module !== \"undefined\" && module.exports) {\n    module.exports = {\n",
    );
    for name in exports {
        let _ = writeln!(out, "        {name}: {name},");
    }
    out.push_str("    };\n}\n");
    Ok(out)
}
