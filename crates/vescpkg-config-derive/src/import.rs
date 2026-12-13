use std::collections::HashSet;
use std::io::Read;

use flate2::read::ZlibDecoder;
use roxmltree::{Document, Node};

#[derive(Debug, PartialEq)]
pub(super) struct Schema {
    pub(super) signature: u32,
    pub(super) defaults: Vec<u8>,
    pub(super) fields: Vec<Field>,
}

#[derive(Debug, PartialEq)]
pub(super) struct Field {
    pub(super) name: String,
    pub(super) offset: usize,
    pub(super) width: usize,
    pub(super) scale: Option<f32>,
}

const MAX_XML_BYTES: usize = 4 * 1024 * 1024;

pub(super) fn parse(compressed: &[u8]) -> Result<Schema, String> {
    if compressed.len() < 4 {
        return Err("config data is missing its four-byte XML length".into());
    }
    let expected_len = u32::from_be_bytes(
        compressed[..4]
            .try_into()
            .map_err(|_| "invalid config XML length")?,
    ) as usize;
    if expected_len == 0 {
        return Err("config XML length must be nonzero".into());
    }
    if expected_len > MAX_XML_BYTES {
        return Err(format!("config XML exceeds the {MAX_XML_BYTES}-byte limit"));
    }

    let mut xml = Vec::with_capacity(expected_len.min(4096));
    ZlibDecoder::new(&compressed[4..])
        .take(expected_len.saturating_add(1) as u64)
        .read_to_end(&mut xml)
        .map_err(|error| format!("invalid config zlib stream: {error}"))?;
    if xml.len() != expected_len {
        return Err(format!(
            "config XML length prefix says {expected_len} bytes but stream decoded to {}",
            xml.len()
        ));
    }
    parse_xml(&xml)
}

pub(super) fn parse_xml(xml: &[u8]) -> Result<Schema, String> {
    if xml.len() > MAX_XML_BYTES {
        return Err(format!("config XML exceeds the {MAX_XML_BYTES}-byte limit"));
    }
    let xml =
        std::str::from_utf8(xml).map_err(|error| format!("config XML is not UTF-8: {error}"))?;
    let document = Document::parse(xml).map_err(|error| format!("invalid config XML: {error}"))?;
    let root = document.root_element();
    if root.tag_name().name() != "ConfigParams" {
        return Err("config XML root must be ConfigParams".into());
    }
    let params = root
        .children()
        .find(|node| node.has_tag_name("Params"))
        .ok_or("config XML is missing Params")?;
    let ser_order = root
        .children()
        .find(|node| node.has_tag_name("SerOrder"))
        .ok_or("config XML is missing SerOrder")?;

    let mut fields = Vec::new();
    let mut defaults = vec![0; 4];
    let mut names = HashSet::new();
    let mut signature = !0_u32;
    for ser in ser_order.children().filter(|node| node.has_tag_name("ser")) {
        let name = ser
            .text()
            .map(str::trim)
            .filter(|name| !name.is_empty())
            .ok_or("SerOrder contains an empty field name")?;
        if !names.insert(name.to_owned()) {
            return Err(format!("SerOrder repeats field {name}"));
        }
        let param = params
            .children()
            .find(|node| node.is_element() && node.tag_name().name() == name)
            .ok_or_else(|| format!("SerOrder field {name} has no Params entry"))?;
        if child_text(param, "transmittable")? != "1" {
            return Err(format!("SerOrder field {name} is not transmittable"));
        }
        let ty = parse_u8(child_text(param, "type")?, name, "type")?;
        let (vtx, width, scale) = match ty {
            1 => match parse_u8(child_text(param, "vTx")?, name, "vTx")? {
                7 => {
                    let scale =
                        parse_f32(child_text(param, "vTxDoubleScale")?, name, "vTxDoubleScale")?;
                    if !scale.is_finite() || scale <= 0.0 {
                        return Err(format!("field {name} has invalid double scale"));
                    }
                    (7, 2, Some(scale))
                }
                9 => (9, 4, None),
                vtx => return Err(format!("field {name} has unsupported double vTx {vtx}")),
            },
            2 => match parse_u8(child_text(param, "vTx")?, name, "vTx")? {
                1 => (1, 1, None),
                2 => (2, 1, None),
                3 => (3, 2, None),
                4 => (4, 2, None),
                5 => (5, 4, None),
                6 => (6, 4, None),
                vtx => return Err(format!("field {name} has unsupported integer vTx {vtx}")),
            },
            4 | 5 => {
                if param.children().any(|child| child.has_tag_name("vTx")) {
                    return Err(format!("field {name} must not define vTx"));
                }
                (0, 1, None)
            }
            other => {
                return Err(format!(
                    "field {name} has unsupported ConfigParams type {other}"
                ));
            }
        };
        if ty == 4 {
            validate_enum_default(param, name)?;
        }
        signature = update_signature(signature, name, ty, vtx, param);

        let offset = defaults.len();
        append_default(&mut defaults, param, name, ty, vtx, width, scale)?;
        fields.push(Field {
            name: name.to_owned(),
            offset,
            width,
            scale,
        });
    }
    if fields.is_empty() {
        return Err("SerOrder contains no fields".into());
    }
    let signature = !signature;
    defaults[..4].copy_from_slice(&signature.to_be_bytes());
    Ok(Schema {
        signature,
        defaults,
        fields,
    })
}

fn validate_enum_default(param: Node<'_, '_>, name: &str) -> Result<(), String> {
    let count = param
        .children()
        .filter(|child| child.has_tag_name("enumNames"))
        .count();
    let default = child_text(param, "valInt")?
        .parse::<usize>()
        .map_err(|_| format!("field {name} has invalid enum valInt"))?;
    if default >= count {
        return Err(format!(
            "field {name} enum default is outside its {count} choices"
        ));
    }
    Ok(())
}

fn update_signature(mut signature: u32, name: &str, ty: u8, vtx: u8, param: Node<'_, '_>) -> u32 {
    for byte in name
        .bytes()
        .chain(ty.to_string().bytes())
        .chain(vtx.to_string().bytes())
    {
        signature = crc32c_byte(signature, byte);
    }
    for enum_name in param
        .children()
        .filter(|node| node.has_tag_name("enumNames"))
    {
        for byte in enum_name.text().unwrap_or_default().bytes() {
            signature = crc32c_byte(signature, byte);
        }
    }
    signature
}

fn child_text<'a>(node: Node<'a, 'a>, tag: &str) -> Result<&'a str, String> {
    node.children()
        .find(|child| child.has_tag_name(tag))
        .and_then(|child| child.text())
        .map(str::trim)
        .ok_or_else(|| format!("field {} is missing {tag}", node.tag_name().name()))
}

fn parse_u8(value: &str, name: &str, tag: &str) -> Result<u8, String> {
    value
        .parse()
        .map_err(|_| format!("field {name} has invalid {tag}: {value}"))
}

fn parse_f32(value: &str, name: &str, tag: &str) -> Result<f32, String> {
    value
        .parse()
        .map_err(|_| format!("field {name} has invalid {tag}: {value}"))
}

fn append_default(
    bytes: &mut Vec<u8>,
    param: Node<'_, '_>,
    name: &str,
    ty: u8,
    vtx: u8,
    width: usize,
    scale: Option<f32>,
) -> Result<(), String> {
    let value = if let (1, Some(scale)) = (ty, scale) {
        let default = parse_f32(child_text(param, "valDouble")?, name, "valDouble")?;
        let scaled = (default * scale).round();
        if !scaled.is_finite() || scaled < f32::from(i16::MIN) || scaled > f32::from(i16::MAX) {
            return Err(format!(
                "field {name} default does not fit its scaled i16 representation"
            ));
        }
        #[allow(clippy::cast_possible_truncation)] // Rounded and range-checked above.
        let scaled = scaled as i16;
        scaled.to_be_bytes().to_vec()
    } else if ty == 1 {
        let value = parse_f32(child_text(param, "valDouble")?, name, "valDouble")?;
        value.to_be_bytes().to_vec()
    } else {
        let value = child_text(param, "valInt")?
            .parse::<i64>()
            .map_err(|_| format!("field {name} has invalid valInt"))?;
        match vtx {
            0 if ty != 5 || value <= 1 => u8::try_from(value).map(|value| vec![value]),
            1 => u8::try_from(value).map(|value| vec![value]),
            2 => i8::try_from(value).map(|value| vec![value.to_be_bytes()[0]]),
            3 => u16::try_from(value).map(|value| value.to_be_bytes().to_vec()),
            4 => i16::try_from(value).map(|value| value.to_be_bytes().to_vec()),
            5 => u32::try_from(value).map(|value| value.to_be_bytes().to_vec()),
            6 => i32::try_from(value).map(|value| value.to_be_bytes().to_vec()),
            _ => return Err(format!("field {name} has invalid default for vTx {vtx}")),
        }
        .map_err(|_| format!("field {name} default does not fit its {width}-byte representation"))?
    };
    bytes.extend(value);
    Ok(())
}

pub(super) fn crc32c_byte(crc: u32, byte: u8) -> u32 {
    let mut crc = crc ^ u32::from(byte);
    for _ in 0..8 {
        crc = (crc >> 1) ^ (0x82f6_3b78 & 0_u32.wrapping_sub(crc & 1));
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::{parse, parse_xml};

    const LEGACY: &[u8] = include_bytes!("../../float-out-boy/src/conf/float_out_boy_config.dat");
    const DEFAULT: &[u8] = include_bytes!("../../float-out-boy/src/conf/default_config.dat");
    const SETTINGS_XML: &[u8] = include_bytes!("../../float-out-boy/src/conf/settings.xml");

    #[test]
    fn imports_legacy_schema_and_exact_default_bytes() {
        let schema = parse(LEGACY).unwrap();
        assert_eq!(schema.signature, 0x191a_6c1b);
        assert_eq!(schema.fields.len(), 172);
        assert_eq!(schema.defaults.len(), 282);
        assert_eq!(schema.defaults, DEFAULT);
        assert_eq!(parse_xml(SETTINGS_XML).unwrap(), schema);
    }

    #[test]
    fn rejects_malformed_length_compression_and_xml() {
        for input in [b"".as_slice(), &[0, 0, 0, 1], &[0, 0, 0, 1, 0]] {
            assert!(parse(input).is_err());
        }
        let mut wrong_length = LEGACY.to_vec();
        wrong_length[..4].copy_from_slice(&1_u32.to_be_bytes());
        assert!(
            parse(&wrong_length)
                .err()
                .unwrap()
                .contains("length prefix")
        );
        assert!(parse_xml(b"<ConfigParams").is_err());
    }

    #[test]
    fn rejects_invalid_boolean_enum_and_double_types_without_panicking() {
        let bool_default = minimal_schema(
            "<enabled><type>5</type><transmittable>1</transmittable><valInt>2</valInt></enabled>",
        );
        assert!(parse_xml(bool_default.as_bytes()).is_err());

        let enum_default = minimal_schema(
            "<mode><type>4</type><transmittable>1</transmittable><valInt>2</valInt><enumNames>A</enumNames><enumNames>B</enumNames></mode>",
        );
        assert!(
            parse_xml(enum_default.as_bytes())
                .unwrap_err()
                .contains("outside")
        );

        let double_vtx = minimal_schema(
            "<gain><type>1</type><transmittable>1</transmittable><vTx>8</vTx><vTxDoubleScale>10</vTxDoubleScale><valDouble>1</valDouble></gain>",
        );
        assert!(
            parse_xml(double_vtx.as_bytes())
                .unwrap_err()
                .contains("double vTx")
        );
    }

    fn minimal_schema(param: &str) -> String {
        let name = if param.contains("enabled") {
            "enabled"
        } else if param.contains("mode") {
            "mode"
        } else {
            "gain"
        };
        format!(
            "<ConfigParams><Params>{param}</Params><SerOrder><ser>{name}</ser></SerOrder></ConfigParams>"
        )
    }
}
