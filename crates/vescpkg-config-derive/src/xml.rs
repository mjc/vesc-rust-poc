use std::io::Write;

use flate2::{Compression, write::ZlibEncoder};

use super::{Field, Kind};

/// Generate the `ConfigParams` XML payload and the serializer signature expected by VESC Tool.
pub(super) fn generate(fields: &[Field]) -> (u32, Vec<u8>) {
    let signature = signature(fields);
    let xml = config_params_xml(fields);
    let xml_len: u32 = xml
        .len()
        .try_into()
        .expect("VESC ConfigParams XML must fit in a 32-bit length prefix");

    // VESC Tool's generated config data prefixes the zlib stream with its
    // uncompressed XML byte length in network byte order.
    let mut compressed = xml_len.to_be_bytes().to_vec();
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
    encoder
        .write_all(xml.as_bytes())
        .expect("writing XML into an in-memory zlib encoder cannot fail");
    compressed.extend(
        encoder
            .finish()
            .expect("finishing an in-memory zlib encoder cannot fail"),
    );

    (signature, compressed)
}

fn config_params_xml(fields: &[Field]) -> String {
    let mut xml =
        String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ConfigParams>\n  <Params>\n");
    for field in fields {
        write_param(&mut xml, field);
    }
    xml.push_str("  </Params>\n  <SerOrder>\n");
    for field in fields {
        xml.push_str("    <ser>");
        push_xml_escaped(&mut xml, &field.name);
        xml.push_str("</ser>\n");
    }
    xml.push_str(
        "  </SerOrder>\n  <Grouping>\n    <group>\n      <groupName>General</groupName>\n      <subgroup>\n        <subgroupName>Settings</subgroupName>\n        <subgroupParams>\n",
    );
    for field in fields {
        xml.push_str("          <param>");
        push_xml_escaped(&mut xml, &field.name);
        xml.push_str("</param>\n");
    }
    xml.push_str(
        "        </subgroupParams>\n      </subgroup>\n    </group>\n  </Grouping>\n</ConfigParams>\n",
    );
    xml
}

fn write_param(xml: &mut String, field: &Field) {
    xml.push_str("    <");
    push_xml_escaped(xml, &field.name);
    xml.push_str(">\n      <longName>");
    push_xml_escaped(xml, &field.label);
    xml.push_str("</longName>\n      <type>");
    xml.push_str(&kind_type(field.kind).to_string());
    xml.push_str("</type>\n      <transmittable>1</transmittable>\n      <description></description>\n      <cDefine></cDefine>\n");

    match field.kind {
        Kind::Bool => {
            xml.push_str("      <valInt>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valInt>\n");
        }
        Kind::U8 | Kind::U16 | Kind::I32 => {
            xml.push_str("      <editorScale>1</editorScale>\n      <editAsPercentage>0</editAsPercentage>\n      <maxInt>");
            push_xml_escaped(xml, &field.max);
            xml.push_str("</maxInt>\n      <minInt>");
            push_xml_escaped(xml, &field.min);
            xml.push_str("</minInt>\n      <showDisplay>0</showDisplay>\n      <stepInt>1</stepInt>\n      <valInt>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valInt>\n      <suffix>");
            push_xml_escaped(xml, &field.unit);
            xml.push_str("</suffix>\n      <vTx>");
            xml.push_str(&kind_tx(field.kind).to_string());
            xml.push_str("</vTx>\n");
        }
        Kind::F32 => {
            xml.push_str("      <editorDecimalsDouble>3</editorDecimalsDouble>\n      <editorScale>1</editorScale>\n      <editAsPercentage>0</editAsPercentage>\n      <maxDouble>");
            push_xml_escaped(xml, &field.max);
            xml.push_str("</maxDouble>\n      <minDouble>");
            push_xml_escaped(xml, &field.min);
            xml.push_str("</minDouble>\n      <showDisplay>0</showDisplay>\n      <stepDouble>0.1</stepDouble>\n      <valDouble>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valDouble>\n      <vTxDoubleScale>1</vTxDoubleScale>\n      <suffix>");
            push_xml_escaped(xml, &field.unit);
            xml.push_str("</suffix>\n      <vTx>");
            xml.push_str(&kind_tx(field.kind).to_string());
            xml.push_str("</vTx>\n");
        }
    }

    xml.push_str("    </");
    push_xml_escaped(xml, &field.name);
    xml.push_str(">\n");
}

fn kind_type(kind: Kind) -> u8 {
    match kind {
        Kind::Bool => 5,                       // CFG_T_BOOL
        Kind::U8 | Kind::U16 | Kind::I32 => 2, // CFG_T_INT
        Kind::F32 => 1,                        // CFG_T_DOUBLE
    }
}

fn kind_tx(kind: Kind) -> u8 {
    match kind {
        Kind::Bool => 0, // VESC_TX_UNDEFINED; bool serializes as one signed byte.
        Kind::U8 => 1,   // VESC_TX_UINT8
        Kind::U16 => 3,  // VESC_TX_UINT16
        Kind::I32 => 6,  // VESC_TX_INT32
        Kind::F32 => 9,  // VESC_TX_DOUBLE32_AUTO
    }
}

fn signature(fields: &[Field]) -> u32 {
    let mut crc = !0_u32;
    for field in fields {
        for byte in field
            .name
            .bytes()
            .chain(kind_type(field.kind).to_string().bytes())
            .chain(kind_tx(field.kind).to_string().bytes())
        {
            crc ^= u32::from(byte);
            for _ in 0..8 {
                crc = (crc >> 1) ^ (0x82f6_3b78 & (0_u32.wrapping_sub(crc & 1)));
            }
        }
    }
    !crc
}

fn push_xml_escaped(xml: &mut String, value: &str) {
    for character in value.chars() {
        match character {
            '&' => xml.push_str("&amp;"),
            '<' => xml.push_str("&lt;"),
            '>' => xml.push_str("&gt;"),
            '"' => xml.push_str("&quot;"),
            '\'' => xml.push_str("&apos;"),
            _ => xml.push(character),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use flate2::read::ZlibDecoder;

    use super::super::{Field, Kind};

    #[test]
    fn generates_vesc_schema_signature_and_length_prefixed_zlib() {
        let fields = [
            Field {
                name: "enabled".into(),
                label: "Enable <feature>".into(),
                unit: String::new(),
                kind: Kind::Bool,
                default: "1".into(),
                min: "0".into(),
                max: "1".into(),
            },
            Field {
                name: "gain".into(),
                label: "Gain & response".into(),
                unit: "A".into(),
                kind: Kind::F32,
                default: "0.5".into(),
                min: "0".into(),
                max: "2".into(),
            },
        ];

        let (signature, compressed) = super::generate(&fields);
        assert_eq!(signature, 2_263_283_822);

        let xml_len = u32::from_be_bytes(compressed[..4].try_into().unwrap()) as usize;
        let mut xml = Vec::with_capacity(xml_len);
        ZlibDecoder::new(&compressed[4..])
            .read_to_end(&mut xml)
            .unwrap();
        assert_eq!(xml.len(), xml_len);
        let xml = String::from_utf8(xml).unwrap();

        assert!(xml.starts_with("<?xml version=\"1.0\" encoding=\"UTF-8\"?>"));
        assert!(xml.contains("<ConfigParams>"));
        assert!(xml.contains("<longName>Enable &lt;feature&gt;</longName>"));
        assert!(xml.contains("<type>5</type>"));
        assert!(xml.contains("<valInt>1</valInt>"));
        assert!(xml.contains("<type>1</type>"));
        assert!(xml.contains("<valDouble>0.5</valDouble>"));
        assert!(xml.contains("<suffix>A</suffix>"));
        assert!(xml.contains("<vTx>9</vTx>"));
        assert!(xml.contains("<ser>enabled</ser>\n    <ser>gain</ser>"));
        assert!(xml.contains("<groupName>General</groupName>"));
        assert!(xml.contains("<subgroupName>Settings</subgroupName>"));
        assert!(xml.contains("<param>enabled</param>"));
        assert!(xml.contains("<param>gain</param>"));
    }

    #[test]
    fn signature_depends_on_serialized_types_and_order_not_ui_metadata() {
        let mut field = Field {
            name: "count".into(),
            label: "Count".into(),
            unit: String::new(),
            kind: Kind::U16,
            default: "4".into(),
            min: "0".into(),
            max: "10".into(),
        };
        let signature = super::signature(std::slice::from_ref(&field));
        assert_eq!(signature, 2_424_331_677);
        field.label = "New label".into();
        field.default = "9".into();
        assert_eq!(signature, super::signature(std::slice::from_ref(&field)));
        field.kind = Kind::U8;
        assert_ne!(signature, super::signature(std::slice::from_ref(&field)));
        let mut fields = [
            field,
            Field {
                name: "enabled".into(),
                kind: Kind::Bool,
                label: String::new(),
                unit: String::new(),
                default: "1".into(),
                min: "0".into(),
                max: "1".into(),
            },
        ];
        let ordered = super::signature(&fields);
        fields.reverse();
        assert_ne!(ordered, super::signature(&fields));
    }
}
