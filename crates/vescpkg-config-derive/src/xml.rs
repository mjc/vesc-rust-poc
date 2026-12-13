use std::io::Write;

use flate2::{Compression, write::ZlibEncoder};

use super::{Field, Kind};

/// Generate the `ConfigParams` XML payload and the serializer signature expected by VESC Tool.
pub(super) fn generate(fields: &[Field]) -> (u32, Vec<u8>, Vec<u8>) {
    let signature = signature(fields);
    let xml = config_params_xml(fields);
    (signature, compress(xml.as_bytes()), xml.into_bytes())
}

pub(super) fn compress(xml: &[u8]) -> Vec<u8> {
    let xml_len: u32 = xml
        .len()
        .try_into()
        .expect("VESC ConfigParams XML must fit in a 32-bit length prefix");

    // VESC Tool's generated config data prefixes the zlib stream with its
    // uncompressed XML byte length in network byte order.
    let mut compressed = xml_len.to_be_bytes().to_vec();
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
    encoder
        .write_all(xml)
        .expect("writing XML into an in-memory zlib encoder cannot fail");
    compressed.extend(
        encoder
            .finish()
            .expect("finishing an in-memory zlib encoder cannot fail"),
    );

    compressed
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
    xml.push_str("  </SerOrder>\n  <Grouping>\n");
    let mut groups = Vec::new();
    for field in fields {
        if !groups.contains(&field.group) {
            groups.push(field.group.clone());
        }
    }
    for group in groups {
        xml.push_str("    <group>\n      <groupName>");
        push_xml_escaped(&mut xml, &group);
        xml.push_str("</groupName>\n");
        let mut subgroups = Vec::new();
        for field in fields.iter().filter(|field| field.group == group) {
            if !subgroups.contains(&field.subgroup) {
                subgroups.push(field.subgroup.clone());
            }
        }
        for subgroup in subgroups {
            xml.push_str("      <subgroup>\n        <subgroupName>");
            push_xml_escaped(&mut xml, &subgroup);
            xml.push_str("</subgroupName>\n        <subgroupParams>\n");
            for field in fields
                .iter()
                .filter(|field| field.group == group && field.subgroup == subgroup)
            {
                xml.push_str("          <param>");
                push_xml_escaped(&mut xml, &field.name);
                xml.push_str("</param>\n");
            }
            xml.push_str("        </subgroupParams>\n      </subgroup>\n");
        }
        xml.push_str("    </group>\n");
    }
    xml.push_str("  </Grouping>\n</ConfigParams>\n");
    xml
}

fn write_param(xml: &mut String, field: &Field) {
    let int_step = field.step.as_deref().unwrap_or("1");
    let double_step = field.step.as_deref().unwrap_or("0.1");
    let decimals = field.decimals.unwrap_or(3);
    xml.push_str("    <");
    push_xml_escaped(xml, &field.name);
    xml.push_str(">\n      <longName>");
    push_xml_escaped(xml, &field.label);
    xml.push_str("</longName>\n      <type>");
    xml.push_str(&kind_type(field).to_string());
    xml.push_str("</type>\n      <transmittable>1</transmittable>\n      <description>");
    push_xml_escaped(xml, &field.description);
    xml.push_str("</description>\n      <cDefine></cDefine>\n");

    match field.kind {
        Kind::Bool => {
            xml.push_str("      <valInt>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valInt>\n");
        }
        Kind::U8 | Kind::U16 if !field.choices.is_empty() => {
            xml.push_str("      <editorScale>");
            push_xml_escaped(xml, &field.scale);
            xml.push_str("</editorScale>\n      <suffix>");
            push_xml_escaped(xml, &field.unit);
            xml.push_str("</suffix>\n");
            xml.push_str("      <valInt>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valInt>\n");
            for (_, label) in &field.choices {
                xml.push_str("      <enumNames>");
                push_xml_escaped(xml, label);
                xml.push_str("</enumNames>\n");
            }
        }
        Kind::U8 | Kind::U16 | Kind::I32 => {
            xml.push_str("      <editorScale>");
            push_xml_escaped(xml, &field.scale);
            xml.push_str(
                "</editorScale>\n      <editAsPercentage>0</editAsPercentage>\n      <maxInt>",
            );
            push_xml_escaped(xml, &field.max);
            xml.push_str("</maxInt>\n      <minInt>");
            push_xml_escaped(xml, &field.min);
            xml.push_str("</minInt>\n      <showDisplay>0</showDisplay>\n      <stepInt>");
            push_xml_escaped(xml, int_step);
            xml.push_str("</stepInt>\n      <valInt>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valInt>\n      <suffix>");
            push_xml_escaped(xml, &field.unit);
            xml.push_str("</suffix>\n      <vTx>");
            xml.push_str(&kind_tx_for_field(field).to_string());
            xml.push_str("</vTx>\n");
        }
        Kind::F32 => {
            xml.push_str("      <editorDecimalsDouble>");
            push_xml_escaped(xml, &decimals.to_string());
            xml.push_str("</editorDecimalsDouble>\n      <editorScale>1</editorScale>\n      <editAsPercentage>0</editAsPercentage>\n      <maxDouble>");
            push_xml_escaped(xml, &field.max);
            xml.push_str("</maxDouble>\n      <minDouble>");
            push_xml_escaped(xml, &field.min);
            xml.push_str("</minDouble>\n      <showDisplay>0</showDisplay>\n      <stepDouble>");
            push_xml_escaped(xml, double_step);
            xml.push_str("</stepDouble>\n      <valDouble>");
            push_xml_escaped(xml, &field.default);
            xml.push_str("</valDouble>\n      <vTxDoubleScale>");
            push_xml_escaped(xml, &field.scale);
            xml.push_str("</vTxDoubleScale>\n      <suffix>");
            push_xml_escaped(xml, &field.unit);
            xml.push_str("</suffix>\n      <vTx>");
            xml.push_str(&kind_tx_for_field(field).to_string());
            xml.push_str("</vTx>\n");
        }
    }

    xml.push_str("    </");
    push_xml_escaped(xml, &field.name);
    xml.push_str(">\n");
}

fn kind_type(field: &Field) -> u8 {
    match (field.kind, field.choices.is_empty()) {
        (Kind::Bool, _) => 5,                       // CFG_T_BOOL
        (Kind::U8, false) => 4,                     // CFG_T_ENUM
        (Kind::U8 | Kind::U16 | Kind::I32, _) => 2, // CFG_T_INT
        (Kind::F32, _) => 1,                        // CFG_T_DOUBLE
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
            .chain(kind_type(field).to_string().bytes())
            .chain(kind_tx_for_field(field).to_string().bytes())
        {
            crc = crate::import::crc32c_byte(crc, byte);
        }
        for (_, label) in &field.choices {
            for byte in label.bytes() {
                crc = crate::import::crc32c_byte(crc, byte);
            }
        }
    }
    !crc
}

fn kind_tx_for_field(field: &Field) -> u8 {
    if !field.choices.is_empty() && field.kind == Kind::U8 {
        0
    } else if field.kind == Kind::F32 && field.scaled_f32 {
        7
    } else {
        kind_tx(field.kind)
    }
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

    fn make_field(
        name: &str,
        label: &str,
        unit: &str,
        kind: Kind,
        default: &str,
        min: &str,
        max: &str,
    ) -> Field {
        Field {
            name: name.into(),
            label: label.into(),
            unit: unit.into(),
            kind,
            default: default.into(),
            min: min.into(),
            max: max.into(),
            group: "General".into(),
            subgroup: "Settings".into(),
            description: String::new(),
            tooltip: String::new(),
            scale: "1".into(),
            scaled_f32: false,
            visible_if: None,
            choices: Vec::new(),
            typed_choice: false,
            step: None,
            decimals: None,
        }
    }

    #[test]
    fn generates_vesc_schema_signature_and_length_prefixed_zlib() {
        let fields = [
            make_field("enabled", "Enable <feature>", "", Kind::Bool, "1", "0", "1"),
            make_field("gain", "Gain & response", "A", Kind::F32, "0.5", "0", "2"),
        ];

        let (signature, compressed, raw_xml) = super::generate(&fields);
        assert_eq!(signature, 2_263_283_822);

        let xml_len = u32::from_be_bytes(compressed[..4].try_into().unwrap()) as usize;
        let mut xml = Vec::with_capacity(xml_len);
        ZlibDecoder::new(&compressed[4..])
            .read_to_end(&mut xml)
            .unwrap();
        assert_eq!(xml.len(), xml_len);
        assert_eq!(raw_xml, xml);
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
        let mut field = make_field("count", "Count", "", Kind::U16, "4", "0", "10");
        let signature = super::signature(std::slice::from_ref(&field));
        assert_eq!(signature, 2_424_331_677);
        field.label = "New label".into();
        field.default = "9".into();
        assert_eq!(signature, super::signature(std::slice::from_ref(&field)));
        field.kind = Kind::U8;
        assert_ne!(signature, super::signature(std::slice::from_ref(&field)));
        let mut fields = [
            field,
            make_field("enabled", "", "", Kind::Bool, "1", "0", "1"),
        ];
        let ordered = super::signature(&fields);
        fields.reverse();
        assert_ne!(ordered, super::signature(&fields));
    }

    #[test]
    fn generated_choice_schema_round_trips_with_enum_labels_in_signature() {
        let mut mode = make_field("mode", "Mode", "", Kind::U8, "0", "0", "1");
        mode.choices = vec![(0, "Eco".into()), (1, "Trail".into())];
        let (signature, _, xml) = super::generate(std::slice::from_ref(&mode));
        let parsed = crate::import::parse_xml(&xml).expect("generated enum schema");
        assert_eq!(parsed.signature, signature);
        assert_eq!(parsed.fields[0].width, 1);

        mode.choices[1].1 = "Sport".into();
        let (renamed_signature, _, renamed_xml) = super::generate(&[mode]);
        assert_ne!(signature, renamed_signature);
        assert_eq!(
            crate::import::parse_xml(&renamed_xml)
                .expect("renamed enum schema")
                .signature,
            renamed_signature
        );
    }

    #[test]
    fn custom_steps_and_decimals_change_xml_without_changing_signature() {
        let mut count = make_field("count", "Count", "", Kind::U16, "4", "0", "10");
        let mut gain = make_field("gain", "Gain", "", Kind::F32, "1.5", "0", "3");
        count.step = Some("2".into());
        gain.step = Some("0.25".into());
        gain.decimals = Some(2);
        let fields = [count, gain];
        let (signature, _, xml) = super::generate(&fields);
        let xml = String::from_utf8(xml).unwrap();
        assert!(xml.contains("<stepInt>2</stepInt>"));
        assert!(xml.contains("<stepDouble>0.25</stepDouble>"));
        assert!(xml.contains("<editorDecimalsDouble>2</editorDecimalsDouble>"));
        assert_eq!(signature, super::signature(&fields));
    }
}
