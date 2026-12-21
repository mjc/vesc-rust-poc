use std::fmt::Write as _;

#[derive(Clone, Debug, PartialEq)]
struct Field {
    name: String,
    label: String,
    xml_type: u8,
    default: String,
    min: String,
    max: String,
    step: String,
    suffix: String,
    enum_names: String,
    signature: String,
    wire: String,
    group: String,
}

impl Field {
    fn wire_width(&self) -> Result<usize, String> {
        match self.wire.as_str() {
            "u8" => Ok(1),
            "u16" => Ok(2),
            "f32" => Ok(4),
            other => Err(format!("{}: unsupported wire type `{other}`", self.name)),
        }
    }

    fn validate(&self) -> Result<(), String> {
        if self.name.is_empty()
            || !self
                .name
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_')
        {
            return Err(format!("invalid field name `{}`", self.name));
        }
        let width = self.wire_width()?;
        if (self.xml_type == 2 && self.wire != "u16")
            || (self.xml_type == 4 && self.wire != "u8")
            || (self.xml_type == 1 && self.wire != "f32")
        {
            return Err(format!("{}: XML type and wire type disagree", self.name));
        }
        if width == 0 || self.signature.is_empty() {
            return Err(format!("{}: missing wire signature metadata", self.name));
        }
        if self.xml_type == 1 {
            let default = self
                .default
                .parse::<f32>()
                .map_err(|_| format!("{}: invalid f32 default `{}`", self.name, self.default))?;
            let minimum = self
                .min
                .parse::<f32>()
                .map_err(|_| format!("{}: invalid f32 minimum", self.name))?;
            let maximum = self
                .max
                .parse::<f32>()
                .map_err(|_| format!("{}: invalid f32 maximum", self.name))?;
            if !(default.is_finite()
                && minimum.is_finite()
                && maximum.is_finite()
                && minimum <= default
                && default <= maximum)
            {
                return Err(format!(
                    "{}: f32 default {} must be finite and within {}..={}",
                    self.name, self.default, self.min, self.max
                ));
            }
            let step = self
                .step
                .parse::<f32>()
                .map_err(|_| format!("{}: invalid f32 step", self.name))?;
            if !(step.is_finite() && step > 0.0) {
                return Err(format!("{}: step must be a positive finite f32", self.name));
            }
        } else if self.xml_type == 2 {
            let default = self
                .default
                .parse::<u16>()
                .map_err(|_| format!("{}: invalid u16 default `{}`", self.name, self.default))?;
            let minimum = self
                .min
                .parse::<u16>()
                .map_err(|_| format!("{}: invalid u16 minimum", self.name))?;
            let maximum = self
                .max
                .parse::<u16>()
                .map_err(|_| format!("{}: invalid u16 maximum", self.name))?;
            let step = self
                .step
                .parse::<u16>()
                .map_err(|_| format!("{}: invalid u16 step", self.name))?;
            if !(minimum <= default && default <= maximum && step > 0) {
                return Err(format!(
                    "{}: u16 default {} must be within {}..={} with a positive step",
                    self.name, self.default, self.min, self.max
                ));
            }
        } else if self.xml_type == 4 {
            let enum_values = self.enum_names.split(',').collect::<Vec<_>>();
            let code = self
                .default
                .parse::<u8>()
                .map_err(|_| format!("{}: enum default must be a u8 index", self.name))?;
            if enum_values.get(usize::from(code)).is_none() {
                return Err(format!(
                    "{}: enum default index {} has no enum name",
                    self.name, code
                ));
            }
        } else {
            return Err(format!(
                "{}: unsupported VESC Tool type {}",
                self.name, self.xml_type
            ));
        }
        Ok(())
    }
}

fn parse_fields(input: &str) -> Result<Vec<Field>, String> {
    let mut fields = Vec::new();
    for (line_number, line) in input.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let columns = line.split('|').collect::<Vec<_>>();
        if columns.len() != 12 {
            return Err(format!(
                "line {}: expected 12 pipe-separated columns, got {}",
                line_number + 1,
                columns.len()
            ));
        }
        let xml_type = columns[2]
            .parse()
            .map_err(|_| format!("line {}: invalid XML type", line_number + 1))?;
        let field = Field {
            name: columns[0].to_owned(),
            label: columns[1].to_owned(),
            xml_type,
            default: columns[3].to_owned(),
            min: columns[4].to_owned(),
            max: columns[5].to_owned(),
            step: columns[6].to_owned(),
            suffix: columns[7].to_owned(),
            enum_names: columns[8].to_owned(),
            signature: columns[9].to_owned(),
            wire: columns[10].to_owned(),
            group: columns[11].to_owned(),
        };
        field.validate()?;
        fields.push(field);
    }
    if fields.is_empty() {
        return Err("settings declaration must contain at least one field".to_owned());
    }
    let mut names = std::collections::BTreeSet::new();
    for field in &fields {
        if !names.insert(field.name.as_str()) {
            return Err(format!("duplicate setting field `{}`", field.name));
        }
    }
    Ok(fields)
}

fn signature_input(fields: &[Field]) -> String {
    let mut input = String::new();
    for field in fields {
        let _ = write!(input, "{}{}", field.name, field.signature);
    }
    input
}

fn validate_voltage_defaults(fields: &[Field]) -> Result<(), String> {
    let minimum = fields
        .iter()
        .find(|field| field.name == "min_v")
        .ok_or_else(|| "settings declaration is missing `min_v`".to_owned())?
        .default
        .parse::<f32>()
        .map_err(|_| "`min_v` default must be an f32".to_owned())?;
    let maximum = fields
        .iter()
        .find(|field| field.name == "max_v")
        .ok_or_else(|| "settings declaration is missing `max_v`".to_owned())?
        .default
        .parse::<f32>()
        .map_err(|_| "`max_v` default must be an f32".to_owned())?;
    if minimum >= maximum {
        return Err(format!(
            "`min_v` default {minimum} must be less than `max_v` default {maximum}"
        ));
    }
    Ok(())
}

fn crc32c(bytes: &[u8]) -> u32 {
    let mut crc = !0_u32;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0x82f6_3b78 & 0_u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}

fn xml(fields: &[Field]) -> String {
    let mut output = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ConfigParams>\n  <Params>\n    <config_name><longName>Configuration</longName><type>3</type><transmittable>0</transmittable><valString>KeelBalanceConfig</valString><maxLen>0</maxLen></config_name>\n    <hw_name><longName>Hardware</longName><type>3</type><transmittable>0</transmittable><valString>Keel Balance</valString></hw_name>\n",
    );
    for field in fields {
        let label = xml_escape(&field.label);
        let _ = write!(
            output,
            "    <{}><longName>{}</longName><type>{}</type><transmittable>1</transmittable>",
            field.name, label, field.xml_type
        );
        match field.xml_type {
            4 => {
                let _ = write!(output, "<valInt>{}</valInt>", field.default);
                for value in field.enum_names.split(',') {
                    let _ = write!(output, "<enumNames>{}</enumNames>", xml_escape(value));
                }
                let _ = write!(output, "<vTx>0</vTx>");
            }
            2 => {
                let _ = write!(
                    output,
                    "<valInt>{}</valInt><minInt>{}</minInt><maxInt>{}</maxInt><stepInt>{}</stepInt><suffix>{}</suffix><vTx>9</vTx><vTx>3</vTx>",
                    field.default,
                    field.min,
                    field.max,
                    field.step,
                    xml_escape(&field.suffix)
                );
            }
            1 => {
                let _ = write!(
                    output,
                    "<valDouble>{}</valDouble><minDouble>{}</minDouble><maxDouble>{}</maxDouble><stepDouble>{}</stepDouble><suffix>{}</suffix><vTx>9</vTx>",
                    field.default,
                    field.min,
                    field.max,
                    field.step,
                    xml_escape(&field.suffix)
                );
            }
            _ => unreachable!("validated XML type"),
        }
        let _ = writeln!(output, "</{}>", field.name);
    }
    output.push_str("  </Params>\n  <SerOrder>\n");
    for field in fields {
        let _ = writeln!(output, "    <ser>{}</ser>", field.name);
    }
    output
        .push_str("  </SerOrder>\n  <Grouping>\n    <group><groupName>Keel Balance</groupName>\n");
    let mut groups = Vec::<&str>::new();
    for field in fields {
        if !groups.contains(&field.group.as_str()) {
            groups.push(field.group.as_str());
        }
    }
    for group in groups {
        let _ = writeln!(
            output,
            "      <subgroup><subgroupName>{}</subgroupName><subgroupParams>",
            xml_escape(group)
        );
        for field in fields.iter().filter(|field| field.group == group) {
            let _ = writeln!(output, "        <param>{}</param>", field.name);
        }
        output.push_str("      </subgroupParams></subgroup>\n");
    }
    output.push_str("    </group>\n  </Grouping>\n</ConfigParams>\n");
    output
}

fn xml_escape(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

fn rust_constants(fields: &[Field], input: &str) -> String {
    let mut output = String::from("// Generated from config.schema by build.rs.\n");
    let _ = writeln!(
        output,
        "pub(crate) const VESC_TOOL_CONFIG_LEN: usize = {} + 4;",
        fields
            .iter()
            .map(|f| f.wire_width().expect("validated"))
            .sum::<usize>()
    );
    let _ = writeln!(
        output,
        "pub(crate) const VESC_TOOL_FLOAT_COUNT: usize = {};",
        fields.iter().filter(|field| field.wire == "f32").count()
    );
    let names = fields
        .iter()
        .map(|field| format!("{:?}", field.name))
        .collect::<Vec<_>>()
        .join(", ");
    let _ = writeln!(
        output,
        "pub(crate) const VESC_TOOL_FIELD_NAMES: [&str; {}] = [{names}];",
        fields.len()
    );
    output.push_str(
        "const _: () = assert!(VESC_TOOL_FIELD_NAMES.len() == VESC_TOOL_FLOAT_COUNT + 2);\n",
    );
    let _ = writeln!(
        output,
        "pub(crate) const VESC_TOOL_SIGNATURE_INPUT: &[u8] = {input:?}.as_bytes();"
    );
    output.push_str(
        "#[expect(clippy::assert_is_empty, reason = \"assert_ne! is unavailable in const context\")]\nconst _: () = assert!(!VESC_TOOL_SIGNATURE_INPUT.is_empty());\n",
    );
    let signature = format!("{:08x}", crc32c(input.as_bytes()));
    let (high, low) = signature.split_at(4);
    let _ = writeln!(
        output,
        "pub(crate) const VESC_TOOL_SIGNATURE: u32 = 0x{high}_{low};"
    );
    let mut offset = 4_usize;
    for field in fields {
        let ident = field.name.to_ascii_uppercase();
        let _ = writeln!(
            output,
            "pub(crate) const VESC_TOOL_OFFSET_{ident}: usize = {offset};"
        );
        if field.wire == "f32" {
            let default = field.default.parse::<f32>().expect("validated f32 default");
            let _ = writeln!(
                output,
                "pub(crate) const SETTING_DEFAULT_{ident}: f32 = {default:?}_f32;"
            );
        } else if field.wire == "u16" {
            let default = field.default.parse::<u16>().expect("validated u16 default");
            let _ = writeln!(
                output,
                "pub(crate) const SETTING_DEFAULT_{ident}: u16 = {default}_u16;"
            );
        } else {
            let default = field.default.parse::<u8>().expect("validated u8 default");
            let _ = writeln!(
                output,
                "pub(crate) const SETTING_DEFAULT_{ident}: u8 = {default}_u8;"
            );
        }
        offset += field.wire_width().expect("validated");
    }
    output
}

pub fn generate(input: &str) -> Result<(String, String, Vec<u8>), String> {
    let fields = parse_fields(input)?;
    validate_voltage_defaults(&fields)?;
    let signature = signature_input(&fields);
    let source = xml(&fields);
    let constants = rust_constants(&fields, &signature);
    Ok((source, constants, signature.into_bytes()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn added_field_updates_xml_order_wire_length_and_signature_input() {
        let source = include_str!("config.schema");
        let added =
            format!("{source}test_extra|Extra & Aux|1|1|0|10|1|A||19|f32|Electrical Limits\n");
        let (xml, rust, signature) = generate(&added).expect("valid added field");
        assert!(xml.contains("<test_extra><longName>Extra &amp; Aux</longName>"));
        assert!(xml.contains("<ser>test_extra</ser>"));
        assert!(rust.contains("VESC_TOOL_OFFSET_TEST_EXTRA: usize = 55;"));
        assert!(rust.contains("VESC_TOOL_CONFIG_LEN: usize = 55 + 4"));
        assert!(
            core::str::from_utf8(&signature)
                .unwrap()
                .ends_with("test_extra19")
        );
    }

    #[test]
    fn invalid_default_reports_the_setting_name_and_range() {
        let input = include_str!("config.schema").replace(
            "charge_a|Charge Current|1|6|0|200",
            "charge_a|Charge Current|1|201|0|200",
        );
        let error = generate(&input).expect_err("out of bounds default rejected");
        assert!(error.contains("charge_a"));
        assert!(error.contains("201"));
        assert!(error.contains("0..=200"));
    }

    #[test]
    fn invalid_wire_defaults_and_voltage_spans_are_rejected_by_field() {
        let source = include_str!("config.schema");
        let fractional_poles = source.replace(
            "pole_pairs|Pole Pairs|2|15|4|60",
            "pole_pairs|Pole Pairs|2|15.5|4|60",
        );
        let error = generate(&fractional_poles).expect_err("fractional u16 default rejected");
        assert!(error.contains("pole_pairs"));
        assert!(error.contains("u16 default"));

        let unrepresentable_float = source.replace(
            "radius_m|Wheel Radius|1|0.1325",
            "radius_m|Wheel Radius|1|1e100",
        );
        let error = generate(&unrepresentable_float).expect_err("non-finite f32 default rejected");
        assert!(error.contains("radius_m"));
        assert!(error.contains("finite"));

        let invalid_voltage_span =
            source.replace("min_v|Minimum Voltage|1|45", "min_v|Minimum Voltage|1|70");
        let error = generate(&invalid_voltage_span).expect_err("invalid default span rejected");
        assert!(error.contains("min_v"));
        assert!(error.contains("max_v"));
    }

    #[test]
    fn rust_constants_emit_canonical_numeric_literals() {
        let source = include_str!("config.schema")
            .replace(
                "radius_m|Wheel Radius|1|0.1325",
                "radius_m|Wheel Radius|1|.1325",
            )
            .replace(
                "pole_pairs|Pole Pairs|2|15|4|60",
                "pole_pairs|Pole Pairs|2|+15|4|60",
            )
            .replace(
                "equilibrium_mode|Equilibrium Mode|4|0|",
                "equilibrium_mode|Equilibrium Mode|4|+0|",
            );

        let (_, rust, _) = generate(&source).expect("valid alternate numeric spellings");

        assert!(rust.contains("SETTING_DEFAULT_RADIUS_M: f32 = 0.1325_f32;"));
        assert!(rust.contains("SETTING_DEFAULT_POLE_PAIRS: u16 = 15_u16;"));
        assert!(rust.contains("SETTING_DEFAULT_EQUILIBRIUM_MODE: u8 = 0_u8;"));
    }
}
