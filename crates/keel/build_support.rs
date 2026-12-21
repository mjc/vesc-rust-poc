use std::fmt::Write as _;

#[derive(Clone, Debug, PartialEq)]
struct NumericSpec<T> {
    default: T,
    raw_default: String,
    min: String,
    max: String,
    step: String,
    suffix: String,
}

#[derive(Clone, Debug, PartialEq)]
enum FieldKind {
    Float(NumericSpec<f32>),
    U16(NumericSpec<u16>),
    Enum {
        default: u8,
        raw_default: String,
        variants: Vec<String>,
    },
}

impl FieldKind {
    const fn wire_width(&self) -> usize {
        match self {
            Self::Float(_) => 4,
            Self::U16(_) => 2,
            Self::Enum { .. } => 1,
        }
    }

    const fn xml_type(&self) -> u8 {
        match self {
            Self::Float(_) => 1,
            Self::U16(_) => 2,
            Self::Enum { .. } => 4,
        }
    }

    const fn is_float(&self) -> bool {
        match self {
            Self::Float(_) => true,
            Self::U16(_) | Self::Enum { .. } => false,
        }
    }

    fn parse_float(
        name: &str,
        raw_default: &str,
        min: &str,
        max: &str,
        step: &str,
        suffix: &str,
    ) -> Result<Self, String> {
        let default = raw_default
            .parse::<f32>()
            .map_err(|_| format!("{name}: invalid f32 default `{raw_default}`"))?;
        let minimum = min
            .parse::<f32>()
            .map_err(|_| format!("{name}: invalid f32 minimum"))?;
        let maximum = max
            .parse::<f32>()
            .map_err(|_| format!("{name}: invalid f32 maximum"))?;
        if !(default.is_finite()
            && minimum.is_finite()
            && maximum.is_finite()
            && minimum <= default
            && default <= maximum)
        {
            return Err(format!(
                "{name}: f32 default {raw_default} must be finite and within {min}..={max}"
            ));
        }
        let parsed_step = step
            .parse::<f32>()
            .map_err(|_| format!("{name}: invalid f32 step"))?;
        if !(parsed_step.is_finite() && parsed_step > 0.0) {
            return Err(format!("{name}: step must be a positive finite f32"));
        }
        Ok(Self::Float(NumericSpec {
            default,
            raw_default: raw_default.to_owned(),
            min: min.to_owned(),
            max: max.to_owned(),
            step: step.to_owned(),
            suffix: suffix.to_owned(),
        }))
    }

    fn parse_u16(
        name: &str,
        raw_default: &str,
        min: &str,
        max: &str,
        step: &str,
        suffix: &str,
    ) -> Result<Self, String> {
        let default = raw_default
            .parse::<u16>()
            .map_err(|_| format!("{name}: invalid u16 default `{raw_default}`"))?;
        let minimum = min
            .parse::<u16>()
            .map_err(|_| format!("{name}: invalid u16 minimum"))?;
        let maximum = max
            .parse::<u16>()
            .map_err(|_| format!("{name}: invalid u16 maximum"))?;
        let parsed_step = step
            .parse::<u16>()
            .map_err(|_| format!("{name}: invalid u16 step"))?;
        if !(minimum <= default && default <= maximum && parsed_step > 0) {
            return Err(format!(
                "{name}: u16 default {raw_default} must be within {min}..={max} with a positive step"
            ));
        }
        Ok(Self::U16(NumericSpec {
            default,
            raw_default: raw_default.to_owned(),
            min: min.to_owned(),
            max: max.to_owned(),
            step: step.to_owned(),
            suffix: suffix.to_owned(),
        }))
    }

    fn parse_enum(name: &str, raw_default: &str, enum_names: &str) -> Result<Self, String> {
        let variants: Vec<String> = enum_names.split(',').map(str::to_owned).collect();
        let default = raw_default
            .parse::<u8>()
            .map_err(|_| format!("{name}: enum default must be a u8 index"))?;
        if variants.get(usize::from(default)).is_none() {
            return Err(format!(
                "{name}: enum default index {default} has no enum name"
            ));
        }
        Ok(Self::Enum {
            default,
            raw_default: raw_default.to_owned(),
            variants,
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Field {
    name: String,
    label: String,
    kind: FieldKind,
    signature: String,
    group: String,
}

impl Field {
    const fn wire_width(&self) -> usize {
        self.kind.wire_width()
    }

    fn parse(line_number: usize, line: &str) -> Result<Self, String> {
        let columns = line.split('|').collect::<Vec<_>>();
        let [
            name,
            label,
            raw_xml_type,
            raw_default,
            min,
            max,
            step,
            suffix,
            enum_names,
            signature,
            wire,
            group,
        ] = columns.as_slice()
        else {
            return Err(format!(
                "line {line_number}: expected 12 pipe-separated columns, got {}",
                columns.len()
            ));
        };
        let xml_type = raw_xml_type
            .parse::<u8>()
            .map_err(|_| format!("line {line_number}: invalid XML type"))?;
        if name.is_empty() || !name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
            return Err(format!("invalid field name `{name}`"));
        }
        if !["u8", "u16", "f32"].contains(wire) {
            return Err(format!("{name}: unsupported wire type `{wire}`"));
        }
        if signature.is_empty() {
            return Err(format!("{name}: missing wire signature metadata"));
        }

        let kind = match (xml_type, *wire) {
            (1, "f32") => FieldKind::parse_float(name, raw_default, min, max, step, suffix)?,
            (2, "u16") => FieldKind::parse_u16(name, raw_default, min, max, step, suffix)?,
            (4, "u8") => FieldKind::parse_enum(name, raw_default, enum_names)?,
            (1 | 2 | 4, _) => return Err(format!("{name}: XML type and wire type disagree")),
            (other, _) => return Err(format!("{name}: unsupported VESC Tool type {other}")),
        };

        Ok(Self {
            name: (*name).to_owned(),
            label: (*label).to_owned(),
            kind,
            signature: (*signature).to_owned(),
            group: (*group).to_owned(),
        })
    }
}

fn parse_fields(input: &str) -> Result<Vec<Field>, String> {
    let mut fields = Vec::new();
    for (line_index, line) in input.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        fields.push(Field::parse(line_index + 1, line)?);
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

fn float_default(fields: &[Field], name: &str) -> Result<f32, String> {
    let field = fields
        .iter()
        .find(|field| field.name == name)
        .ok_or_else(|| format!("settings declaration is missing `{name}`"))?;
    match &field.kind {
        FieldKind::Float(spec) => Ok(spec.default),
        FieldKind::U16(_) | FieldKind::Enum { .. } => {
            Err(format!("`{name}` default must be an f32"))
        }
    }
}

fn validate_voltage_defaults(fields: &[Field]) -> Result<(), String> {
    let minimum = float_default(fields, "min_v")?;
    let maximum = float_default(fields, "max_v")?;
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
            field.name,
            label,
            field.kind.xml_type()
        );
        match &field.kind {
            FieldKind::Enum {
                raw_default,
                variants,
                ..
            } => {
                let _ = write!(output, "<valInt>{raw_default}</valInt>");
                for value in variants {
                    let _ = write!(output, "<enumNames>{}</enumNames>", xml_escape(value));
                }
                let _ = write!(output, "<vTx>0</vTx>");
            }
            FieldKind::U16(spec) => {
                let _ = write!(
                    output,
                    "<valInt>{}</valInt><minInt>{}</minInt><maxInt>{}</maxInt><stepInt>{}</stepInt><suffix>{}</suffix><vTx>9</vTx><vTx>3</vTx>",
                    spec.raw_default,
                    spec.min,
                    spec.max,
                    spec.step,
                    xml_escape(&spec.suffix)
                );
            }
            FieldKind::Float(spec) => {
                let _ = write!(
                    output,
                    "<valDouble>{}</valDouble><minDouble>{}</minDouble><maxDouble>{}</maxDouble><stepDouble>{}</stepDouble><suffix>{}</suffix><vTx>9</vTx>",
                    spec.raw_default,
                    spec.min,
                    spec.max,
                    spec.step,
                    xml_escape(&spec.suffix)
                );
            }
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
        fields.iter().map(Field::wire_width).sum::<usize>()
    );
    let _ = writeln!(
        output,
        "pub(crate) const VESC_TOOL_FLOAT_COUNT: usize = {};",
        fields.iter().filter(|field| field.kind.is_float()).count()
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
        match &field.kind {
            FieldKind::Float(spec) => {
                let _ = writeln!(
                    output,
                    "pub(crate) const SETTING_DEFAULT_{ident}: f32 = {:?}_f32;",
                    spec.default
                );
            }
            FieldKind::U16(spec) => {
                let _ = writeln!(
                    output,
                    "pub(crate) const SETTING_DEFAULT_{ident}: u16 = {}_u16;",
                    spec.default
                );
            }
            FieldKind::Enum { default, .. } => {
                let _ = writeln!(
                    output,
                    "pub(crate) const SETTING_DEFAULT_{ident}: u8 = {default}_u8;"
                );
            }
        }
        offset += field.wire_width();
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
