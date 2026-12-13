use std::io::{self, Write};
use std::string::{String, ToString};

use super::{ConfigChoice, ConfigField, ConfigKind, ConfigValue, VescConfig};

/// Print opted-in settings metadata and uncompressed XML for `cargo vescpkg preview`.
///
/// Returns `Ok(false)` unless the first argument is `--vescpkg-preview-metadata`.
/// Metadata uses tab-separated rows; backslash, tab, carriage return, and
/// newline characters are escaped as `\\`, `\t`, `\r`, and `\n`. Field rows
/// end with the optional editor step and decimal places, as empty columns when
/// those values are not configured.
///
/// # Errors
/// Returns an I/O error if output cannot be written or preview was not enabled
/// with `#[vesc(preview = true)]` on the configuration type.
pub fn run_settings_preview_cli<C: VescConfig>() -> io::Result<bool> {
    let mut arguments = std::env::args();
    let _program = arguments.next();
    if arguments.next().as_deref() != Some("--vescpkg-preview-metadata") {
        return Ok(false);
    }
    if !C::PREVIEW {
        return Err(io::Error::other(
            "settings preview is disabled; add #[vesc(preview = true)] to the config type",
        ));
    }

    let mut output = io::BufWriter::new(io::stdout().lock());
    for field in C::FIELDS {
        write_field(&mut output, field)?;
    }
    output.write_all(b"--xml--\n")?;
    output.write_all(C::XML_UNCOMPRESSED)?;
    output.flush()?;
    Ok(true)
}

fn write_field(output: &mut impl Write, field: &ConfigField) -> io::Result<()> {
    let kind = match field.kind {
        ConfigKind::Bool => "bool",
        ConfigKind::Unsigned => "unsigned",
        ConfigKind::Signed => "signed",
        ConfigKind::Float => "float",
        ConfigKind::Enum => "enum",
    };
    writeln!(
        output,
        "field\t{}\t{}\t{}\t{}\t{}\t{}\t{kind}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
        escape_tsv(field.name),
        escape_tsv(field.label),
        escape_tsv(field.group),
        escape_tsv(field.subgroup),
        escape_tsv(field.description),
        escape_tsv(field.tooltip),
        value(field.default),
        field.min.map_or_else(String::new, value),
        field.max.map_or_else(String::new, value),
        escape_tsv(field.unit),
        field.scale,
        field.visible_if.map_or_else(String::new, escape_tsv),
        field.step.map_or_else(String::new, |step| step.to_string()),
        field
            .decimals
            .map_or_else(String::new, |decimals| decimals.to_string()),
    )?;
    for choice in field.choices {
        write_choice(output, field.name, choice)?;
    }
    Ok(())
}

fn write_choice(output: &mut impl Write, field: &str, choice: &ConfigChoice) -> io::Result<()> {
    writeln!(
        output,
        "choice\t{}\t{}\t{}",
        escape_tsv(field),
        choice.value,
        escape_tsv(choice.label)
    )
}

fn value(value: ConfigValue) -> String {
    match value {
        ConfigValue::Bool(value) => value.to_string(),
        ConfigValue::Unsigned(value) => value.to_string(),
        ConfigValue::Signed(value) => value.to_string(),
        ConfigValue::Float(value) => value.to_string(),
    }
}

fn escape_tsv(value: &str) -> String {
    value
        .replace('\\', "\\\\")
        .replace('\t', "\\t")
        .replace('\r', "\\r")
        .replace('\n', "\\n")
}
