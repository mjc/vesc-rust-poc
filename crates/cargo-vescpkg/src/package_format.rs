use std::fs;
use std::io;
#[cfg(any(feature = "cli", test))]
use std::io::Write;
use std::num::NonZeroU64;
use std::path::{Component, Path, PathBuf};

#[cfg(any(feature = "cli", test))]
use flate2::{Compression, write::ZlibEncoder};
use pulldown_cmark::{Event, Options, Parser, html};

const PACKAGE_MAGIC: &str = "VESC Packet";
const VESC_STM32_LISP_FLASH_BYTES: usize = 128 * 1024;
const VESC_TOOL_LISP_UPLOAD_PREFIX_BYTES: usize = 6;
const VESC_TOOL_LISP_UPLOAD_HEADROOM_BYTES: usize = 6;
const VESC_LISP_DATA_LIMIT: usize = VESC_STM32_LISP_FLASH_BYTES
    - VESC_TOOL_LISP_UPLOAD_PREFIX_BYTES
    - VESC_TOOL_LISP_UPLOAD_HEADROOM_BYTES;

/// Source inputs used to build a VESC package archive.
#[derive(Debug, Clone)]
pub struct VescPackageInput<'a> {
    /// Package name embedded in the archive.
    pub name: &'a str,
    /// Markdown description used for the generated README.
    pub description_md: &'a str,
    /// Lisp loader source before native-payload packing.
    pub lisp_source: &'a str,
    /// Workspace path used to resolve Lisp imports.
    pub lisp_editor_path: &'a Path,
    /// QML source embedded in the package.
    pub qml_file: &'a str,
    /// `pkgdesc.qml` descriptor contents.
    pub pkg_desc_qml: &'a str,
    /// Whether the package's QML app should run fullscreen.
    pub qml_is_fullscreen: bool,
}

/// Compression strategy used for Qt `qCompress`-framed VESC payloads.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "cli", derive(clap::ValueEnum))]
pub enum PackageCompression {
    /// High-effort Zopfli zlib compression for minimum archive and upload sizes.
    #[default]
    Zopfli,
    /// Fast zlib level-9 compression via `flate2` for rapid development iteration.
    #[cfg(any(feature = "cli", test))]
    Fast,
}

/// Options controlling how a VESC package archive is encoded.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VescPackageBuildOptions {
    /// Strip `;` comments and redundant whitespace from Lisp scripts before packing.
    pub reduce_lisp: bool,
    /// Compression strategy used for the outer `.vescpkg` `qCompress` stream.
    pub compression: PackageCompression,
}

/// Summary of packing a `.vescpkg` archive from a `pkgdesc.qml` descriptor.
#[cfg(any(feature = "cli", test))]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackedDescriptorReport {
    /// Display name read from `pkgName`.
    pub package_name: String,
    /// Output `.vescpkg` archive path written to disk.
    pub output_path: PathBuf,
    /// Uncompressed packed `lispData` length in bytes.
    pub lisp_data_len: usize,
    /// Final compressed `.vescpkg` byte length.
    pub package_bytes_len: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PackageField<'a> {
    Text { key: &'static str, value: &'a str },
    Bytes { key: &'static str, value: &'a [u8] },
    Bool { key: &'static str, value: bool },
}

/// Builds compressed VESC package bytes from source package inputs with Lisp compaction enabled.
///
/// The VESC wire `description` field is rendered HTML derived from
/// `description_md`; the original markdown is also emitted as `description_md`.
#[cfg(test)]
pub fn build_vesc_package(input: &VescPackageInput<'_>) -> io::Result<Vec<u8>> {
    build_vesc_package_with_options(
        input,
        VescPackageBuildOptions {
            reduce_lisp: true,
            ..VescPackageBuildOptions::default()
        },
    )
}

/// Builds compressed VESC package bytes from source package inputs with explicit options.
///
/// The VESC wire `description` field is rendered HTML derived from
/// `description_md`; the original markdown is also emitted as `description_md`.
pub fn build_vesc_package_with_options(
    input: &VescPackageInput<'_>,
    options: VescPackageBuildOptions,
) -> io::Result<Vec<u8>> {
    let lisp_data =
        pack_lisp_imports_with_options(input.lisp_source, options.reduce_lisp, |path| {
            join_relative(input.lisp_editor_path, path, "Lisp import")
        })?;
    encode_package(input, &lisp_data, options.compression)
}

/// Packs and validates a `.vescpkg` archive described by an external `pkgdesc.qml`.
#[cfg(test)]
pub fn pack_vesc_package_from_descriptor(
    descriptor_path: &Path,
    output_override: Option<&Path>,
) -> io::Result<PackedDescriptorReport> {
    pack_vesc_package_from_descriptor_with_options(
        descriptor_path,
        output_override,
        VescPackageBuildOptions::default(),
    )
}

/// Packs and validates a `.vescpkg` archive with explicit build options.
#[cfg(any(feature = "cli", test))]
pub fn pack_vesc_package_from_descriptor_with_options(
    descriptor_path: &Path,
    output_override: Option<&Path>,
    options: VescPackageBuildOptions,
) -> io::Result<PackedDescriptorReport> {
    let descriptor = descriptor_path.canonicalize()?;
    let pkg_desc_qml = fs::read_to_string(&descriptor)?;
    let pkg_root = parent_directory(descriptor_path).canonicalize()?;

    let name = descriptor_string_property(&pkg_desc_qml, "pkgName")?;
    if name.trim().is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "pkgName in pkgdesc.qml must not be empty",
        ));
    }
    let qml_is_fullscreen =
        descriptor_bool_property(&pkg_desc_qml, "pkgQmlIsFullscreen")?.unwrap_or(false);
    let output_path = match output_override {
        Some(path) => path.to_path_buf(),
        None => join_relative(
            parent_directory(descriptor_path),
            descriptor_string_property(&pkg_desc_qml, "pkgOutput")?,
            "pkgOutput",
        )?,
    };
    let destination = resolve_output_path(&std::path::absolute(&output_path)?)?;
    if output_override.is_none() {
        check_package_root(&pkg_root, &destination, "pkgOutput")?;
    }

    let mut consumed = vec![descriptor];
    let mut read_asset = |property| {
        let value = optional_string_property(&pkg_desc_qml, property)?.unwrap_or_default();
        if value.is_empty() {
            return Ok::<_, io::Error>((String::new(), pkg_root.clone()));
        }
        let path = join_relative(&pkg_root, value, property)?;
        let resolved = path
            .canonicalize()
            .map_err(|error| path_error(property, &path, &error))?;
        check_package_root(&pkg_root, &resolved, property)?;
        let contents = fs::read_to_string(&resolved)
            .map_err(|error| path_error(property, &resolved, &error))?;
        consumed.push(resolved);
        Ok((contents, parent_directory(&path).to_path_buf()))
    };

    let (description_md, _) = read_asset("pkgDescriptionMd")?;
    let (lisp_source, lisp_dir) = read_asset("pkgLisp")?;
    let (qml_file, _) = read_asset("pkgQml")?;
    let input = VescPackageInput {
        name,
        description_md: &description_md,
        lisp_source: &lisp_source,
        lisp_editor_path: &lisp_dir,
        qml_file: &qml_file,
        pkg_desc_qml: &pkg_desc_qml,
        qml_is_fullscreen,
    };
    let bytes = build_vesc_package_with_import_roots(&input, &pkg_root, options, &mut consumed)?;
    let decoded = crate::package::Package::from_bytes(&bytes)
        .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error.to_string()))?;

    write_package(&destination, &consumed, &bytes)?;

    Ok(PackedDescriptorReport {
        package_name: decoded.name,
        output_path,
        lisp_data_len: decoded.lisp_data.len(),
        package_bytes_len: bytes.len(),
    })
}

#[cfg(any(feature = "cli", test))]
fn parent_directory(path: &Path) -> &Path {
    path.parent()
        .filter(|dir| !dir.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."))
}

#[cfg(any(feature = "cli", test))]
fn resolve_output_path(path: &Path) -> io::Result<PathBuf> {
    match path.canonicalize() {
        Ok(resolved) => Ok(resolved),
        Err(error) if error.kind() == io::ErrorKind::NotFound => {
            // A dangling symlink is an existing entry and cannot serve as a missing component.
            match fs::symlink_metadata(path) {
                Err(missing) if missing.kind() == io::ErrorKind::NotFound => {}
                _ => return Err(path_error("package output", path, &error)),
            }
            let (Some(parent), Some(name)) = (path.parent(), path.file_name()) else {
                return Err(path_error("package output", path, &error));
            };
            Ok(resolve_output_path(parent)?.join(name))
        }
        Err(error) => Err(path_error("package output", path, &error)),
    }
}

#[cfg(any(feature = "cli", test))]
fn write_package(destination: &Path, consumed: &[PathBuf], bytes: &[u8]) -> io::Result<()> {
    let existing = match fs::metadata(destination) {
        Ok(metadata) if metadata.is_file() => Some(same_file::Handle::from_path(destination)?),
        Ok(_) => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "Package output must be a file, found `{}`",
                    destination.display()
                ),
            ));
        }
        Err(error) if error.kind() == io::ErrorKind::NotFound => None,
        Err(error) => return Err(path_error("package output", destination, &error)),
    };
    for source in consumed {
        if destination == source
            || match &existing {
                Some(handle) => *handle == same_file::Handle::from_path(source)?,
                None => false,
            }
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "Package output would overwrite input `{}`",
                    source.display()
                ),
            ));
        }
    }
    let parent = parent_directory(destination);
    fs::create_dir_all(parent)?;
    let mut output = tempfile::NamedTempFile::new_in(parent)?;
    output.write_all(bytes)?;
    output.persist(destination).map_err(|error| error.error)?;
    Ok(())
}

#[cfg(any(feature = "cli", test))]
fn build_vesc_package_with_import_roots(
    input: &VescPackageInput<'_>,
    pkg_root: &Path,
    options: VescPackageBuildOptions,
    consumed: &mut Vec<PathBuf>,
) -> io::Result<Vec<u8>> {
    let lisp_data = if input.lisp_source.is_empty() {
        Vec::new()
    } else {
        pack_lisp_imports_with_options(input.lisp_source, options.reduce_lisp, |path| {
            let resolved = resolve_package_import(input.lisp_editor_path, pkg_root, path)?;
            consumed.push(resolved.clone());
            Ok(resolved)
        })?
    };
    encode_package(input, &lisp_data, options.compression)
}

fn encode_package(
    input: &VescPackageInput<'_>,
    lisp_data: &[u8],
    compression: PackageCompression,
) -> io::Result<Vec<u8>> {
    validate_vesc_lisp_data_len(lisp_data.len())?;

    let description_html = markdown_description_html(input.description_md);
    encode_package_fields(
        [
            PackageField::Text {
                key: "name",
                value: input.name,
            },
            PackageField::Text {
                key: "description",
                value: &description_html,
            },
            PackageField::Text {
                key: "description_md",
                value: input.description_md,
            },
            PackageField::Bytes {
                key: "lispData",
                value: lisp_data,
            },
            PackageField::Text {
                key: "qmlFile",
                value: input.qml_file,
            },
            PackageField::Text {
                key: "pkgDescQml",
                value: input.pkg_desc_qml,
            },
            PackageField::Bool {
                key: "qmlIsFullscreen",
                value: input.qml_is_fullscreen,
            },
        ],
        compression,
    )
}

pub(crate) fn descriptor_string_property<'a>(
    descriptor: &'a str,
    property: &str,
) -> io::Result<&'a str> {
    optional_string_property(descriptor, property)?.ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("pkgdesc.qml must declare property string {property}"),
        )
    })
}

fn optional_string_property<'a>(
    descriptor: &'a str,
    property: &str,
) -> io::Result<Option<&'a str>> {
    descriptor_property(descriptor, "string", property)?
        .map(|value| {
            value
                .strip_prefix('"')
                .and_then(|body| body.split_once('"'))
                .filter(|(literal, tail)| {
                    !literal.contains('\\') && strip_literal_suffix(tail).is_empty()
                })
                .map(|(literal, _)| literal)
                .ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!(
                            "{property} must be a double-quoted string literal, found `{value}`"
                        ),
                    )
                })
        })
        .transpose()
}

pub(crate) fn descriptor_bool_property(
    descriptor: &str,
    property: &str,
) -> io::Result<Option<bool>> {
    descriptor_property(descriptor, "bool", property)?
        .map(|value| match strip_literal_suffix(value) {
            "true" => Ok(true),
            "false" => Ok(false),
            _ => Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{property} must be the literal `true` or `false`, found `{value}`"),
            )),
        })
        .transpose()
}

fn descriptor_property<'a>(
    descriptor: &'a str,
    kind: &str,
    property: &str,
) -> io::Result<Option<&'a str>> {
    let mut in_block_comment = false;
    let mut lines = descriptor
        .lines()
        .filter_map(move |line| descriptor_line_code(line, &mut in_block_comment));
    let property_value = |line: &'a str| {
        let (declaration, value) = line.split_once(':')?;
        declaration
            .split_whitespace()
            .eq(["property", kind, property])
            .then_some(value.trim())
    };
    let Some(value) = lines.find_map(property_value) else {
        return Ok(None);
    };
    let following_code = lines.next().unwrap_or_default();
    if property_value(following_code).is_some() || lines.find_map(property_value).is_some() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("pkgdesc.qml declares {property} more than once"),
        ));
    }
    let following_word = following_code
        .split(|ch: char| !(ch.is_alphanumeric() || ch == '_' || ch == '$'))
        .next()
        .unwrap_or_default();
    if following_code.starts_with([
        '+', '-', '*', '/', '%', '&', '|', '^', '<', '>', '=', '!', '?', '.', '(', '[', ',', '`',
    ]) || ["in", "instanceof"].contains(&following_word)
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("pkgdesc.qml requires a literal for {property}, found a multiline expression"),
        ));
    }
    Ok(Some(value))
}

fn descriptor_line_code<'a>(line: &'a str, in_block_comment: &mut bool) -> Option<&'a str> {
    let mut chars = line.char_indices().peekable();
    let mut quote = None;
    let mut first = None;
    let mut end = 0;
    while let Some((offset, ch)) = chars.next() {
        let next = chars.peek().map(|&(_, ch)| ch);
        if *in_block_comment {
            if ch == '*' && next == Some('/') {
                chars.next();
                *in_block_comment = false;
            }
            continue;
        }

        if let Some(delimiter) = quote {
            end = offset + ch.len_utf8();
            if ch == '\\' {
                if let Some((offset, escaped)) = chars.next() {
                    end = offset + escaped.len_utf8();
                }
            } else if ch == delimiter {
                quote = None;
            }
        } else if ch == '/' && next == Some('/') {
            break;
        } else if ch == '/' && next == Some('*') {
            chars.next();
            *in_block_comment = true;
        } else if !ch.is_whitespace() {
            if ch == '"' || ch == '\'' {
                quote = Some(ch);
            }
            first.get_or_insert(offset);
            end = offset + ch.len_utf8();
        }
    }
    first.map(|start| &line[start..end])
}

fn strip_literal_suffix(value: &str) -> &str {
    value.strip_suffix(';').unwrap_or(value).trim_end()
}

fn validate_vesc_lisp_data_len(len: usize) -> io::Result<()> {
    (len <= VESC_LISP_DATA_LIMIT).then_some(()).ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!(
                "packed Lisp data is {len} bytes; VESC Tool permits at most {VESC_LISP_DATA_LIMIT} bytes inside its {VESC_STM32_LISP_FLASH_BYTES}-byte STM32 upload envelope"
            ),
        )
    })
}

fn encode_package_fields<'a>(
    fields: impl IntoIterator<Item = PackageField<'a>>,
    compression: PackageCompression,
) -> io::Result<Vec<u8>> {
    let mut data = Vec::new();
    append_string(&mut data, PACKAGE_MAGIC)?;
    fields
        .into_iter()
        .try_for_each(|field| field.append_to(&mut data))?;
    q_compress(&data, compression)
}

impl PackageField<'_> {
    fn append_to(self, buf: &mut Vec<u8>) -> io::Result<()> {
        match self {
            Self::Text { key, value } => append_len_prefixed_field(buf, key, value.as_bytes()),
            Self::Bytes { key, value } => append_len_prefixed_field(buf, key, value),
            Self::Bool { key, value } => {
                append_string(buf, key)?;
                append_i32_be(buf, 1);
                buf.push(u8::from(value));
                Ok(())
            }
        }
    }
}

fn append_len_prefixed_field(buf: &mut Vec<u8>, key: &str, value: &[u8]) -> io::Result<()> {
    if value.is_empty() {
        return Ok(());
    }

    append_string(buf, key)?;
    let len = i32::try_from(value.len()).map_err(|_| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "package field exceeds the VESC packet length limit",
        )
    })?;
    append_i32_be(buf, len);
    buf.extend_from_slice(value);
    Ok(())
}

fn append_string(buf: &mut Vec<u8>, value: &str) -> io::Result<()> {
    if value.as_bytes().contains(&0) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "NUL-terminated package string field cannot contain interior NUL bytes",
        ));
    }
    buf.extend_from_slice(value.as_bytes());
    buf.push(0);
    Ok(())
}

fn append_i32_be(buf: &mut Vec<u8>, value: i32) {
    buf.extend_from_slice(&value.to_be_bytes());
}

fn append_i16_be(buf: &mut Vec<u8>, value: i16) {
    buf.extend_from_slice(&value.to_be_bytes());
}

const ZOPFLI_ITERATION_COUNT: NonZeroU64 = NonZeroU64::new(15).unwrap();
const ZOPFLI_ITERATIONS_WITHOUT_IMPROVEMENT: NonZeroU64 = NonZeroU64::new(u64::MAX).unwrap();
const ZOPFLI_MAX_BLOCK_SPLITS: u16 = 15;

const fn zopfli_options() -> zopfli::Options {
    // 15 iterations with 15 block splits captures ~99.5% of Zopfli's max
    // compression while keeping release builds around ~1s; note `zopfli` 0.8.4
    // treats `maximum_block_splits == 0` as disabling block splitting.
    zopfli::Options {
        iteration_count: ZOPFLI_ITERATION_COUNT,
        iterations_without_improvement: ZOPFLI_ITERATIONS_WITHOUT_IMPROVEMENT,
        maximum_block_splits: ZOPFLI_MAX_BLOCK_SPLITS,
    }
}

pub(crate) fn q_compress(data: &[u8], compression: PackageCompression) -> io::Result<Vec<u8>> {
    let uncompressed_len = u32::try_from(data.len()).map_err(|_| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "package payload exceeds the Qt qCompress length limit",
        )
    })?;

    let mut output = Vec::with_capacity(4 + data.len().min(64 * 1024));
    output.extend_from_slice(&uncompressed_len.to_be_bytes());
    match compression {
        PackageCompression::Zopfli => {
            zopfli::compress(zopfli_options(), zopfli::Format::Zlib, data, &mut output)?;
        }
        #[cfg(any(feature = "cli", test))]
        PackageCompression::Fast => {
            let mut encoder = ZlibEncoder::new(output, Compression::best());
            encoder.write_all(data)?;
            output = encoder.finish()?;
        }
    }
    Ok(output)
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct LispImportPayload {
    tag: String,
    data: Vec<u8>,
}

fn pack_lisp_imports_with_options(
    code_str: &str,
    reduce_lisp: bool,
    mut resolve_import: impl FnMut(&str) -> io::Result<PathBuf>,
) -> io::Result<Vec<u8>> {
    let imports = code_str
        .lines()
        .filter_map(parse_import_line)
        .map(|(declared_path, tag)| {
            let resolved_path = resolve_import(&declared_path)?;
            let mut data = fs::read(&resolved_path)
                .map_err(|error| path_error("Lisp import", &resolved_path, &error))?;
            if reduce_lisp
                && Path::new(&declared_path)
                    .extension()
                    .and_then(|ext| ext.to_str())
                    .is_some_and(|ext| {
                        ext.eq_ignore_ascii_case("lisp") || ext.eq_ignore_ascii_case("lbm")
                    })
                && let Ok(text) = std::str::from_utf8(&data)
            {
                data = compact_lisp_source(text).into_bytes();
            }
            data.push(0);
            Ok(LispImportPayload { tag, data })
        })
        .collect::<io::Result<Vec<_>>>()?;
    let count = i16::try_from(imports.len())
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "too many Lisp imports"))?;
    let table_size = imports
        .iter()
        .map(|import| import.tag.len() + 9)
        .sum::<usize>();
    let packed_source;
    let code_for_prefix = if reduce_lisp {
        packed_source = compact_lisp_source(code_str);
        packed_source.as_str()
    } else {
        code_str
    };
    let mut packed = lisp_code_prefix(code_for_prefix)?;
    append_i16_be(&mut packed, count);

    let mut offset = packed
        .len()
        .checked_add(table_size)
        .and_then(|value| value.checked_sub(2))
        .ok_or_else(lisp_import_offset_overflow)?;
    let mut offsets = Vec::with_capacity(imports.len());
    for import in &imports {
        offset = align_lisp_payload_offset(offset)?;
        offsets.push(offset);
        offset = offset
            .checked_add(import.data.len())
            .ok_or_else(lisp_import_offset_overflow)?;
    }

    for (import, offset) in imports.iter().zip(offsets) {
        append_string(&mut packed, &import.tag)?;
        append_i32_be(
            &mut packed,
            i32::try_from(offset).map_err(|_| lisp_import_offset_overflow())?,
        );
        append_i32_be(
            &mut packed,
            i32::try_from(import.data.len()).map_err(|_| lisp_import_offset_overflow())?,
        );
    }
    for import in imports {
        let padding = (4 - ((packed.len() - 2) % 4)) % 4;
        packed.extend(std::iter::repeat_n(0, padding));
        packed.extend_from_slice(&import.data);
    }
    Ok(packed)
}

/// Strips `;` comments and redundant whitespace outside string and `LispBM` character literals.
pub(crate) fn compact_lisp_source(source: &str) -> String {
    let mut compacted = String::with_capacity(source.len());
    let mut chars = source.chars().peekable();
    let mut in_string = false;
    let mut escaped = false;
    let mut in_comment = false;
    let mut pending_newline = false;
    let mut pending_space = false;

    while let Some(ch) = chars.next() {
        if in_string {
            compacted.push(ch);
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_string = false;
            }
            continue;
        }

        if in_comment {
            if ch == '\n' {
                in_comment = false;
                if !compacted.is_empty() && !compacted.ends_with('\n') {
                    pending_newline = true;
                }
                pending_space = false;
            }
            continue;
        }

        if ch == ';' {
            in_comment = true;
            pending_space = false;
            continue;
        }

        if ch == '\n' {
            if !compacted.is_empty() && !compacted.ends_with('\n') {
                pending_newline = true;
            }
            pending_space = false;
            continue;
        }

        if ch.is_whitespace() {
            if !compacted.is_empty() && !pending_newline && !compacted.ends_with(['(', '{', '\n']) {
                pending_space = true;
            }
            continue;
        }

        if pending_newline {
            compacted.push('\n');
            pending_newline = false;
        } else if pending_space && ch != ')' && ch != '}' {
            compacted.push(' ');
        }
        pending_space = false;

        // LispBM character literals (`\#c` or `\#\n`, see tokpar.c:253-289) may
        // embed `;`, `"`, or whitespace verbatim without altering parser state.
        if ch == '\\'
            && let Some(hash) = chars.next_if_eq(&'#')
        {
            compacted.push(ch);
            compacted.push(hash);
            if let Some(literal) = chars.next() {
                compacted.push(literal);
                if literal == '\\'
                    && let Some(escaped_literal) = chars.next()
                {
                    compacted.push(escaped_literal);
                }
            }
            continue;
        }

        if ch == '"' {
            in_string = true;
        }
        compacted.push(ch);
    }

    compacted
}

fn lisp_code_prefix(code_str: &str) -> io::Result<Vec<u8>> {
    let mut packed = Vec::with_capacity(2 + code_str.len() + 1);
    append_i16_be(&mut packed, 0);
    append_null_terminated_bytes(&mut packed, code_str.as_bytes())?;
    Ok(packed)
}

fn append_null_terminated_bytes(buf: &mut Vec<u8>, bytes: &[u8]) -> io::Result<()> {
    let body = bytes.strip_suffix(&[0]).unwrap_or(bytes);
    if body.contains(&0) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "NUL-terminated Lisp payload cannot contain interior NUL bytes",
        ));
    }
    buf.extend_from_slice(bytes);
    if !bytes.ends_with(&[0]) {
        buf.push(0);
    }
    Ok(())
}

#[cfg(any(feature = "cli", test))]
fn resolve_package_import(lisp_dir: &Path, pkg_root: &Path, path: &str) -> io::Result<PathBuf> {
    let local = join_relative(lisp_dir, path, "Lisp import")?;
    let resolved = match local.canonicalize() {
        Ok(resolved) => {
            check_package_root(pkg_root, &resolved, "Lisp import")?;
            if resolved.is_file() {
                return Ok(resolved);
            }
            pkg_root.join(path).canonicalize()
        }
        Err(error) if error.kind() == io::ErrorKind::NotFound && lisp_dir != pkg_root => {
            pkg_root.join(path).canonicalize()
        }
        Err(error) => Err(error),
    }
    .map_err(|error| path_error("Lisp import", Path::new(path), &error))?;
    check_package_root(pkg_root, &resolved, "Lisp import")?;
    Ok(resolved)
}

fn align_lisp_payload_offset(offset: usize) -> io::Result<usize> {
    offset
        .checked_add(3)
        .map(|value| value & !3)
        .ok_or_else(lisp_import_offset_overflow)
}

fn lisp_import_offset_overflow() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidInput,
        "Lisp import offset exceeds the VESC package limit",
    )
}

fn markdown_description_html(markdown: &str) -> String {
    if markdown.is_empty() {
        return String::new();
    }

    let mut rendered = String::from(
        "<!DOCTYPE HTML PUBLIC \"-//W3C//DTD HTML 4.0//EN\" \"http://www.w3.org/TR/REC-html40/strict.dtd\">\n",
    );
    let events = Parser::new_ext(markdown, Options::empty()).map(|event| match event {
        Event::Html(html) | Event::InlineHtml(html) => Event::Text(html),
        event => event,
    });
    html::push_html(&mut rendered, events);
    rendered
}

fn join_relative(root: &Path, value: &str, label: &str) -> io::Result<PathBuf> {
    let path = Path::new(value);
    if path.as_os_str().is_empty()
        || path.components().any(|component| match component {
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => true,
            Component::CurDir | Component::Normal(_) => false,
        })
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("{label} requires a relative path within the package root, found `{value}`"),
        ));
    }
    Ok(root.join(path))
}

#[cfg(any(feature = "cli", test))]
fn check_package_root(root: &Path, path: &Path, label: &str) -> io::Result<()> {
    if !path.starts_with(root) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!(
                "{label} resolves outside the package root to `{}`",
                path.display()
            ),
        ));
    }
    Ok(())
}

fn path_error(label: &str, path: &Path, error: &io::Error) -> io::Error {
    io::Error::new(
        error.kind(),
        format!("{label} `{}`: {error}", path.display()),
    )
}

fn parse_import_line(line: &str) -> Option<(String, String)> {
    let trimmed = line.trim_start().strip_prefix('(')?.trim_start();
    let trimmed = trimmed.strip_prefix("import")?;
    if !trimmed.chars().next().is_some_and(char::is_whitespace) {
        return None;
    }
    let trimmed = trimmed.trim_start();

    let start = trimmed.find('"')?;
    let end = trimmed.rfind('"')?;
    if end <= start {
        return None;
    }

    let path = trimmed[start + 1..end].to_owned();
    let mut tag = trimmed[end + 1..].replace(['\r', ' ', ')', '\''], "");
    if let Some(index) = tag.find(';') {
        tag.truncate(index);
    }

    if path.is_empty() || tag.is_empty() {
        return None;
    }

    Some((path, tag))
}

#[cfg(test)]
mod tests {
    use std::fs;

    use crate::package::Package;

    use super::{
        PackageCompression, VESC_LISP_DATA_LIMIT, VESC_STM32_LISP_FLASH_BYTES,
        VESC_TOOL_LISP_UPLOAD_HEADROOM_BYTES, VESC_TOOL_LISP_UPLOAD_PREFIX_BYTES,
        VescPackageBuildOptions, VescPackageInput, build_vesc_package_with_options,
        compact_lisp_source, pack_vesc_package_from_descriptor,
        pack_vesc_package_from_descriptor_with_options, parse_import_line, q_compress,
        validate_vesc_lisp_data_len,
    };

    #[test]
    fn parses_import_lines_with_whitespace_after_parenthesis() {
        assert_eq!(
            parse_import_line("( import \"src/package_lib.bin\" 'package-lib)"),
            Some(("src/package_lib.bin".to_owned(), "package-lib".to_owned()))
        );
    }

    #[test]
    fn accepts_only_lisp_data_that_fits_the_real_vesc_tool_stm32_upload_limit() {
        let error =
            validate_vesc_lisp_data_len(VESC_LISP_DATA_LIMIT + 1).expect_err("oversized Lisp");

        assert!(error.to_string().contains("VESC Tool permits"));
        assert!(validate_vesc_lisp_data_len(VESC_LISP_DATA_LIMIT).is_ok());
        assert_eq!(
            VESC_LISP_DATA_LIMIT
                + VESC_TOOL_LISP_UPLOAD_PREFIX_BYTES
                + VESC_TOOL_LISP_UPLOAD_HEADROOM_BYTES,
            VESC_STM32_LISP_FLASH_BYTES
        );
    }

    #[test]
    fn packs_external_descriptor_resolving_imports_from_lisp_and_descriptor_dirs() {
        let temp = tempfile::tempdir().expect("create tempdir");
        let root = temp.path();
        fs::create_dir_all(root.join("lisp")).expect("create lisp dir");
        fs::create_dir_all(root.join("src")).expect("create src dir");

        fs::write(root.join("README-gen.md"), "# Example\n\nBody.\n").expect("write md");
        fs::write(root.join("ui.qml"), "import QtQuick 2.15\nItem {}\n").expect("write qml");
        fs::write(root.join("src/package_lib.bin"), [0x7f, b'E', b'L', b'F']).expect("write bin");
        fs::write(
            root.join("lisp/bms.lisp"),
            "(defun bms-loop () (sleep 1))\n",
        )
        .expect("write bms lisp");
        fs::write(root.join("bms.lisp"), "wrong payload").expect("write fallback");
        fs::write(
            root.join("lisp/package.lisp"),
            "(import \"src/package_lib.bin\" 'package-lib)\n(import \"bms.lisp\" 'bms)\n",
        )
        .expect("write root lisp");
        fs::write(
            root.join("pkgdesc.qml"),
            "import QtQuick 2.15\n\nItem {\n    property string pkgName: \"Refloat\"\n    property string pkgDescriptionMd: \"README-gen.md\"\n    property string pkgLisp: \"lisp/package.lisp\"\n    property string pkgQml: \"ui.qml\"\n    property bool pkgQmlIsFullscreen: false\n    property string pkgOutput: \"out/refloat.vescpkg\"\n}\n",
        )
        .expect("write pkgdesc");

        let report = pack_vesc_package_from_descriptor(&root.join("pkgdesc.qml"), None)
            .expect("pack descriptor");
        assert_eq!(report.package_name, "Refloat");
        assert_eq!(report.output_path, root.join("out/refloat.vescpkg"));
        assert!(report.output_path.is_file());

        let bytes = fs::read(&report.output_path).expect("read packed archive");
        let decoded = Package::from_bytes(&bytes).expect("decode packed archive");
        assert_eq!(decoded.name, "Refloat");
        assert_eq!(decoded.description_md, "# Example\n\nBody.\n");
        assert_eq!(decoded.lisp_data.len(), report.lisp_data_len);
        assert!(decoded.qml_app_ui.is_some());
        assert!(
            decoded
                .lisp_data
                .ends_with(b"(defun bms-loop () (sleep 1))\n\0")
        );
    }

    fn qml_fixture(properties: &str) -> (tempfile::TempDir, std::path::PathBuf) {
        let temp = tempfile::tempdir().expect("create package root");
        let descriptor = temp.path().join("pkgdesc.qml");
        fs::write(temp.path().join("ui.qml"), "Item {}").expect("write QML");
        fs::write(
            &descriptor,
            format!("Item {{\nproperty string pkgName: \"Example\"\n{properties}\n}}"),
        )
        .expect("write descriptor");
        (temp, descriptor)
    }

    #[test]
    fn output_override_accepts_missing_or_declared_output() {
        for declared in ["", "property string pkgOutput: \"ignored.vescpkg\""] {
            let (root, descriptor) =
                qml_fixture(&format!("property string pkgQml: \"ui.qml\"\n{declared}"));
            let outside = tempfile::tempdir().expect("create output directory");
            let output = outside.path().join("chosen.vescpkg");
            let report = pack_vesc_package_from_descriptor(&descriptor, Some(&output))
                .expect("pack with explicit output");
            assert_eq!(report.output_path, output);
            assert!(output.is_file());
            assert!(!root.path().join("ignored.vescpkg").exists());
        }
    }

    #[test]
    fn empty_lisp_is_omitted_and_an_empty_package_is_rejected() {
        let (_root, descriptor) = qml_fixture(
            "property string pkgLisp: \"\"\nproperty string pkgQml: \"ui.qml\"\nproperty string pkgOutput: \"out.vescpkg\"",
        );
        let report = pack_vesc_package_from_descriptor(&descriptor, None).expect("pack QML");
        assert_eq!(report.lisp_data_len, 0);

        for qml in ["", "property string pkgQml: \"\""] {
            let (root, descriptor) = qml_fixture(&format!("property string pkgLisp: \"\"\n{qml}"));
            let output = root.path().join("empty.vescpkg");
            let error = pack_vesc_package_from_descriptor(&descriptor, Some(&output))
                .expect_err("reject package with no Lisp or QML");
            assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
            assert!(!output.exists());
        }
    }

    #[test]
    fn descriptor_properties_accept_literal_comments_and_reject_expressions() {
        let strings = |value| {
            let descriptor = format!("property string pkgName: {value}");
            super::descriptor_string_property(&descriptor, "pkgName").map(str::to_owned)
        };
        let bools = |value| {
            super::descriptor_bool_property(
                &format!("property bool pkgQmlIsFullscreen: {value}"),
                "pkgQmlIsFullscreen",
            )
        };
        assert_eq!(strings(r#""a//b;" ; // text"#).unwrap(), "a//b;");
        assert_eq!(bools("false; // text").unwrap(), Some(false));
        assert!(strings(r#""a" + "b""#).is_err());
        assert!(strings(r#""a"b""#).is_err());
        assert!(bools("false || true").is_err());
    }

    #[test]
    fn descriptor_properties_ignore_block_comments() {
        let declaration = r#"property string pkgName: "New""#;
        for comment in [
            r#"/* property string pkgName: "Old" */"#,
            "/*\nproperty string pkgName: \"Old\"\n*/",
            "Item { /*\nproperty string pkgName: \"Old\"\n*/ }",
        ] {
            for descriptor in [
                format!("{comment}\n{declaration}"),
                format!("{declaration}\n{comment}"),
            ] {
                assert_eq!(
                    super::descriptor_string_property(&descriptor, "pkgName").unwrap(),
                    "New"
                );
            }
            let error = super::descriptor_string_property(comment, "pkgName")
                .expect_err("require an uncommented pkgName");
            assert_eq!(error.kind(), std::io::ErrorKind::InvalidInput);
            assert_eq!(
                error.to_string(),
                "pkgdesc.qml must declare property string pkgName"
            );
        }
    }

    #[test]
    fn descriptor_block_comment_markers_in_strings_are_literal() {
        let descriptor = r#"
property string other: "/*"
property string pkgName: "/* New */"
"#;
        assert_eq!(
            super::descriptor_string_property(descriptor, "pkgName").unwrap(),
            "/* New */"
        );
    }

    #[test]
    fn descriptor_string_property_rejects_multiline_concatenation() {
        let descriptor = "property string pkgOutput: \"first.vescpkg\"\n    + \".suffix\"";
        let error = super::descriptor_string_property(descriptor, "pkgOutput")
            .expect_err("reject multiline concatenation");
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidInput);
    }

    #[test]
    fn descriptor_bool_property_rejects_multiline_expression() {
        let descriptor = "property bool pkgQmlIsFullscreen: false\n    || true";
        let error = super::descriptor_bool_property(descriptor, "pkgQmlIsFullscreen")
            .expect_err("reject multiline boolean expression");
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidInput);
    }

    #[test]
    fn descriptor_property_checks_for_continuations_after_comments() {
        let descriptor = "property bool pkgQmlIsFullscreen: false // explanation\n\n\
                          // still a comment\n/* ignored\n   */ ? true : false";
        let error = super::descriptor_bool_property(descriptor, "pkgQmlIsFullscreen")
            .expect_err("reject ternary expression after comments");
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidInput);
    }

    #[test]
    fn descriptor_property_accepts_qml_siblings_after_comments() {
        for sibling in [
            "property string pkgName: \"Name\"",
            "Item {",
            "id: descriptor",
            "}",
            "Component.onCompleted: setup()",
            "",
        ] {
            let descriptor = format!(
                "property string pkgOutput: \"first.vescpkg\"\n\n\
                 // + is part of this comment\n/* another\n   comment */\n{sibling}"
            );
            assert_eq!(
                super::descriptor_string_property(&descriptor, "pkgOutput").unwrap(),
                "first.vescpkg"
            );
        }
    }

    #[test]
    fn rejects_output_that_aliases_a_consumed_file() {
        let (root, descriptor) = qml_fixture(
            "property string pkgQml: \"ui.qml\"\nproperty string pkgOutput: \"pkgdesc.qml\"",
        );
        let source = fs::read(&descriptor).unwrap();
        fs::hard_link(root.path().join("ui.qml"), root.path().join("alias")).unwrap();
        for output in [
            None,
            Some(root.path().join("./ui.qml")),
            Some(root.path().join("alias")),
        ] {
            let error = pack_vesc_package_from_descriptor(&descriptor, output.as_deref())
                .expect_err("reject self-overwrite");
            assert!(error.to_string().contains("overwrite"));
        }
        assert_eq!(fs::read(&descriptor).unwrap(), source);
        assert_eq!(
            fs::read_to_string(root.path().join("ui.qml")).unwrap(),
            "Item {}"
        );
    }

    #[test]
    fn rejects_output_that_aliases_a_lisp_import() {
        let (root, descriptor) = qml_fixture("property string pkgLisp: \"main.lisp\"");
        let payload = root.path().join("payload");
        fs::write(&payload, b"import data").unwrap();
        fs::write(root.path().join("main.lisp"), "(import \"payload\" 'asset)").unwrap();

        let error = pack_vesc_package_from_descriptor(&descriptor, Some(&payload))
            .expect_err("reject import overwrite");
        assert!(error.to_string().contains("overwrite"));
        assert_eq!(fs::read(payload).unwrap(), b"import data");

        let report = pack_vesc_package_from_descriptor(
            &descriptor,
            Some(&root.path().join("lisp-only.vescpkg")),
        )
        .expect("pack Lisp with omitted pkgQml");
        assert!(report.lisp_data_len > 0);
    }

    #[cfg(unix)]
    #[test]
    fn rejects_symlinks_that_escape_the_package_root() {
        use std::os::unix::fs::symlink;

        let outside = tempfile::tempdir().expect("create external directory");
        fs::write(outside.path().join("ui.qml"), "Item {}").expect("write external QML");
        for properties in [
            "property string pkgQml: \"link/ui.qml\"\nproperty string pkgOutput: \"out.vescpkg\"",
            "property string pkgQml: \"ui.qml\"\nproperty string pkgOutput: \"link/new/out.vescpkg\"",
            "property string pkgLisp: \"main.lisp\"\nproperty string pkgOutput: \"out.vescpkg\"",
        ] {
            let (root, descriptor) = qml_fixture(properties);
            symlink(outside.path(), root.path().join("link")).expect("create escaping symlink");
            fs::write(
                root.path().join("main.lisp"),
                "(import \"link/ui.qml\" 'payload)",
            )
            .expect("write import");
            let error = pack_vesc_package_from_descriptor(&descriptor, None)
                .expect_err("reject escaping symlink");
            assert!(error.to_string().contains("package root"));
        }
        assert!(!outside.path().join("new").exists());
    }

    #[test]
    fn rejects_parent_traversal_in_descriptor_paths() {
        let temp = tempfile::tempdir().expect("create tempdir");
        let root = temp.path();
        fs::write(
            root.join("pkgdesc.qml"),
            "Item {\n    property string pkgName: \"Bad\"\n    property string pkgDescriptionMd: \"../secret.md\"\n    property string pkgLisp: \"\"\n    property string pkgQml: \"\"\n    property string pkgOutput: \"bad.vescpkg\"\n}\n",
        )
        .expect("write bad pkgdesc");

        let error = pack_vesc_package_from_descriptor(&root.join("pkgdesc.qml"), None)
            .expect_err("reject traversal");
        assert!(error.to_string().contains("relative"));
    }

    #[test]
    fn compacts_lisp_comments_and_whitespace_without_corrupting_strings() {
        let source = "\
; header comment\n\
(defun demo () {\n\
    ; indented comment\n\
    (print   \"keep ; comment and   spaces \\\"here\\\"\")  ; trailing comment\n\
    (print \"first line\n\
;second line inside multiline string\n\n\
  third line\")\n\
    (list \\#; \\#\" \\#  \\#\\\\)\n\
    (var x   (+  1   2 ))\n\
})\n";
        assert_eq!(
            compact_lisp_source(source),
            "(defun demo () {\n\
(print \"keep ; comment and   spaces \\\"here\\\"\")\n\
(print \"first line\n\
;second line inside multiline string\n\n\
  third line\")\n\
(list \\#; \\#\" \\#  \\#\\\\)\n\
(var x (+ 1 2))\n\
})"
        );
        assert_eq!(compact_lisp_source("; only a comment\n   ; another\n"), "");
    }

    #[test]
    fn reduce_lisp_shrinks_packed_lisp_data_while_leaving_binary_imports_intact() {
        let (root, descriptor) = qml_fixture("property string pkgLisp: \"main.lisp\"");
        let binary_asset = vec![0x7f, b';', b' ', 0x00, 0xaa, 0xbb];
        fs::write(root.path().join("asset.bin"), &binary_asset).unwrap();
        fs::write(
            root.path().join("helper.lisp"),
            "; comment\n(define   x   42)\n(define y \"multi\n;keep\")\n",
        )
        .unwrap();
        fs::write(
            root.path().join("extra.lbm"),
            "; comment\n(list \\#; \\#\"  1)\n",
        )
        .unwrap();
        fs::write(
            root.path().join("main.lisp"),
            "; comment\n(import \"asset.bin\" 'asset)\n(import \"helper.lisp\" 'helper)\n(import \"extra.lbm\" 'extra)\n",
        )
        .unwrap();

        let full_out = root.path().join("full.vescpkg");
        let slim_out = root.path().join("slim.vescpkg");
        let full = pack_vesc_package_from_descriptor(&descriptor, Some(&full_out)).expect("full");
        let slim = pack_vesc_package_from_descriptor_with_options(
            &descriptor,
            Some(&slim_out),
            VescPackageBuildOptions {
                reduce_lisp: true,
                ..VescPackageBuildOptions::default()
            },
        )
        .expect("slim");

        assert!(slim.lisp_data_len < full.lisp_data_len);
        let decoded = Package::from_bytes(&fs::read(&slim_out).unwrap()).expect("decode slim");
        assert!(
            decoded
                .lisp_data
                .windows(binary_asset.len())
                .any(|w| w == binary_asset)
        );
        assert!(
            decoded
                .lisp_data
                .windows(b"(define x 42)\n(define y \"multi\n;keep\")".len())
                .any(|w| w == b"(define x 42)\n(define y \"multi\n;keep\")")
        );
        assert!(
            decoded
                .lisp_data
                .windows(b"(list \\#; \\#\" 1)".len())
                .any(|w| w == b"(list \\#; \\#\" 1)")
        );
    }

    #[cfg(unix)]
    #[test]
    fn reduce_lisp_uses_declared_import_extension_across_in_tree_symlinks() {
        use std::os::unix::fs::symlink;

        let (root, descriptor) = qml_fixture("property string pkgLisp: \"main.lisp\"");
        let target_bytes = b"alpha;beta\n";
        fs::write(root.path().join("payload.lisp"), target_bytes).unwrap();
        symlink(
            root.path().join("payload.lisp"),
            root.path().join("payload.bin"),
        )
        .unwrap();
        fs::write(
            root.path().join("main.lisp"),
            "(import \"payload.bin\" 'linked-bin)\n",
        )
        .unwrap();

        let slim_out = root.path().join("slim.vescpkg");
        pack_vesc_package_from_descriptor_with_options(
            &descriptor,
            Some(&slim_out),
            VescPackageBuildOptions {
                reduce_lisp: true,
                ..VescPackageBuildOptions::default()
            },
        )
        .expect("pack with symlinked .bin import");

        let decoded = Package::from_bytes(&fs::read(&slim_out).unwrap()).expect("decode slim");
        assert!(
            decoded
                .lisp_data
                .windows(target_bytes.len())
                .any(|w| w == target_bytes)
        );
    }
    #[test]
    fn q_compress_validates_qt_zlib_framing_for_fast_and_zopfli() {
        use std::io::Read;

        let mut payload = Vec::new();
        for i in 0..120 {
            payload.extend_from_slice(
                format!(
                    "Item {{ id: item_{i}; width: 320; height: 240; text: \"Float Out Boy\" }}\n"
                )
                .as_bytes(),
            );
        }

        let fast = q_compress(&payload, PackageCompression::Fast).expect("fast q_compress");
        let zopfli = q_compress(&payload, PackageCompression::Zopfli).expect("zopfli q_compress");

        for encoded in [&fast, &zopfli] {
            assert!(encoded.len() >= 6);
            assert_eq!(
                u32::from_be_bytes(encoded[..4].try_into().unwrap()) as usize,
                payload.len()
            );
            // Standard zlib header (CMF=0x78 deflate/32KiB, FCHECK multiple of 31).
            assert_eq!(encoded[4], 0x78);
            assert_eq!(u16::from_be_bytes([encoded[4], encoded[5]]) % 31, 0);

            let mut decoded = Vec::new();
            flate2::read::ZlibDecoder::new(&encoded[4..])
                .read_to_end(&mut decoded)
                .expect("valid zlib stream");
            assert_eq!(decoded, payload);
        }
        assert!(
            zopfli.len() <= fast.len(),
            "zopfli ({}) should be <= fast ({})",
            zopfli.len(),
            fast.len()
        );
    }

    #[test]
    fn build_and_pack_support_fast_and_zopfli_with_exact_roundtrip() {
        let (root, descriptor) = qml_fixture(
            "property string pkgLisp: \"main.lisp\"\nproperty string pkgQml: \"ui.qml\"",
        );
        let qml = "import QtQuick 2.15\n".to_owned()
            + &"Rectangle { color: \"#112233\"; width: 100; height: 50 }\n".repeat(60);
        let lisp = "(defun step () (print \"ok\"))\n".repeat(40);
        fs::write(root.path().join("ui.qml"), &qml).unwrap();
        fs::write(root.path().join("main.lisp"), &lisp).unwrap();

        let fast_out = root.path().join("fast.vescpkg");
        let zopfli_out = root.path().join("zopfli.vescpkg");
        let fast_report = pack_vesc_package_from_descriptor_with_options(
            &descriptor,
            Some(&fast_out),
            VescPackageBuildOptions {
                reduce_lisp: false,
                compression: PackageCompression::Fast,
            },
        )
        .expect("pack fast");
        let zopfli_report = pack_vesc_package_from_descriptor_with_options(
            &descriptor,
            Some(&zopfli_out),
            VescPackageBuildOptions {
                reduce_lisp: false,
                compression: PackageCompression::Zopfli,
            },
        )
        .expect("pack zopfli");

        assert!(zopfli_report.package_bytes_len <= fast_report.package_bytes_len);

        let fast_pkg = Package::read(&fast_out).expect("decode fast");
        let zopfli_pkg = Package::read(&zopfli_out).expect("decode zopfli");
        assert_eq!(fast_pkg, zopfli_pkg);
        assert_eq!(zopfli_pkg.qml_app_ui.unwrap().source, qml);

        let direct_fast = build_vesc_package_with_options(
            &VescPackageInput {
                name: "Example",
                description_md: "# Example\n",
                lisp_source: &lisp,
                lisp_editor_path: root.path(),
                qml_file: &qml,
                pkg_desc_qml: "Item {}",
                qml_is_fullscreen: false,
            },
            VescPackageBuildOptions {
                reduce_lisp: false,
                compression: PackageCompression::Fast,
            },
        )
        .expect("direct fast");
        let direct_zopfli = build_vesc_package_with_options(
            &VescPackageInput {
                name: "Example",
                description_md: "# Example\n",
                lisp_source: &lisp,
                lisp_editor_path: root.path(),
                qml_file: &qml,
                pkg_desc_qml: "Item {}",
                qml_is_fullscreen: false,
            },
            VescPackageBuildOptions {
                reduce_lisp: false,
                compression: PackageCompression::Zopfli,
            },
        )
        .expect("direct zopfli");
        assert!(direct_zopfli.len() <= direct_fast.len());
        assert_eq!(
            Package::from_bytes(&direct_fast).expect("decode direct fast"),
            Package::from_bytes(&direct_zopfli).expect("decode direct zopfli")
        );
    }

    #[test]
    fn build_vesc_package_compacts_lisp_comments_and_whitespace_by_default() {
        let dir = tempfile::tempdir().expect("create tempdir");
        fs::write(dir.path().join("pkg.bin"), [0x7f, b';', b' ', 0x00]).expect("write bin");
        fs::write(
            dir.path().join("bms.lisp"),
            "; bms comment\n(defun bms-loop ()   (sleep 0.2))\n",
        )
        .expect("write bms lisp");

        let pkg_bytes = super::build_vesc_package(&super::VescPackageInput {
            name: "Compacted",
            description_md: "# Compacted\n",
            lisp_source: "; loader comment\n(import \"pkg.bin\" 'pkg)\n(import \"bms.lisp\" 'bms)\n",
            lisp_editor_path: dir.path(),
            qml_file: "Item {}\n",
            pkg_desc_qml: "Item {}\n",
            qml_is_fullscreen: false,
        })
        .expect("build vesc package");

        let decoded = Package::from_bytes(&pkg_bytes).expect("decode package");
        assert!(
            !decoded
                .lisp_data
                .windows(b"loader comment".len())
                .any(|w| w == b"loader comment")
        );
        assert!(
            !decoded
                .lisp_data
                .windows(b"bms comment".len())
                .any(|w| w == b"bms comment")
        );
        assert!(
            decoded
                .lisp_data
                .windows(b"(defun bms-loop () (sleep 0.2))\0".len())
                .any(|w| w == b"(defun bms-loop () (sleep 0.2))\0")
        );
    }

    mod proptests {
        use std::io::Read;
        use std::path::Path;

        use flate2::read::ZlibDecoder;
        use proptest::collection::vec;
        use proptest::prelude::{
            ProptestConfig, Strategy, any, prop_assert, prop_assert_eq, proptest,
        };

        use super::{
            Package, PackageCompression, VescPackageBuildOptions, VescPackageInput,
            build_vesc_package_with_options, compact_lisp_source, parse_import_line, q_compress,
        };

        fn utf8_no_nul(max_chars: usize) -> impl Strategy<Value = String> {
            vec(
                any::<char>().prop_filter("non-nul", |&c| c != '\0'),
                0..=max_chars,
            )
            .prop_map(|chars| chars.into_iter().collect())
        }

        fn escape_lisp_string(raw: &str) -> String {
            let mut out = String::with_capacity(raw.len());
            for ch in raw.chars() {
                match ch {
                    '\\' => out.push_str("\\\\"),
                    '"' => out.push_str("\\\""),
                    other => out.push(other),
                }
            }
            out
        }

        proptest! {
            #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, ..ProptestConfig::default() })]

            #[test]
            fn compact_lisp_source_never_panics_and_is_idempotent(source in any::<String>()) {
                let once = compact_lisp_source(&source);
                let twice = compact_lisp_source(&once);
                prop_assert_eq!(twice, once);
            }

            #[test]
            fn compact_lisp_source_preserves_string_literals_and_strips_comments(raw_lit in any::<String>()) {
                let escaped = escape_lisp_string(&raw_lit);
                let literal = format!("\"{escaped}\"");
                let source = format!(
                    "; top_secret_comment\n(define   msg   {literal}  )  ; trailing_comment \"quoted\"\n(print\t{literal}\n)\n"
                );
                let compacted = compact_lisp_source(&source);
                prop_assert!(compacted.contains(&literal));
                prop_assert!(!compacted.contains("top_secret_comment"));
                prop_assert!(!compacted.contains("trailing_comment"));
                prop_assert_eq!(compact_lisp_source(&compacted), compacted);
            }
        }

        proptest! {
            #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

            #[test]
            fn q_compress_fast_and_zopfli_round_trip_arbitrary_bytes(
                payload in vec(any::<u8>(), 0..512),
                use_zopfli in any::<bool>(),
            ) {
                let mode = if use_zopfli {
                    PackageCompression::Zopfli
                } else {
                    PackageCompression::Fast
                };
                let encoded = q_compress(&payload, mode).expect("q_compress succeeds");
                prop_assert!(encoded.len() >= 6);
                let len_bytes: [u8; 4] = encoded[..4].try_into().expect("4-byte prefix");
                prop_assert_eq!(
                    u32::from_be_bytes(len_bytes),
                    u32::try_from(payload.len()).expect("payload fits u32")
                );
                let mut decoded = Vec::new();
                ZlibDecoder::new(&encoded[4..])
                    .read_to_end(&mut decoded)
                    .expect("valid zlib stream");
                prop_assert_eq!(decoded, payload);
            }

            #[test]
            fn build_vesc_package_round_trips_arbitrary_utf8_inputs(
                name in utf8_no_nul(48),
                description_md in utf8_no_nul(128),
                raw_lisp in utf8_no_nul(192),
                qml_file in utf8_no_nul(192),
                fullscreen in any::<bool>(),
            ) {
                // Keep Lisp free of `(import ...)` directives so no external files are read.
                let lisp_source: String = raw_lisp
                    .lines()
                    .filter(|line| parse_import_line(line).is_none())
                    .collect::<Vec<_>>()
                    .join("\n");

                let bytes = build_vesc_package_with_options(
                    &VescPackageInput {
                        name: &name,
                        description_md: &description_md,
                        lisp_source: &lisp_source,
                        lisp_editor_path: Path::new("."),
                        qml_file: &qml_file,
                        pkg_desc_qml: "Item {}",
                        qml_is_fullscreen: fullscreen,
                    },
                    VescPackageBuildOptions {
                        reduce_lisp: false,
                        compression: PackageCompression::Fast,
                    },
                )
                .expect("build package");

                let decoded = Package::from_bytes(&bytes).expect("decode built package");
                prop_assert_eq!(decoded.name, name);
                prop_assert_eq!(decoded.description_md, description_md);

                let mut expected_lisp = vec![0_u8, 0];
                expected_lisp.extend_from_slice(lisp_source.as_bytes());
                expected_lisp.push(0);
                expected_lisp.extend_from_slice(&[0_u8, 0]);
                prop_assert_eq!(decoded.lisp_data, expected_lisp);

                if qml_file.is_empty() {
                    prop_assert!(decoded.qml_app_ui.is_none());
                } else {
                    let ui = decoded.qml_app_ui.expect("QML UI present");
                    prop_assert_eq!(ui.source(), qml_file.as_str());
                    prop_assert_eq!(ui.is_fullscreen(), fullscreen);
                }
            }
        }
    }
}
