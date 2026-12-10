use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

use crate::package::Package;
use crate::package_format::PackageCompression;
use crate::package_install::qml_compress;

use super::sha256_hex;

/// VESC STM32 Lisp flash limit matching `package_format::VESC_LISP_DATA_LIMIT`.
pub(super) const VESC_LISP_DATA_LIMIT_BYTES: usize = 128 * 1024 - 12;

/// One imported payload unpacked from a `.vescpkg` `lispData` blob.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LispImportSize {
    /// Import tag name recorded in the `lispData` header table.
    pub tag: String,
    /// Stored byte length in `lispData` (including trailing NUL terminator if present).
    pub stored_bytes: usize,
    /// Payload byte length excluding the trailing NUL terminator added by VESC packing.
    pub payload_bytes: usize,
    /// Whether the imported payload contains non-UTF-8 binary bytes (such as a native library).
    pub is_binary: bool,
    /// Whether the embedded Lisp source loads this import via `(load-native-lib <tag>)`.
    pub is_native_lib: bool,
}

/// Size summary decoded directly from a `.vescpkg` archive without rebuilding its source.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackageSizeSummary {
    /// Display name from the package header.
    pub package_name: String,
    /// Path the `.vescpkg` bytes were read from, if any.
    pub path: Option<PathBuf>,
    /// Compressed `.vescpkg` archive byte length.
    pub vescpkg_bytes: usize,
    /// Lowercase hexadecimal SHA-256 digest of the `.vescpkg` archive bytes.
    pub vescpkg_sha256: String,
    /// Uncompressed `lispData` byte length.
    pub lisp_data_bytes: usize,
    /// Remaining bytes below VESC's 131,060-byte STM32 Lisp flash upload limit.
    pub lisp_headroom_bytes: isize,
    /// Embedded Lisp source byte length (excluding import table and imported blobs).
    pub lisp_source_bytes: usize,
    /// Imported blobs packed into `lispData` (for example native binaries or Lisp modules).
    pub imports: Vec<LispImportSize>,
    /// Largest native binary import size found inside `lispData`, if any.
    pub native_import_bytes: Option<usize>,
    /// Embedded QML source byte length.
    pub qml_bytes: usize,
    /// `qCompress`-encoded QML upload payload length, if QML is present.
    pub qml_compressed_bytes: usize,
    /// Original Markdown description length.
    pub description_md_bytes: usize,
    /// Rendered HTML description length.
    pub description_html_bytes: usize,
}

/// Unpack the embedded Lisp source length and import table from VESC `lispData`.
///
/// Follows `vesc_tool/codeloader.cpp` (`lispUnpackImports`) and `bldc`
/// `lispif_vesc_extensions.c` (`ext_import`): 2-byte zero flags prefix, NUL-terminated
/// Lisp source, `u16` import count (`< 500`), then per-import NUL-terminated tag,
/// `i32` offset (relative to `lisp_data[2..]`), and `i32` stored length.
#[must_use]
pub(super) fn parse_lisp_data_imports(lisp_data: &[u8]) -> (usize, Vec<LispImportSize>) {
    const MAX_VESC_LISP_IMPORTS: usize = 500;
    const MIN_IMPORT_ENTRY_BYTES: usize = 1 + 8;

    if lisp_data.len() < 4 || u16::from_be_bytes([lisp_data[0], lisp_data[1]]) != 0 {
        return (lisp_data.len(), Vec::new());
    }
    let Some(nul_rel) = lisp_data[2..].iter().position(|byte| *byte == 0) else {
        return (lisp_data.len(), Vec::new());
    };
    let source_bytes = nul_rel;
    let native_lib_tags = std::str::from_utf8(&lisp_data[2..2 + source_bytes])
        .ok()
        .map(extract_native_lib_tags)
        .unwrap_or_default();
    let mut cursor = 2 + nul_rel + 1;
    let Some(count_bytes) = lisp_data.get(cursor..cursor + 2) else {
        return (source_bytes, Vec::new());
    };
    let count = usize::from(u16::from_be_bytes([count_bytes[0], count_bytes[1]]));
    cursor += 2;
    let max_possible = lisp_data.len().saturating_sub(cursor) / MIN_IMPORT_ENTRY_BYTES;
    if count == 0 || count >= MAX_VESC_LISP_IMPORTS || count > max_possible {
        return (source_bytes, Vec::new());
    }

    let mut raw_entries = Vec::with_capacity(count);
    for _ in 0..count {
        let Some(tag_end_rel) = lisp_data
            .get(cursor..)
            .and_then(|tail| tail.iter().position(|byte| *byte == 0))
        else {
            return (source_bytes, Vec::new());
        };
        let Ok(tag) = std::str::from_utf8(&lisp_data[cursor..cursor + tag_end_rel]) else {
            return (source_bytes, Vec::new());
        };
        cursor += tag_end_rel + 1;
        let Some(meta) = lisp_data.get(cursor..cursor + 8) else {
            return (source_bytes, Vec::new());
        };
        let offset = i32::from_be_bytes([meta[0], meta[1], meta[2], meta[3]]);
        let len = i32::from_be_bytes([meta[4], meta[5], meta[6], meta[7]]);
        cursor += 8;
        let (Ok(offset), Ok(stored_bytes)) = (usize::try_from(offset), usize::try_from(len)) else {
            return (source_bytes, Vec::new());
        };
        let Some(payload_start) = 2usize.checked_add(offset) else {
            return (source_bytes, Vec::new());
        };
        let Some(payload_end) = payload_start.checked_add(stored_bytes) else {
            return (source_bytes, Vec::new());
        };
        if payload_end > lisp_data.len() {
            return (source_bytes, Vec::new());
        }
        raw_entries.push((tag, payload_start, stored_bytes, payload_end));
    }

    let table_end = cursor;
    let mut imports = Vec::with_capacity(raw_entries.len());
    for (tag, payload_start, stored_bytes, payload_end) in raw_entries {
        if payload_start < table_end {
            return (source_bytes, Vec::new());
        }
        let payload_bytes = if stored_bytes > 0
            && payload_end
                .checked_sub(1)
                .and_then(|idx| lisp_data.get(idx))
                == Some(&0)
        {
            stored_bytes - 1
        } else {
            stored_bytes
        };
        let Some(payload_slice) = lisp_data.get(payload_start..payload_start + payload_bytes)
        else {
            return (source_bytes, Vec::new());
        };
        imports.push(LispImportSize {
            tag: tag.to_owned(),
            stored_bytes,
            payload_bytes,
            is_binary: std::str::from_utf8(payload_slice).is_err(),
            is_native_lib: native_lib_tags.contains(tag),
        });
    }
    (source_bytes, imports)
}

const fn is_lisp_delimiter(byte: u8) -> bool {
    byte == b'('
        || byte == b')'
        || byte == b'\''
        || byte == b'`'
        || byte == b','
        || byte == b';'
        || byte == b'"'
}

fn extract_native_lib_tags(lisp_source: &str) -> HashSet<String> {
    let mut tokens: Vec<String> = Vec::new();
    let bytes = lisp_source.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let byte = bytes[i];
        if byte.is_ascii_whitespace() || byte == b'\'' || byte == b'`' || byte == b',' {
            i += 1;
            continue;
        }
        if byte == b';' {
            while i < bytes.len() && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        if byte == b'"' {
            let start = i;
            i += 1;
            while i < bytes.len() {
                if bytes[i] == b'\\' && i + 1 < bytes.len() {
                    i += 2;
                } else if bytes[i] == b'"' {
                    i += 1;
                    break;
                } else {
                    i += 1;
                }
            }
            tokens.push(lisp_source[start..i].to_owned());
            continue;
        }
        if byte == b'(' || byte == b')' {
            tokens.push((byte as char).to_string());
            i += 1;
            continue;
        }
        let start = i;
        while i < bytes.len() && !bytes[i].is_ascii_whitespace() && !is_lisp_delimiter(bytes[i]) {
            i += 1;
        }
        tokens.push(lisp_source[start..i].to_owned());
    }

    let mut tags = HashSet::new();
    for window in tokens.windows(3) {
        if window[0] == "("
            && window[1] == "load-native-lib"
            && window[2] != "("
            && window[2] != ")"
            && !window[2].starts_with('"')
        {
            tags.insert(window[2].clone());
        }
    }
    tags
}

fn select_native_import_bytes(imports: &[LispImportSize]) -> Option<usize> {
    imports
        .iter()
        .filter(|import| import.is_native_lib)
        .map(|import| import.payload_bytes)
        .max()
}

/// Decode a `.vescpkg` archive from raw bytes into a [`PackageSizeSummary`].
///
/// # Errors
///
/// Returns an error if the archive cannot be parsed as a valid `.vescpkg` or if QML compression fails.
#[cfg(test)]
pub fn inspect_vescpkg_bytes(
    bytes: &[u8],
    path: Option<PathBuf>,
) -> Result<PackageSizeSummary, String> {
    inspect_vescpkg_bytes_with_compression(bytes, path, PackageCompression::default())
}

/// Decode a `.vescpkg` archive from raw bytes into a [`PackageSizeSummary`] using
/// the requested QML compression strategy.
///
/// # Errors
///
/// Returns an error if the archive cannot be parsed as a valid `.vescpkg` or if QML compression fails.
fn inspect_vescpkg_bytes_with_compression(
    bytes: &[u8],
    path: Option<PathBuf>,
    compression: PackageCompression,
) -> Result<PackageSizeSummary, String> {
    let package = Package::from_bytes(bytes).map_err(|error| error.to_string())?;
    let (lisp_source_bytes, imports) = parse_lisp_data_imports(&package.lisp_data);
    let native_import_bytes = select_native_import_bytes(&imports);
    let (qml_bytes, qml_compressed_bytes) = match package.qml_app_ui.as_ref() {
        Some(app_ui) => {
            let compressed =
                qml_compress(&app_ui.source, compression).map_err(|error| error.to_string())?;
            (app_ui.source.len(), compressed.len())
        }
        None => (0, 0),
    };
    let lisp_data_bytes = package.lisp_data.len();
    let lisp_headroom_bytes = isize::try_from(VESC_LISP_DATA_LIMIT_BYTES).unwrap_or(isize::MAX)
        - isize::try_from(lisp_data_bytes).unwrap_or(isize::MAX);
    Ok(PackageSizeSummary {
        package_name: package.name,
        path,
        vescpkg_bytes: bytes.len(),
        vescpkg_sha256: sha256_hex(bytes),
        lisp_data_bytes,
        lisp_headroom_bytes,
        lisp_source_bytes,
        imports,
        native_import_bytes,
        qml_bytes,
        qml_compressed_bytes,
        description_md_bytes: package.description_md.len(),
        description_html_bytes: package.description.len(),
    })
}

/// Read and decode a `.vescpkg` file from disk into a [`PackageSizeSummary`] using
/// the requested QML compression strategy.
///
/// # Errors
///
/// Returns an error if the file cannot be read or decoded.
pub fn inspect_vescpkg_path(
    path: &Path,
    compression: PackageCompression,
) -> Result<PackageSizeSummary, String> {
    let bytes =
        fs::read(path).map_err(|error| format!("failed to read `{}`: {error}", path.display()))?;
    inspect_vescpkg_bytes_with_compression(&bytes, Some(path.to_path_buf()), compression)
}
