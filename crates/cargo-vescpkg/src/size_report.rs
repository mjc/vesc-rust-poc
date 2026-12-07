//! Native ARM ELF and `.vescpkg` size analysis and upstream package comparison.

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::{Value, json};

use crate::elf_audit::{ElfLoadedSymbol, ElfSectionSize, ElfSizeInspection, inspect_elf_sizes};
use crate::package::Package;
use crate::package_format::PackageCompression;
use crate::package_install::qml_compress;

/// VESC STM32 Lisp flash limit matching `package_format::VESC_LISP_DATA_LIMIT`.
const VESC_LISP_DATA_LIMIT_BYTES: usize = 128 * 1024 - 12;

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

/// Mutually exclusive attribution bucket for loaded ELF symbols.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SymbolCategory {
    /// Config XML blobs and default serialized config images.
    ConfigXmlAndDefault,
    /// Double-precision soft-float helpers (`__aeabi_d*`, `___*df3`, `<f64>` helpers).
    DoubleSoftFloat,
    /// Single-precision math and compiler-builtins helpers.
    MathAndBuiltins,
    /// Static protocol tables and non-config read-only blobs.
    ProtocolAndStaticBlobs,
    /// Loader entrypoints, runtime shims, and SDK synchronization/storage glue.
    LoaderAndRuntimeShims,
    /// Thread trampolines and firmware callback entrypoints.
    ThreadAndCallbackEntries,
    /// Other `vescpkg-rs`, `vescpkg-rs-units`, and `vesc-protocol` helpers.
    VescpkgHelpers,
    /// Remaining package application code and data.
    PackageApplication,
}

impl SymbolCategory {
    /// Ordered list of all reporting categories.
    pub const ALL: [Self; 8] = [
        Self::ConfigXmlAndDefault,
        Self::DoubleSoftFloat,
        Self::MathAndBuiltins,
        Self::ProtocolAndStaticBlobs,
        Self::LoaderAndRuntimeShims,
        Self::ThreadAndCallbackEntries,
        Self::VescpkgHelpers,
        Self::PackageApplication,
    ];

    /// Stable machine-readable identifier for JSON output.
    #[must_use]
    pub const fn key(self) -> &'static str {
        match self {
            Self::ConfigXmlAndDefault => "config_xml_and_default",
            Self::DoubleSoftFloat => "double_soft_float",
            Self::MathAndBuiltins => "math_and_builtins",
            Self::ProtocolAndStaticBlobs => "protocol_and_static_blobs",
            Self::LoaderAndRuntimeShims => "loader_and_runtime_shims",
            Self::ThreadAndCallbackEntries => "thread_and_callback_entries",
            Self::VescpkgHelpers => "vescpkg_helpers",
            Self::PackageApplication => "package_application",
        }
    }

    /// Human-readable label for text tables.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::ConfigXmlAndDefault => "Config XML & default config",
            Self::DoubleSoftFloat => "Double soft-float helpers",
            Self::MathAndBuiltins => "Math & compiler-builtins",
            Self::ProtocolAndStaticBlobs => "Protocol & static blobs",
            Self::LoaderAndRuntimeShims => "Loader & runtime shims",
            Self::ThreadAndCallbackEntries => "Thread & callback entries",
            Self::VescpkgHelpers => "Generic vescpkg-rs helpers",
            Self::PackageApplication => "Package application logic",
        }
    }
}

/// Aggregated bytes and symbol count for one [`SymbolCategory`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CategoryBreakdown {
    /// Attribution category.
    pub category: SymbolCategory,
    /// Sum of symbol sizes in this category.
    pub bytes: u64,
    /// Number of deduplicated loaded symbols in this category.
    pub symbol_count: usize,
}

/// One loaded symbol row with its assigned category.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CategorizedSymbol {
    /// Raw ELF symbol name.
    pub raw_name: String,
    /// Demangled symbol name.
    pub demangled_name: String,
    /// Containing ELF section name.
    pub section: String,
    /// Normalized symbol address in the ELF image (Thumb bit cleared for functions).
    pub addr: u32,
    /// Symbol byte size.
    pub size: u32,
    /// Attribution category.
    pub category: SymbolCategory,
}

/// Owning call-path report for one double-precision soft-float helper present in the ELF.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DoubleFloatCallPath {
    /// Symbol name (demangled when possible).
    pub symbol: String,
    /// Symbol size in bytes.
    pub size: u32,
    /// Direct callers observed in disassembly.
    pub direct_callers: Vec<String>,
    /// Representative owning call chains from package/root callers to this helper.
    pub call_chains: Vec<Vec<String>>,
}

/// One direct child callee of a thread or callback entrypoint.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CalleeSize {
    /// Demangled callee name.
    pub name: String,
    /// Symbol size in bytes when present in the ELF symbol table.
    pub size: Option<u32>,
}

/// Major thread or callback entrypoint together with its largest direct children.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ThreadEntryBreakdown {
    /// Demangled entrypoint symbol name.
    pub name: String,
    /// Own symbol size in bytes.
    pub own_bytes: u32,
    /// Largest direct callees observed in disassembly.
    pub top_children: Vec<CalleeSize>,
}

/// Optional size comparison against a supplied upstream `.vescpkg` artifact.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamComparison {
    /// Decoded summary of the supplied upstream `.vescpkg`.
    pub upstream: PackageSizeSummary,
    /// Byte delta (`current - upstream`) for the complete `.vescpkg`.
    pub vescpkg_delta_bytes: isize,
    /// Byte delta (`current - upstream`) for packed `lispData`.
    pub lisp_data_delta_bytes: isize,
    /// Byte delta (`current - upstream`) for the native binary payload, when both exist.
    pub native_payload_delta_bytes: Option<isize>,
    /// Byte delta (`current - upstream`) for embedded QML source bytes.
    pub qml_delta_bytes: isize,
    /// Byte delta (`current - upstream`) for compressed QML upload bytes.
    pub qml_compressed_delta_bytes: isize,
}

/// Outcome of attempting to disassemble the ELF with `arm-none-eabi-objdump`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisassemblyStatus {
    /// No ELF was supplied for disassembly.
    NotApplicable,
    /// `arm-none-eabi-objdump` succeeded and produced disassembly output.
    Available,
    /// `arm-none-eabi-objdump` could not be launched (for example, not installed on `PATH`).
    ToolUnavailable,
    /// `arm-none-eabi-objdump` exited with a non-zero status.
    CommandFailed,
}

impl DisassemblyStatus {
    /// Stable machine-readable identifier for JSON output.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::NotApplicable => "not_applicable",
            Self::Available => "available",
            Self::ToolUnavailable => "tool_unavailable",
            Self::CommandFailed => "command_failed",
        }
    }
}

/// Complete native ELF and `.vescpkg` size report.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SizeReport {
    /// Package label for display.
    pub label: String,
    /// Path to the analyzed ARM ELF, if inspected.
    pub elf_path: Option<PathBuf>,
    /// Path to the flat native payload (`package_lib.bin`), if present.
    pub flat_bin_path: Option<PathBuf>,
    /// Flat native payload (`package_lib.bin`) length in bytes, if present.
    pub flat_bin_bytes: Option<usize>,
    /// SHA-256 digest of the flat native payload, if present.
    pub flat_bin_sha256: Option<String>,
    /// Decoded `.vescpkg` archive summary, if present.
    pub package: Option<PackageSizeSummary>,
    /// Allocated ELF sections sorted by descending byte size.
    pub sections: Vec<ElfSectionSize>,
    /// Total allocated ELF section bytes.
    pub total_alloc_bytes: u64,
    /// Total bytes attributed to deduplicated loaded symbols.
    pub attributed_symbol_bytes: u64,
    /// Difference between allocated section bytes and attributed symbol bytes (padding/unmarked literals).
    pub unattributed_bytes: u64,
    /// Whether any non-empty unwind section was present in the ELF.
    pub has_unwind_sections: bool,
    /// Whether the inspected ELF contained a `.symtab` section (`None` when no ELF was inspected).
    pub has_symbol_table: Option<bool>,
    /// Status of `arm-none-eabi-objdump` disassembly for call-path attribution.
    pub disassembly_status: DisassemblyStatus,
    /// Number of loaded symbols classified as config XML blobs (expected 1 for single-copy XML).
    pub config_xml_symbol_count: usize,
    /// Total bytes across all double soft-float helper symbols.
    pub double_soft_float_bytes: u64,
    /// Category breakdown covering every attributed symbol.
    pub categories: Vec<CategoryBreakdown>,
    /// Top N loaded symbols sorted by descending byte size.
    pub top_symbols: Vec<CategorizedSymbol>,
    /// Owning call paths for every double soft-float helper present in the ELF.
    pub double_float_call_paths: Vec<DoubleFloatCallPath>,
    /// Major thread/callback entrypoints and their largest direct children.
    pub thread_entries: Vec<ThreadEntryBreakdown>,
    /// Optional comparison against a supplied upstream `.vescpkg` file.
    pub comparison: Option<UpstreamComparison>,
}

/// How a `.vescpkg` archive path should be resolved for a [`SizeReportRequest`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VescpkgInput {
    /// Do not inspect a `.vescpkg` archive.
    None,
    /// Inspect the archive if it exists on disk; ignore if absent.
    Optional(PathBuf),
    /// Require the archive to exist on disk and fail if missing.
    Required(PathBuf),
}

/// Inputs for building a [`SizeReport`] from on-disk artifacts.
#[derive(Debug, Clone)]
pub struct SizeReportRequest {
    /// Human-readable package label.
    pub label: String,
    /// Path to the ARM ELF32 binary to inspect.
    pub elf_path: Option<PathBuf>,
    /// Path to the flattened `src/package_lib.bin`, if available.
    pub flat_bin_path: Option<PathBuf>,
    /// `.vescpkg` archive resolution policy for this report.
    pub vescpkg: VescpkgInput,
    /// Optional path to an upstream `.vescpkg` archive for side-by-side comparison.
    pub compare_vescpkg_path: Option<PathBuf>,
    /// Maximum number of top symbols to include.
    pub top_symbols_limit: usize,
    /// Compression strategy used when measuring `qCompress` QML upload sizes.
    pub compression: PackageCompression,
}

#[derive(Debug, Default)]
struct DisasmNode {
    address: Option<u32>,
    name: String,
    callees: Vec<(Option<u32>, String)>,
}

/// Compute a lowercase hexadecimal SHA-256 digest using standard FIPS 180-4 constants.
#[must_use]
pub fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a_2f98,
        0x7137_4491,
        0xb5c0_fbcf,
        0xe9b5_dba5,
        0x3956_c25b,
        0x59f1_11f1,
        0x923f_82a4,
        0xab1c_5ed5,
        0xd807_aa98,
        0x1283_5b01,
        0x2431_85be,
        0x550c_7dc3,
        0x72be_5d74,
        0x80de_b1fe,
        0x9bdc_06a7,
        0xc19b_f174,
        0xe49b_69c1,
        0xefbe_4786,
        0x0fc1_9dc6,
        0x240c_a1cc,
        0x2de9_2c6f,
        0x4a74_84aa,
        0x5cb0_a9dc,
        0x76f9_88da,
        0x983e_5152,
        0xa831_c66d,
        0xb003_27c8,
        0xbf59_7fc7,
        0xc6e0_0bf3,
        0xd5a7_9147,
        0x06ca_6351,
        0x1429_2967,
        0x27b7_0a85,
        0x2e1b_2138,
        0x4d2c_6dfc,
        0x5338_0d13,
        0x650a_7354,
        0x766a_0abb,
        0x81c2_c92e,
        0x9272_2c85,
        0xa2bf_e8a1,
        0xa81a_664b,
        0xc24b_8b70,
        0xc76c_51a3,
        0xd192_e819,
        0xd699_0624,
        0xf40e_3585,
        0x106a_a070,
        0x19a4_c116,
        0x1e37_6c08,
        0x2748_774c,
        0x34b0_bcb5,
        0x391c_0cb3,
        0x4ed8_aa4a,
        0x5b9c_ca4f,
        0x682e_6ff3,
        0x748f_82ee,
        0x78a5_636f,
        0x84c8_7814,
        0x8cc7_0208,
        0x90be_fffa,
        0xa450_6ceb,
        0xbef9_a3f7,
        0xc671_78f2,
    ];
    let mut state: [u32; 8] = [
        0x6a09_e667,
        0xbb67_ae85,
        0x3c6e_f372,
        0xa54f_f53a,
        0x510e_527f,
        0x9b05_688c,
        0x1f83_d9ab,
        0x5be0_cd19,
    ];

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut padded = Vec::with_capacity((data.len() + 9).div_ceil(64) * 64);
    padded.extend_from_slice(data);
    padded.push(0x80);
    while (padded.len() % 64) != 56 {
        padded.push(0);
    }
    padded.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in padded.chunks_exact(64) {
        let mut w = [0_u32; 64];
        for (index, word) in chunk.chunks_exact(4).enumerate() {
            w[index] = u32::from_be_bytes([word[0], word[1], word[2], word[3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = h
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }
        for (slot, delta) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *slot = slot.wrapping_add(delta);
        }
    }

    let mut hex = String::with_capacity(64);
    for word in state {
        let _ = write!(hex, "{word:08x}");
    }
    hex
}

/// Unpack the embedded Lisp source length and import table from VESC `lispData`.
///
/// Follows `vesc_tool/codeloader.cpp` (`lispUnpackImports`) and `bldc`
/// `lispif_vesc_extensions.c` (`ext_import`): 2-byte zero flags prefix, NUL-terminated
/// Lisp source, `u16` import count (`< 500`), then per-import NUL-terminated tag,
/// `i32` offset (relative to `lisp_data[2..]`), and `i32` stored length.
#[must_use]
pub fn parse_lisp_data_imports(lisp_data: &[u8]) -> (usize, Vec<LispImportSize>) {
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
pub fn inspect_vescpkg_bytes_with_compression(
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

fn is_double_soft_float_leaf(token: &str, allow_bare: bool) -> bool {
    const AEABI_TO_DOUBLE: &[&str] = &["f2d", "h2d", "i2d", "ui2d", "l2d", "ul2d"];
    const DOUBLE_BINARY_OPS: &[&str] = &[
        "add", "sub", "mul", "div", "neg", "cmp", "eq", "ne", "lt", "le", "gt", "ge", "unord",
        "powi",
    ];
    if let Some(rest) = token.strip_prefix("__aeabi_") {
        return rest.starts_with('d') || rest.starts_with("cd") || AEABI_TO_DOUBLE.contains(&rest);
    }
    if !allow_bare && !token.starts_with("__") {
        return false;
    }
    let bare = token.trim_start_matches('_');
    if let Some((op, tail)) = bare.split_once("df")
        && (tail.starts_with('2') || tail.starts_with('3'))
        && DOUBLE_BINARY_OPS.contains(&op)
    {
        return true;
    }
    (bare.starts_with("fix")
        || bare.starts_with("float")
        || bare.starts_with("trunc")
        || bare.starts_with("extend"))
        && bare.contains("df")
}

pub(crate) fn is_double_soft_float_symbol(raw: &str, demangled: &str) -> bool {
    let raw_stem = raw.split('.').next().unwrap_or(raw);
    if is_double_soft_float_leaf(raw_stem, false) {
        return true;
    }
    let lower = demangled.to_ascii_lowercase();
    let in_compiler_builtins_float = lower.contains("compiler_builtins::float::");
    if in_compiler_builtins_float && lower.contains("f64") {
        return true;
    }
    if (lower.contains("libm::") && lower.contains("<f64"))
        || lower.contains("::scalbn::<f64")
        || lower.contains("::scalbn<f64")
        || lower.contains("goldschmidt::<f64")
        || lower.contains("goldschmidt<f64")
    {
        return true;
    }
    lower
        .split(|ch: char| !(ch.is_ascii_alphanumeric() || ch == '_'))
        .any(|token| {
            !token.is_empty() && is_double_soft_float_leaf(token, in_compiler_builtins_float)
        })
}

fn is_config_xml_symbol(symbol: &ElfLoadedSymbol) -> bool {
    if symbol.is_func {
        return false;
    }
    let upper = symbol.demangled_name.to_ascii_uppercase();
    let raw_upper = symbol.raw_name.to_ascii_uppercase();
    upper.contains("CONFIG_XML")
        || raw_upper.contains("CONFIG_XML")
        || upper.contains("CONFXML")
        || raw_upper.contains("CONFXML")
}

fn is_default_config_symbol(symbol: &ElfLoadedSymbol) -> bool {
    if symbol.is_func {
        return false;
    }
    let upper = symbol.demangled_name.to_ascii_uppercase();
    let raw_upper = symbol.raw_name.to_ascii_uppercase();
    upper.contains("DEFAULT_CONFIG")
        || raw_upper.contains("DEFAULT_CONFIG")
        || upper.contains("CONFIG_DEFAULTS")
}

fn is_math_or_builtin_symbol(raw: &str, demangled: &str) -> bool {
    const KNOWN_BUILTINS: &[&str] = &[
        "memcpy",
        "memmove",
        "memset",
        "memcmp",
        "bcmp",
        "sqrtf",
        "powf",
        "sinf",
        "cosf",
        "tanf",
        "asinf",
        "atan2f",
        "expf",
        "fmodf",
        "u64_div_rem",
        "__udivmoddi4",
        "RSQRT_TAB",
    ];
    let raw_stem = raw.split('.').next().unwrap_or(raw);
    if raw_stem.starts_with("__aeabi_")
        || raw_stem.starts_with("___")
        || KNOWN_BUILTINS.contains(&raw_stem)
    {
        return true;
    }
    let path = demangled.trim_start_matches('<');
    path.starts_with("compiler_builtins::")
        || path.starts_with("libm::")
        || path.starts_with("vescpkg_rs::math::")
        || path.starts_with("vescpkg_rs::numeric::")
        || demangled.contains("::libm::")
        || demangled.contains("::compiler_builtins::")
}

fn is_thread_or_callback_symbol(symbol: &ElfLoadedSymbol) -> bool {
    if !symbol.is_func {
        return false;
    }
    let raw = symbol.raw_name.as_str();
    let stem = strip_rust_hash(&symbol.demangled_name);
    stem.contains("firmware_thread_entry")
        || stem.contains("lbm_extension_handler")
        || stem.ends_with("__vescpkg_imu_read_callback")
        || stem.ends_with("__vescpkg_app_data_callback")
        || stem.ends_with("__vescpkg_custom_config_get")
        || stem.ends_with("__vescpkg_custom_config_set")
        || stem.ends_with("__vescpkg_custom_config_xml")
        || raw.contains("firmware_thread_entry")
        || raw.contains("__vescpkg_imu_read_callback")
        || raw.contains("__vescpkg_app_data_callback")
}

fn is_loader_or_runtime_shim(raw: &str, demangled: &str, section: &str) -> bool {
    const LOADER_SECTIONS: &[&str] = &[".program_ptr", ".init_fun", ".program_address"];
    const LOADER_RAW_NAMES: &[&str] = &["init", "prog_ptr", "package_lib_init", "stop_fun"];
    const LOADER_DEMANGLED_NAMES: &[&str] = &[
        "init",
        "prog_ptr",
        "package_lib_init",
        "stop_fun",
        "__vescpkg_program_address",
    ];
    if LOADER_SECTIONS.contains(&section)
        || LOADER_RAW_NAMES.contains(&raw)
        || LOADER_DEMANGLED_NAMES.contains(&demangled)
    {
        return true;
    }
    let path = demangled.trim_start_matches('<');
    path.starts_with("vescpkg_rs::firmware::")
        || path.starts_with("vescpkg_rs::extension::")
        || path.starts_with("vescpkg_rs::sync::")
        || path.starts_with("vescpkg_rs::eeprom::")
        || path.starts_with("vescpkg_rs::alloc")
        || path.starts_with("vescpkg_rs::thread::")
        || demangled.contains("::package_lib_init")
        || demangled.contains("::vescpkg_init")
}

fn is_protocol_or_static_blob(symbol: &ElfLoadedSymbol) -> bool {
    if symbol.is_func {
        return false;
    }
    let upper = symbol.demangled_name.to_ascii_uppercase();
    upper.contains("REALTIME_DATA_IDS")
        || upper.contains("PROTOCOL")
        || symbol.demangled_name.contains("::protocol::")
        || symbol.section.starts_with(".rodata")
}

/// Classify one loaded ELF symbol into its mutually exclusive [`SymbolCategory`].
#[must_use]
pub(crate) fn classify_symbol(symbol: &ElfLoadedSymbol) -> SymbolCategory {
    let raw = symbol.raw_name.as_str();
    let demangled = symbol.demangled_name.as_str();
    if is_config_xml_symbol(symbol) || is_default_config_symbol(symbol) {
        return SymbolCategory::ConfigXmlAndDefault;
    }
    if symbol.has_double_soft_float_alias || is_double_soft_float_symbol(raw, demangled) {
        return SymbolCategory::DoubleSoftFloat;
    }
    if is_math_or_builtin_symbol(raw, demangled) {
        return SymbolCategory::MathAndBuiltins;
    }
    if is_thread_or_callback_symbol(symbol) {
        return SymbolCategory::ThreadAndCallbackEntries;
    }
    if is_loader_or_runtime_shim(raw, demangled, &symbol.section) {
        return SymbolCategory::LoaderAndRuntimeShims;
    }
    if is_protocol_or_static_blob(symbol) {
        return SymbolCategory::ProtocolAndStaticBlobs;
    }
    let path = demangled.trim_start_matches('<');
    if path.starts_with("vescpkg_rs::")
        || path.starts_with("vescpkg_rs_sys::")
        || path.starts_with("vescpkg_rs_units::")
        || path.starts_with("vesc_protocol::")
        || path.starts_with("core::")
        || path.starts_with("alloc::")
    {
        return SymbolCategory::VescpkgHelpers;
    }
    SymbolCategory::PackageApplication
}

fn parse_disassembly_call_graph(report: &str) -> Vec<DisasmNode> {
    let mut nodes = Vec::new();
    for line in report.lines() {
        let line = line.trim_end();
        if let Some((address, name)) = line.split_once(" <")
            && !address.is_empty()
            && address.chars().all(|ch| ch.is_ascii_hexdigit())
            && let Some(name) = name.strip_suffix(">:")
        {
            nodes.push(DisasmNode {
                address: u32::from_str_radix(address, 16).ok(),
                name: strip_rust_hash(name).to_owned(),
                callees: Vec::new(),
            });
            continue;
        }
        let Some(node) = nodes.last_mut() else {
            continue;
        };
        let fields: Vec<&str> = line.split_whitespace().collect();
        let Some((mnemonic_index, mnemonic)) = instruction_mnemonic(&fields) else {
            continue;
        };
        let base = mnemonic
            .strip_suffix(".w")
            .or_else(|| mnemonic.strip_suffix(".n"))
            .unwrap_or(mnemonic);
        const TAIL_BRANCHES: &[&str] = &[
            "b", "beq", "bne", "bcs", "bhs", "bcc", "blo", "bmi", "bpl", "bvs", "bvc", "bhi",
            "bls", "bge", "blt", "bgt", "ble", "cbz", "cbnz",
        ];
        let is_call = base == "bl";
        let is_tail_branch = TAIL_BRANCHES.contains(&base);
        if !(is_call || is_tail_branch) {
            continue;
        }
        let (Some(start), Some(end)) = (line.find('<'), line.rfind('>')) else {
            continue;
        };
        if start >= end {
            continue;
        }
        let raw_target = &line[start + 1..end];
        if is_tail_branch && raw_target.contains("+0x") {
            continue;
        }
        let target_idx = match base {
            "cbz" | "cbnz" => mnemonic_index + 2,
            _ => mnemonic_index + 1,
        };
        let target_addr = fields
            .get(target_idx)
            .and_then(|value| u32::from_str_radix(value, 16).ok());
        let callee_raw = raw_target
            .split_once("+0x")
            .map_or(raw_target, |(stem, _)| stem);
        let callee = strip_rust_hash(callee_raw);
        if is_tail_branch && callee == node.name {
            continue;
        }
        node.callees.push((target_addr, callee.to_owned()));
    }
    nodes
}

fn instruction_mnemonic<'a>(fields: &[&'a str]) -> Option<(usize, &'a str)> {
    let mut index = 1;
    while let Some(field) = fields.get(index) {
        if [2, 4, 8].contains(&field.len()) && field.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            index += 1;
            continue;
        }
        return Some((index, *field));
    }
    None
}

fn strip_rust_hash(name: &str) -> &str {
    if let Some((stem, hash)) = name.rsplit_once("::h")
        && hash.len() == 16
        && hash.bytes().all(|byte| byte.is_ascii_hexdigit())
    {
        stem
    } else {
        name
    }
}

fn run_arm_objdump(elf_path: &Path) -> (DisassemblyStatus, Option<String>) {
    let Ok(output) = Command::new("arm-none-eabi-objdump")
        .args(["--disassemble", "--demangle=rust"])
        .arg(elf_path)
        .output()
    else {
        return (DisassemblyStatus::ToolUnavailable, None);
    };
    if output.status.success() {
        (
            DisassemblyStatus::Available,
            Some(String::from_utf8_lossy(&output.stdout).into_owned()),
        )
    } else {
        (DisassemblyStatus::CommandFailed, None)
    }
}

struct ReverseCallGraph<'a> {
    nodes: &'a [DisasmNode],
    known_node_addrs: HashSet<u32>,
    by_addr: HashMap<u32, Vec<usize>>,
    by_name: HashMap<&'a str, Vec<usize>>,
}

impl<'a> ReverseCallGraph<'a> {
    fn build(nodes: &'a [DisasmNode]) -> Self {
        let mut known_node_addrs: HashSet<u32> = HashSet::new();
        let mut by_addr: HashMap<u32, Vec<usize>> = HashMap::new();
        let mut by_name: HashMap<&'a str, Vec<usize>> = HashMap::new();
        for (caller_idx, node) in nodes.iter().enumerate() {
            if let Some(addr) = node.address {
                known_node_addrs.insert(addr);
            }
            for (callee_addr, callee_name) in &node.callees {
                if let Some(addr) = *callee_addr {
                    let entry = by_addr.entry(addr).or_default();
                    if !entry.contains(&caller_idx) {
                        entry.push(caller_idx);
                    }
                }
                let entry = by_name.entry(callee_name.as_str()).or_default();
                if !entry.contains(&caller_idx) {
                    entry.push(caller_idx);
                }
            }
        }
        Self {
            nodes,
            known_node_addrs,
            by_addr,
            by_name,
        }
    }

    fn parents(&self, addr: Option<u32>, names: &[&str]) -> Vec<usize> {
        let mut parents = Vec::new();
        if let Some(address) = addr
            && let Some(found) = self.by_addr.get(&address)
        {
            for &idx in found {
                if !parents.contains(&idx) {
                    parents.push(idx);
                }
            }
        }
        let use_name_fallback =
            !addr.is_some_and(|address| self.known_node_addrs.contains(&address));
        if use_name_fallback {
            for &name in names {
                if let Some(found) = self.by_name.get(name) {
                    for &idx in found {
                        if !parents.contains(&idx) {
                            parents.push(idx);
                        }
                    }
                }
            }
        }
        parents.sort_by(|left, right| {
            self.nodes[*left]
                .name
                .cmp(&self.nodes[*right].name)
                .then_with(|| left.cmp(right))
        });
        parents
    }

    fn format_chain(&self, caller_path: &[usize], leaf_name: &str) -> Vec<String> {
        let mut forward: Vec<String> = caller_path
            .iter()
            .rev()
            .map(|&idx| self.nodes[idx].name.clone())
            .collect();
        forward.push(leaf_name.to_owned());
        forward.dedup();
        forward
    }
}

fn trace_double_float_call_paths(
    symbols: &[CategorizedSymbol],
    disasm_nodes: &[DisasmNode],
) -> Vec<DoubleFloatCallPath> {
    const MAX_CHAINS: usize = 5;
    const MAX_CHAIN_LEN: usize = 6;
    const MAX_BFS_STATES: usize = 2048;

    let double_syms: Vec<&CategorizedSymbol> = symbols
        .iter()
        .filter(|sym| sym.category == SymbolCategory::DoubleSoftFloat)
        .collect();
    if double_syms.is_empty() {
        return Vec::new();
    }

    let graph = ReverseCallGraph::build(disasm_nodes);
    double_syms
        .into_iter()
        .map(|sym| {
            let leaf_name = strip_rust_hash(&sym.demangled_name);
            let lookup_keys = [leaf_name, strip_rust_hash(&sym.raw_name)];
            let direct_indices = graph.parents(Some(sym.addr), &lookup_keys);
            let mut direct: Vec<String> = direct_indices
                .iter()
                .map(|&idx| disasm_nodes[idx].name.clone())
                .collect();
            direct.sort();
            direct.dedup();

            let mut chains: Vec<Vec<String>> = Vec::new();
            let mut queue: VecDeque<Vec<usize>> =
                direct_indices.into_iter().map(|idx| vec![idx]).collect();
            let mut expanded = 0_usize;

            while let Some(path) = queue.pop_front() {
                if chains.len() >= MAX_CHAINS || expanded >= MAX_BFS_STATES {
                    break;
                }
                expanded += 1;
                let Some(current_node) = path.last().and_then(|&idx| disasm_nodes.get(idx)) else {
                    continue;
                };
                let parents = graph.parents(current_node.address, &[current_node.name.as_str()]);
                if parents.is_empty() || path.len() + 1 >= MAX_CHAIN_LEN {
                    let forward = graph.format_chain(&path, leaf_name);
                    if !chains.contains(&forward) {
                        chains.push(forward);
                    }
                    continue;
                }
                let mut pushed = false;
                for parent_idx in parents {
                    if path.contains(&parent_idx) {
                        continue;
                    }
                    if expanded + queue.len() >= MAX_BFS_STATES {
                        break;
                    }
                    let mut next = path.clone();
                    next.push(parent_idx);
                    queue.push_back(next);
                    pushed = true;
                }
                if !pushed {
                    let forward = graph.format_chain(&path, leaf_name);
                    if !chains.contains(&forward) {
                        chains.push(forward);
                    }
                }
            }

            DoubleFloatCallPath {
                symbol: sym.demangled_name.clone(),
                size: sym.size,
                direct_callers: direct,
                call_chains: chains,
            }
        })
        .collect()
}

fn collect_thread_entry_breakdowns(
    raw_symbols: &[ElfLoadedSymbol],
    disasm_nodes: &[DisasmNode],
) -> Vec<ThreadEntryBreakdown> {
    let mut size_by_addr: HashMap<u32, u32> = HashMap::new();
    let mut size_by_name: HashMap<&str, u32> = HashMap::new();
    for sym in raw_symbols {
        size_by_addr
            .entry(sym.addr)
            .and_modify(|existing| *existing = (*existing).max(sym.size))
            .or_insert(sym.size);
        let key = strip_rust_hash(&sym.demangled_name);
        size_by_name
            .entry(key)
            .and_modify(|existing| *existing = (*existing).max(sym.size))
            .or_insert(sym.size);
    }

    let mut entries = Vec::new();
    for sym in raw_symbols
        .iter()
        .filter(|sym| is_thread_or_callback_symbol(sym))
    {
        let sym_stem = strip_rust_hash(&sym.demangled_name);
        let matching_node = disasm_nodes
            .iter()
            .find(|node| node.address == Some(sym.addr))
            .or_else(|| disasm_nodes.iter().find(|node| node.name == sym_stem));

        let mut seen: HashSet<(Option<u32>, String)> = HashSet::new();
        let mut children = Vec::new();
        if let Some(node) = matching_node {
            for (addr, callee) in &node.callees {
                if !seen.insert((*addr, callee.clone())) {
                    continue;
                }
                let size = addr
                    .and_then(|address| size_by_addr.get(&address).copied())
                    .or_else(|| size_by_name.get(callee.as_str()).copied());
                children.push(CalleeSize {
                    name: callee.clone(),
                    size,
                });
            }
        }
        children.sort_by(|left, right| {
            right
                .size
                .unwrap_or(0)
                .cmp(&left.size.unwrap_or(0))
                .then_with(|| left.name.cmp(&right.name))
        });
        children.truncate(8);

        entries.push(ThreadEntryBreakdown {
            name: sym.demangled_name.clone(),
            own_bytes: sym.size,
            top_children: children,
        });
    }
    entries.sort_by(|left, right| {
        right
            .own_bytes
            .cmp(&left.own_bytes)
            .then_with(|| left.name.cmp(&right.name))
    });
    entries
}

pub(crate) struct SizeReportParts<'a> {
    pub(crate) label: String,
    pub(crate) elf_path: Option<PathBuf>,
    pub(crate) flat_bin: Option<(PathBuf, usize, String)>,
    pub(crate) package: Option<PackageSizeSummary>,
    pub(crate) elf: Option<ElfSizeInspection>,
    pub(crate) disassembly: Option<&'a str>,
    pub(crate) disassembly_status: DisassemblyStatus,
    pub(crate) compare: Option<PackageSizeSummary>,
    pub(crate) top_symbols_limit: usize,
}

/// Build a [`SizeReport`] directly from in-memory ELF inspection, optional disassembly text,
/// optional package summary, and optional upstream comparison.
#[must_use]
pub(crate) fn build_size_report_from_parts(parts: SizeReportParts<'_>) -> SizeReport {
    let SizeReportParts {
        label,
        elf_path,
        flat_bin,
        package,
        elf,
        disassembly,
        disassembly_status,
        compare,
        top_symbols_limit,
    } = parts;
    let mut sections = Vec::new();
    let mut total_alloc_bytes = 0_u64;
    let mut attributed_symbol_bytes = 0_u64;
    let mut has_unwind_sections = false;
    let mut has_symbol_table = None;
    let mut config_xml_symbol_count = 0_usize;
    let mut categorized = Vec::new();
    let mut raw_symbols = Vec::new();

    if let Some(inspection) = elf {
        sections = inspection.alloc_sections;
        total_alloc_bytes = inspection.total_alloc_bytes;
        has_unwind_sections = inspection.has_unwind_sections;
        has_symbol_table = Some(inspection.has_symbol_table);
        raw_symbols = inspection.symbols;

        for sym in &raw_symbols {
            if is_config_xml_symbol(sym) {
                config_xml_symbol_count += 1;
            }
            let category = classify_symbol(sym);
            attributed_symbol_bytes = attributed_symbol_bytes.saturating_add(u64::from(sym.size));
            categorized.push(CategorizedSymbol {
                raw_name: sym.raw_name.clone(),
                demangled_name: sym.demangled_name.clone(),
                section: sym.section.clone(),
                addr: sym.addr,
                size: sym.size,
                category,
            });
        }
    }

    let mut totals: BTreeMap<SymbolCategory, (u64, usize)> = BTreeMap::new();
    for category in SymbolCategory::ALL {
        totals.insert(category, (0, 0));
    }
    for sym in &categorized {
        let entry = totals.entry(sym.category).or_insert((0, 0));
        entry.0 = entry.0.saturating_add(u64::from(sym.size));
        entry.1 += 1;
    }
    let double_soft_float_bytes = totals
        .get(&SymbolCategory::DoubleSoftFloat)
        .map_or(0, |(bytes, _)| *bytes);
    let categories: Vec<CategoryBreakdown> = SymbolCategory::ALL
        .into_iter()
        .map(|category| {
            let (bytes, symbol_count) = totals.get(&category).copied().unwrap_or((0, 0));
            CategoryBreakdown {
                category,
                bytes,
                symbol_count,
            }
        })
        .collect();

    let disasm_nodes = disassembly
        .map(parse_disassembly_call_graph)
        .unwrap_or_default();
    let double_float_call_paths = trace_double_float_call_paths(&categorized, &disasm_nodes);
    let thread_entries = collect_thread_entry_breakdowns(&raw_symbols, &disasm_nodes);

    let mut top_symbols = categorized;
    top_symbols.truncate(top_symbols_limit);

    let unattributed_bytes = total_alloc_bytes.saturating_sub(attributed_symbol_bytes);
    let (flat_bin_path, flat_bin_bytes, flat_bin_sha256) = match flat_bin {
        Some((path, bytes, sha)) => (Some(path), Some(bytes), Some(sha)),
        None => (None, None, None),
    };

    let current_native_bytes = flat_bin_bytes.or_else(|| {
        package
            .as_ref()
            .and_then(|summary| summary.native_import_bytes)
    });
    let comparison = compare.and_then(|upstream| {
        let current = package.as_ref()?;
        let delta = |a: usize, b: usize| -> isize {
            isize::try_from(a).unwrap_or(isize::MAX) - isize::try_from(b).unwrap_or(isize::MAX)
        };
        let native_payload_delta_bytes = current_native_bytes
            .zip(upstream.native_import_bytes)
            .map(|(cur, up)| delta(cur, up));
        Some(UpstreamComparison {
            vescpkg_delta_bytes: delta(current.vescpkg_bytes, upstream.vescpkg_bytes),
            lisp_data_delta_bytes: delta(current.lisp_data_bytes, upstream.lisp_data_bytes),
            native_payload_delta_bytes,
            qml_delta_bytes: delta(current.qml_bytes, upstream.qml_bytes),
            qml_compressed_delta_bytes: delta(
                current.qml_compressed_bytes,
                upstream.qml_compressed_bytes,
            ),
            upstream,
        })
    });

    SizeReport {
        label,
        elf_path,
        flat_bin_path,
        flat_bin_bytes,
        flat_bin_sha256,
        package,
        sections,
        total_alloc_bytes,
        attributed_symbol_bytes,
        unattributed_bytes,
        has_unwind_sections,
        has_symbol_table,
        disassembly_status,
        config_xml_symbol_count,
        double_soft_float_bytes,
        categories,
        top_symbols,
        double_float_call_paths,
        thread_entries,
        comparison,
    }
}

/// Generate a [`SizeReport`] by inspecting the requested ELF, flat binary, and `.vescpkg` files.
///
/// # Errors
///
/// Returns an error if a requested input file is missing or malformed.
pub fn generate_size_report(request: &SizeReportRequest) -> Result<SizeReport, String> {
    let elf_inspection = match request.elf_path.as_ref() {
        Some(path) => {
            let bytes = fs::read(path)
                .map_err(|error| format!("failed to read ELF `{}`: {error}", path.display()))?;
            Some(inspect_elf_sizes(&bytes)?)
        }
        None => None,
    };
    let (disassembly_status, disassembly) = match request.elf_path.as_deref() {
        Some(path) => run_arm_objdump(path),
        None => (DisassemblyStatus::NotApplicable, None),
    };
    let flat_bin = match request.flat_bin_path.as_ref() {
        Some(path) if path.is_file() => {
            let bytes = fs::read(path).map_err(|error| {
                format!("failed to read flat payload `{}`: {error}", path.display())
            })?;
            Some((path.clone(), bytes.len(), sha256_hex(&bytes)))
        }
        _ => None,
    };
    let package = match &request.vescpkg {
        VescpkgInput::None => None,
        VescpkgInput::Optional(path) => {
            if path.is_file() {
                Some(inspect_vescpkg_path(path, request.compression)?)
            } else {
                None
            }
        }
        VescpkgInput::Required(path) => {
            if path.is_file() {
                Some(inspect_vescpkg_path(path, request.compression)?)
            } else {
                return Err(format!("package archive `{}` not found", path.display()));
            }
        }
    };
    let compare = match request.compare_vescpkg_path.as_ref() {
        Some(path) => {
            if package.is_none() {
                return Err(
                    "`--compare` requires a current `.vescpkg` archive (pass `--vescpkg <PATH>` or `--build`)"
                        .to_owned(),
                );
            }
            Some(inspect_vescpkg_path(path, request.compression)?)
        }
        None => None,
    };

    Ok(build_size_report_from_parts(SizeReportParts {
        label: request.label.clone(),
        elf_path: request.elf_path.clone(),
        flat_bin,
        package,
        elf: elf_inspection,
        disassembly: disassembly.as_deref(),
        disassembly_status,
        compare,
        top_symbols_limit: request.top_symbols_limit,
    }))
}

fn format_delta(delta: isize, baseline: usize) -> String {
    if baseline == 0 {
        return format!("{delta:+} B");
    }
    #[expect(
        clippy::cast_precision_loss,
        reason = "percentage display for human-readable byte deltas"
    )]
    let pct = (delta as f64 / baseline as f64) * 100.0;
    format!("{delta:+} B ({pct:+.1}%)")
}

/// Format a [`SizeReport`] as structured, human-readable text.
#[must_use]
pub fn format_text_report(report: &SizeReport) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "=== VESC Native Size Report: {} ===", report.label);

    if let (Some(bytes), Some(sha)) = (report.flat_bin_bytes, report.flat_bin_sha256.as_deref()) {
        let path_display = report
            .flat_bin_path
            .as_deref()
            .map_or_else(|| "package_lib.bin".to_owned(), |p| p.display().to_string());
        let _ = writeln!(out, "Flat native payload: {bytes} B ({path_display})");
        let _ = writeln!(out, "Flat payload SHA-256: {sha}");
    }
    if let Some(pkg) = report.package.as_ref() {
        let path_display = pkg
            .path
            .as_deref()
            .map_or_else(|| pkg.package_name.clone(), |p| p.display().to_string());
        let _ = writeln!(
            out,
            "Complete .vescpkg:   {} B ({path_display})",
            pkg.vescpkg_bytes
        );
        let _ = writeln!(out, "Package SHA-256:     {}", pkg.vescpkg_sha256);
        let _ = writeln!(
            out,
            "Packed lispData:     {} B (limit {VESC_LISP_DATA_LIMIT_BYTES} B, headroom {:+} B; Lisp source {} B)",
            pkg.lisp_data_bytes, pkg.lisp_headroom_bytes, pkg.lisp_source_bytes
        );
        for import in &pkg.imports {
            let _ = writeln!(
                out,
                "  lispData import `{}`: {} B payload ({} B stored)",
                import.tag, import.payload_bytes, import.stored_bytes
            );
        }
        let _ = writeln!(
            out,
            "Embedded QML:        {} B raw ({} B qCompress)",
            pkg.qml_bytes, pkg.qml_compressed_bytes
        );
        let _ = writeln!(
            out,
            "Description:         {} B markdown ({} B HTML)",
            pkg.description_md_bytes, pkg.description_html_bytes
        );
    }

    if !report.sections.is_empty() {
        let _ = writeln!(
            out,
            "\n-- Allocated ELF Sections (total {} B; unwind sections: {}) --",
            report.total_alloc_bytes,
            if report.has_unwind_sections {
                "PRESENT"
            } else {
                "none"
            }
        );
        for sec in &report.sections {
            let flags = format!(
                "{}{}",
                if sec.writable { "W" } else { "R" },
                if sec.executable { "X" } else { "" }
            );
            let _ = writeln!(
                out,
                "  {:<24} {:>8} B  (addr {:#010x}, {flags})",
                sec.name, sec.size, sec.addr
            );
        }

        let _ = writeln!(
            out,
            "\n-- Symbol Categories (attributed {} B, unattributed/padding {} B) --",
            report.attributed_symbol_bytes, report.unattributed_bytes
        );
        for row in &report.categories {
            let _ = writeln!(
                out,
                "  {:<30} {:>8} B  ({} symbols)",
                row.category.label(),
                row.bytes,
                row.symbol_count
            );
        }
        if report.has_symbol_table == Some(false) {
            let _ = writeln!(
                out,
                "  Symbol table: STRIPPED (no .symtab; symbol attribution and double soft-float counts unavailable)"
            );
        } else {
            let _ = writeln!(
                out,
                "  Config XML copies: {} | Double soft-float total: {} B",
                report.config_xml_symbol_count, report.double_soft_float_bytes
            );
        }
        match report.disassembly_status {
            DisassemblyStatus::ToolUnavailable => {
                let _ = writeln!(
                    out,
                    "  Disassembly: unavailable (`arm-none-eabi-objdump` not found)"
                );
            }
            DisassemblyStatus::CommandFailed => {
                let _ = writeln!(
                    out,
                    "  Disassembly: failed (`arm-none-eabi-objdump` exited with an error)"
                );
            }
            DisassemblyStatus::NotApplicable | DisassemblyStatus::Available => {}
        }
    }

    if !report.double_float_call_paths.is_empty() {
        let _ = writeln!(out, "\n-- Double Soft-Float Owning Call Paths --");
        for entry in &report.double_float_call_paths {
            let _ = writeln!(out, "  {} ({} B)", entry.symbol, entry.size);
            if entry.call_chains.is_empty() {
                if !entry.direct_callers.is_empty() {
                    let _ = writeln!(
                        out,
                        "    direct callers: {}",
                        entry.direct_callers.join(", ")
                    );
                } else if report.disassembly_status == DisassemblyStatus::Available {
                    let _ = writeln!(out, "    callers: <none observed in disassembly>");
                } else {
                    let _ = writeln!(out, "    callers: <disassembly unavailable>");
                }
            } else {
                for chain in &entry.call_chains {
                    let _ = writeln!(out, "    {}", chain.join(" -> "));
                }
            }
        }
    }

    if !report.thread_entries.is_empty() {
        let _ = writeln!(out, "\n-- Thread & Callback Entrypoints --");
        for entry in &report.thread_entries {
            let _ = writeln!(out, "  {} ({} B)", entry.name, entry.own_bytes);
            for child in &entry.top_children {
                match child.size {
                    Some(size) => {
                        let _ = writeln!(out, "    -> {:>6} B  {}", size, child.name);
                    }
                    None => {
                        let _ = writeln!(out, "    ->      ?    {}", child.name);
                    }
                }
            }
        }
    }

    if !report.top_symbols.is_empty() {
        let _ = writeln!(
            out,
            "\n-- Top {} Loaded Symbols --",
            report.top_symbols.len()
        );
        for sym in &report.top_symbols {
            let _ = writeln!(
                out,
                "  {:>8} B  {:<12} {:<26} {}",
                sym.size,
                sym.section,
                sym.category.key(),
                sym.demangled_name
            );
        }
    }

    if let Some(cmp) = report.comparison.as_ref() {
        let up = &cmp.upstream;
        let _ = writeln!(out, "\n-- Upstream Comparison ({}) --", up.package_name);
        let _ = writeln!(
            out,
            "  Upstream .vescpkg:  {} B (SHA-256 {})",
            up.vescpkg_bytes, up.vescpkg_sha256
        );
        let _ = writeln!(
            out,
            "  .vescpkg delta:     {}",
            format_delta(cmp.vescpkg_delta_bytes, up.vescpkg_bytes)
        );
        let _ = writeln!(
            out,
            "  lispData delta:     {} (upstream {} B)",
            format_delta(cmp.lisp_data_delta_bytes, up.lisp_data_bytes),
            up.lisp_data_bytes
        );
        if let (Some(delta), Some(up_native)) =
            (cmp.native_payload_delta_bytes, up.native_import_bytes)
        {
            let _ = writeln!(
                out,
                "  Native bin delta:   {} (upstream {} B)",
                format_delta(delta, up_native),
                up_native
            );
        }
        let _ = writeln!(
            out,
            "  QML raw delta:      {} (upstream {} B)",
            format_delta(cmp.qml_delta_bytes, up.qml_bytes),
            up.qml_bytes
        );
        let _ = writeln!(
            out,
            "  QML upload delta:   {} (upstream {} B)",
            format_delta(cmp.qml_compressed_delta_bytes, up.qml_compressed_bytes),
            up.qml_compressed_bytes
        );
        for import in &up.imports {
            let _ = writeln!(
                out,
                "  upstream import `{}`: {} B payload ({} B stored)",
                import.tag, import.payload_bytes, import.stored_bytes
            );
        }
    }

    out
}

fn package_summary_json(pkg: &PackageSizeSummary) -> Value {
    json!({
        "package_name": pkg.package_name,
        "path": pkg.path.as_ref().map(|p| p.display().to_string()),
        "vescpkg_bytes": pkg.vescpkg_bytes,
        "vescpkg_sha256": pkg.vescpkg_sha256,
        "lisp_data_bytes": pkg.lisp_data_bytes,
        "lisp_flash_limit_bytes": VESC_LISP_DATA_LIMIT_BYTES,
        "lisp_headroom_bytes": pkg.lisp_headroom_bytes,
        "lisp_source_bytes": pkg.lisp_source_bytes,
        "native_import_bytes": pkg.native_import_bytes,
        "imports": pkg.imports.iter().map(|imp| json!({
            "tag": imp.tag,
            "stored_bytes": imp.stored_bytes,
            "payload_bytes": imp.payload_bytes,
            "is_binary": imp.is_binary,
            "is_native_lib": imp.is_native_lib,
        })).collect::<Vec<_>>(),
        "qml_bytes": pkg.qml_bytes,
        "qml_compressed_bytes": pkg.qml_compressed_bytes,
        "description_md_bytes": pkg.description_md_bytes,
        "description_html_bytes": pkg.description_html_bytes,
    })
}

/// Convert a [`SizeReport`] into structured JSON.
#[must_use]
pub fn report_to_json(report: &SizeReport) -> Value {
    json!({
        "label": report.label,
        "elf_path": report.elf_path.as_ref().map(|p| p.display().to_string()),
        "flat_bin_path": report.flat_bin_path.as_ref().map(|p| p.display().to_string()),
        "flat_bin_bytes": report.flat_bin_bytes,
        "flat_bin_sha256": report.flat_bin_sha256,
        "package": report.package.as_ref().map(package_summary_json),
        "total_alloc_bytes": report.total_alloc_bytes,
        "attributed_symbol_bytes": report.attributed_symbol_bytes,
        "unattributed_bytes": report.unattributed_bytes,
        "has_unwind_sections": report.has_unwind_sections,
        "has_symbol_table": report.has_symbol_table,
        "disassembly_status": report.disassembly_status.as_str(),
        "config_xml_symbol_count": report.config_xml_symbol_count,
        "double_soft_float_bytes": report.double_soft_float_bytes,
        "sections": report.sections.iter().map(|sec| json!({
            "name": sec.name,
            "addr": sec.addr,
            "size": sec.size,
            "writable": sec.writable,
            "executable": sec.executable,
        })).collect::<Vec<_>>(),
        "categories": report.categories.iter().map(|cat| json!({
            "key": cat.category.key(),
            "label": cat.category.label(),
            "bytes": cat.bytes,
            "symbol_count": cat.symbol_count,
        })).collect::<Vec<_>>(),
        "double_float_call_paths": report.double_float_call_paths.iter().map(|entry| json!({
            "symbol": entry.symbol,
            "size": entry.size,
            "direct_callers": entry.direct_callers,
            "call_chains": entry.call_chains,
        })).collect::<Vec<_>>(),
        "thread_entries": report.thread_entries.iter().map(|entry| json!({
            "name": entry.name,
            "own_bytes": entry.own_bytes,
            "top_children": entry.top_children.iter().map(|child| json!({
                "name": child.name,
                "size": child.size,
            })).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
        "top_symbols": report.top_symbols.iter().map(|sym| json!({
            "raw_name": sym.raw_name,
            "demangled_name": sym.demangled_name,
            "section": sym.section,
            "size": sym.size,
            "category": sym.category.key(),
        })).collect::<Vec<_>>(),
        "comparison": report.comparison.as_ref().map(|cmp| json!({
            "upstream": package_summary_json(&cmp.upstream),
            "vescpkg_delta_bytes": cmp.vescpkg_delta_bytes,
            "lisp_data_delta_bytes": cmp.lisp_data_delta_bytes,
            "native_payload_delta_bytes": cmp.native_payload_delta_bytes,
            "qml_delta_bytes": cmp.qml_delta_bytes,
            "qml_compressed_delta_bytes": cmp.qml_compressed_delta_bytes,
        })),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::package_format::{VescPackageInput, build_vesc_package};

    #[test]
    fn sha256_matches_nist_vectors() {
        assert_eq!(
            sha256_hex(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
    }

    #[test]
    fn classifies_symbols_and_traces_double_float_and_thread_children() {
        let elf = ElfSizeInspection {
            alloc_sections: vec![
                ElfSectionSize {
                    name: ".text".to_owned(),
                    addr: 0x20,
                    size: 5000,
                    writable: false,
                    executable: true,
                },
                ElfSectionSize {
                    name: ".rodata".to_owned(),
                    addr: 0x1400,
                    size: 26000,
                    writable: false,
                    executable: false,
                },
            ],
            total_alloc_bytes: 31000,
            has_unwind_sections: false,
            has_symbol_table: true,
            symbols: vec![
                ElfLoadedSymbol {
                    raw_name: "FLOAT_OUT_BOY_CONFIG_XML".to_owned(),
                    demangled_name: "vesc_example_float_out_boy::config::FLOAT_OUT_BOY_CONFIG_XML"
                        .to_owned(),
                    section: ".rodata".to_owned(),
                    addr: 0x1400,
                    size: 25000,
                    is_func: false,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "firmware_thread_entry".to_owned(),
                    demangled_name: "vescpkg_rs::thread::firmware_thread_entry".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0x100,
                    size: 2000,
                    is_func: true,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "balance_step".to_owned(),
                    demangled_name: "vesc_example_float_out_boy::balance::balance_step".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0x900,
                    size: 800,
                    is_func: true,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "__adddf3".to_owned(),
                    demangled_name: "__adddf3".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0xd00,
                    size: 864,
                    is_func: true,
                    has_double_soft_float_alias: true,
                },
                ElfLoadedSymbol {
                    raw_name: "REALTIME_DATA_IDS".to_owned(),
                    demangled_name: "vesc_example_float_out_boy::protocol::REALTIME_DATA_IDS"
                        .to_owned(),
                    section: ".rodata".to_owned(),
                    addr: 0x7600,
                    size: 300,
                    is_func: false,
                    has_double_soft_float_alias: false,
                },
            ],
        };
        let disasm = "\
00000100 <vescpkg_rs::thread::firmware_thread_entry::h0123456789abcdef>:\n\
    100: f000 f801 bl 900 <vesc_example_float_out_boy::balance::balance_step::h0123456789abcdef>\n\
00000900 <vesc_example_float_out_boy::balance::balance_step::h0123456789abcdef>:\n\
    900: f000 f801 bl d00 <__adddf3>\n\
00000d00 <__adddf3>:\n\
    d00: 4770 bx lr\n";

        let report = build_size_report_from_parts(SizeReportParts {
            label: "Float Out Boy".to_owned(),
            elf_path: None,
            flat_bin: None,
            package: None,
            elf: Some(elf),
            disassembly: Some(disasm),
            disassembly_status: DisassemblyStatus::Available,
            compare: None,
            top_symbols_limit: 10,
        });

        assert_eq!(report.config_xml_symbol_count, 1);
        assert_eq!(report.double_soft_float_bytes, 864);
        assert_eq!(report.double_float_call_paths.len(), 1);
        assert_eq!(
            report.double_float_call_paths[0].direct_callers,
            vec!["vesc_example_float_out_boy::balance::balance_step"]
        );
        assert_eq!(
            report.double_float_call_paths[0].call_chains,
            vec![vec![
                "vescpkg_rs::thread::firmware_thread_entry".to_owned(),
                "vesc_example_float_out_boy::balance::balance_step".to_owned(),
                "__adddf3".to_owned(),
            ]]
        );
        assert_eq!(report.thread_entries.len(), 1);
        assert_eq!(
            report.thread_entries[0].top_children,
            vec![CalleeSize {
                name: "vesc_example_float_out_boy::balance::balance_step".to_owned(),
                size: Some(800),
            }]
        );

        let text = format_text_report(&report);
        assert!(text.contains("Config XML copies: 1 | Double soft-float total: 864 B"));
        assert!(text.contains("vescpkg_rs::thread::firmware_thread_entry -> vesc_example_float_out_boy::balance::balance_step -> __adddf3"));
        let json = report_to_json(&report);
        assert_eq!(json["double_soft_float_bytes"], 864);
        assert_eq!(json["config_xml_symbol_count"], 1);
    }

    #[test]
    fn compares_two_vescpkg_archives_and_unpacks_lisp_imports() {
        let dir = tempfile::tempdir().expect("temp dir");
        fs::create_dir_all(dir.path().join("src")).expect("src dir");
        fs::write(dir.path().join("src/package_lib.bin"), vec![0xAA; 2048]).expect("write bin");
        let rust_bytes = build_vesc_package(&VescPackageInput {
            name: "Float Out Boy",
            description_md: "# Float Out Boy\n",
            lisp_source: "(import \"src/package_lib.bin\" 'native-lib)\n(load-native-lib native-lib)\n",
            lisp_editor_path: dir.path(),
            qml_file: "import QtQuick 2.15\nItem { property string tabTitle: \"Float Out Boy\" }\n",
            pkg_desc_qml: "import QtQuick 2.15\nItem {}\n",
            qml_is_fullscreen: false,
        })
        .expect("build rust vescpkg");

        let up_dir = tempfile::tempdir().expect("upstream temp dir");
        fs::write(up_dir.path().join("refloat.bin"), vec![0xBB; 1500]).expect("write upstream bin");
        let upstream_bytes = build_vesc_package(&VescPackageInput {
            name: "Refloat",
            description_md: "# Refloat\n",
            lisp_source: "(import \"refloat.bin\" 'refloat-lib)\n(load-native-lib refloat-lib)\n",
            lisp_editor_path: up_dir.path(),
            qml_file: "import QtQuick 2.15\nItem {}\n",
            pkg_desc_qml: "import QtQuick 2.15\nItem {}\n",
            qml_is_fullscreen: false,
        })
        .expect("build upstream vescpkg");

        let current = inspect_vescpkg_bytes(&rust_bytes, None).expect("inspect rust pkg");
        let upstream = inspect_vescpkg_bytes(&upstream_bytes, None).expect("inspect upstream pkg");
        assert_eq!(current.native_import_bytes, Some(2048));
        assert_eq!(upstream.native_import_bytes, Some(1500));

        let report = build_size_report_from_parts(SizeReportParts {
            label: "Float Out Boy".to_owned(),
            elf_path: None,
            flat_bin: Some((
                PathBuf::from("package_lib.bin"),
                2048,
                sha256_hex(&vec![0xAA; 2048]),
            )),
            package: Some(current),
            elf: None,
            disassembly: None,
            disassembly_status: DisassemblyStatus::NotApplicable,
            compare: Some(upstream),
            top_symbols_limit: 10,
        });
        let cmp = report.comparison.as_ref().expect("comparison present");
        assert_eq!(cmp.native_payload_delta_bytes, Some(548));
        let text = format_text_report(&report);
        assert!(text.contains("Upstream Comparison (Refloat)"));
        assert!(text.contains("+548 B"));
    }

    #[test]
    fn parse_lisp_data_imports_rejects_malformed_and_oob_tables() {
        // Huge count exceeding remaining bytes.
        let mut huge_count = vec![0, 0, b'(', b')', 0];
        huge_count.extend_from_slice(&400_u16.to_be_bytes());
        assert_eq!(parse_lisp_data_imports(&huge_count), (2, Vec::new()));

        // Count >= 500 rejected to match bldc ext_import.
        let mut too_many = vec![0, 0, b'a', 0];
        too_many.extend_from_slice(&500_u16.to_be_bytes());
        too_many.resize(6000, 0);
        assert_eq!(parse_lisp_data_imports(&too_many), (1, Vec::new()));

        // Out-of-bounds payload end (offset + len > lisp_data.len()).
        let mut oob_payload = vec![0, 0, b'a', 0];
        oob_payload.extend_from_slice(&1_u16.to_be_bytes());
        oob_payload.extend_from_slice(b"lib\0");
        oob_payload.extend_from_slice(&20_i32.to_be_bytes());
        oob_payload.extend_from_slice(&500_i32.to_be_bytes());
        assert_eq!(parse_lisp_data_imports(&oob_payload), (1, Vec::new()));

        // Payload overlapping the import header table (payload_start < table_end).
        let mut overlapping = vec![0, 0, b'a', 0];
        overlapping.extend_from_slice(&1_u16.to_be_bytes());
        overlapping.extend_from_slice(b"lib\0");
        overlapping.extend_from_slice(&0_i32.to_be_bytes());
        overlapping.extend_from_slice(&4_i32.to_be_bytes());
        overlapping.extend_from_slice(&[0xAA; 16]);
        assert_eq!(parse_lisp_data_imports(&overlapping), (1, Vec::new()));
    }

    #[test]
    fn pure_lisp_packages_report_no_native_import_bytes() {
        let dir = tempfile::tempdir().expect("temp dir");
        fs::write(
            dir.path().join("helper.lisp"),
            "(defun helper () 1)\n".repeat(120),
        )
        .expect("write lisp helper");
        let pkg_bytes = build_vesc_package(&VescPackageInput {
            name: "Pure Lisp",
            description_md: "# Pure Lisp\n",
            lisp_source: "(import \"helper.lisp\" 'lib-helper)\n",
            lisp_editor_path: dir.path(),
            qml_file: "",
            pkg_desc_qml: "import QtQuick 2.15\nItem {}\n",
            qml_is_fullscreen: false,
        })
        .expect("build pure-lisp vescpkg");

        let summary = inspect_vescpkg_bytes(&pkg_bytes, None).expect("inspect pure-lisp pkg");
        assert_eq!(summary.imports.len(), 1);
        assert!(!summary.imports[0].is_binary);
        assert_eq!(summary.native_import_bytes, None);
    }

    fn minimal_arm_elf32() -> Vec<u8> {
        let shstrtab = b"\0.shstrtab\0";
        let shstrtab_offset = 52_u32;
        let shoff = shstrtab_offset + u32::try_from(shstrtab.len()).expect("small shstrtab");
        let mut elf = vec![0_u8; usize::try_from(shoff).expect("u32 fits") + 2 * 40];
        // e_ident: ELF32 little-endian v1
        elf[0..4].copy_from_slice(b"\x7fELF");
        elf[4] = 1;
        elf[5] = 1;
        elf[6] = 1;
        // e_type = ET_EXEC (2), e_machine = EM_ARM (40), e_version = 1
        elf[16..18].copy_from_slice(&2_u16.to_le_bytes());
        elf[18..20].copy_from_slice(&40_u16.to_le_bytes());
        elf[20..24].copy_from_slice(&1_u32.to_le_bytes());
        // e_shoff, e_ehsize = 52, e_shentsize = 40, e_shnum = 2, e_shstrndx = 1
        elf[32..36].copy_from_slice(&shoff.to_le_bytes());
        elf[40..42].copy_from_slice(&52_u16.to_le_bytes());
        elf[46..48].copy_from_slice(&40_u16.to_le_bytes());
        elf[48..50].copy_from_slice(&2_u16.to_le_bytes());
        elf[50..52].copy_from_slice(&1_u16.to_le_bytes());
        // .shstrtab bytes
        elf[52..52 + shstrtab.len()].copy_from_slice(shstrtab);
        // Section header 1: .shstrtab (SHT_STRTAB = 3)
        let sh1 = usize::try_from(shoff).expect("u32 fits") + 40;
        elf[sh1..sh1 + 4].copy_from_slice(&1_u32.to_le_bytes());
        elf[sh1 + 4..sh1 + 8].copy_from_slice(&3_u32.to_le_bytes());
        elf[sh1 + 16..sh1 + 20].copy_from_slice(&shstrtab_offset.to_le_bytes());
        elf[sh1 + 20..sh1 + 24]
            .copy_from_slice(&u32::try_from(shstrtab.len()).expect("len").to_le_bytes());
        elf
    }

    #[test]
    fn generate_size_report_errors_on_missing_required_vescpkg_and_compare_without_package() {
        let dir = tempfile::tempdir().expect("temp dir");
        let elf_path = dir.path().join("minimal.elf");
        fs::write(&elf_path, minimal_arm_elf32()).expect("write minimal elf");
        fs::write(dir.path().join("upstream.bin"), vec![0xBB; 64]).expect("write bin");
        let upstream_bytes = build_vesc_package(&VescPackageInput {
            name: "Upstream",
            description_md: "# Upstream\n",
            lisp_source: "(import \"upstream.bin\" 'up)\n",
            lisp_editor_path: dir.path(),
            qml_file: "",
            pkg_desc_qml: "import QtQuick 2.15\nItem {}\n",
            qml_is_fullscreen: false,
        })
        .expect("build upstream vescpkg");
        let upstream_path = dir.path().join("upstream.vescpkg");
        fs::write(&upstream_path, &upstream_bytes).expect("write upstream vescpkg");

        // `--compare` with `--elf` only (no current `.vescpkg`) must return Err.
        let compare_err = generate_size_report(&SizeReportRequest {
            label: "elf-only-compare".to_owned(),
            elf_path: Some(elf_path.clone()),
            flat_bin_path: None,
            vescpkg: VescpkgInput::None,
            compare_vescpkg_path: Some(upstream_path.clone()),
            top_symbols_limit: 10,
            compression: PackageCompression::Fast,
        })
        .expect_err("compare without current package must fail");
        assert!(compare_err.contains("--compare"), "{compare_err}");

        // Explicit missing `--vescpkg` must error even when a valid `elf_path` is provided.
        let missing_pkg_err = generate_size_report(&SizeReportRequest {
            label: "missing-pkg".to_owned(),
            elf_path: Some(elf_path.clone()),
            flat_bin_path: None,
            vescpkg: VescpkgInput::Required(dir.path().join("missing.vescpkg")),
            compare_vescpkg_path: None,
            top_symbols_limit: 10,
            compression: PackageCompression::Fast,
        })
        .expect_err("explicit missing vescpkg must fail");
        assert!(
            missing_pkg_err.contains("missing.vescpkg"),
            "{missing_pkg_err}"
        );

        // Optional `.vescpkg` (Cargo-resolved before `vescpkg build`, no `--compare`) succeeds.
        let optional_ok = generate_size_report(&SizeReportRequest {
            label: "optional-pkg".to_owned(),
            elf_path: Some(elf_path),
            flat_bin_path: None,
            vescpkg: VescpkgInput::Optional(dir.path().join("missing.vescpkg")),
            compare_vescpkg_path: None,
            top_symbols_limit: 10,
            compression: PackageCompression::Fast,
        })
        .expect("optional missing vescpkg should succeed with valid ELF");
        assert!(optional_ok.package.is_none());
    }

    #[test]
    fn double_float_classification_alias_address_tracing_and_non_func_filter() {
        for (raw, demangled) in [
            ("__aeabi_cdcmpeq", "__aeabi_cdcmpeq"),
            ("__aeabi_h2d", "__aeabi_h2d"),
            ("__fixdfsi", "__fixdfsi"),
            ("__floatsidf", "__floatsidf"),
            ("__truncdfsf2", "__truncdfsf2"),
            ("__powidf2", "__powidf2"),
            ("cb_conv", "compiler_builtins::float::conv::fixdfsi"),
            ("scalbn_f64", "libm::math::scalbn<f64>"),
        ] {
            let sym = ElfLoadedSymbol {
                raw_name: raw.to_owned(),
                demangled_name: demangled.to_owned(),
                section: ".text".to_owned(),
                addr: 0x100,
                size: 64,
                is_func: true,
                has_double_soft_float_alias: false,
            };
            assert_eq!(
                classify_symbol(&sym),
                SymbolCategory::DoubleSoftFloat,
                "expected DoubleSoftFloat for {raw} / {demangled}"
            );
        }

        let elf = ElfSizeInspection {
            alloc_sections: vec![ElfSectionSize {
                name: ".text".to_owned(),
                addr: 0x100,
                size: 1024,
                writable: false,
                executable: true,
            }],
            total_alloc_bytes: 1024,
            has_unwind_sections: false,
            has_symbol_table: true,
            symbols: vec![
                ElfLoadedSymbol {
                    raw_name: "firmware_thread_entry_const".to_owned(),
                    demangled_name: "pkg::firmware_thread_entry_const".to_owned(),
                    section: ".rodata".to_owned(),
                    addr: 0x800,
                    size: 128,
                    is_func: false,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "__adddf3".to_owned(),
                    demangled_name: "__adddf3".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0xd00,
                    size: 400,
                    is_func: true,
                    has_double_soft_float_alias: true,
                },
                ElfLoadedSymbol {
                    raw_name: "scalbn_v0".to_owned(),
                    demangled_name: "libm::math::scalbn<f64>".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0xe00,
                    size: 200,
                    is_func: true,
                    has_double_soft_float_alias: true,
                },
            ],
        };
        // Disassembly uses alias `__aeabi_dadd` at 0xd00 and `::` turbofish at 0xe00.
        let disasm = "\
00000100 <pkg::root_step>:\n\
    100: f000 f801 bl 200 <pkg::mid_step>\n\
00000200 <pkg::mid_step>:\n\
    200: f000 f801 bl d00 <__aeabi_dadd>\n\
    204: f000 f801 bl e00 <libm::math::scalbn::<f64>>\n\
00000d00 <__aeabi_dadd>:\n\
    d00: 4770 bx lr\n\
00000e00 <libm::math::scalbn::<f64>>:\n\
    e00: 4770 bx lr\n";

        let report = build_size_report_from_parts(SizeReportParts {
            label: "Alias Trace".to_owned(),
            elf_path: None,
            flat_bin: None,
            package: None,
            elf: Some(elf),
            disassembly: Some(disasm),
            disassembly_status: DisassemblyStatus::Available,
            compare: None,
            top_symbols_limit: 10,
        });

        assert!(
            report.thread_entries.is_empty(),
            "non-func symbol must not be emitted as a thread entry"
        );
        assert_eq!(report.double_float_call_paths.len(), 2);
        for entry in &report.double_float_call_paths {
            assert_eq!(entry.direct_callers, vec!["pkg::mid_step"]);
            assert_eq!(
                entry.call_chains,
                vec![vec![
                    "pkg::root_step".to_owned(),
                    "pkg::mid_step".to_owned(),
                    entry.symbol.clone(),
                ]]
            );
        }
    }

    fn arm_elf32_with_empty_or_aliased_symtab(
        include_symtab: bool,
        aliases: Option<(&str, &str)>,
    ) -> Vec<u8> {
        // Sections: 0 NULL, 1 .shstrtab, 2 .text (PROGBITS|ALLOC|EXECINSTR),
        // optional 3 .strtab, optional 4 .symtab.
        let shstrtab = b"\0.shstrtab\0.text\0.strtab\0.symtab\0";
        let sh_text_name = 11_u32;
        let sh_strtab_name = 17_u32;
        let sh_symtab_name = 25_u32;

        let mut strtab = vec![0_u8];
        let mut sym_entries = Vec::new();
        if include_symtab {
            sym_entries.push([0_u8; 16]); // STN_UNDEF
            if let Some((first_name, second_name)) = aliases {
                for name in [first_name, second_name] {
                    let name_off = u32::try_from(strtab.len()).expect("strtab offset fits u32");
                    strtab.extend_from_slice(name.as_bytes());
                    strtab.push(0);
                    let mut entry = [0_u8; 16];
                    entry[0..4].copy_from_slice(&name_off.to_le_bytes());
                    entry[4..8].copy_from_slice(&0x101_u32.to_le_bytes()); // Thumb bit set in .text at 0x100
                    entry[8..12].copy_from_slice(&32_u32.to_le_bytes());
                    entry[12] = (1 << 4) | 2; // STB_GLOBAL | STT_FUNC
                    entry[14..16].copy_from_slice(&2_u16.to_le_bytes()); // .text (section 2)
                    sym_entries.push(entry);
                }
            }
        }

        let shstrtab_off = 52_u32;
        let text_off = shstrtab_off + u32::try_from(shstrtab.len()).expect("len");
        let text_len = 64_u32;
        let strtab_off = (text_off + text_len + 3) & !3;
        let symtab_off = (strtab_off + u32::try_from(strtab.len()).expect("len") + 3) & !3;
        let symtab_len = u32::try_from(sym_entries.len() * 16).expect("len");
        let shoff = if include_symtab {
            (symtab_off + symtab_len + 3) & !3
        } else {
            (text_off + text_len + 3) & !3
        };
        let shnum = if include_symtab { 5_u16 } else { 3_u16 };
        let total = usize::try_from(shoff).expect("fits") + usize::from(shnum) * 40;
        let mut elf = vec![0_u8; total];

        elf[0..4].copy_from_slice(b"\x7fELF");
        elf[4] = 1;
        elf[5] = 1;
        elf[6] = 1;
        elf[16..18].copy_from_slice(&2_u16.to_le_bytes());
        elf[18..20].copy_from_slice(&40_u16.to_le_bytes());
        elf[20..24].copy_from_slice(&1_u32.to_le_bytes());
        elf[32..36].copy_from_slice(&shoff.to_le_bytes());
        elf[40..42].copy_from_slice(&52_u16.to_le_bytes());
        elf[46..48].copy_from_slice(&40_u16.to_le_bytes());
        elf[48..50].copy_from_slice(&shnum.to_le_bytes());
        elf[50..52].copy_from_slice(&1_u16.to_le_bytes());

        let s = usize::try_from(shstrtab_off).expect("fits");
        elf[s..s + shstrtab.len()].copy_from_slice(shstrtab);

        let write_shdr = |buf: &mut [u8],
                          idx: usize,
                          name: u32,
                          kind: u32,
                          flags: u32,
                          addr: u32,
                          off: u32,
                          size: u32,
                          link: u32,
                          entsize: u32| {
            let base = usize::try_from(shoff).expect("fits") + idx * 40;
            buf[base..base + 4].copy_from_slice(&name.to_le_bytes());
            buf[base + 4..base + 8].copy_from_slice(&kind.to_le_bytes());
            buf[base + 8..base + 12].copy_from_slice(&flags.to_le_bytes());
            buf[base + 12..base + 16].copy_from_slice(&addr.to_le_bytes());
            buf[base + 16..base + 20].copy_from_slice(&off.to_le_bytes());
            buf[base + 20..base + 24].copy_from_slice(&size.to_le_bytes());
            buf[base + 24..base + 28].copy_from_slice(&link.to_le_bytes());
            buf[base + 36..base + 40].copy_from_slice(&entsize.to_le_bytes());
        };
        write_shdr(
            &mut elf,
            1,
            1,
            3,
            0,
            0,
            shstrtab_off,
            u32::try_from(shstrtab.len()).expect("len"),
            0,
            0,
        );
        write_shdr(
            &mut elf,
            2,
            sh_text_name,
            1,
            6,
            0x100,
            text_off,
            text_len,
            0,
            0,
        );

        if include_symtab {
            let st = usize::try_from(strtab_off).expect("fits");
            elf[st..st + strtab.len()].copy_from_slice(&strtab);
            let mut sym = usize::try_from(symtab_off).expect("fits");
            for entry in &sym_entries {
                elf[sym..sym + 16].copy_from_slice(entry);
                sym += 16;
            }
            write_shdr(
                &mut elf,
                3,
                sh_strtab_name,
                3,
                0,
                0,
                strtab_off,
                u32::try_from(strtab.len()).expect("len"),
                0,
                0,
            );
            write_shdr(
                &mut elf,
                4,
                sh_symtab_name,
                2,
                0,
                0,
                symtab_off,
                symtab_len,
                3,
                16,
            );
        }
        elf
    }

    #[test]
    fn distinguishes_stripped_elf_and_preserves_double_soft_float_alias_on_dedup() {
        let stripped = inspect_elf_sizes(&arm_elf32_with_empty_or_aliased_symtab(false, None))
            .expect("inspect stripped elf");
        assert!(!stripped.has_symbol_table);
        let stripped_report = build_size_report_from_parts(SizeReportParts {
            label: "Stripped".to_owned(),
            elf_path: None,
            flat_bin: None,
            package: None,
            elf: Some(stripped),
            disassembly: None,
            disassembly_status: DisassemblyStatus::ToolUnavailable,
            compare: None,
            top_symbols_limit: 10,
        });
        assert_eq!(stripped_report.has_symbol_table, Some(false));
        assert_eq!(
            stripped_report.disassembly_status,
            DisassemblyStatus::ToolUnavailable
        );
        let stripped_text = format_text_report(&stripped_report);
        assert!(stripped_text.contains("STRIPPED"));
        assert!(stripped_text.contains("arm-none-eabi-objdump"));
        let stripped_json = report_to_json(&stripped_report);
        assert_eq!(stripped_json["has_symbol_table"], false);
        assert_eq!(stripped_json["disassembly_status"], "tool_unavailable");

        let with_symtab = inspect_elf_sizes(&arm_elf32_with_empty_or_aliased_symtab(
            true,
            Some(("__adddf3", "__aeabi_dadd")),
        ))
        .expect("inspect unstripped aliased elf");
        assert!(with_symtab.has_symbol_table);
        assert_eq!(with_symtab.symbols.len(), 1);
        assert_eq!(with_symtab.symbols[0].raw_name, "__adddf3");
        assert!(with_symtab.symbols[0].has_double_soft_float_alias);

        // Even when a shorter non-helper alias wins deduplication at the same address,
        // `has_double_soft_float_alias` still routes it into DoubleSoftFloat.
        let short_alias_wins = inspect_elf_sizes(&arm_elf32_with_empty_or_aliased_symtab(
            true,
            Some(("fn0", "__aeabi_dadd")),
        ))
        .expect("inspect aliased elf with shorter alias");
        assert_eq!(short_alias_wins.symbols.len(), 1);
        assert_eq!(short_alias_wins.symbols[0].raw_name, "fn0");
        assert!(short_alias_wins.symbols[0].has_double_soft_float_alias);
        assert_eq!(
            classify_symbol(&short_alias_wins.symbols[0]),
            SymbolCategory::DoubleSoftFloat
        );
    }

    #[test]
    fn select_native_import_uses_load_native_lib_not_largest_binary() {
        let dir = tempfile::tempdir().expect("temp dir");
        fs::write(dir.path().join("asset.bin"), vec![0xCC; 4096]).expect("write large asset");
        fs::write(dir.path().join("pkg.bin"), vec![0xAA; 512]).expect("write native lib");
        let pkg_bytes = build_vesc_package(&VescPackageInput {
            name: "Asset Plus Native",
            description_md: "# Test\n",
            lisp_source: "; (load-native-lib big-asset)\n(import \"asset.bin\" 'big-asset)\n(import \"pkg.bin\" 'pkg-native)\n(load-native-lib 'pkg-native)\n",
            lisp_editor_path: dir.path(),
            qml_file: "",
            pkg_desc_qml: "import QtQuick 2.15\nItem {}\n",
            qml_is_fullscreen: false,
        })
        .expect("build vescpkg");

        let summary = inspect_vescpkg_bytes(&pkg_bytes, None).expect("inspect vescpkg");
        assert_eq!(summary.native_import_bytes, Some(512));
        let native = summary
            .imports
            .iter()
            .find(|imp| imp.tag == "pkg-native")
            .expect("native import");
        assert!(native.is_native_lib);
        let asset = summary
            .imports
            .iter()
            .find(|imp| imp.tag == "big-asset")
            .expect("asset import");
        assert!(asset.is_binary);
        assert!(!asset.is_native_lib);
    }

    #[test]
    fn call_graph_and_thread_children_respect_addresses_when_names_collide() {
        let elf = ElfSizeInspection {
            alloc_sections: vec![ElfSectionSize {
                name: ".text".to_owned(),
                addr: 0x100,
                size: 2048,
                writable: false,
                executable: true,
            }],
            total_alloc_bytes: 2048,
            has_unwind_sections: false,
            has_symbol_table: true,
            symbols: vec![
                ElfLoadedSymbol {
                    raw_name: "firmware_thread_entry".to_owned(),
                    demangled_name: "vescpkg_rs::thread::firmware_thread_entry".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0x100,
                    size: 500,
                    is_func: true,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "helper_a".to_owned(),
                    demangled_name: "pkg::helper".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0x300,
                    size: 120,
                    is_func: true,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "helper_b".to_owned(),
                    demangled_name: "pkg::helper".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0x400,
                    size: 240,
                    is_func: true,
                    has_double_soft_float_alias: false,
                },
                ElfLoadedSymbol {
                    raw_name: "__adddf3".to_owned(),
                    demangled_name: "__adddf3".to_owned(),
                    section: ".text".to_owned(),
                    addr: 0xd00,
                    size: 400,
                    is_func: true,
                    has_double_soft_float_alias: true,
                },
            ],
        };
        let disasm = "\
00000100 <vescpkg_rs::thread::firmware_thread_entry>:\n\
    100: f000 f801 bl 300 <pkg::helper>\n\
    104: f000 f801 bl 400 <pkg::helper>\n\
00000200 <pkg::other_root>:\n\
    200: f000 f801 bl 400 <pkg::helper>\n\
00000300 <pkg::helper>:\n\
    300: f000 f801 bl d00 <__adddf3>\n\
00000400 <pkg::helper>:\n\
    400: 4770 bx lr\n\
00000d00 <__adddf3>:\n\
    d00: 4770 bx lr\n";

        let report = build_size_report_from_parts(SizeReportParts {
            label: "Address Collision".to_owned(),
            elf_path: None,
            flat_bin: None,
            package: None,
            elf: Some(elf),
            disassembly: Some(disasm),
            disassembly_status: DisassemblyStatus::Available,
            compare: None,
            top_symbols_limit: 10,
        });

        assert_eq!(report.thread_entries.len(), 1);
        assert_eq!(
            report.thread_entries[0].top_children,
            vec![
                CalleeSize {
                    name: "pkg::helper".to_owned(),
                    size: Some(240),
                },
                CalleeSize {
                    name: "pkg::helper".to_owned(),
                    size: Some(120),
                },
            ]
        );
        assert_eq!(report.double_float_call_paths.len(), 1);
        assert_eq!(
            report.double_float_call_paths[0].call_chains,
            vec![vec![
                "vescpkg_rs::thread::firmware_thread_entry".to_owned(),
                "pkg::helper".to_owned(),
                "__adddf3".to_owned(),
            ]]
        );
    }
}
