//! Native ARM ELF and `.vescpkg` size analysis and upstream package comparison.

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use crate::elf_audit::{ElfSectionSize, ElfSizeInspection, inspect_elf_sizes};
use crate::package_format::PackageCompression;

mod archive;
mod call_graph;
mod render;
mod symbols;
#[cfg(test)]
mod tests;

pub use crate::digest::sha256_hex;
#[cfg(test)]
pub use archive::inspect_vescpkg_bytes;
pub use archive::{PackageSizeSummary, inspect_vescpkg_path};
pub use render::{format_text_report, report_to_json};
pub(crate) use symbols::is_double_soft_float_symbol;

use call_graph::{
    collect_thread_entry_breakdowns, parse_disassembly_call_graph, run_arm_objdump,
    trace_double_float_call_paths,
};
use symbols::{classify_symbol, is_config_xml_symbol};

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

/// Details collected from an inspected ELF artifact.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ElfReport {
    path: Option<PathBuf>,
    /// Allocated ELF sections sorted by descending byte size.
    sections: Vec<ElfSectionSize>,
    /// Total allocated ELF section bytes.
    total_alloc_bytes: u64,
    /// Total bytes attributed to deduplicated loaded symbols.
    attributed_symbol_bytes: u64,
    /// Difference between allocated section bytes and attributed symbol bytes (padding/unmarked literals).
    unattributed_bytes: u64,
    /// Whether any non-empty unwind section was present in the ELF.
    has_unwind_sections: bool,
    /// Whether the inspected ELF contained a `.symtab` section.
    has_symbol_table: bool,
    /// Status of `arm-none-eabi-objdump` disassembly for call-path attribution.
    disassembly_status: DisassemblyStatus,
    /// Number of loaded symbols classified as config XML blobs (expected 1 for single-copy XML).
    config_xml_symbol_count: usize,
    /// Total bytes across all double soft-float helper symbols.
    double_soft_float_bytes: u64,
    /// Category breakdown covering every attributed symbol.
    categories: Vec<CategoryBreakdown>,
    /// Top N loaded symbols sorted by descending byte size.
    top_symbols: Vec<CategorizedSymbol>,
    /// Owning call paths for every double soft-float helper present in the ELF.
    double_float_call_paths: Vec<DoubleFloatCallPath>,
    /// Major thread/callback entrypoints and their largest direct children.
    thread_entries: Vec<ThreadEntryBreakdown>,
}

impl ElfReport {
    #[must_use]
    pub fn path(&self) -> Option<&std::path::Path> {
        self.path.as_deref()
    }
    #[must_use]
    pub fn sections(&self) -> &[ElfSectionSize] {
        &self.sections
    }
    #[must_use]
    pub const fn total_alloc_bytes(&self) -> u64 {
        self.total_alloc_bytes
    }
    #[must_use]
    pub const fn attributed_symbol_bytes(&self) -> u64 {
        self.attributed_symbol_bytes
    }
    #[must_use]
    pub const fn unattributed_bytes(&self) -> u64 {
        self.unattributed_bytes
    }
    #[must_use]
    pub const fn has_unwind_sections(&self) -> bool {
        self.has_unwind_sections
    }
    #[must_use]
    pub const fn has_symbol_table(&self) -> bool {
        self.has_symbol_table
    }
    #[must_use]
    pub const fn disassembly_status(&self) -> DisassemblyStatus {
        self.disassembly_status
    }
    #[must_use]
    pub const fn config_xml_symbol_count(&self) -> usize {
        self.config_xml_symbol_count
    }
    #[must_use]
    pub const fn double_soft_float_bytes(&self) -> u64 {
        self.double_soft_float_bytes
    }
    #[must_use]
    pub fn categories(&self) -> &[CategoryBreakdown] {
        &self.categories
    }
    #[must_use]
    pub fn top_symbols(&self) -> &[CategorizedSymbol] {
        &self.top_symbols
    }
    #[must_use]
    pub fn double_float_call_paths(&self) -> &[DoubleFloatCallPath] {
        &self.double_float_call_paths
    }
    #[must_use]
    pub fn thread_entries(&self) -> &[ThreadEntryBreakdown] {
        &self.thread_entries
    }
}

/// Details collected from a flat native payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FlatBinaryReport {
    path: PathBuf,
    bytes: usize,
    sha256: String,
}

impl FlatBinaryReport {
    #[must_use]
    pub fn path(&self) -> &std::path::Path {
        &self.path
    }
    #[must_use]
    pub const fn bytes(&self) -> usize {
        self.bytes
    }
    #[must_use]
    pub fn sha256(&self) -> &str {
        &self.sha256
    }
}

/// Complete native ELF and `.vescpkg` size report.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SizeReport {
    label: String,
    elf: Option<ElfReport>,
    flat_binary: Option<FlatBinaryReport>,
    package: Option<PackageSizeSummary>,
    /// Optional comparison against a supplied upstream `.vescpkg` file.
    comparison: Option<UpstreamComparison>,
}

impl SizeReport {
    #[must_use]
    pub fn label(&self) -> &str {
        &self.label
    }
    #[must_use]
    pub fn elf(&self) -> Option<&ElfReport> {
        self.elf.as_ref()
    }
    #[must_use]
    pub fn flat_binary(&self) -> Option<&FlatBinaryReport> {
        self.flat_binary.as_ref()
    }
    #[must_use]
    pub fn package(&self) -> Option<&PackageSizeSummary> {
        self.package.as_ref()
    }
    #[must_use]
    pub fn comparison(&self) -> Option<&UpstreamComparison> {
        self.comparison.as_ref()
    }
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
    let elf_report = elf.map(|inspection| {
        let sections = inspection.alloc_sections;
        let total_alloc_bytes = inspection.total_alloc_bytes;
        let has_unwind_sections = inspection.has_unwind_sections;
        let has_symbol_table = inspection.has_symbol_table;
        let raw_symbols = inspection.symbols;
        let mut attributed_symbol_bytes = 0_u64;
        let mut config_xml_symbol_count = 0_usize;
        let mut categorized = Vec::new();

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
        ElfReport {
            path: elf_path,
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
        }
    });
    let flat_binary = flat_bin.map(|(path, bytes, sha256)| FlatBinaryReport {
        path,
        bytes,
        sha256,
    });

    let current_native_bytes = flat_binary.as_ref().map(|flat| flat.bytes).or_else(|| {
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
        elf: elf_report,
        flat_binary,
        package,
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
