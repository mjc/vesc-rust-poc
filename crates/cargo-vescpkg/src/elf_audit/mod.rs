//! Pure-Rust ELF32 ARM section, relocation, and native builtin symbol auditor.

#[cfg(any(feature = "cli", test))]
use std::cmp::Reverse;
use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::Path;

use crate::build::BuildError;

mod parse;
mod symbols;
#[cfg(test)]
mod tests;

use parse::{
    ArmRelocation, Elf32Image, ElfSection, RelocTableKind, SectionIndex, SectionKind, SymbolKind,
    SymbolRef, SymbolSection, parse_reloc_section,
};
#[cfg(test)]
use parse::{
    R_ARM_ABS32, R_ARM_BASE_ABS, R_ARM_GOT_PREL, R_ARM_GOTOFF32, R_ARM_THM_GOT_BREL12,
    R_ARM_THM_MOVT_ABS, R_ARM_THM_MOVW_ABS_NC, SHT_NOBITS,
};
#[cfg(any(feature = "cli", test))]
pub(crate) use symbols::demangle_rust_symbol;
use symbols::validate_builtin_symbols;
#[cfg(test)]
use symbols::{is_forbidden_demangled, is_forbidden_symbol};

const IMAGE_OFFSET_SECTION: &str = ".vescpkg.image_offsets";
const IMAGE_OFFSET_MARKER_PREFIX: &str = "__vescpkg_image_offset_";
const STACK_AUDIT_SECTION: &str = ".vescpkg.stack_audit";
const STACK_AUDIT_RECORD_SIZE: usize = 12;
const STACK_AUDIT_KIND_PACKET_CALLBACK: u32 = 1;
const STACK_AUDIT_KIND_IMU_CALLBACK: u32 = 2;
const STACK_AUDIT_KIND_THREAD_SPAWN: u32 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ElfStackAuditKind {
    PacketCallback,
    ImuCallback,
    ThreadSpawn { working_area_bytes: u32 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ElfStackAuditRecord {
    pub(crate) kind: ElfStackAuditKind,
    pub(crate) func_addr: u32,
}

/// Allocated ELF32 section metadata for native size reporting.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ElfSectionSize {
    pub(crate) name: String,
    pub(crate) addr: u32,
    pub(crate) size: u32,
    pub(crate) writable: bool,
    pub(crate) executable: bool,
}

/// One defined, non-zero-sized symbol residing in an allocated ELF32 section.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ElfLoadedSymbol {
    pub(crate) raw_name: String,
    pub(crate) demangled_name: String,
    pub(crate) section: String,
    pub(crate) addr: u32,
    pub(crate) size: u32,
    pub(crate) is_func: bool,
    pub(crate) has_double_soft_float_alias: bool,
}

/// Parsed section and symbol size inventory extracted from an ARM ELF32 image.
#[cfg(feature = "cli")]
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ElfSizeInspection {
    pub(crate) alloc_sections: Vec<ElfSectionSize>,
    pub(crate) total_alloc_bytes: u64,
    pub(crate) symbols: Vec<ElfLoadedSymbol>,
    pub(crate) has_unwind_sections: bool,
    pub(crate) has_symbol_table: bool,
}

/// Options controlling section, `.got`, and builtin-symbol enforcement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct AuditOptions {
    pub(crate) audit_builtins: bool,
    pub(crate) strict_writable_and_got: bool,
    pub(crate) deny_panic: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GotPresence {
    Absent,
    Validated,
}

/// Audit the ARM ELF flat-image file at `path` (loader layout, sections, relocations, `.got`, optional builtins, and stack call chains).
pub(crate) fn audit_elf_path(path: &Path, options: AuditOptions) -> Result<(), BuildError> {
    let bytes = fs::read(path)
        .map_err(|error| BuildError(format!("failed to read ELF `{}`: {error}", path.display())))?;
    audit_elf_bytes(&bytes, options).map_err(|reason| {
        BuildError(format!(
            "ELF audit failed for `{}`: {reason}",
            path.display()
        ))
    })?;
    crate::build::validate_native_stack(path)
}

/// Audit raw ARM ELF32 flat-image bytes in memory.
pub(crate) fn audit_elf_bytes(bytes: &[u8], options: AuditOptions) -> Result<(), String> {
    let image = Elf32Image::parse(bytes)?;
    let got_presence = validate_relocations_and_got(&image, options.strict_writable_and_got)?;
    validate_sections(&image, got_presence, options.strict_writable_and_got)?;
    validate_loader_entrypoints(&image)?;
    if options.deny_panic {
        symbols::validate_no_panic_symbols(&image)?;
    }
    if options.audit_builtins {
        validate_builtin_symbols(&image)?;
    }
    Ok(())
}

#[cfg(test)]
fn parse_elf32(bytes: &[u8]) -> Result<Elf32Image<'_>, String> {
    Elf32Image::parse(bytes)
}

fn validate_loader_entrypoints(image: &Elf32Image<'_>) -> Result<(), String> {
    let prog_ptr_sec = image
        .section_index_by_name(".program_ptr")
        .ok_or_else(|| "missing `.program_ptr` section".to_owned())?;
    let init_fun_sec = image
        .section_index_by_name(".init_fun")
        .ok_or_else(|| "missing `.init_fun` section".to_owned())?;

    let mut prog_ptr = None;
    let mut init = None;
    for (_, symbols) in image.symtabs() {
        for symbol in symbols {
            if symbol.section.is_undefined() {
                continue;
            }
            match symbol.name {
                "prog_ptr" => {
                    if symbol.section != SymbolSection::Section(prog_ptr_sec) {
                        return Err(format!(
                            "`prog_ptr` must be defined in `.program_ptr` (section {}), found section {:#x}",
                            prog_ptr_sec.0,
                            symbol.section.raw()
                        ));
                    }
                    prog_ptr = Some(symbol.value);
                }
                "init" => {
                    if symbol.section != SymbolSection::Section(init_fun_sec)
                        || symbol.kind != SymbolKind::Func
                    {
                        return Err(format!(
                            "`init` must be an STT_FUNC defined in `.init_fun` (section {}), found section {:#x}, type={}",
                            init_fun_sec.0,
                            symbol.section.raw(),
                            symbol.kind.raw()
                        ));
                    }
                    init = Some(symbol.value);
                }
                _ => {}
            }
        }
    }
    if prog_ptr == Some(0) && init.is_some_and(|address| (address & !1) == 4) {
        return Ok(());
    }
    Err(format!(
        "invalid VESC loader entrypoint layout: expected `prog_ptr` at 0x0 and `init` at 0x4, found {prog_ptr:?} and {init:?}"
    ))
}

fn collect_marked_symbols(image: &Elf32Image<'_>) -> Result<HashSet<SymbolRef>, String> {
    // Collect marked image-offset callback symbols keyed by `SymbolRef`:
    // 1. Defined executable functions sharing `(value, section)` with `__vescpkg_image_offset_<name>`
    // 2. Defined executable functions referenced by `R_ARM_ABS32` targeting `.vescpkg.image_offsets`
    let mut marked_symbols = HashSet::new();
    for (symtab_index, entries) in image.symtabs() {
        let markers: Vec<(u32, SymbolSection, &str)> = entries
            .iter()
            .filter_map(|entry| {
                (!entry.section.is_undefined())
                    .then(|| entry.name.strip_prefix(IMAGE_OFFSET_MARKER_PREFIX))
                    .flatten()
                    .map(|marked| (entry.value, entry.section, marked))
            })
            .collect();
        for (sym_idx, entry) in entries.iter().enumerate() {
            if image.is_defined_exec_func(entry)
                && markers.iter().any(|&(val, sec, marked)| {
                    val == entry.value && sec == entry.section && marked == entry.name
                })
            {
                marked_symbols.insert(SymbolRef {
                    symtab: symtab_index,
                    index: sym_idx,
                });
            }
        }
    }

    for (section, table_kind) in image.relocation_sections() {
        let (target, symtab_index, symbols) = image.resolve_reloc_target_and_symtab(section)?;
        if target.name != IMAGE_OFFSET_SECTION {
            continue;
        }
        for reloc in parse_reloc_section(section, table_kind)? {
            if reloc.kind != ArmRelocation::Abs32 {
                continue;
            }
            validate_reloc_offset(section.name, target, reloc.offset)?;
            let sym = symbols.get(reloc.sym_index).ok_or_else(|| {
                format!(
                    "relocation in `{}` references out-of-range symbol {}",
                    section.name, reloc.sym_index
                )
            })?;
            if !sym.name.is_empty() && image.is_defined_exec_func(sym) {
                marked_symbols.insert(SymbolRef {
                    symtab: symtab_index,
                    index: reloc.sym_index,
                });
            }
        }
    }

    Ok(marked_symbols)
}

fn validate_reloc_offset(
    reloc_section: &str,
    target: &ElfSection<'_>,
    r_offset: u32,
) -> Result<u32, String> {
    let rel_offset = r_offset.checked_sub(target.addr).ok_or_else(|| {
        format!(
            "relocation offset {r_offset:#x} in `{reloc_section}` precedes target `{}` address {:#x}",
            target.name, target.addr
        )
    })?;
    let rel_offset_usize =
        usize::try_from(rel_offset).map_err(|_| "relocation offset overflow".to_owned())?;
    let end = rel_offset_usize
        .checked_add(4)
        .ok_or_else(|| "relocation span overflow".to_owned())?;
    if end > target.data.len() {
        return Err(format!(
            "relocation offset {r_offset:#x} in `{reloc_section}` exceeds `{}` bounds ({} bytes)",
            target.name,
            target.data.len()
        ));
    }
    Ok(rel_offset)
}

fn collect_validated_got_targets(
    image: &Elf32Image<'_>,
    marked_symbols: &HashSet<SymbolRef>,
) -> Result<HashMap<SymbolRef, u32>, String> {
    let mut validated_got_targets = HashMap::new();

    for (section, table_kind) in image.relocation_sections() {
        let (target, symtab_index, symbols) = image.resolve_reloc_target_and_symtab(section)?;
        if !target.flags.is_alloc() {
            continue;
        }

        for reloc in parse_reloc_section(section, table_kind)? {
            let sym = symbols.get(reloc.sym_index).ok_or_else(|| {
                format!(
                    "relocation in `{}` references out-of-range symbol {}",
                    section.name, reloc.sym_index
                )
            })?;
            match reloc.kind {
                ArmRelocation::Abs32 | ArmRelocation::OtherAbsolute(_) => {
                    return Err(format!(
                        "unsupported absolute relocation type {} in `{}` (targeting `{}`); VESC flat images cannot contain pointer-bearing loadable statics",
                        reloc.kind.raw(),
                        section.name,
                        target.name
                    ));
                }
                ArmRelocation::UnsupportedGot(raw) => {
                    if table_kind != RelocTableKind::Rel {
                        return Err(format!(
                            "unsupported SHT_RELA GOT relocation in `{}`",
                            section.name
                        ));
                    }
                    return Err(format!(
                        "unsupported GOT relocation type {raw} in `{}`; VESC flat images only support marked image offsets",
                        section.name
                    ));
                }
                ArmRelocation::GotPrel => {
                    if table_kind != RelocTableKind::Rel {
                        return Err(format!(
                            "unsupported SHT_RELA GOT relocation in `{}`",
                            section.name
                        ));
                    }
                    validate_reloc_offset(section.name, target, reloc.offset)?;
                    let sym_ref = SymbolRef {
                        symtab: symtab_index,
                        index: reloc.sym_index,
                    };
                    if sym.section.is_undefined() || !marked_symbols.contains(&sym_ref) {
                        return Err(format!(
                            "unmarked image-offset symbol `{}` in `{}`; SDK-resolved callbacks must emit a `{IMAGE_OFFSET_MARKER_PREFIX}{}` alias",
                            sym.name, section.name, sym.name
                        ));
                    }
                    validated_got_targets.insert(sym_ref, sym.value);
                }
                ArmRelocation::Other(_) => {}
            }
        }
    }

    Ok(validated_got_targets)
}

fn validate_got_section(
    image: &Elf32Image<'_>,
    validated_got_targets: &HashMap<SymbolRef, u32>,
    strict_no_writable: bool,
) -> Result<GotPresence, String> {
    let nonempty_got_sections: Vec<&ElfSection<'_>> = image
        .sections()
        .iter()
        .filter(|section| section.name == ".got" && section.size > 0)
        .collect();
    let got = match nonempty_got_sections.as_slice() {
        [] => {
            if !validated_got_targets.is_empty() {
                return Err(
                    "`R_ARM_GOT_PREL` relocations require a non-empty `.got` section".to_owned(),
                );
            }
            return Ok(GotPresence::Absent);
        }
        [got] => *got,
        many => {
            if strict_no_writable {
                return Err(
                    "non-empty `.got` section is forbidden when strict builtin/writable audit is enabled"
                        .to_owned(),
                );
            }
            return Err(format!(
                "expected at most 1 non-empty `.got` section, found {}",
                many.len()
            ));
        }
    };
    if strict_no_writable {
        return Err(
            "non-empty `.got` section is forbidden when strict builtin/writable audit is enabled"
                .to_owned(),
        );
    }
    if got.kind != SectionKind::ProgBits
        || !got.flags.is_writable()
        || !got.flags.is_alloc()
        || got.flags.is_executable()
    {
        return Err(format!(
            "invalid `.got` attributes (type={}, flags={:#x})",
            got.kind.raw(),
            got.flags.raw()
        ));
    }
    if validated_got_targets.is_empty() {
        return Err(
            "non-empty `.got` without any validated marked `R_ARM_GOT_PREL` relocations".to_owned(),
        );
    }
    let (words, []) = got.data.as_chunks::<4>() else {
        return Err(format!(
            "unaligned `.got` address/size (addr={:#x}, size={})",
            got.addr, got.size
        ));
    };
    if !got.addr.is_multiple_of(4) || !got.size.is_multiple_of(4) {
        return Err(format!(
            "unaligned `.got` address/size (addr={:#x}, size={})",
            got.addr, got.size
        ));
    }
    // GNU ARM ld appends a 3-word (12-byte) zeroed `_GLOBAL_OFFSET_TABLE_` header
    // alongside the 4-byte slot for each unique GOT target.
    let max_got_bytes = validated_got_targets
        .len()
        .saturating_mul(4)
        .saturating_add(12);
    if got.data.len() > max_got_bytes {
        return Err(format!(
            "`.got` size {} exceeds expected {} bytes for {} validated target(s)",
            got.data.len(),
            max_got_bytes,
            validated_got_targets.len()
        ));
    }
    let expected_values: HashSet<u32> = validated_got_targets.values().copied().collect();
    let mut seen_values = HashSet::new();
    let mut nonzero_words = 0usize;
    for &chunk in words {
        let word = u32::from_le_bytes(chunk);
        if word == 0 {
            continue;
        }
        if !expected_values.contains(&word) {
            return Err(format!("`.got` contains unvalidated entry {word:#010x}"));
        }
        seen_values.insert(word);
        nonzero_words += 1;
    }
    if seen_values.len() != expected_values.len() || nonzero_words > validated_got_targets.len() {
        return Err(format!(
            "`.got` entries ({} unique, {} non-zero) do not match {} validated target(s)",
            seen_values.len(),
            nonzero_words,
            validated_got_targets.len()
        ));
    }

    Ok(GotPresence::Validated)
}

fn validate_relocations_and_got(
    image: &Elf32Image<'_>,
    strict_no_writable: bool,
) -> Result<GotPresence, String> {
    let marked_symbols = collect_marked_symbols(image)?;
    let validated_got_targets = collect_validated_got_targets(image, &marked_symbols)?;
    validate_got_section(image, &validated_got_targets, strict_no_writable)
}

#[derive(Default)]
struct RequiredSectionTracker {
    seen_program_ptr: usize,
    seen_init_fun: usize,
    seen_text: usize,
    init_fun_end: u32,
    text_addr: Option<u32>,
}

fn validate_required_section(
    section: &ElfSection<'_>,
    tracker: &mut RequiredSectionTracker,
    problems: &mut Vec<String>,
) {
    let is_progbits = section.kind == SectionKind::ProgBits;
    let is_alloc = section.flags.is_alloc();
    let is_write = section.flags.is_writable();
    let is_exec = section.flags.is_executable();

    match section.name {
        ".program_ptr" => {
            tracker.seen_program_ptr += 1;
            if !is_progbits || is_write || !is_alloc || section.addr != 0 || section.size != 4 {
                problems.push(format!(
                    "required section `.program_ptr` has invalid attributes (addr={:#x}, type={}, flags={:#x}, size={})",
                    section.addr,
                    section.kind.raw(),
                    section.flags.raw(),
                    section.size
                ));
            }
        }
        ".init_fun" => {
            tracker.seen_init_fun += 1;
            tracker.init_fun_end = section.addr.saturating_add(section.size);
            if !is_progbits
                || is_write
                || !is_alloc
                || !is_exec
                || section.addr != 4
                || section.size == 0
            {
                problems.push(format!(
                    "required section `.init_fun` has invalid attributes (addr={:#x}, type={}, flags={:#x}, size={})",
                    section.addr,
                    section.kind.raw(),
                    section.flags.raw(),
                    section.size
                ));
            }
        }
        ".text" => {
            tracker.seen_text += 1;
            tracker.text_addr = Some(section.addr);
            if !is_progbits || is_write || !is_alloc || !is_exec || section.size == 0 {
                problems.push(format!(
                    "required section `.text` has invalid attributes (addr={:#x}, type={}, flags={:#x}, size={})",
                    section.addr,
                    section.kind.raw(),
                    section.flags.raw(),
                    section.size
                ));
            }
        }
        _ => {}
    }
}

fn validate_sections(
    image: &Elf32Image<'_>,
    got_presence: GotPresence,
    strict_writable_and_got: bool,
) -> Result<(), String> {
    let mut tracker = RequiredSectionTracker {
        init_fun_end: 4,
        ..RequiredSectionTracker::default()
    };
    let mut problems = Vec::new();
    let allow_got = got_presence == GotPresence::Validated;

    for section in image.sections() {
        if [IMAGE_OFFSET_SECTION, STACK_AUDIT_SECTION].contains(&section.name)
            && section.flags.is_alloc()
        {
            problems.push(format!(
                "`{}` section must be non-allocated (found flags={:#x})",
                section.name,
                section.flags.raw()
            ));
        }
        validate_required_section(section, &mut tracker, &mut problems);
        let disallowed_writable = if strict_writable_and_got {
            section.flags.is_writable() && section.size > 0
        } else {
            section.flags.is_writable()
                && section.flags.is_alloc()
                && section.size > 0
                && !(allow_got && section.name == ".got")
        };
        if disallowed_writable {
            problems.push(format!(
                "writable section `{}` has non-zero size {}",
                section.name, section.size
            ));
        }
        if is_unwind_section(section) && section.size > 0 {
            problems.push(format!(
                "unwind section `{}` has non-zero size {}",
                section.name, section.size
            ));
        }
    }

    if let Some(addr) = tracker.text_addr
        && addr < tracker.init_fun_end
    {
        problems.push(format!(
            "`.text` address {addr:#x} overlaps `.init_fun` end {:#x}",
            tracker.init_fun_end
        ));
    }

    for (name, count) in [
        (".program_ptr", tracker.seen_program_ptr),
        (".init_fun", tracker.seen_init_fun),
        (".text", tracker.seen_text),
    ] {
        if count != 1 {
            problems.push(format!(
                "expected exactly 1 `{name}` section, found {count}"
            ));
        }
    }

    if problems.is_empty() {
        Ok(())
    } else {
        Err(problems.join("; "))
    }
}

fn is_unwind_section(section: &ElfSection<'_>) -> bool {
    section.kind == SectionKind::ArmExidx || is_unwind_section_name(section.name)
}

fn is_unwind_section_name(name: &str) -> bool {
    [".ARM.exidx", ".ARM.extab", ".eh_frame", ".eh_frame_hdr"].contains(&name)
        || name.starts_with(".ARM.exidx.")
        || name.starts_with(".ARM.extab.")
        || name.starts_with(".eh_frame.")
        || name.starts_with(".eh_frame_hdr.")
}

#[cfg(feature = "cli")]
fn is_arm_mapping_symbol(name: &str) -> bool {
    matches!(name, "$a" | "$t" | "$d")
        || name.starts_with("$a.")
        || name.starts_with("$t.")
        || name.starts_with("$d.")
}

#[cfg(any(feature = "cli", test))]
fn symbol_alias_rank(name: &str) -> u8 {
    if name.starts_with(IMAGE_OFFSET_MARKER_PREFIX) {
        0
    } else if name.starts_with(".L") || name.starts_with("anon.") {
        1
    } else {
        2
    }
}

#[cfg(any(feature = "cli", test))]
fn prefer_symbol_alias(
    candidate_raw: &str,
    candidate_is_func: bool,
    existing_raw: &str,
    existing_is_func: bool,
) -> bool {
    (
        candidate_is_func,
        symbol_alias_rank(candidate_raw),
        Reverse(candidate_raw.len()),
        Reverse(candidate_raw),
    ) > (
        existing_is_func,
        symbol_alias_rank(existing_raw),
        Reverse(existing_raw.len()),
        Reverse(existing_raw),
    )
}

#[cfg(feature = "cli")]
fn collect_loaded_symbols(image: &Elf32Image<'_>) -> Vec<ElfLoadedSymbol> {
    let mut deduped: HashMap<(SectionIndex, u32, u32), ElfLoadedSymbol> = HashMap::new();
    for (_, entries) in image.symtabs() {
        for sym in entries {
            let Some(sec_index) = sym.section.section_index() else {
                continue;
            };
            if sym.size == 0
                || sym.name.is_empty()
                || matches!(sym.kind, SymbolKind::File | SymbolKind::Section)
                || is_arm_mapping_symbol(sym.name)
            {
                continue;
            }
            let Some(target_sec) = image.section(sec_index) else {
                continue;
            };
            if !target_sec.flags.is_alloc() {
                continue;
            }
            let clears_thumb_bit = sym.kind == SymbolKind::Func
                || (sym.kind != SymbolKind::Object && target_sec.flags.is_executable());
            let addr = if clears_thumb_bit {
                sym.value & !1
            } else {
                sym.value
            };
            let demangled = demangle_rust_symbol(sym.name).unwrap_or_else(|| sym.name.to_owned());
            let has_double_soft_float_alias =
                crate::size_report::is_double_soft_float_symbol(sym.name, &demangled);
            let mut entry = ElfLoadedSymbol {
                raw_name: sym.name.to_owned(),
                demangled_name: demangled,
                section: target_sec.name.to_owned(),
                addr,
                size: sym.size,
                is_func: sym.kind == SymbolKind::Func,
                has_double_soft_float_alias,
            };
            let key = (sec_index, addr, sym.size);
            match deduped.get_mut(&key) {
                Some(existing) => {
                    let combined_double_alias =
                        existing.has_double_soft_float_alias || entry.has_double_soft_float_alias;
                    if prefer_symbol_alias(
                        &entry.raw_name,
                        entry.is_func,
                        &existing.raw_name,
                        existing.is_func,
                    ) {
                        entry.has_double_soft_float_alias = combined_double_alias;
                        *existing = entry;
                    } else {
                        existing.has_double_soft_float_alias = combined_double_alias;
                    }
                }
                None => {
                    deduped.insert(key, entry);
                }
            }
        }
    }

    let mut symbols: Vec<ElfLoadedSymbol> = deduped.into_values().collect();
    symbols.sort_by(|left, right| {
        right
            .size
            .cmp(&left.size)
            .then_with(|| left.demangled_name.cmp(&right.demangled_name))
            .then_with(|| left.addr.cmp(&right.addr))
    });
    symbols
}

/// Extract allocated section sizes and deduplicated loaded symbol sizes from an ARM ELF32 image.
#[cfg(feature = "cli")]
pub(crate) fn inspect_elf_sizes(bytes: &[u8]) -> Result<ElfSizeInspection, String> {
    let image = Elf32Image::parse(bytes)?;
    let mut alloc_sections = Vec::new();
    let mut total_alloc_bytes = 0_u64;
    let mut has_unwind_sections = false;

    for section in image.sections() {
        if is_unwind_section(section) && section.size > 0 {
            has_unwind_sections = true;
        }
        if section.flags.is_alloc() && section.size > 0 {
            total_alloc_bytes = total_alloc_bytes.saturating_add(u64::from(section.size));
            alloc_sections.push(ElfSectionSize {
                name: section.name.to_owned(),
                addr: section.addr,
                size: section.size,
                writable: section.flags.is_writable(),
                executable: section.flags.is_executable(),
            });
        }
    }
    alloc_sections.sort_by(|left, right| {
        right
            .size
            .cmp(&left.size)
            .then_with(|| left.name.cmp(&right.name))
    });

    Ok(ElfSizeInspection {
        alloc_sections,
        total_alloc_bytes,
        symbols: collect_loaded_symbols(&image),
        has_unwind_sections,
        has_symbol_table: image.has_symtabs(),
    })
}

struct RawStackAuditRecord {
    kind_raw: u32,
    arg: u32,
    raw_addr: u32,
}

impl RawStackAuditRecord {
    const fn decode(bytes: &[u8; STACK_AUDIT_RECORD_SIZE]) -> Self {
        let [k0, k1, k2, k3, a0, a1, a2, a3, r0, r1, r2, r3] = *bytes;
        Self {
            kind_raw: u32::from_le_bytes([k0, k1, k2, k3]),
            arg: u32::from_le_bytes([a0, a1, a2, a3]),
            raw_addr: u32::from_le_bytes([r0, r1, r2, r3]),
        }
    }

    fn into_record(
        self,
        record_offset: u32,
        reloc_targets: Option<&HashMap<u32, u32>>,
    ) -> Result<ElfStackAuditRecord, String> {
        let func_field_offset = record_offset + 8;
        let resolved_addr = if self.raw_addr != 0 {
            self.raw_addr
        } else {
            reloc_targets
                .and_then(|map| map.get(&func_field_offset).copied())
                .unwrap_or(0)
        };
        let func_addr = resolved_addr & !1;
        if func_addr == 0 {
            return Err(format!(
                "stack-audit record at offset {record_offset} in `{STACK_AUDIT_SECTION}` resolved to null address"
            ));
        }
        let kind = match self.kind_raw {
            STACK_AUDIT_KIND_PACKET_CALLBACK => {
                if self.arg != 0 {
                    return Err(format!(
                        "packet-callback stack-audit record at offset {record_offset} has non-zero arg {}",
                        self.arg
                    ));
                }
                ElfStackAuditKind::PacketCallback
            }
            STACK_AUDIT_KIND_IMU_CALLBACK => {
                if self.arg != 0 {
                    return Err(format!(
                        "IMU-callback stack-audit record at offset {record_offset} has non-zero arg {}",
                        self.arg
                    ));
                }
                ElfStackAuditKind::ImuCallback
            }
            STACK_AUDIT_KIND_THREAD_SPAWN => ElfStackAuditKind::ThreadSpawn {
                working_area_bytes: self.arg,
            },
            other => {
                return Err(format!(
                    "unknown stack-audit record kind {other} at offset {record_offset} in `{STACK_AUDIT_SECTION}`"
                ));
            }
        };
        Ok(ElfStackAuditRecord { kind, func_addr })
    }
}

/// Extract `.vescpkg.stack_audit` callback and thread-spawn audit records from an ARM ELF32 image.
pub(crate) fn inspect_elf_stack_audit(bytes: &[u8]) -> Result<Vec<ElfStackAuditRecord>, String> {
    let image = Elf32Image::parse(bytes)?;
    let audit_sections: Vec<&ElfSection<'_>> = image
        .sections()
        .iter()
        .filter(|section| section.name == STACK_AUDIT_SECTION)
        .collect();
    if audit_sections.is_empty() {
        return Ok(Vec::new());
    }
    let audit_indices: HashSet<SectionIndex> = audit_sections.iter().map(|s| s.index).collect();

    let mut relocs_by_section: HashMap<SectionIndex, HashMap<u32, u32>> = HashMap::new();
    for (section, table_kind) in image.relocation_sections() {
        let (target, _, symbols) = image.resolve_reloc_target_and_symtab(section)?;
        if !audit_indices.contains(&target.index) {
            continue;
        }
        let entries = relocs_by_section.entry(target.index).or_default();
        for reloc in parse_reloc_section(section, table_kind)? {
            if reloc.kind != ArmRelocation::Abs32 {
                continue;
            }
            let rel_offset = validate_reloc_offset(section.name, target, reloc.offset)?;
            let sym = symbols.get(reloc.sym_index).ok_or_else(|| {
                format!(
                    "relocation in `{}` references out-of-range symbol {}",
                    section.name, reloc.sym_index
                )
            })?;
            if sym.section.is_undefined() {
                return Err(format!(
                    "stack-audit relocation in `{}` references undefined symbol `{}`",
                    section.name, sym.name
                ));
            }
            if sym.kind != SymbolKind::Section {
                entries.insert(rel_offset, sym.value);
            }
        }
    }

    let mut records = Vec::new();
    for section in audit_sections {
        if section.kind != SectionKind::ProgBits {
            return Err(format!(
                "`{STACK_AUDIT_SECTION}` section must be SHT_PROGBITS (found sh_type={})",
                section.kind.raw()
            ));
        }
        if section.flags.is_alloc() {
            return Err(format!(
                "`{STACK_AUDIT_SECTION}` section must be non-allocated (found flags={:#x})",
                section.flags.raw()
            ));
        }
        let (chunks, []) = section.data.as_chunks::<STACK_AUDIT_RECORD_SIZE>() else {
            return Err(format!(
                "`{STACK_AUDIT_SECTION}` section size {} is not a multiple of {STACK_AUDIT_RECORD_SIZE} bytes",
                section.data.len()
            ));
        };
        let reloc_targets = relocs_by_section.get(&section.index);
        for (chunk_idx, chunk) in chunks.iter().enumerate() {
            let record_offset = u32::try_from(chunk_idx * STACK_AUDIT_RECORD_SIZE)
                .map_err(|_| "stack-audit section offset overflow".to_owned())?;
            records.push(
                RawStackAuditRecord::decode(chunk).into_record(record_offset, reloc_targets)?,
            );
        }
    }

    Ok(records)
}
