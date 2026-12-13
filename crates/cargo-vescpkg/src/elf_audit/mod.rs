//! Pure-Rust ELF32 ARM section, relocation, and native builtin symbol auditor.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::Path;

use crate::build::BuildError;

mod symbols;
#[cfg(test)]
mod tests;

pub(crate) use symbols::demangle_rust_symbol;
use symbols::validate_builtin_symbols;
#[cfg(test)]
use symbols::{is_forbidden_demangled, is_forbidden_symbol};

const ELF_MAGIC: [u8; 4] = *b"\x7fELF";
const ELFCLASS32: u8 = 1;
const ELFDATA2LSB: u8 = 1;
const EV_CURRENT: u8 = 1;
const ET_EXEC: u16 = 2;
const EM_ARM: u16 = 40;
const ELF_HEADER_MIN_SIZE: usize = 52;
const PROGRAM_HEADER_SIZE: usize = 32;
const SECTION_HEADER_SIZE: usize = 40;
const SYMBOL_ENTRY_SIZE: usize = 16;
const REL_ENTRY_SIZE: usize = 8;
const RELA_ENTRY_SIZE: usize = 12;

const PT_DYNAMIC: u32 = 2;
const PT_INTERP: u32 = 3;

const SHT_NULL: u32 = 0;
const SHT_PROGBITS: u32 = 1;
const SHT_SYMTAB: u32 = 2;
const SHT_STRTAB: u32 = 3;
const SHT_RELA: u32 = 4;
const SHT_DYNAMIC: u32 = 6;
const SHT_NOBITS: u32 = 8;
const SHT_REL: u32 = 9;
const SHT_DYNSYM: u32 = 11;
const SHT_ARM_EXIDX: u32 = 0x7000_0001;

const SHF_WRITE: u32 = 0x1;
const SHF_ALLOC: u32 = 0x2;
const SHF_EXECINSTR: u32 = 0x4;

const SHN_UNDEF: u16 = 0;
const SHN_LORESERVE: u16 = 0xff00;
const SHN_ABS: u16 = 0xfff1;

const STT_OBJECT: u8 = 1;
const STT_FUNC: u8 = 2;
const STT_SECTION: u8 = 3;
const STT_FILE: u8 = 4;

const R_ARM_ABS32: u8 = 2;
const R_ARM_ABS16: u8 = 5;
const R_ARM_ABS12: u8 = 6;
const R_ARM_THM_ABS5: u8 = 7;
const R_ARM_ABS8: u8 = 8;
const R_ARM_RELATIVE: u8 = 23;
const R_ARM_GOTOFF32: u8 = 24;
const R_ARM_GOTPC: u8 = 25;
const R_ARM_GOT_BREL: u8 = 26;
const R_ARM_BASE_ABS: u8 = 31;
const R_ARM_TARGET1: u8 = 38;
const R_ARM_MOVW_ABS_NC: u8 = 43;
const R_ARM_MOVT_ABS: u8 = 44;
const R_ARM_THM_MOVW_ABS_NC: u8 = 47;
const R_ARM_THM_MOVT_ABS: u8 = 48;
const R_ARM_ABS32_NOI: u8 = 55;
const R_ARM_TLS_GOTDESC: u8 = 90;
const R_ARM_GOT_ABS: u8 = 95;
const R_ARM_GOT_PREL: u8 = 96;
const R_ARM_GOT_BREL12: u8 = 97;
const R_ARM_GOTOFF12: u8 = 98;
const R_ARM_GOTRELAX: u8 = 99;
const R_ARM_THM_GOT_BREL12: u8 = 131;

const IMAGE_OFFSET_SECTION: &str = ".vescpkg.image_offsets";
const IMAGE_OFFSET_MARKER_PREFIX: &str = "__vescpkg_image_offset_";
const STACK_AUDIT_SECTION: &str = ".vescpkg.stack_audit";
const CONTRACT_SECTION: &str = vescpkg_schema::contract::CONTRACT_SECTION_NAME;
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

struct ElfSection<'a> {
    name: &'a str,
    sh_type: u32,
    sh_flags: u32,
    sh_addr: u32,
    sh_size: u32,
    sh_link: u32,
    sh_info: u32,
    sh_entsize: u32,
    data: &'a [u8],
}

struct RawSectionHeader {
    name: u32,
    kind: u32,
    flags: u32,
    addr: u32,
    offset: u32,
    size: u32,
    link: u32,
    info: u32,
    entsize: u32,
}

struct ElfSymbol<'a> {
    name: &'a str,
    st_value: u32,
    st_size: u32,
    sym_type: u8,
    st_shndx: u16,
}

/// Allocated ELF32 section metadata for native size reporting.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ElfSectionSize {
    pub(crate) name: String,
    pub(crate) addr: u32,
    pub(crate) size: u32,
    pub(crate) writable: bool,
    pub(crate) executable: bool,
}

/// One defined, non-zero-sized symbol residing in an allocated ELF32 section.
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
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ElfSizeInspection {
    pub(crate) alloc_sections: Vec<ElfSectionSize>,
    pub(crate) total_alloc_bytes: u64,
    pub(crate) symbols: Vec<ElfLoadedSymbol>,
    pub(crate) has_unwind_sections: bool,
    pub(crate) has_symbol_table: bool,
}

#[derive(Clone, Copy)]
struct ParsedReloc {
    offset: u32,
    sym: usize,
    reloc_type: u8,
}

/// Options controlling section, `.got`, and builtin-symbol enforcement.
#[derive(Clone, Copy)]
pub(crate) struct AuditOptions {
    pub(crate) audit_builtins: bool,
    pub(crate) strict_writable_and_got: bool,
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

/// LLVM can lower a match on static slices to an array of absolute pointers.
/// Only consider a rebuild for a compiler-generated table in writable memory.
pub(crate) fn has_writable_switch_table(path: &Path) -> bool {
    let Ok(bytes) = fs::read(path) else {
        return false;
    };
    let Ok(sections) = parse_elf32(&bytes) else {
        return false;
    };
    sections
        .iter()
        .filter(|section| section.sh_type == SHT_SYMTAB)
        .any(|table| {
            symtab_entries(&sections, table).is_ok_and(|symbols| {
                symbols.iter().any(|symbol| {
                    symbol.name.starts_with(".Lswitch.table.")
                        && sections
                            .get(usize::from(symbol.st_shndx))
                            .is_some_and(|section| {
                                let required = SHF_ALLOC | SHF_WRITE;
                                section.sh_flags & required == required
                            })
                })
            })
        })
}

/// Audit raw ARM ELF32 flat-image bytes in memory.
pub(crate) fn audit_elf_bytes(bytes: &[u8], options: AuditOptions) -> Result<(), String> {
    let sections = parse_elf32(bytes)?;
    for (index, section) in sections.iter().enumerate() {
        if section.name == CONTRACT_SECTION {
            if section.sh_flags & SHF_ALLOC != 0 {
                return Err(format!(
                    "`{CONTRACT_SECTION}` section must be non-allocated (found flags={:#x})",
                    section.sh_flags
                ));
            }
            if sections.iter().any(|rel| {
                matches!(rel.sh_type, SHT_REL | SHT_RELA) && rel.sh_info as usize == index
            }) {
                return Err(format!(
                    "`{CONTRACT_SECTION}` section must not have relocations"
                ));
            }
        }
    }
    let allow_got = validate_relocations_and_got(&sections, options.strict_writable_and_got)?;
    validate_sections(&sections, allow_got, options.strict_writable_and_got)?;
    validate_loader_entrypoints(&sections)?;
    if options.audit_builtins {
        validate_builtin_symbols(&sections)?;
    }
    Ok(())
}

#[derive(Debug)]
pub(crate) struct ElfAuditError(pub(crate) String);

impl std::fmt::Display for ElfAuditError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

/// Decode the optional, non-loadable contract section from an ARM ELF32 image.
pub(crate) fn extract_contract_section(
    bytes: &[u8],
) -> Result<Option<vescpkg_schema::contract::PackageContract>, ElfAuditError> {
    let sections = parse_elf32(bytes).map_err(ElfAuditError)?;
    let Some(section) = sections
        .iter()
        .find(|section| section.name == CONTRACT_SECTION)
    else {
        return Ok(None);
    };
    if section.sh_flags & SHF_ALLOC != 0 {
        return Err(ElfAuditError(format!(
            "`{CONTRACT_SECTION}` section must be non-allocated (found flags={:#x})",
            section.sh_flags
        )));
    }
    if sections.iter().any(|rel| {
        matches!(rel.sh_type, SHT_REL | SHT_RELA)
            && rel.sh_info as usize
                == sections
                    .iter()
                    .position(|candidate| std::ptr::eq(candidate, section))
                    .unwrap_or(usize::MAX)
    }) {
        return Err(ElfAuditError(format!(
            "`{CONTRACT_SECTION}` section must not have relocations"
        )));
    }
    vescpkg_schema::contract::decode_contract_section(section.data)
        .map(Some)
        .map_err(|error| ElfAuditError(format!("failed to decode `{CONTRACT_SECTION}`: {error}")))
}

fn read_u16_le(bytes: &[u8], offset: usize) -> Result<u16, String> {
    let end = offset
        .checked_add(2)
        .ok_or_else(|| "ELF offset overflow".to_owned())?;
    let slice = bytes
        .get(offset..end)
        .ok_or_else(|| "unexpected end of ELF header/table".to_owned())?;
    Ok(u16::from_le_bytes([slice[0], slice[1]]))
}

fn read_u32_le(bytes: &[u8], offset: usize) -> Result<u32, String> {
    let end = offset
        .checked_add(4)
        .ok_or_else(|| "ELF offset overflow".to_owned())?;
    let slice = bytes
        .get(offset..end)
        .ok_or_else(|| "unexpected end of ELF header/table".to_owned())?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn cstr_at(table: &[u8], offset: u32) -> Result<&str, String> {
    let start = usize::try_from(offset).map_err(|_| "string table offset overflow".to_owned())?;
    let rest = table
        .get(start..)
        .ok_or_else(|| format!("string table offset {start} out of bounds"))?;
    let len = rest
        .iter()
        .position(|&byte| byte == 0)
        .ok_or_else(|| format!("unterminated string in ELF string table at {start}"))?;
    std::str::from_utf8(&rest[..len])
        .map_err(|error| format!("non-UTF-8 ELF string at {start}: {error}"))
}

fn validate_program_headers(bytes: &[u8], eh_size: usize) -> Result<(), String> {
    let ph_offset = usize::try_from(read_u32_le(bytes, 28)?)
        .map_err(|_| "program header offset overflow".to_owned())?;
    let ph_entsize = usize::from(read_u16_le(bytes, 42)?);
    let ph_count = usize::from(read_u16_le(bytes, 44)?);
    if ph_count == 0 {
        return Ok(());
    }
    if ph_entsize != PROGRAM_HEADER_SIZE {
        return Err(format!(
            "expected {PROGRAM_HEADER_SIZE}-byte program headers, found {ph_entsize}"
        ));
    }
    if ph_offset < eh_size {
        return Err(format!(
            "program header table offset {ph_offset} overlaps ELF header ({eh_size})"
        ));
    }
    let ph_table_len = ph_count
        .checked_mul(PROGRAM_HEADER_SIZE)
        .ok_or_else(|| "program header table size overflow".to_owned())?;
    let ph_table_end = ph_offset
        .checked_add(ph_table_len)
        .ok_or_else(|| "program header table end overflow".to_owned())?;
    if ph_table_end > bytes.len() {
        return Err("program header table extends past end of file".to_owned());
    }
    for index in 0..ph_count {
        let p_type = read_u32_le(bytes, ph_offset + index * PROGRAM_HEADER_SIZE)?;
        if p_type == PT_DYNAMIC || p_type == PT_INTERP {
            return Err(format!(
                "dynamic/interpreted ELF program header (p_type={p_type}) is forbidden"
            ));
        }
    }
    Ok(())
}

fn parse_raw_section_headers(
    bytes: &[u8],
    eh_size: usize,
) -> Result<(Vec<RawSectionHeader>, usize), String> {
    let sh_offset = usize::try_from(read_u32_le(bytes, 32)?)
        .map_err(|_| "section header offset overflow".to_owned())?;
    let sh_entsize = usize::from(read_u16_le(bytes, 46)?);
    if sh_entsize != SECTION_HEADER_SIZE {
        return Err(format!(
            "expected {SECTION_HEADER_SIZE}-byte section headers, found {sh_entsize}"
        ));
    }
    let sh_num = usize::from(read_u16_le(bytes, 48)?);
    let shstrndx = usize::from(read_u16_le(bytes, 50)?);
    if sh_num == 0 || shstrndx == 0 || shstrndx >= sh_num {
        return Err(format!(
            "invalid section table metadata: shnum={sh_num}, shstrndx={shstrndx}"
        ));
    }
    if sh_offset < eh_size {
        return Err(format!(
            "section header table offset {sh_offset} overlaps ELF header ({eh_size})"
        ));
    }
    let table_len = sh_num
        .checked_mul(SECTION_HEADER_SIZE)
        .ok_or_else(|| "section header table size overflow".to_owned())?;
    let table_end = sh_offset
        .checked_add(table_len)
        .ok_or_else(|| "section header table end overflow".to_owned())?;
    if table_end > bytes.len() {
        return Err("section header table extends past end of file".to_owned());
    }

    let mut raw_headers = Vec::with_capacity(sh_num);
    for index in 0..sh_num {
        let base = sh_offset + index * SECTION_HEADER_SIZE;
        raw_headers.push(RawSectionHeader {
            name: read_u32_le(bytes, base)?,
            kind: read_u32_le(bytes, base + 4)?,
            flags: read_u32_le(bytes, base + 8)?,
            addr: read_u32_le(bytes, base + 12)?,
            offset: read_u32_le(bytes, base + 16)?,
            size: read_u32_le(bytes, base + 20)?,
            link: read_u32_le(bytes, base + 24)?,
            info: read_u32_le(bytes, base + 28)?,
            entsize: read_u32_le(bytes, base + 36)?,
        });
    }
    Ok((raw_headers, shstrndx))
}

fn parse_elf32(bytes: &[u8]) -> Result<Vec<ElfSection<'_>>, String> {
    if bytes.len() < ELF_HEADER_MIN_SIZE {
        return Err("file is smaller than an ELF32 header".to_owned());
    }
    if bytes[0..4] != ELF_MAGIC {
        return Err("missing ELF magic header".to_owned());
    }
    if bytes[4] != ELFCLASS32 || bytes[5] != ELFDATA2LSB || bytes[6] != EV_CURRENT {
        return Err("not a little-endian ELF32 object".to_owned());
    }
    let e_type = read_u16_le(bytes, 16)?;
    if e_type != ET_EXEC {
        return Err(format!(
            "expected ET_EXEC ({ET_EXEC}), found e_type={e_type}"
        ));
    }
    let e_machine = read_u16_le(bytes, 18)?;
    if e_machine != EM_ARM {
        return Err(format!(
            "expected EM_ARM ({EM_ARM}), found e_machine={e_machine}"
        ));
    }
    let e_version = read_u32_le(bytes, 20)?;
    if e_version != u32::from(EV_CURRENT) {
        return Err(format!("unsupported ELF version {e_version}"));
    }

    let e_ehsize = usize::from(read_u16_le(bytes, 40)?);
    if e_ehsize < ELF_HEADER_MIN_SIZE || e_ehsize > bytes.len() {
        return Err(format!("invalid ELF header size {e_ehsize}"));
    }
    validate_program_headers(bytes, e_ehsize)?;
    let (raw_headers, e_shstrndx) = parse_raw_section_headers(bytes, e_ehsize)?;

    if raw_headers[0].kind != SHT_NULL || raw_headers[0].size != 0 {
        return Err("section header 0 must be SHT_NULL with size 0".to_owned());
    }

    let shstr = &raw_headers[e_shstrndx];
    if shstr.kind != SHT_STRTAB {
        return Err("e_shstrndx does not point to SHT_STRTAB".to_owned());
    }
    let shstr_data = section_slice(bytes, shstr)?;

    let mut sections = Vec::with_capacity(raw_headers.len());
    for header in &raw_headers {
        if matches!(header.kind, SHT_DYNAMIC | SHT_DYNSYM) {
            return Err(format!(
                "dynamic ELF section type ({}) is forbidden in flat package images",
                header.kind
            ));
        }
        let data = if header.kind == SHT_NOBITS {
            &[]
        } else {
            section_slice(bytes, header)?
        };
        let name = cstr_at(shstr_data, header.name)?;
        sections.push(ElfSection {
            name,
            sh_type: header.kind,
            sh_flags: header.flags,
            sh_addr: header.addr,
            sh_size: header.size,
            sh_link: header.link,
            sh_info: header.info,
            sh_entsize: header.entsize,
            data,
        });
    }
    Ok(sections)
}

fn section_slice<'a>(bytes: &'a [u8], header: &RawSectionHeader) -> Result<&'a [u8], String> {
    let start = usize::try_from(header.offset).map_err(|_| "section offset overflow".to_owned())?;
    let size = usize::try_from(header.size).map_err(|_| "section size overflow".to_owned())?;
    let end = start
        .checked_add(size)
        .ok_or_else(|| "section end offset overflow".to_owned())?;
    bytes.get(start..end).ok_or_else(|| {
        format!(
            "section data {start}..{end} extends past EOF ({})",
            bytes.len()
        )
    })
}

fn symtab_entries<'a>(
    sections: &'a [ElfSection<'a>],
    symtab: &ElfSection<'a>,
) -> Result<Vec<ElfSymbol<'a>>, String> {
    if symtab.sh_type != SHT_SYMTAB {
        return Err(format!(
            "expected SHT_SYMTAB, found sh_type={}",
            symtab.sh_type
        ));
    }
    if usize::try_from(symtab.sh_entsize).ok() != Some(SYMBOL_ENTRY_SIZE)
        || !symtab.data.len().is_multiple_of(SYMBOL_ENTRY_SIZE)
    {
        return Err("malformed SHT_SYMTAB entry size".to_owned());
    }
    let strtab_index =
        usize::try_from(symtab.sh_link).map_err(|_| "symtab sh_link overflow".to_owned())?;
    let strtab = sections
        .get(strtab_index)
        .filter(|candidate| candidate.sh_type == SHT_STRTAB)
        .ok_or_else(|| format!("symtab sh_link {strtab_index} is not SHT_STRTAB"))?;

    let mut symbols = Vec::with_capacity(symtab.data.len() / SYMBOL_ENTRY_SIZE);
    for entry in symtab.data.chunks_exact(SYMBOL_ENTRY_SIZE) {
        let st_name = u32::from_le_bytes([entry[0], entry[1], entry[2], entry[3]]);
        let st_value = u32::from_le_bytes([entry[4], entry[5], entry[6], entry[7]]);
        let st_size = u32::from_le_bytes([entry[8], entry[9], entry[10], entry[11]]);
        let st_info = entry[12];
        let st_shndx = u16::from_le_bytes([entry[14], entry[15]]);
        let name = cstr_at(strtab.data, st_name)?;
        symbols.push(ElfSymbol {
            name,
            st_value,
            st_size,
            sym_type: st_info & 0x0f,
            st_shndx,
        });
    }
    Ok(symbols)
}

fn parse_reloc_section(section: &ElfSection<'_>) -> Result<Vec<ParsedReloc>, String> {
    let expected_entsize = match section.sh_type {
        SHT_REL => REL_ENTRY_SIZE,
        SHT_RELA => RELA_ENTRY_SIZE,
        other => return Err(format!("unexpected relocation section type {other}")),
    };
    if usize::try_from(section.sh_entsize).ok() != Some(expected_entsize)
        || !section.data.len().is_multiple_of(expected_entsize)
    {
        return Err(format!(
            "malformed relocation entry size in `{}`",
            section.name
        ));
    }
    let mut entries = Vec::with_capacity(section.data.len() / expected_entsize);
    for entry in section.data.chunks_exact(expected_entsize) {
        let offset = u32::from_le_bytes([entry[0], entry[1], entry[2], entry[3]]);
        let r_info = u32::from_le_bytes([entry[4], entry[5], entry[6], entry[7]]);
        entries.push(ParsedReloc {
            offset,
            sym: (r_info >> 8) as usize,
            reloc_type: (r_info & 0xff) as u8,
        });
    }
    Ok(entries)
}

fn validate_loader_entrypoints(sections: &[ElfSection<'_>]) -> Result<(), String> {
    let prog_ptr_sec = sections
        .iter()
        .position(|section| section.name == ".program_ptr")
        .ok_or_else(|| "missing `.program_ptr` section".to_owned())?;
    let init_fun_sec = sections
        .iter()
        .position(|section| section.name == ".init_fun")
        .ok_or_else(|| "missing `.init_fun` section".to_owned())?;

    let mut prog_ptr = None;
    let mut init = None;
    for section in sections {
        if section.sh_type != SHT_SYMTAB {
            continue;
        }
        for symbol in symtab_entries(sections, section)? {
            if symbol.st_shndx == SHN_UNDEF {
                continue;
            }
            match symbol.name {
                "prog_ptr" => {
                    if usize::from(symbol.st_shndx) != prog_ptr_sec {
                        return Err(format!(
                            "`prog_ptr` must be defined in `.program_ptr` (section {prog_ptr_sec}), found section {:#x}",
                            symbol.st_shndx
                        ));
                    }
                    prog_ptr = Some(symbol.st_value);
                }
                "init" => {
                    if usize::from(symbol.st_shndx) != init_fun_sec || symbol.sym_type != STT_FUNC {
                        return Err(format!(
                            "`init` must be an STT_FUNC defined in `.init_fun` (section {init_fun_sec}), found section {:#x}, type={}",
                            symbol.st_shndx, symbol.sym_type
                        ));
                    }
                    init = Some(symbol.st_value);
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

fn is_absolute_relocation(r_type: u8) -> bool {
    matches!(
        r_type,
        R_ARM_ABS32
            | R_ARM_ABS16
            | R_ARM_ABS12
            | R_ARM_THM_ABS5
            | R_ARM_ABS8
            | R_ARM_RELATIVE
            | R_ARM_BASE_ABS
            | R_ARM_TARGET1
            | R_ARM_MOVW_ABS_NC
            | R_ARM_MOVT_ABS
            | R_ARM_THM_MOVW_ABS_NC
            | R_ARM_THM_MOVT_ABS
            | R_ARM_ABS32_NOI
    )
}

fn is_got_relocation(r_type: u8) -> bool {
    matches!(
        r_type,
        R_ARM_GOTOFF32
            | R_ARM_GOTPC
            | R_ARM_GOT_BREL
            | R_ARM_TLS_GOTDESC
            | R_ARM_GOT_ABS
            | R_ARM_GOT_PREL
            | R_ARM_GOT_BREL12
            | R_ARM_GOTOFF12
            | R_ARM_GOTRELAX
            | R_ARM_THM_GOT_BREL12
    )
}

type SymtabCache<'a> = Vec<Option<Vec<ElfSymbol<'a>>>>;

fn reloc_target_and_symtab<'a, 'b>(
    sections: &'a [ElfSection<'a>],
    symtab_cache: &'b SymtabCache<'a>,
    section: &ElfSection<'_>,
) -> Result<(&'a ElfSection<'a>, usize, &'b [ElfSymbol<'a>]), String> {
    let target_index = usize::try_from(section.sh_info)
        .map_err(|_| format!("relocation sh_info overflow in `{}`", section.name))?;
    let target = sections.get(target_index).ok_or_else(|| {
        format!(
            "relocation `{}` targets missing section index {target_index}",
            section.name
        )
    })?;
    let symtab_index = usize::try_from(section.sh_link)
        .map_err(|_| format!("relocation sh_link overflow in `{}`", section.name))?;
    let symbols = symtab_cache
        .get(symtab_index)
        .and_then(Option::as_deref)
        .ok_or_else(|| {
            format!(
                "relocation `{}` links invalid symtab {symtab_index}",
                section.name
            )
        })?;
    Ok((target, symtab_index, symbols))
}

fn is_defined_exec_func(sections: &[ElfSection<'_>], sym: &ElfSymbol<'_>) -> bool {
    sym.st_shndx != SHN_UNDEF
        && sym.st_shndx < SHN_LORESERVE
        && sym.sym_type == STT_FUNC
        && sections.get(usize::from(sym.st_shndx)).is_some_and(|sec| {
            (sec.sh_flags & (SHF_ALLOC | SHF_EXECINSTR)) == (SHF_ALLOC | SHF_EXECINSTR)
        })
}

fn collect_symtabs_and_marked_symbols<'a>(
    sections: &'a [ElfSection<'a>],
) -> Result<(SymtabCache<'a>, HashSet<(usize, usize)>), String> {
    // Collect marked image-offset callback symbols keyed by `(symtab_section_index, symbol_index)`:
    // 1. Defined executable functions referenced by `R_ARM_ABS32` targeting `.vescpkg.image_offsets`
    // 2. Defined executable functions sharing `(st_value, st_shndx)` with `__vescpkg_image_offset_<name>`
    let mut symtab_cache: SymtabCache<'a> = Vec::with_capacity(sections.len());
    let mut marked_symbols: HashSet<(usize, usize)> = HashSet::new();
    for (symtab_index, section) in sections.iter().enumerate() {
        if section.sh_type == SHT_SYMTAB {
            let entries = symtab_entries(sections, section)?;
            let mut markers: Vec<(u32, u16, &str)> = Vec::new();
            for entry in &entries {
                if entry.st_shndx != SHN_UNDEF
                    && let Some(marked) = entry.name.strip_prefix(IMAGE_OFFSET_MARKER_PREFIX)
                {
                    markers.push((entry.st_value, entry.st_shndx, marked));
                }
            }
            for (sym_idx, entry) in entries.iter().enumerate() {
                if is_defined_exec_func(sections, entry)
                    && markers.iter().any(|&(val, shndx, marked)| {
                        val == entry.st_value && shndx == entry.st_shndx && marked == entry.name
                    })
                {
                    marked_symbols.insert((symtab_index, sym_idx));
                }
            }
            symtab_cache.push(Some(entries));
        } else {
            symtab_cache.push(None);
        }
    }

    for section in sections {
        if !matches!(section.sh_type, SHT_REL | SHT_RELA) {
            continue;
        }
        let (target, symtab_index, symbols) =
            reloc_target_and_symtab(sections, &symtab_cache, section)?;
        if target.name != IMAGE_OFFSET_SECTION {
            continue;
        }
        for reloc in parse_reloc_section(section)? {
            if reloc.reloc_type == R_ARM_ABS32 {
                validate_reloc_offset(section.name, target, reloc.offset)?;
                let sym = symbols.get(reloc.sym).ok_or_else(|| {
                    format!(
                        "relocation in `{}` references out-of-range symbol {}",
                        section.name, reloc.sym
                    )
                })?;
                if !sym.name.is_empty() && is_defined_exec_func(sections, sym) {
                    marked_symbols.insert((symtab_index, reloc.sym));
                }
            }
        }
    }

    Ok((symtab_cache, marked_symbols))
}

fn validate_reloc_offset(
    reloc_section: &str,
    target: &ElfSection<'_>,
    r_offset: u32,
) -> Result<(), String> {
    let rel_offset = r_offset.checked_sub(target.sh_addr).ok_or_else(|| {
        format!(
            "relocation offset {r_offset:#x} in `{reloc_section}` precedes target `{}` address {:#x}",
            target.name, target.sh_addr
        )
    })?;
    let rel_offset =
        usize::try_from(rel_offset).map_err(|_| "relocation offset overflow".to_owned())?;
    let end = rel_offset
        .checked_add(4)
        .ok_or_else(|| "relocation span overflow".to_owned())?;
    if end > target.data.len() {
        return Err(format!(
            "relocation offset {r_offset:#x} in `{reloc_section}` exceeds `{}` bounds ({} bytes)",
            target.name,
            target.data.len()
        ));
    }
    Ok(())
}

fn collect_validated_got_targets(
    sections: &[ElfSection<'_>],
    symtab_cache: &SymtabCache<'_>,
    marked_symbols: &HashSet<(usize, usize)>,
) -> Result<HashMap<(usize, usize), u32>, String> {
    let mut validated_got_targets: HashMap<(usize, usize), u32> = HashMap::new();

    for section in sections {
        if !matches!(section.sh_type, SHT_REL | SHT_RELA) {
            continue;
        }
        let (target, symtab_index, symbols) =
            reloc_target_and_symtab(sections, symtab_cache, section)?;
        if (target.sh_flags & SHF_ALLOC) == 0 {
            continue;
        }

        for reloc in parse_reloc_section(section)? {
            let sym = symbols.get(reloc.sym).ok_or_else(|| {
                format!(
                    "relocation in `{}` references out-of-range symbol {}",
                    section.name, reloc.sym
                )
            })?;
            if is_absolute_relocation(reloc.reloc_type) {
                return Err(format!(
                    "unsupported absolute relocation type {} in `{}` (targeting `{}`); VESC flat images cannot contain pointer-bearing loadable statics",
                    reloc.reloc_type, section.name, target.name
                ));
            }
            if is_got_relocation(reloc.reloc_type) {
                if section.sh_type != SHT_REL {
                    return Err(format!(
                        "unsupported SHT_RELA GOT relocation in `{}`",
                        section.name
                    ));
                }
                if reloc.reloc_type != R_ARM_GOT_PREL {
                    return Err(format!(
                        "unsupported GOT relocation type {} in `{}`; VESC flat images only support marked image offsets",
                        reloc.reloc_type, section.name
                    ));
                }
                validate_reloc_offset(section.name, target, reloc.offset)?;
                if sym.st_shndx == SHN_UNDEF || !marked_symbols.contains(&(symtab_index, reloc.sym))
                {
                    return Err(format!(
                        "unmarked image-offset symbol `{}` in `{}`; SDK-resolved callbacks must emit a `{IMAGE_OFFSET_MARKER_PREFIX}{}` alias",
                        sym.name, section.name, sym.name
                    ));
                }
                validated_got_targets.insert((symtab_index, reloc.sym), sym.st_value);
            }
        }
    }

    Ok(validated_got_targets)
}

fn validate_got_section(
    sections: &[ElfSection<'_>],
    validated_got_targets: &HashMap<(usize, usize), u32>,
    strict_no_writable: bool,
) -> Result<bool, String> {
    let nonempty_got_sections: Vec<&ElfSection<'_>> = sections
        .iter()
        .filter(|section| section.name == ".got" && section.sh_size > 0)
        .collect();
    if nonempty_got_sections.is_empty() {
        if !validated_got_targets.is_empty() {
            return Err(
                "`R_ARM_GOT_PREL` relocations require a non-empty `.got` section".to_owned(),
            );
        }
        return Ok(false);
    }
    if strict_no_writable {
        return Err(
            "non-empty `.got` section is forbidden when strict builtin/writable audit is enabled"
                .to_owned(),
        );
    }
    if nonempty_got_sections.len() > 1 {
        return Err(format!(
            "expected at most 1 non-empty `.got` section, found {}",
            nonempty_got_sections.len()
        ));
    }
    let got = nonempty_got_sections[0];
    if got.sh_type != SHT_PROGBITS
        || (got.sh_flags & (SHF_WRITE | SHF_ALLOC)) != (SHF_WRITE | SHF_ALLOC)
        || (got.sh_flags & SHF_EXECINSTR) != 0
    {
        return Err(format!(
            "invalid `.got` attributes (type={}, flags={:#x})",
            got.sh_type, got.sh_flags
        ));
    }
    if validated_got_targets.is_empty() {
        return Err(
            "non-empty `.got` without any validated marked `R_ARM_GOT_PREL` relocations".to_owned(),
        );
    }
    if !got.sh_addr.is_multiple_of(4)
        || !got.sh_size.is_multiple_of(4)
        || !got.data.len().is_multiple_of(4)
    {
        return Err(format!(
            "unaligned `.got` address/size (addr={:#x}, size={})",
            got.sh_addr, got.sh_size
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
    let mut seen_values: HashSet<u32> = HashSet::new();
    let mut nonzero_words = 0usize;
    for chunk in got.data.chunks_exact(4) {
        let word = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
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

    Ok(true)
}

fn validate_relocations_and_got(
    sections: &[ElfSection<'_>],
    strict_no_writable: bool,
) -> Result<bool, String> {
    let (symtab_cache, marked_symbols) = collect_symtabs_and_marked_symbols(sections)?;
    let validated_got_targets =
        collect_validated_got_targets(sections, &symtab_cache, &marked_symbols)?;
    validate_got_section(sections, &validated_got_targets, strict_no_writable)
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
    let is_alloc = (section.sh_flags & SHF_ALLOC) != 0;
    let is_write = (section.sh_flags & SHF_WRITE) != 0;
    let is_exec = (section.sh_flags & SHF_EXECINSTR) != 0;

    match section.name {
        ".program_ptr" => {
            tracker.seen_program_ptr += 1;
            if section.sh_type != SHT_PROGBITS
                || is_write
                || !is_alloc
                || section.sh_addr != 0
                || section.sh_size != 4
            {
                problems.push(format!(
                    "required section `.program_ptr` has invalid attributes (addr={:#x}, type={}, flags={:#x}, size={})",
                    section.sh_addr, section.sh_type, section.sh_flags, section.sh_size
                ));
            }
        }
        ".init_fun" => {
            tracker.seen_init_fun += 1;
            tracker.init_fun_end = section.sh_addr.saturating_add(section.sh_size);
            if section.sh_type != SHT_PROGBITS
                || is_write
                || !is_alloc
                || !is_exec
                || section.sh_addr != 4
                || section.sh_size == 0
            {
                problems.push(format!(
                    "required section `.init_fun` has invalid attributes (addr={:#x}, type={}, flags={:#x}, size={})",
                    section.sh_addr, section.sh_type, section.sh_flags, section.sh_size
                ));
            }
        }
        ".text" => {
            tracker.seen_text += 1;
            tracker.text_addr = Some(section.sh_addr);
            if section.sh_type != SHT_PROGBITS
                || is_write
                || !is_alloc
                || !is_exec
                || section.sh_size == 0
            {
                problems.push(format!(
                    "required section `.text` has invalid attributes (addr={:#x}, type={}, flags={:#x}, size={})",
                    section.sh_addr, section.sh_type, section.sh_flags, section.sh_size
                ));
            }
        }
        _ => {}
    }
}

fn validate_sections(
    sections: &[ElfSection<'_>],
    allow_got: bool,
    strict_writable_and_got: bool,
) -> Result<(), String> {
    let mut tracker = RequiredSectionTracker {
        init_fun_end: 4,
        ..RequiredSectionTracker::default()
    };
    let mut problems = Vec::new();

    for section in sections {
        let is_alloc = (section.sh_flags & SHF_ALLOC) != 0;
        let is_write = (section.sh_flags & SHF_WRITE) != 0;
        if [IMAGE_OFFSET_SECTION, STACK_AUDIT_SECTION, CONTRACT_SECTION].contains(&section.name)
            && is_alloc
        {
            problems.push(format!(
                "`{}` section must be non-allocated (found flags={:#x})",
                section.name, section.sh_flags
            ));
        }
        validate_required_section(section, &mut tracker, &mut problems);
        let disallowed_writable = if strict_writable_and_got {
            is_write && section.sh_size > 0
        } else {
            is_write && is_alloc && section.sh_size > 0 && !(allow_got && section.name == ".got")
        };
        if disallowed_writable {
            problems.push(format!(
                "writable section `{}` has non-zero size {}",
                section.name, section.sh_size
            ));
        }
        if (section.sh_type == SHT_ARM_EXIDX || is_unwind_section_name(section.name))
            && section.sh_size > 0
        {
            problems.push(format!(
                "unwind section `{}` has non-zero size {}",
                section.name, section.sh_size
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

    if tracker.seen_program_ptr != 1 {
        problems.push(format!(
            "expected exactly 1 `.program_ptr` section, found {}",
            tracker.seen_program_ptr
        ));
    }
    if tracker.seen_init_fun != 1 {
        problems.push(format!(
            "expected exactly 1 `.init_fun` section, found {}",
            tracker.seen_init_fun
        ));
    }
    if tracker.seen_text != 1 {
        problems.push(format!(
            "expected exactly 1 `.text` section, found {}",
            tracker.seen_text
        ));
    }

    if problems.is_empty() {
        Ok(())
    } else {
        Err(problems.join("; "))
    }
}

fn is_unwind_section_name(name: &str) -> bool {
    matches!(
        name,
        ".ARM.exidx" | ".ARM.extab" | ".eh_frame" | ".eh_frame_hdr"
    ) || name.starts_with(".ARM.exidx.")
        || name.starts_with(".ARM.extab.")
        || name.starts_with(".eh_frame.")
        || name.starts_with(".eh_frame_hdr.")
}

fn is_arm_mapping_symbol(name: &str) -> bool {
    match name {
        "$a" | "$t" | "$d" => true,
        _ => name.starts_with("$a.") || name.starts_with("$t.") || name.starts_with("$d."),
    }
}

fn prefer_symbol_alias(
    candidate_raw: &str,
    candidate_is_func: bool,
    existing_raw: &str,
    existing_is_func: bool,
) -> bool {
    if candidate_is_func != existing_is_func {
        return candidate_is_func;
    }
    let rank = |name: &str| -> u8 {
        if name.starts_with(IMAGE_OFFSET_MARKER_PREFIX) {
            0
        } else if name.starts_with(".L") || name.starts_with("anon.") {
            1
        } else {
            2
        }
    };
    let cand_rank = rank(candidate_raw);
    let exist_rank = rank(existing_raw);
    cand_rank > exist_rank
        || (cand_rank == exist_rank
            && (candidate_raw.len() < existing_raw.len()
                || (candidate_raw.len() == existing_raw.len() && candidate_raw < existing_raw)))
}

/// Extract allocated section sizes and deduplicated loaded symbol sizes from an ARM ELF32 image.
pub(crate) fn inspect_elf_sizes(bytes: &[u8]) -> Result<ElfSizeInspection, String> {
    let sections = parse_elf32(bytes)?;
    let mut alloc_sections = Vec::new();
    let mut total_alloc_bytes = 0_u64;
    let mut has_unwind_sections = false;

    for section in &sections {
        if (section.sh_type == SHT_ARM_EXIDX || is_unwind_section_name(section.name))
            && section.sh_size > 0
        {
            has_unwind_sections = true;
        }
        if (section.sh_flags & SHF_ALLOC) != 0 && section.sh_size > 0 {
            total_alloc_bytes = total_alloc_bytes.saturating_add(u64::from(section.sh_size));
            alloc_sections.push(ElfSectionSize {
                name: section.name.to_owned(),
                addr: section.sh_addr,
                size: section.sh_size,
                writable: (section.sh_flags & SHF_WRITE) != 0,
                executable: (section.sh_flags & SHF_EXECINSTR) != 0,
            });
        }
    }
    alloc_sections.sort_by(|left, right| {
        right
            .size
            .cmp(&left.size)
            .then_with(|| left.name.cmp(&right.name))
    });

    let mut has_symbol_table = false;
    let mut deduped: HashMap<(u16, u32, u32), ElfLoadedSymbol> = HashMap::new();
    for section in &sections {
        if section.sh_type != SHT_SYMTAB {
            continue;
        }
        has_symbol_table = true;
        for sym in symtab_entries(&sections, section)? {
            if sym.st_shndx == SHN_UNDEF
                || sym.st_shndx >= SHN_LORESERVE
                || sym.st_size == 0
                || sym.name.is_empty()
                || sym.sym_type == STT_FILE
                || sym.sym_type == STT_SECTION
                || is_arm_mapping_symbol(sym.name)
            {
                continue;
            }
            let Some(target_sec) = sections.get(usize::from(sym.st_shndx)) else {
                continue;
            };
            if (target_sec.sh_flags & SHF_ALLOC) == 0 {
                continue;
            }
            let clears_thumb_bit = sym.sym_type == STT_FUNC
                || (sym.sym_type != STT_OBJECT && (target_sec.sh_flags & SHF_EXECINSTR) != 0);
            let addr = if clears_thumb_bit {
                sym.st_value & !1
            } else {
                sym.st_value
            };
            let demangled = demangle_rust_symbol(sym.name).unwrap_or_else(|| sym.name.to_owned());
            let has_double_soft_float_alias =
                crate::size_report::is_double_soft_float_symbol(sym.name, &demangled);
            let mut entry = ElfLoadedSymbol {
                raw_name: sym.name.to_owned(),
                demangled_name: demangled,
                section: target_sec.name.to_owned(),
                addr,
                size: sym.st_size,
                is_func: sym.sym_type == STT_FUNC,
                has_double_soft_float_alias,
            };
            let key = (sym.st_shndx, addr, sym.st_size);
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

    Ok(ElfSizeInspection {
        alloc_sections,
        total_alloc_bytes,
        symbols,
        has_unwind_sections,
        has_symbol_table,
    })
}

/// Extract `.vescpkg.stack_audit` callback and thread-spawn audit records from an ARM ELF32 image.
pub(crate) fn inspect_elf_stack_audit(bytes: &[u8]) -> Result<Vec<ElfStackAuditRecord>, String> {
    let sections = parse_elf32(bytes)?;
    let audit_indices: Vec<usize> = sections
        .iter()
        .enumerate()
        .filter(|(_, section)| section.name == STACK_AUDIT_SECTION)
        .map(|(index, _)| index)
        .collect();
    if audit_indices.is_empty() {
        return Ok(Vec::new());
    }

    let mut symtab_cache: SymtabCache<'_> = Vec::with_capacity(sections.len());
    for section in &sections {
        if section.sh_type == SHT_SYMTAB {
            symtab_cache.push(Some(symtab_entries(&sections, section)?));
        } else {
            symtab_cache.push(None);
        }
    }

    let mut relocs_by_section: HashMap<usize, HashMap<u32, u32>> = HashMap::new();
    for section in &sections {
        if section.sh_type != SHT_REL && section.sh_type != SHT_RELA {
            continue;
        }
        let target_index = usize::try_from(section.sh_info)
            .map_err(|_| format!("relocation sh_info overflow in `{}`", section.name))?;
        if !audit_indices.contains(&target_index) {
            continue;
        }
        let (target, _, symbols) = reloc_target_and_symtab(&sections, &symtab_cache, section)?;
        let entries = relocs_by_section.entry(target_index).or_default();
        for reloc in parse_reloc_section(section)? {
            if reloc.reloc_type != R_ARM_ABS32 {
                continue;
            }
            validate_reloc_offset(section.name, target, reloc.offset)?;
            let sym = symbols.get(reloc.sym).ok_or_else(|| {
                format!(
                    "relocation in `{}` references out-of-range symbol {}",
                    section.name, reloc.sym
                )
            })?;
            if sym.st_shndx == SHN_UNDEF {
                return Err(format!(
                    "stack-audit relocation in `{}` references undefined symbol `{}`",
                    section.name, sym.name
                ));
            }
            let rel_offset = reloc.offset - target.sh_addr;
            if sym.sym_type != STT_SECTION {
                entries.insert(rel_offset, sym.st_value);
            }
        }
    }

    let mut records = Vec::new();
    for audit_idx in audit_indices {
        let section = &sections[audit_idx];
        if section.sh_type != SHT_PROGBITS {
            return Err(format!(
                "`{STACK_AUDIT_SECTION}` section must be SHT_PROGBITS (found sh_type={})",
                section.sh_type
            ));
        }
        if (section.sh_flags & SHF_ALLOC) != 0 {
            return Err(format!(
                "`{STACK_AUDIT_SECTION}` section must be non-allocated (found flags={:#x})",
                section.sh_flags
            ));
        }
        if !section.data.len().is_multiple_of(STACK_AUDIT_RECORD_SIZE) {
            return Err(format!(
                "`{STACK_AUDIT_SECTION}` section size {} is not a multiple of {STACK_AUDIT_RECORD_SIZE} bytes",
                section.data.len()
            ));
        }
        let reloc_targets = relocs_by_section.get(&audit_idx);
        for (chunk_idx, chunk) in section
            .data
            .chunks_exact(STACK_AUDIT_RECORD_SIZE)
            .enumerate()
        {
            let record_offset = u32::try_from(chunk_idx * STACK_AUDIT_RECORD_SIZE)
                .map_err(|_| "stack-audit section offset overflow".to_owned())?;
            let kind_raw = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            let arg = u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
            let raw_addr = u32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
            let func_field_offset = record_offset + 8;
            let resolved_addr = if raw_addr != 0 {
                raw_addr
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
            let kind = match kind_raw {
                STACK_AUDIT_KIND_PACKET_CALLBACK => {
                    if arg != 0 {
                        return Err(format!(
                            "packet-callback stack-audit record at offset {record_offset} has non-zero arg {arg}"
                        ));
                    }
                    ElfStackAuditKind::PacketCallback
                }
                STACK_AUDIT_KIND_IMU_CALLBACK => {
                    if arg != 0 {
                        return Err(format!(
                            "IMU-callback stack-audit record at offset {record_offset} has non-zero arg {arg}"
                        ));
                    }
                    ElfStackAuditKind::ImuCallback
                }
                STACK_AUDIT_KIND_THREAD_SPAWN => ElfStackAuditKind::ThreadSpawn {
                    working_area_bytes: arg,
                },
                other => {
                    return Err(format!(
                        "unknown stack-audit record kind {other} at offset {record_offset} in `{STACK_AUDIT_SECTION}`"
                    ));
                }
            };
            records.push(ElfStackAuditRecord { kind, func_addr });
        }
    }

    Ok(records)
}
