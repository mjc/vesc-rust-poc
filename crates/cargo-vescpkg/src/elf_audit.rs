//! Pure-Rust ELF32 ARM section, relocation, and native builtin symbol auditor.

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use crate::build::BuildError;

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
const STACK_AUDIT_RECORD_SIZE: usize = 12;
const STACK_AUDIT_KIND_PACKET_CALLBACK: u32 = 1;
const STACK_AUDIT_KIND_IMU_CALLBACK: u32 = 2;
const STACK_AUDIT_KIND_THREAD_SPAWN: u32 = 3;
const MAX_DEMANGLE_DEPTH: usize = 64;
const MAX_DEMANGLE_STEPS: usize = 4096;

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

/// Audit raw ARM ELF32 flat-image bytes in memory.
pub(crate) fn audit_elf_bytes(bytes: &[u8], options: AuditOptions) -> Result<(), String> {
    let sections = parse_elf32(bytes)?;
    let allow_got = validate_relocations_and_got(&sections, options.strict_writable_and_got)?;
    validate_sections(&sections, allow_got, options.strict_writable_and_got)?;
    validate_loader_entrypoints(&sections)?;
    if options.audit_builtins {
        validate_builtin_symbols(&sections)?;
    }
    Ok(())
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
        if [IMAGE_OFFSET_SECTION, STACK_AUDIT_SECTION].contains(&section.name) && is_alloc {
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

fn validate_builtin_symbols(sections: &[ElfSection<'_>]) -> Result<(), String> {
    let mut defined_count = 0usize;
    let mut symtab_count = 0usize;
    let mut forbidden = Vec::new();

    for section in sections {
        if section.sh_type != SHT_SYMTAB {
            continue;
        }
        symtab_count += 1;
        for sym in symtab_entries(sections, section)? {
            if sym.st_shndx == SHN_UNDEF {
                continue;
            }
            if sym.st_shndx != SHN_ABS
                && (sym.st_shndx >= SHN_LORESERVE || usize::from(sym.st_shndx) >= sections.len())
            {
                return Err(format!(
                    "defined symbol `{}` uses unsupported section index {:#x}",
                    sym.name, sym.st_shndx
                ));
            }
            if sym.sym_type == STT_FILE || sym.name.is_empty() {
                continue;
            }
            // Audit every non-FILE symbol name (including section-typed or `.L`-prefixed names)
            // so forbidden native helpers cannot hide behind `.L` or `STT_SECTION`, while only
            // real non-local non-section definitions count toward the stripped-ELF check.
            if sym.sym_type != STT_SECTION && !sym.name.starts_with(".L") {
                defined_count += 1;
            }
            if is_forbidden_symbol(sym.name) {
                forbidden.push(sym.name.to_owned());
            }
        }
    }

    if symtab_count == 0 || defined_count == 0 {
        return Err("ELF contains no defined symbols (stripped ELF?)".to_owned());
    }
    if forbidden.is_empty() {
        Ok(())
    } else {
        forbidden.sort();
        forbidden.dedup();
        let mut message = String::from("forbidden native ELF symbols:");
        for symbol in forbidden {
            let _ = write!(message, " {symbol}");
        }
        Err(message)
    }
}

fn strip_compiler_suffixes(mut symbol: &str) -> &str {
    loop {
        if let Some((stem, suffix)) = symbol.rsplit_once(".llvm.")
            && !stem.is_empty()
            && !suffix.is_empty()
            && suffix.bytes().all(|byte| byte.is_ascii_hexdigit())
        {
            symbol = stem;
            continue;
        }
        if let Some(stem) = strip_tagged_clone_suffix(symbol) {
            symbol = stem;
            continue;
        }
        return symbol;
    }
}

fn strip_tagged_clone_suffix(symbol: &str) -> Option<&str> {
    if let Some(stem) = symbol
        .strip_suffix(".cold")
        .or_else(|| symbol.strip_suffix(".localalias"))
        && !stem.is_empty()
        && stem.strip_suffix(".L").is_none()
    {
        return Some(stem);
    }
    let (before_digits, digits) = symbol.rsplit_once('.')?;
    if digits.is_empty() || !digits.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    let (stem, tag) = before_digits.rsplit_once('.')?;
    if !stem.is_empty()
        && stem.strip_suffix(".L").is_none()
        && matches!(
            tag,
            "part" | "isra" | "constprop" | "lto_priv" | "cold" | "localalias"
        )
    {
        Some(stem)
    } else {
        None
    }
}

fn is_hex16(text: &str) -> bool {
    text.len() == 16 && text.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn is_allowed_panic_fmt(symbol: &str, demangled: Option<&str>) -> bool {
    if symbol == "core::panicking::panic_fmt" {
        return true;
    }
    demangled.is_some_and(|name| name == "core::panicking::panic_fmt")
}

/// Demangle Rust v0 (`_R...`) and legacy (`_ZN...E`) symbols into Rust path strings.
pub(crate) fn demangle_rust_symbol(symbol: &str) -> Option<String> {
    let symbol = strip_compiler_suffixes(symbol);
    if symbol.starts_with("_ZN") {
        return demangle_legacy(symbol);
    }
    if symbol.starts_with("_R") {
        return demangle_v0(symbol);
    }
    None
}

fn demangle_legacy(symbol: &str) -> Option<String> {
    demangle_legacy_with_terminator(symbol, false)
}

fn demangle_legacy_with_terminator(symbol: &str, allow_suffix_terminator: bool) -> Option<String> {
    let bytes = symbol.as_bytes();
    if !bytes.starts_with(b"_ZN") {
        return None;
    }
    let mut pos = 3;
    let mut segments = Vec::new();
    while let Some(&byte) = bytes.get(pos) {
        if byte == b'E' {
            break;
        }
        if !byte.is_ascii_digit() {
            return None;
        }
        let (ident, next) = parse_prefixed_ident(bytes, pos, false)?;
        segments.push(ident);
        pos = next;
    }
    let terminator_ok = if allow_suffix_terminator {
        pos + 1 < bytes.len() && matches!(bytes.get(pos + 1), Some(b'.' | b'$'))
    } else {
        pos + 1 == bytes.len()
    };
    if bytes.get(pos) != Some(&b'E') || !terminator_ok || segments.is_empty() {
        return None;
    }
    if let Some(last) = segments.last().copied()
        && let Some(hash) = last.strip_prefix('h')
        && is_hex16(hash)
    {
        segments.pop();
    }
    let decoded: Vec<String> = segments.into_iter().map(unescape_legacy_segment).collect();
    (!decoded.is_empty()).then(|| decoded.join("::"))
}

fn unescape_legacy_segment(segment: &str) -> String {
    let mut out = String::with_capacity(segment.len());
    let mut rest = segment;
    if let Some(trimmed) = rest.strip_prefix("_$") {
        rest = trimmed;
        out.push('$');
        // `_$` marks leading `$` in legacy mangling; re-apply `$`-escape decoding cleanly below.
        let synthetic = format!("${rest}");
        out.clear();
        return unescape_legacy_dollars(&synthetic);
    }
    unescape_legacy_dollars(segment)
}

fn unescape_legacy_dollars(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while !rest.is_empty() {
        if let Some(after_dollar) = rest.strip_prefix('$')
            && let Some((code, tail)) = after_dollar.split_once('$')
        {
            match code {
                "SP" => out.push('@'),
                "BP" => out.push('*'),
                "RF" => out.push('&'),
                "LT" => out.push('<'),
                "GT" => out.push('>'),
                "LP" => out.push('('),
                "RP" => out.push(')'),
                "C" => out.push(','),
                _ => {
                    if let Some(hex) = code.strip_prefix('u')
                        && let Ok(val) = u32::from_str_radix(hex, 16)
                        && let Some(ch) = char::from_u32(val)
                    {
                        out.push(ch);
                    } else {
                        out.push('$');
                        out.push_str(code);
                        out.push('$');
                    }
                }
            }
            rest = tail;
        } else if let Some(after_dots) = rest.strip_prefix("..") {
            out.push_str("::");
            rest = after_dots;
        } else if let Some(ch) = rest.chars().next() {
            out.push(ch);
            rest = &rest[ch.len_utf8()..];
        }
    }
    out
}

fn demangle_v0(symbol: &str) -> Option<String> {
    let bytes = symbol.as_bytes();
    if !bytes.starts_with(b"_R") {
        return None;
    }
    let tail = &bytes[2..];
    let mut pos = 0;
    while pos < tail.len() && tail[pos].is_ascii_digit() {
        pos += 1;
    }
    let mut steps = 0usize;
    let (path, mut end) = parse_v0_path(tail, pos, 0, &mut steps)?;
    if end < tail.len() {
        let (_, after_crate) = parse_v0_path(tail, end, 0, &mut steps)?;
        end = after_crate;
    }
    (end == tail.len()).then_some(path)
}

fn parse_v0_base62(tail: &[u8], mut pos: usize) -> Option<(usize, usize)> {
    let first = *tail.get(pos)?;
    if first == b'_' {
        return Some((0, pos + 1));
    }
    let mut value = 0usize;
    while let Some(&byte) = tail.get(pos) {
        pos += 1;
        if byte == b'_' {
            return Some((value.checked_add(1)?, pos));
        }
        let digit = match byte {
            b'0'..=b'9' => usize::from(byte - b'0'),
            b'a'..=b'z' => usize::from(byte - b'a') + 10,
            b'A'..=b'Z' => usize::from(byte - b'A') + 36,
            _ => return None,
        };
        value = value.checked_mul(62)?.checked_add(digit)?;
    }
    None
}

fn skip_v0_disambiguator(tail: &[u8], pos: usize) -> Option<usize> {
    if tail.get(pos) == Some(&b's') {
        let (_, next) = parse_v0_base62(tail, pos + 1)?;
        Some(next)
    } else {
        Some(pos)
    }
}

fn parse_v0_undisambiguated_ident(tail: &[u8], mut pos: usize) -> Option<(&str, usize)> {
    let _is_punycode = if tail.get(pos) == Some(&b'u') {
        pos += 1;
        true
    } else {
        false
    };
    let mut cursor = pos;
    let mut len = 0usize;
    let mut digits = 0usize;
    while let Some(&byte) = tail.get(cursor) {
        if !byte.is_ascii_digit() {
            break;
        }
        len = len.checked_mul(10)?.checked_add(usize::from(byte - b'0'))?;
        cursor += 1;
        digits += 1;
    }
    if digits == 0 {
        return None;
    }
    if tail.get(cursor) == Some(&b'_') {
        cursor += 1;
    }
    let end = cursor.checked_add(len)?;
    let slice = tail.get(cursor..end)?;
    let ident = std::str::from_utf8(slice).ok()?;
    Some((ident, end))
}

fn parse_v0_ident(tail: &[u8], pos: usize) -> Option<(&str, usize)> {
    let pos = skip_v0_disambiguator(tail, pos)?;
    parse_v0_undisambiguated_ident(tail, pos)
}

fn tick_demangle_step(depth: usize, steps: &mut usize) -> Option<()> {
    if depth >= MAX_DEMANGLE_DEPTH || *steps >= MAX_DEMANGLE_STEPS {
        return None;
    }
    *steps += 1;
    Some(())
}

fn parse_v0_path(
    tail: &[u8],
    pos: usize,
    depth: usize,
    steps: &mut usize,
) -> Option<(String, usize)> {
    tick_demangle_step(depth, steps)?;
    match *tail.get(pos)? {
        b'B' => {
            let (target, next) = parse_v0_base62(tail, pos + 1)?;
            if target >= pos {
                return None;
            }
            let (resolved, _) = parse_v0_path(tail, target, depth + 1, steps)?;
            Some((resolved, next))
        }
        b'C' => {
            let (ident, next) = parse_v0_ident(tail, pos + 1)?;
            Some((ident.to_owned(), next))
        }
        b'M' => {
            let impl_pos = skip_v0_disambiguator(tail, pos + 1)?;
            let (_impl_path, type_pos) = parse_v0_path(tail, impl_pos, depth + 1, steps)?;
            let (ty, next) = parse_v0_type(tail, type_pos, depth + 1, steps)?;
            Some((format!("<{ty}>"), next))
        }
        b'X' => {
            let impl_pos = skip_v0_disambiguator(tail, pos + 1)?;
            let (_impl_path, type_pos) = parse_v0_path(tail, impl_pos, depth + 1, steps)?;
            let (ty, trait_pos) = parse_v0_type(tail, type_pos, depth + 1, steps)?;
            let (trait_path, next) = parse_v0_path(tail, trait_pos, depth + 1, steps)?;
            Some((format!("<{ty} as {trait_path}>"), next))
        }
        b'Y' => {
            let (ty, trait_pos) = parse_v0_type(tail, pos + 1, depth + 1, steps)?;
            let (trait_path, next) = parse_v0_path(tail, trait_pos, depth + 1, steps)?;
            Some((format!("<{ty} as {trait_path}>"), next))
        }
        b'N' => {
            let ns = *tail.get(pos + 1)?;
            if !ns.is_ascii_alphabetic() {
                return None;
            }
            let (parent, ident_pos) = parse_v0_path(tail, pos + 2, depth + 1, steps)?;
            let (ident, next) = parse_v0_ident(tail, ident_pos)?;
            let out = match ns {
                b'C' => format!("{parent}::{{closure}}"),
                b'S' if ident == "vtable" || ident.is_empty() => {
                    format!("{parent}::{{vtable}}")
                }
                b's' if !ident.is_empty() => format!("{parent}::{{{ident}}}"),
                _ if ident.is_empty() => parent,
                _ => format!("{parent}::{ident}"),
            };
            Some((out, next))
        }
        b'I' => {
            let (base, mut cursor) = parse_v0_path(tail, pos + 1, depth + 1, steps)?;
            let mut args = Vec::new();
            while tail.get(cursor) != Some(&b'E') {
                let (arg, next) = parse_v0_generic_arg(tail, cursor, depth + 1, steps)?;
                args.push(arg);
                cursor = next;
            }
            let formatted = if args.is_empty() {
                base
            } else {
                format!("{base}<{}>", args.join(", "))
            };
            Some((formatted, cursor + 1))
        }
        _ => None,
    }
}

fn parse_v0_generic_arg(
    tail: &[u8],
    pos: usize,
    depth: usize,
    steps: &mut usize,
) -> Option<(String, usize)> {
    tick_demangle_step(depth, steps)?;
    match *tail.get(pos)? {
        b'L' => {
            let (_, next) = parse_v0_base62(tail, pos + 1)?;
            Some(("'_".to_owned(), next))
        }
        b'K' => parse_v0_const(tail, pos + 1, depth + 1, steps),
        _ => parse_v0_type(tail, pos, depth + 1, steps),
    }
}

fn parse_v0_const(
    tail: &[u8],
    pos: usize,
    depth: usize,
    steps: &mut usize,
) -> Option<(String, usize)> {
    tick_demangle_step(depth, steps)?;
    match *tail.get(pos)? {
        b'B' => {
            let (target, next) = parse_v0_base62(tail, pos + 1)?;
            if target >= pos {
                return None;
            }
            let (resolved, _) = parse_v0_const(tail, target, depth + 1, steps)?;
            Some((resolved, next))
        }
        b'p' => Some(("_".to_owned(), pos + 1)),
        _ => {
            let (_ty, mut cursor) = parse_v0_type(tail, pos, depth + 1, steps)?;
            if tail.get(cursor) == Some(&b'n') {
                cursor += 1;
            }
            let start = cursor;
            while let Some(&byte) = tail.get(cursor) {
                cursor += 1;
                if byte == b'_' {
                    let hex = std::str::from_utf8(tail.get(start..cursor - 1)?).ok()?;
                    let value = if hex.is_empty() { "0" } else { hex };
                    return Some((format!("0x{value}"), cursor));
                }
                if !byte.is_ascii_hexdigit() {
                    return None;
                }
            }
            None
        }
    }
}

fn parse_v0_basic_type(tag: u8) -> Option<&'static str> {
    match tag {
        b'a' => Some("i8"),
        b'b' => Some("bool"),
        b'c' => Some("char"),
        b'd' => Some("f64"),
        b'e' => Some("str"),
        b'f' => Some("f32"),
        b'h' => Some("u8"),
        b'i' => Some("isize"),
        b'j' => Some("usize"),
        b'l' => Some("i32"),
        b'm' => Some("u32"),
        b'n' => Some("i128"),
        b'o' => Some("u128"),
        b'p' => Some("_"),
        b's' => Some("i16"),
        b't' => Some("u16"),
        b'u' => Some("()"),
        b'v' => Some("..."),
        b'x' => Some("i64"),
        b'y' => Some("u64"),
        b'z' => Some("!"),
        _ => None,
    }
}

fn parse_v0_fn_type(
    tail: &[u8],
    pos: usize,
    depth: usize,
    steps: &mut usize,
) -> Option<(String, usize)> {
    tick_demangle_step(depth, steps)?;
    let mut cursor = pos + 1;
    if tail.get(cursor) == Some(&b'G') {
        let (_, next) = parse_v0_base62(tail, cursor + 1)?;
        cursor = next;
    }
    if tail.get(cursor) == Some(&b'U') {
        cursor += 1;
    }
    if tail.get(cursor) == Some(&b'K') {
        cursor += 1;
        if tail.get(cursor) == Some(&b'C') {
            cursor += 1;
        } else {
            let (_, next) = parse_v0_undisambiguated_ident(tail, cursor)?;
            cursor = next;
        }
    }
    let mut params = Vec::new();
    while tail.get(cursor) != Some(&b'E') {
        let (param, next) = parse_v0_type(tail, cursor, depth + 1, steps)?;
        params.push(param);
        cursor = next;
    }
    let (ret, next) = parse_v0_type(tail, cursor + 1, depth + 1, steps)?;
    Some((format!("fn({}) -> {ret}", params.join(", ")), next))
}

fn parse_v0_dyn_type(
    tail: &[u8],
    pos: usize,
    depth: usize,
    steps: &mut usize,
) -> Option<(String, usize)> {
    tick_demangle_step(depth, steps)?;
    let mut cursor = pos + 1;
    if tail.get(cursor) == Some(&b'G') {
        let (_, next) = parse_v0_base62(tail, cursor + 1)?;
        cursor = next;
    }
    let mut traits = Vec::new();
    while tail.get(cursor) != Some(&b'E') {
        let (trait_path, mut next) = parse_v0_path(tail, cursor, depth + 1, steps)?;
        while tail.get(next) == Some(&b'p') {
            let (_, ty_pos) = parse_v0_undisambiguated_ident(tail, next + 1)?;
            let (_, after_ty) = parse_v0_type(tail, ty_pos, depth + 1, steps)?;
            next = after_ty;
        }
        traits.push(trait_path);
        cursor = next;
    }
    let lt_pos = cursor + 1;
    let next = match tail.get(lt_pos) {
        Some(b'L' | b'B') => parse_v0_base62(tail, lt_pos + 1)?.1,
        _ => return None,
    };
    Some((format!("dyn {}", traits.join(" + ")), next))
}

fn parse_v0_type(
    tail: &[u8],
    pos: usize,
    depth: usize,
    steps: &mut usize,
) -> Option<(String, usize)> {
    tick_demangle_step(depth, steps)?;
    let tag = *tail.get(pos)?;
    if let Some(basic) = parse_v0_basic_type(tag) {
        return Some((basic.to_owned(), pos + 1));
    }

    match tag {
        b'B' => {
            let (target, next) = parse_v0_base62(tail, pos + 1)?;
            if target >= pos {
                return None;
            }
            let (resolved, _) = parse_v0_type(tail, target, depth + 1, steps)?;
            Some((resolved, next))
        }
        b'A' => {
            let (elem, const_pos) = parse_v0_type(tail, pos + 1, depth + 1, steps)?;
            let (len, next) = parse_v0_const(tail, const_pos, depth + 1, steps)?;
            Some((format!("[{elem}; {len}]"), next))
        }
        b'S' => {
            let (elem, next) = parse_v0_type(tail, pos + 1, depth + 1, steps)?;
            Some((format!("[{elem}]"), next))
        }
        b'T' => {
            let mut cursor = pos + 1;
            let mut elems = Vec::new();
            while tail.get(cursor) != Some(&b'E') {
                let (elem, next) = parse_v0_type(tail, cursor, depth + 1, steps)?;
                elems.push(elem);
                cursor = next;
            }
            Some((format!("({})", elems.join(", ")), cursor + 1))
        }
        b'R' | b'Q' => {
            let mut cursor = pos + 1;
            if tail.get(cursor) == Some(&b'L') {
                let (_, after_lt) = parse_v0_base62(tail, cursor + 1)?;
                cursor = after_lt;
            }
            let (inner, next) = parse_v0_type(tail, cursor, depth + 1, steps)?;
            let prefix = if tag == b'Q' { "&mut " } else { "&" };
            Some((format!("{prefix}{inner}"), next))
        }
        b'P' | b'O' => {
            let (inner, next) = parse_v0_type(tail, pos + 1, depth + 1, steps)?;
            let prefix = if tag == b'O' { "*mut " } else { "*const " };
            Some((format!("{prefix}{inner}"), next))
        }
        b'F' => parse_v0_fn_type(tail, pos, depth, steps),
        b'D' => parse_v0_dyn_type(tail, pos, depth, steps),
        _ => parse_v0_path(tail, pos, depth + 1, steps),
    }
}

fn parse_prefixed_ident(bytes: &[u8], pos: usize, skip_underscore: bool) -> Option<(&str, usize)> {
    let mut cursor = pos;
    let mut len = 0usize;
    let mut digits = 0usize;
    while let Some(&byte) = bytes.get(cursor) {
        if !byte.is_ascii_digit() {
            break;
        }
        len = len.checked_mul(10)?.checked_add(usize::from(byte - b'0'))?;
        cursor += 1;
        digits += 1;
    }
    if digits == 0 || len == 0 {
        return None;
    }
    if skip_underscore && bytes.get(cursor) == Some(&b'_') {
        cursor += 1;
    }
    let end = cursor.checked_add(len)?;
    let slice = bytes.get(cursor..end)?;
    let ident = std::str::from_utf8(slice).ok()?;
    Some((ident, end))
}

fn demangled_stem_before_unrecognized_suffix(candidate: &str) -> Option<String> {
    if candidate.starts_with("_R") {
        let stem = candidate.split_once(['.', '$']).map(|(stem, _)| stem)?;
        demangle_rust_symbol(stem)
    } else if candidate.starts_with("_ZN") {
        demangle_legacy_with_terminator(candidate, true)
    } else {
        None
    }
}

fn is_forbidden_symbol(symbol: &str) -> bool {
    let raw = strip_compiler_suffixes(symbol);
    let candidate = raw.strip_prefix(".L").unwrap_or(raw);
    let is_local = raw.len() != candidate.len();
    let demangled = demangle_rust_symbol(candidate);

    if !is_local && is_allowed_panic_fmt(candidate, demangled.as_deref()) {
        return false;
    }

    if let Some(demangled) = demangled.as_deref()
        && is_forbidden_demangled(demangled)
    {
        return true;
    }

    if is_forbidden_leaf(raw) || (is_local && is_forbidden_leaf(candidate)) {
        return true;
    }

    // Defense-in-depth for unrecognized suffixes (`.custom`, `$suffix`) or partial Rust manglings:
    // recheck the mangled stem before any dot/dollar suffix plus every separated token/segment.
    if demangled.is_none() && (candidate.starts_with("_R") || candidate.starts_with("_ZN")) {
        if let Some(stem_demangled) = demangled_stem_before_unrecognized_suffix(candidate)
            && is_forbidden_demangled(&stem_demangled)
        {
            return true;
        }
        if candidate.split(['.', '$']).any(is_forbidden_leaf) {
            return true;
        }
        let mut pos = 0;
        let bytes = candidate.as_bytes();
        while pos < bytes.len() {
            if bytes[pos].is_ascii_digit()
                && let Some((ident, next)) = parse_prefixed_ident(bytes, pos, true)
                && ident
                    .bytes()
                    .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'$')
            {
                let decoded = unescape_legacy_dollars(ident);
                if decoded.contains("{vtable")
                    || decoded.contains("panicking")
                    || is_forbidden_leaf(&decoded)
                {
                    return true;
                }
                pos = next;
                continue;
            }
            pos += 1;
        }
    }

    false
}

fn crate_path_tails<'a>(demangled: &'a str, prefix: &str) -> Vec<&'a str> {
    let bytes = demangled.as_bytes();
    let mut tails = Vec::new();
    let mut start = 0usize;
    while let Some(rel) = demangled[start..].find(prefix) {
        let pos = start + rel;
        if pos == 0
            || (!bytes[pos - 1].is_ascii_alphanumeric() && !matches!(bytes[pos - 1], b'_' | b':'))
        {
            tails.push(&demangled[pos + prefix.len()..]);
        }
        start = pos + prefix.len();
    }
    tails
}

fn is_forbidden_demangled(demangled: &str) -> bool {
    if !crate_path_tails(demangled, "core::fmt::").is_empty()
        || demangled.contains("::panicking::")
        || demangled.starts_with("panicking::")
        || demangled.contains("{vtable")
        || !crate_path_tails(demangled, "compiler_builtins::mem::memmove").is_empty()
    {
        return true;
    }

    for tail in crate_path_tails(demangled, "libm::math::") {
        let head = tail
            .split(|ch: char| !(ch.is_ascii_alphanumeric() || ch == '_' || ch == ':'))
            .next()
            .unwrap_or(tail);
        if head.split("::").any(|segment| {
            matches!(
                segment,
                "sqrt"
                    | "sqrtf"
                    | "pow"
                    | "powf"
                    | "fmod"
                    | "fmodf"
                    | "sinf"
                    | "cosf"
                    | "tanf"
                    | "k_sinf"
                    | "k_cosf"
                    | "k_tanf"
                    | "RSQRT_TAB"
            ) || segment.starts_with("rem_pio2")
        }) {
            return true;
        }
    }

    for tail in crate_path_tails(demangled, "vescpkg_rs::math::") {
        let matched = tail
            .split(|ch: char| !(ch.is_ascii_alphanumeric() || ch == '_'))
            .any(|token| matches!(token, "pow" | "sin" | "cos" | "tan"));
        if matched {
            return true;
        }
    }

    demangled
        .split(|ch: char| !(ch.is_ascii_alphanumeric() || ch == '_'))
        .any(|token| !token.is_empty() && is_forbidden_leaf(token))
}

fn is_forbidden_leaf(name: &str) -> bool {
    if let Some(rest) = name.strip_prefix("__aeabi_")
        && (rest.starts_with('d')
            || rest.starts_with("cd")
            || rest.starts_with("memmove")
            || rest.starts_with("unwind")
            || matches!(
                rest,
                "f2d" | "i2d" | "ui2d" | "l2d" | "ul2d" | "ldivmod" | "uldivmod"
            ))
    {
        return true;
    }

    let bare = name.trim_start_matches('_');
    if let Some((op, tail)) = bare.split_once("df")
        && (tail.starts_with('2') || tail.starts_with('3'))
        && matches!(
            op,
            "add"
                | "sub"
                | "mul"
                | "div"
                | "neg"
                | "cmp"
                | "eq"
                | "ne"
                | "lt"
                | "le"
                | "gt"
                | "ge"
                | "unord"
        )
    {
        return true;
    }

    if (bare.starts_with("fix")
        || bare.starts_with("float")
        || bare.starts_with("trunc")
        || bare.starts_with("extend"))
        && bare.contains("df")
    {
        return true;
    }

    if bare.starts_with("powidf2")
        || matches!(
            bare,
            "udivmoddi4" | "divmoddi4" | "divdi3" | "udivdi3" | "moddi3" | "umoddi3"
        )
    {
        return true;
    }

    if let Some(rest) = name.strip_prefix("memmove")
        && rest.bytes().all(|byte| byte.is_ascii_digit())
    {
        return true;
    }

    if name.starts_with("_Unwind_") || name.contains("{vtable") {
        return true;
    }

    matches!(
        name,
        "u64_div_rem"
            | "sqrtf"
            | "powf"
            | "fmodf"
            | "sinf"
            | "cosf"
            | "tanf"
            | "k_sinf"
            | "k_cosf"
            | "k_tanf"
            | "RSQRT_TAB"
            | "rust_begin_unwind"
    )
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

#[cfg(test)]
mod tests {
    use std::fmt::Write as _;

    use super::{
        AuditOptions, IMAGE_OFFSET_MARKER_PREFIX, IMAGE_OFFSET_SECTION, R_ARM_ABS32,
        R_ARM_GOT_PREL, R_ARM_GOTOFF32, R_ARM_THM_MOVT_ABS, R_ARM_THM_MOVW_ABS_NC,
        demangle_rust_symbol, is_forbidden_symbol,
    };

    fn audit_elf_bytes(bytes: &[u8], audit_builtins: bool) -> Result<(), String> {
        super::audit_elf_bytes(
            bytes,
            AuditOptions {
                audit_builtins,
                strict_writable_and_got: audit_builtins,
            },
        )
    }

    #[derive(Clone, Copy)]
    struct TestSection<'a> {
        name: &'a str,
        sh_type: u32,
        sh_flags: u32,
        sh_addr: u32,
        sh_info: u32,
        sh_entsize: u32,
        link_symtab: bool,
        data: &'a [u8],
    }

    impl<'a> TestSection<'a> {
        const fn progbits(name: &'a str, sh_flags: u32, data: &'a [u8]) -> Self {
            Self::alloc(name, sh_flags, 0, data)
        }

        const fn alloc(name: &'a str, sh_flags: u32, sh_addr: u32, data: &'a [u8]) -> Self {
            Self {
                name,
                sh_type: 1,
                sh_flags,
                sh_addr,
                sh_info: 0,
                sh_entsize: 0,
                link_symtab: false,
                data,
            }
        }
    }

    fn build_symtab_and_strtab(symbols: &[(&str, u32, u16, u8)]) -> (Vec<u8>, Vec<u8>) {
        const SYM_LEN: usize = 16;

        let mut strtab = vec![0u8];
        let mut symtab = vec![0u8; SYM_LEN];
        for (name, st_value, shndx, st_info) in symbols {
            let name_off = u32::try_from(strtab.len()).expect("strtab offset");
            strtab.extend_from_slice(name.as_bytes());
            strtab.push(0);
            symtab.extend_from_slice(&name_off.to_le_bytes());
            symtab.extend_from_slice(&st_value.to_le_bytes());
            symtab.extend_from_slice(&0u32.to_le_bytes());
            symtab.push(*st_info);
            symtab.push(0);
            symtab.extend_from_slice(&shndx.to_le_bytes());
        }
        (symtab, strtab)
    }

    fn encode_rel(entries: &[(u32, u32, u8)]) -> Vec<u8> {
        let mut out = Vec::with_capacity(entries.len() * 8);
        for &(r_offset, r_sym, r_type) in entries {
            let r_info = (r_sym << 8) | u32::from(r_type);
            out.extend_from_slice(&r_offset.to_le_bytes());
            out.extend_from_slice(&r_info.to_le_bytes());
        }
        out
    }

    fn append_symtab_sections(
        image: &mut Vec<u8>,
        shdrs: &mut Vec<[u8; 40]>,
        symbols: &[(&str, u32, u16, u8)],
        symtab_idx: u32,
        symtab_name: u32,
        strtab_name: u32,
    ) {
        if symbols.is_empty() {
            return;
        }
        let (symtab, strtab) = build_symtab_and_strtab(symbols);
        let sym_off = u32::try_from(image.len()).expect("symtab offset");
        image.extend_from_slice(&symtab);
        let sym_size = u32::try_from(symtab.len()).expect("symtab size");
        shdrs.push(encode_shdr(
            symtab_name,
            2,
            0,
            0,
            sym_off,
            sym_size,
            symtab_idx + 1,
            0,
            16,
        ));

        let str_off = u32::try_from(image.len()).expect("strtab offset");
        image.extend_from_slice(&strtab);
        let str_size = u32::try_from(strtab.len()).expect("strtab size");
        shdrs.push(encode_shdr(
            strtab_name,
            3,
            0,
            0,
            str_off,
            str_size,
            0,
            0,
            0,
        ));
    }

    fn build_arm_elf(
        e_type: u16,
        e_machine: u16,
        sections: &[TestSection<'_>],
        symbols: &[(&str, u32, u16, u8)],
    ) -> Vec<u8> {
        const ET_HEADER_LEN: usize = 52;
        const SHDR_LEN: usize = 40;

        let mut shstrtab = vec![0u8];
        let mut sh_names = Vec::with_capacity(sections.len() + 3);
        for section in sections {
            sh_names.push(u32::try_from(shstrtab.len()).expect("shstrtab offset"));
            shstrtab.extend_from_slice(section.name.as_bytes());
            shstrtab.push(0);
        }

        let include_symtab = !symbols.is_empty();
        let symtab_idx = u32::try_from(1 + sections.len()).expect("symtab idx");
        let symtab_name = u32::try_from(shstrtab.len()).expect("symtab name");
        if include_symtab {
            shstrtab.extend_from_slice(b".symtab\0");
        }
        let strtab_name = u32::try_from(shstrtab.len()).expect("strtab name");
        if include_symtab {
            shstrtab.extend_from_slice(b".strtab\0");
        }
        let shstrtab_name = u32::try_from(shstrtab.len()).expect("shstrtab name");
        shstrtab.extend_from_slice(b".shstrtab\0");

        // Section layout: 0=NULL, 1..=sections, optional symtab+strtab, final .shstrtab
        let shstrndx = 1 + sections.len() + usize::from(include_symtab) * 2;
        let total_sections = shstrndx + 1;

        let mut image = vec![0u8; ET_HEADER_LEN];
        let mut shdrs = vec![[0u8; SHDR_LEN]];

        for (index, section) in sections.iter().enumerate() {
            let offset = if section.sh_type == 8 {
                0
            } else {
                let off = image.len();
                image.extend_from_slice(section.data);
                off
            };
            let size = u32::try_from(section.data.len()).expect("section len");
            let sh_link = if section.link_symtab && include_symtab {
                symtab_idx
            } else {
                0
            };
            shdrs.push(encode_shdr(
                sh_names[index],
                section.sh_type,
                section.sh_flags,
                section.sh_addr,
                u32::try_from(offset).expect("offset"),
                size,
                sh_link,
                section.sh_info,
                section.sh_entsize,
            ));
        }

        append_symtab_sections(
            &mut image,
            &mut shdrs,
            symbols,
            symtab_idx,
            symtab_name,
            strtab_name,
        );
        let shstr_off = u32::try_from(image.len()).expect("shstr offset");
        image.extend_from_slice(&shstrtab);
        shdrs.push(encode_shdr(
            shstrtab_name,
            3,
            0,
            0,
            shstr_off,
            u32::try_from(shstrtab.len()).expect("shstr len"),
            0,
            0,
            0,
        ));

        let shoff = u32::try_from(image.len()).expect("shoff");
        for shdr in shdrs {
            image.extend_from_slice(&shdr);
        }

        image[0..4].copy_from_slice(b"\x7fELF");
        image[4] = 1; // ELFCLASS32
        image[5] = 1; // ELFDATA2LSB
        image[6] = 1; // EV_CURRENT
        image[16..18].copy_from_slice(&e_type.to_le_bytes());
        image[18..20].copy_from_slice(&e_machine.to_le_bytes());
        image[20..24].copy_from_slice(&1u32.to_le_bytes());
        image[32..36].copy_from_slice(&shoff.to_le_bytes());
        image[40..42].copy_from_slice(&52u16.to_le_bytes());
        image[46..48].copy_from_slice(&40u16.to_le_bytes());
        image[48..50].copy_from_slice(
            &u16::try_from(total_sections)
                .expect("section count")
                .to_le_bytes(),
        );
        image[50..52].copy_from_slice(&u16::try_from(shstrndx).expect("shstrndx").to_le_bytes());
        image
    }

    #[expect(clippy::too_many_arguments, reason = "raw ELF32 Shdr test encoder")]
    fn encode_shdr(
        name: u32,
        sh_type: u32,
        sh_flags: u32,
        sh_addr: u32,
        sh_offset: u32,
        sh_size: u32,
        sh_link: u32,
        sh_info: u32,
        sh_entsize: u32,
    ) -> [u8; 40] {
        let mut buf = [0u8; 40];
        buf[0..4].copy_from_slice(&name.to_le_bytes());
        buf[4..8].copy_from_slice(&sh_type.to_le_bytes());
        buf[8..12].copy_from_slice(&sh_flags.to_le_bytes());
        buf[12..16].copy_from_slice(&sh_addr.to_le_bytes());
        buf[16..20].copy_from_slice(&sh_offset.to_le_bytes());
        buf[20..24].copy_from_slice(&sh_size.to_le_bytes());
        buf[24..28].copy_from_slice(&sh_link.to_le_bytes());
        buf[28..32].copy_from_slice(&sh_info.to_le_bytes());
        buf[36..40].copy_from_slice(&sh_entsize.to_le_bytes());
        buf
    }

    fn valid_sections() -> [TestSection<'static>; 3] {
        [
            TestSection::alloc(".program_ptr", 0x2, 0x0, &[1, 2, 3, 4]),
            TestSection::alloc(".init_fun", 0x6, 0x4, &[5, 6, 7, 8]),
            TestSection::alloc(".text", 0x6, 0x8, &[9, 10, 11, 12]),
        ]
    }

    #[test]
    fn demangles_v0_backrefs_generics_and_legacy_escapes() {
        assert_eq!(
            demangle_rust_symbol(
                "_RNvXs_NtNtCs2Y5aVkZPKTG_4core3str5errorNtB4_9Utf8ErrorNtNtB8_3fmt7Display3fmt"
            )
            .as_deref(),
            Some("<core::str::error::Utf8Error as core::fmt::Display>::fmt")
        );
        assert_eq!(
            demangle_rust_symbol("_RNvNtC4core3fmt5write").as_deref(),
            Some("core::fmt::write")
        );
        assert_eq!(
            demangle_rust_symbol("_RNvINtNtCs1234_10vescpkg_rs4math3FoojE3pow").as_deref(),
            Some("vescpkg_rs::math::Foo<usize>::pow")
        );
        assert_eq!(
            demangle_rust_symbol(
                "_RNvMs6_NtNtCsjbIMIXEk0Ax_10vescpkg_rs5types6configINtB5_17CustomConfigImageKj11a_E22read_scaled_be16_pow10"
            )
            .as_deref(),
            Some("<vescpkg_rs::types::config::CustomConfigImage<0x11a>>::read_scaled_be16_pow10")
        );
        assert_eq!(
            demangle_rust_symbol(
                "_ZN42_$LT$Foo$u20$as$u20$core..fmt..Display$GT$3fmt17h0123456789abcdefE"
            )
            .as_deref(),
            Some("<Foo as core::fmt::Display>::fmt")
        );
        assert_eq!(
            demangle_rust_symbol(
                "_ZN31_$LT$Foo$u20$as$u20$MyTrait$GT$16$u7b$vtable$u7d$17h0123456789abcdefE"
            )
            .as_deref(),
            Some("<Foo as MyTrait>::{vtable}")
        );
    }

    #[test]
    fn accepts_clean_arm_elf_with_panic_fmt_and_safe_helpers() {
        let elf = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt", 8, 3, 2),
                ("_RNvNtC4core9panicking9panic_fmt", 12, 3, 2),
                (
                    "_RNvNtC4core9panicking9panic_fmtCsbQ0wusAtIYn_26vesc_example_float_out_boy",
                    14,
                    3,
                    2,
                ),
                (
                    "_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt.llvm.123456",
                    16,
                    3,
                    2,
                ),
                ("_ZN4core9panicking9panic_fmt17h0123456789abcdefE", 20, 3, 2),
                (
                    "_RNvNtCsbQ0wusAtIYn_26vesc_example_float_out_boy4leds8pow_unit",
                    24,
                    3,
                    2,
                ),
                (
                    "_RNvMs6_NtNtCsjbIMIXEk0Ax_10vescpkg_rs5types6configINtB5_17CustomConfigImageKj11a_E22read_scaled_be16_pow10",
                    28,
                    3,
                    2,
                ),
                ("_RNvNtCsjbIMIXEk0Ax_10vescpkg_rs4math9remainder", 32, 3, 2),
            ],
        );
        audit_elf_bytes(&elf, true).expect("clean ARM ELF should pass audit");
    }

    #[test]
    fn validates_loader_entrypoints_sections_and_relocation_rules() {
        let mut ok_sections = valid_sections().to_vec();
        let debug_rel = encode_rel(&[(0, 1, R_ARM_ABS32)]);
        ok_sections.push(TestSection::progbits(".debug_frame", 0x0, &[0; 4]));
        ok_sections.push(TestSection {
            name: ".rel.debug_frame",
            sh_type: 9,
            sh_flags: 0,
            sh_addr: 0,
            sh_info: 4,
            sh_entsize: 8,
            link_symtab: true,
            data: &debug_rel,
        });
        let valid = build_arm_elf(
            2,
            40,
            &ok_sections,
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        audit_elf_bytes(&valid, true).expect("valid loader + debug reloc");

        // `init` at 0x8 instead of 0x4 fails entrypoint check.
        let bad_init = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[("prog_ptr", 0, 1, 1), ("init", 9, 2, 2)],
        );
        assert!(audit_elf_bytes(&bad_init, true).is_err());

        // `prog_ptr` placed in `SHN_ABS` (0xfff1) instead of `.program_ptr` must fail.
        let abs_loader = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[("prog_ptr", 0, 0xfff1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&abs_loader, false).is_err());

        // `.program_ptr` at non-zero `sh_addr` or `.init_fun` at wrong `sh_addr` must fail.
        let bad_addr = build_arm_elf(
            2,
            40,
            &[
                TestSection::alloc(".program_ptr", 0x2, 0x10, &[1, 2, 3, 4]),
                valid_sections()[1],
                valid_sections()[2],
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&bad_addr, false).is_err());

        // Thumb-2 `R_ARM_THM_MOVW_ABS_NC` and `R_ARM_THM_MOVT_ABS` in `.text` must be rejected.
        for r_type in [R_ARM_THM_MOVW_ABS_NC, R_ARM_THM_MOVT_ABS] {
            let mut thm_sections = valid_sections().to_vec();
            let text_rel = encode_rel(&[(0x8, 1, r_type)]);
            thm_sections.push(TestSection {
                name: ".rel.text",
                sh_type: 9,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 3,
                sh_entsize: 8,
                link_symtab: true,
                data: &text_rel,
            });
            let bad_thm = build_arm_elf(
                2,
                40,
                &thm_sections,
                &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
            );
            let err = audit_elf_bytes(&bad_thm, false).expect_err("thumb abs reloc");
            assert!(err.contains("unsupported absolute relocation"));
        }

        // Absolute relocation targeting `.rodata` (SHF_ALLOC) fails even with a spoofed reloc section name.
        let mut abs_sections = valid_sections().to_vec();
        let rodata_rel = encode_rel(&[(0x20, 1, R_ARM_ABS32)]);
        abs_sections.push(TestSection::alloc(".rodata", 0x2, 0x20, &[0; 4]));
        abs_sections.push(TestSection {
            name: ".rel.debug_spoof",
            sh_type: 9,
            sh_flags: 0,
            sh_addr: 0,
            sh_info: 4,
            sh_entsize: 8,
            link_symtab: true,
            data: &rodata_rel,
        });
        let bad_abs = build_arm_elf(
            2,
            40,
            &abs_sections,
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        let err = audit_elf_bytes(&bad_abs, false).expect_err("alloc abs32");
        assert!(err.contains("unsupported absolute relocation"));
    }

    #[test]
    fn rejects_thumb_got_and_preserves_non_alloc_writable_metadata() {
        // Non-allocated writable sections remain valid in ordinary package builds (`strict_writable_and_got = false`),
        // while strict mode rejects any non-zero writable section.
        let mut metadata_write = valid_sections().to_vec();
        metadata_write.push(TestSection::progbits(".note.write", 0x1, &[1, 2, 3, 4]));
        let metadata_elf = build_arm_elf(
            2,
            40,
            &metadata_write,
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        super::audit_elf_bytes(
            &metadata_elf,
            AuditOptions {
                audit_builtins: false,
                strict_writable_and_got: false,
            },
        )
        .expect("non-allocated writable metadata stays valid in ordinary mode");
        assert!(
            super::audit_elf_bytes(
                &metadata_elf,
                AuditOptions {
                    audit_builtins: false,
                    strict_writable_and_got: true,
                },
            )
            .is_err()
        );

        // Unsupported Thumb GOT relocation (`R_ARM_THM_GOT_BREL12` = 131) must fail even with a valid marked alias.
        let callback_addr = 0x9u32;
        let marker_name = format!("{IMAGE_OFFSET_MARKER_PREFIX}callback");
        let thm_got_rel = encode_rel(&[(0x8, 3, super::R_ARM_THM_GOT_BREL12)]);
        let thm_got_elf = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &thm_got_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
                (&marker_name, callback_addr, 3, 0),
            ],
        );
        let err = super::audit_elf_bytes(
            &thm_got_elf,
            AuditOptions {
                audit_builtins: false,
                strict_writable_and_got: false,
            },
        )
        .expect_err("thumb GOT reloc");
        assert!(err.contains("unsupported GOT relocation"));
    }

    fn marked_got_bytes(callback_addr: u32) -> Vec<u8> {
        let mut got_bytes = Vec::new();
        got_bytes.extend_from_slice(&callback_addr.to_le_bytes());
        got_bytes.extend_from_slice(&[0u8; 12]);
        got_bytes
    }

    #[test]
    fn validates_marked_got_via_section_and_alias_and_rejects_in_strict_mode() {
        let callback_addr = 0x9u32;
        let got_bytes = marked_got_bytes(callback_addr);
        let text_rel = encode_rel(&[(0x8, 3, R_ARM_GOT_PREL)]);
        let marker_rel = encode_rel(&[(0x0, 3, R_ARM_ABS32)]);

        // Sections: 1=.program_ptr, 2=.init_fun, 3=.text, 4=.got, 5=.vescpkg.image_offsets, 6=.rel.text, 7=.rel.vescpkg.image_offsets
        let sections = [
            valid_sections()[0],
            valid_sections()[1],
            valid_sections()[2],
            TestSection::alloc(".got", 0x3, 0x28, &got_bytes),
            TestSection::progbits(IMAGE_OFFSET_SECTION, 0x0, &[0; 4]),
            TestSection {
                name: ".rel.text",
                sh_type: 9,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 3,
                sh_entsize: 8,
                link_symtab: true,
                data: &text_rel,
            },
            TestSection {
                name: ".rel.vescpkg.image_offsets",
                sh_type: 9,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 5,
                sh_entsize: 8,
                link_symtab: true,
                data: &marker_rel,
            },
        ];

        let marked_via_section = build_arm_elf(
            2,
            40,
            &sections,
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
            ],
        );
        // Passes only when `strict_writable_and_got = false`; disabling builtin scans does NOT relax strict `.got`.
        audit_elf_bytes(&marked_via_section, false)
            .expect("marked GOT passes normal package audit");
        assert!(audit_elf_bytes(&marked_via_section, true).is_err());
        assert!(
            super::audit_elf_bytes(
                &marked_via_section,
                AuditOptions {
                    audit_builtins: false,
                    strict_writable_and_got: true,
                },
            )
            .is_err()
        );

        // `.vescpkg.image_offsets` with `SHF_ALLOC` must fail.
        let mut alloc_marker = sections;
        alloc_marker[4] = TestSection::alloc(IMAGE_OFFSET_SECTION, 0x2, 0x40, &[0; 4]);
        let bad_marker_sec = build_arm_elf(
            2,
            40,
            &alloc_marker,
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
            ],
        );
        assert!(audit_elf_bytes(&bad_marker_sec, false).is_err());

        // Also allowed via `__vescpkg_image_offset_callback` symbol alias without marker reloc.
        let marker_name = format!("{IMAGE_OFFSET_MARKER_PREFIX}callback");
        let marked_via_alias = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc(".got", 0x3, 0x28, &got_bytes),
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &text_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
                (&marker_name, callback_addr, 3, 0),
            ],
        );
        audit_elf_bytes(&marked_via_alias, false).expect("marked alias GOT passes");
    }

    #[test]
    fn rejects_unmarked_duplicate_name_and_unsupported_got_relocations() {
        let callback_addr = 0x9u32;
        let got_bytes = marked_got_bytes(callback_addr);
        let text_rel = encode_rel(&[(0x8, 3, R_ARM_GOT_PREL)]);
        let marker_name = format!("{IMAGE_OFFSET_MARKER_PREFIX}callback");

        // Unmarked callback fails.
        let unmarked = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc(".got", 0x3, 0x28, &got_bytes),
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &text_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
            ],
        );
        let err = audit_elf_bytes(&unmarked, false).expect_err("unmarked got");
        assert!(err.contains("unmarked image-offset symbol"));

        // Marking local symbol #3 (`callback` @ 0x9) must NOT authorize same-named symbol #4 (`callback` @ 0xb).
        let text_rel_unmarked_dup = encode_rel(&[(0x8, 4, R_ARM_GOT_PREL)]);
        let dup_name = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc(".got", 0x3, 0x28, &marked_got_bytes(0xb)),
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &text_rel_unmarked_dup,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
                ("callback", 0xb, 3, 2),
                (&marker_name, callback_addr, 3, 0),
            ],
        );
        assert!(audit_elf_bytes(&dup_name, false).is_err());

        // Non-GOT_PREL relocation (`R_ARM_GOTOFF32`) fails.
        let bad_got_rel = encode_rel(&[(0x8, 3, R_ARM_GOTOFF32)]);
        let unsupported_got = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &bad_got_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
                (&marker_name, callback_addr, 3, 0),
            ],
        );
        let err = audit_elf_bytes(&unsupported_got, false).expect_err("unsupported GOT reloc");
        assert!(err.contains("unsupported GOT relocation"));
    }

    #[test]
    fn rejects_forged_and_duplicate_got_sections() {
        let callback_addr = 0x9u32;
        let got_bytes = marked_got_bytes(callback_addr);
        let text_rel = encode_rel(&[(0x8, 3, R_ARM_GOT_PREL)]);
        let marker_rel = encode_rel(&[(0x0, 3, R_ARM_ABS32)]);
        let base_sections = [
            valid_sections()[0],
            valid_sections()[1],
            valid_sections()[2],
            TestSection::alloc(".got", 0x3, 0x28, &got_bytes),
            TestSection::progbits(IMAGE_OFFSET_SECTION, 0x0, &[0; 4]),
            TestSection {
                name: ".rel.text",
                sh_type: 9,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 3,
                sh_entsize: 8,
                link_symtab: true,
                data: &text_rel,
            },
            TestSection {
                name: ".rel.vescpkg.image_offsets",
                sh_type: 9,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 5,
                sh_entsize: 8,
                link_symtab: true,
                data: &marker_rel,
            },
        ];

        // Extra unvalidated entry in `.got` fails.
        let mut forged_got = got_bytes.clone();
        forged_got[4..8].copy_from_slice(&0xdead_beefu32.to_le_bytes());
        let forged = build_arm_elf(
            2,
            40,
            &[
                base_sections[0],
                base_sections[1],
                base_sections[2],
                TestSection::alloc(".got", 0x3, 0x28, &forged_got),
                base_sections[4],
                base_sections[5],
                base_sections[6],
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
            ],
        );
        assert!(audit_elf_bytes(&forged, false).is_err());

        // Duplicate `.got` section fails.
        let dup_got = build_arm_elf(
            2,
            40,
            &[
                base_sections[0],
                base_sections[1],
                base_sections[2],
                base_sections[3],
                TestSection::alloc(".got", 0x3, 0x40, &got_bytes),
                base_sections[4],
                base_sections[5],
                base_sections[6],
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
            ],
        );
        assert!(audit_elf_bytes(&dup_got, false).is_err());
    }

    #[test]
    fn rejects_incomplete_got_for_distinct_targets() {
        // Two distinct GOT targets must NOT pass if `.got` repeats the first target address twice.
        let mut dup_entry_got = Vec::new();
        dup_entry_got.extend_from_slice(&0x9u32.to_le_bytes());
        dup_entry_got.extend_from_slice(&0x9u32.to_le_bytes());
        dup_entry_got.extend_from_slice(&[0u8; 12]);
        let two_text_rel = encode_rel(&[(0x8, 3, R_ARM_GOT_PREL), (0x8, 4, R_ARM_GOT_PREL)]);
        let two_marker_rel = encode_rel(&[(0x0, 3, R_ARM_ABS32), (0x4, 4, R_ARM_ABS32)]);
        let incomplete_got = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                TestSection::alloc(".text", 0x6, 0x8, &[0; 12]),
                TestSection::alloc(".got", 0x3, 0x28, &dup_entry_got),
                TestSection::progbits(IMAGE_OFFSET_SECTION, 0x0, &[0; 8]),
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &two_text_rel,
                },
                TestSection {
                    name: ".rel.vescpkg.image_offsets",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 5,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &two_marker_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("cb1", 0x9, 3, 2),
                ("cb2", 0xd, 3, 2),
            ],
        );
        assert!(audit_elf_bytes(&incomplete_got, false).is_err());
    }

    #[test]
    fn rejects_malformed_headers_local_only_symtabs_and_hidden_forbidden_symbols() {
        // ELF with only `.L*` local labels must fail the builtin validator even if loader checks pass.
        let local_only = build_arm_elf(2, 40, &valid_sections(), &[(".LBB0_1", 8, 3, 2)]);
        let local_sections = super::parse_elf32(&local_only).expect("valid ELF32 structure");
        let err = super::validate_builtin_symbols(&local_sections)
            .expect_err("local-only symbol table must fail stripped-ELF check");
        assert!(err.contains("no defined symbols"));

        // Forbidden symbol tagged `STT_SECTION` (3) must still fail.
        let section_hidden = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("__aeabi_dadd", 0, 3, 3),
            ],
        );
        assert!(audit_elf_bytes(&section_hidden, true).is_err());

        // Forbidden symbol disguised with `.L` prefix must fail.
        let dotl_hidden = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                (".L__aeabi_dadd", 0, 3, 2),
            ],
        );
        assert!(audit_elf_bytes(&dotl_hidden, true).is_err());

        // Malformed program header table past EOF must fail.
        let mut bad_phdr = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        bad_phdr[28..32].copy_from_slice(&52u32.to_le_bytes()); // e_phoff = 52
        bad_phdr[42..44].copy_from_slice(&32u16.to_le_bytes()); // e_phentsize = 32
        bad_phdr[44..46].copy_from_slice(&999u16.to_le_bytes()); // e_phnum = 999
        assert!(audit_elf_bytes(&bad_phdr, false).is_err());

        // Non-null section header 0 fails (prevents hiding symbols at shndx 0).
        let mut bad_sh0 = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        let shoff =
            u32::from_le_bytes([bad_sh0[32], bad_sh0[33], bad_sh0[34], bad_sh0[35]]) as usize;
        bad_sh0[shoff + 4..shoff + 8].copy_from_slice(&1u32.to_le_bytes());
        assert!(audit_elf_bytes(&bad_sh0, true).is_err());
    }

    #[test]
    fn rejects_non_executable_wrong_machine_and_stripped_elfs() {
        let shared = build_arm_elf(
            3,
            40,
            &valid_sections(),
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&shared, true).is_err());

        let x86 = build_arm_elf(
            2,
            62,
            &valid_sections(),
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&x86, true).is_err());

        let stripped = build_arm_elf(2, 40, &valid_sections(), &[]);
        assert!(audit_elf_bytes(&stripped, true).is_err());

        assert!(audit_elf_bytes(b"!<arch>\nfoo/", true).is_err());
    }

    #[test]
    fn rejects_writable_nobits_unwind_and_newline_spoofed_sections() {
        let nobits_loader = build_arm_elf(
            2,
            40,
            &[
                TestSection {
                    name: ".program_ptr",
                    sh_type: 8,
                    sh_flags: 0x2,
                    sh_addr: 0,
                    sh_info: 0,
                    sh_entsize: 0,
                    link_symtab: false,
                    data: &[1, 2, 3, 4],
                },
                valid_sections()[1],
                valid_sections()[2],
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&nobits_loader, true).is_err());

        let writable_sdata = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc(".sdata", 0x3, 0x20, &[0, 0, 0, 0]),
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&writable_sdata, true).is_err());

        let exidx_named_text = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                TestSection {
                    name: ".text",
                    sh_type: 0x7000_0001,
                    sh_flags: 0x2,
                    sh_addr: 0x8,
                    sh_info: 0,
                    sh_entsize: 0,
                    link_symtab: false,
                    data: &[1, 2, 3, 4],
                },
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&exidx_named_text, true).is_err());

        let eh_frame_hdr = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc(".eh_frame_hdr", 0x2, 0x20, &[1, 2, 3, 4]),
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&eh_frame_hdr, true).is_err());

        let newline_writable = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc("x (0)\n    Size: 0\n  }\n]\n", 0x3, 0x20, &[0u8; 64]),
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&newline_writable, true).is_err());
    }

    #[test]
    fn symbol_filter_catches_all_forbidden_categories_and_llvm_suffixes() {
        for forbidden in [
            "__aeabi_dadd",
            "__aeabi_f2d",
            "__aeabi_i2d",
            "__aeabi_ui2d",
            "__aeabi_l2d",
            "__aeabi_ul2d",
            "__aeabi_cdcmpeq",
            "__aeabi_cdcmple",
            "__aeabi_cdrcmple",
            "__aeabi_cdcmpeq_check_nan",
            "___adddf3",
            "__negdf2vfp",
            "__powidf2",
            "__udivmoddi4",
            "__divmoddi4",
            "__divdi3",
            "__umoddi3",
            "__aeabi_ldivmod.llvm.1234",
            "__divdf3.llvm.1234",
            "__aeabi_f2d.part.0",
            "__divdi3.isra.0",
            "memmove.cold",
            "sqrtf.part.0",
            "memmove",
            "__aeabi_memmove4",
            "u64_div_rem",
            "sqrtf",
            "powf",
            "fmodf",
            "RSQRT_TAB",
            "rust_begin_unwind",
            "__aeabi_unwind_cpp_pr0",
            "_Unwind_Resume",
            "_RNvNtCs1234_4core9panicking18panic_bounds_check",
            "_RNvNtC4core9panicking18panic_bounds_check",
            "_RNvNtC4core9panicking9panic_fmt_extra",
            "_RNvNtC4core9panicking9panic_fmt.__aeabi_dadd",
            "_RNvNtC4core9panicking9panic_fmt$__aeabi_dadd",
            "_RNvNtC4core9panicking9panic_fmt.llvm.__aeabi_dadd",
            "_RNvCs1234_3foo3bar$__aeabi_dadd",
            "_RNvNtC4core3fmt5write.custom",
            ".L_RNvNtC4core3fmt5write.custom",
            ".L_RNvNtC4core9panicking9panic_fmt",
            "_ZN4core3fmt5write17h0123456789abcdefE.custom.extra",
            "_ZN4core3fmt5write17h0123456789abcdefE$custom",
            "_ZN4libm4math4sqrt17h0123456789abcdefE.custom.0",
            "_ZN10vescpkg_rs4math3pow17h0123456789abcdefE.foo.bar",
            "_RNvNtCs1234_5alloc9panicking5panic",
            "_ZN4core9panicking18panic_bounds_check17h0123456789abcdefE.cold",
            "_ZN4core3fmt5write17h0123456789abcdefE.part.0",
            "_RNvNtCs1234_4core3fmt5write",
            "_RNvNtC4core3fmt5write",
            "_RNvXs_NtNtCs2Y5aVkZPKTG_4core3str5errorNtB4_9Utf8ErrorNtNtB8_3fmt7Display3fmt",
            "_ZN42_$LT$Foo$u20$as$u20$core..fmt..Display$GT$3fmt17h0123456789abcdefE",
            "_ZN31_$LT$Foo$u20$as$u20$MyTrait$GT$16$u7b$vtable$u7d$17h0123456789abcdefE",
            "_RNvNtCs1234_10vescpkg_rs4math3sin.llvm.999",
            "_RNvINtNtCs1234_10vescpkg_rs4math3FoojE3pow",
            "_ZN10vescpkg_rs4math3pow17h0123456789abcdefE",
            "_RNvNtNtCs1234_4libm4math4sinf4sinf",
            "_RNvNtNtCs1234_4libm4math7generic4sqrtINtNtC4core3num3FooE",
            "_RNvNCNtNtNtCs1234_4libm4math4powf4powfs0_0",
            "_RNvNtCs1234_4libm4math9rem_pio2f",
            "_RNvNtCs1234_4libm4math14rem_pio2_large",
            "_RNvNtCs1234_17compiler_builtins3mem7memmove",
        ] {
            assert!(
                is_forbidden_symbol(forbidden),
                "expected `{forbidden}` to be forbidden"
            );
        }

        assert!(super::is_forbidden_demangled(
            "foo<libm::math::safe, libm::math::sqrt>"
        ));

        for allowed in [
            "core::panicking::panic_fmt",
            "_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt",
            "_RNvNtC4core9panicking9panic_fmt",
            "_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt.llvm.123456",
            "_ZN4core9panicking9panic_fmt17h0123456789abcdefE",
            "_RNvNtCsbQ0wusAtIYn_26vesc_example_float_out_boy4leds8pow_unit",
            "_RNvMs6_NtNtCsjbIMIXEk0Ax_10vescpkg_rs5types6configINtB5_17CustomConfigImageKj11a_E22read_scaled_be16_pow10",
            "_RNvNtCsjbIMIXEk0Ax_10vescpkg_rs4math9remainder",
            "mylibm::math::sqrt",
            "_RNvNtCs1234_6mylibm4math4sqrt",
            "__aeabi_memcpy4",
            "__aeabi_memclr8",
        ] {
            assert!(
                !is_forbidden_symbol(allowed),
                "expected `{allowed}` to be allowed"
            );
        }
    }

    #[test]
    fn rejects_overlapping_loader_sections() {
        // Overlapping 8-byte `.program_ptr` covering `.init_fun` at 0x4 must fail.
        let overlap_prog = build_arm_elf(
            2,
            40,
            &[
                super::tests::TestSection::alloc(".program_ptr", 0x2, 0x0, &[1; 8]),
                valid_sections()[1],
                valid_sections()[2],
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&overlap_prog, false).is_err());
    }

    #[test]
    fn rejects_base_abs_relocation() {
        // `R_ARM_BASE_ABS` (31) in `.text` must be rejected.
        let base_abs_rel = encode_rel(&[(0x8, 1, super::R_ARM_BASE_ABS)]);
        let bad_base_abs = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &base_abs_rel,
                },
            ],
            &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
        );
        assert!(audit_elf_bytes(&bad_base_abs, false).is_err());
    }

    #[test]
    fn rejects_got_prel_with_missing_got() {
        // `R_ARM_GOT_PREL` with missing `.got` section must be rejected.
        let callback_addr = 0x9u32;
        let text_rel = encode_rel(&[(0x8, 3, R_ARM_GOT_PREL)]);
        let marker_name = format!("{IMAGE_OFFSET_MARKER_PREFIX}callback");
        let missing_got = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &text_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
                (&marker_name, callback_addr, 3, 0),
            ],
        );
        assert!(audit_elf_bytes(&missing_got, false).is_err());
    }

    #[test]
    fn rejects_out_of_bounds_image_offset_marker() {
        // Out-of-bounds marker relocation at offset 0x4 inside 4-byte `.vescpkg.image_offsets` fails.
        let callback_addr = 0x9u32;
        let text_rel = encode_rel(&[(0x8, 3, R_ARM_GOT_PREL)]);
        let oob_marker_rel = encode_rel(&[(0x4, 3, R_ARM_ABS32)]);
        let got_bytes = marked_got_bytes(callback_addr);
        let oob_marker = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection::alloc(".got", 0x3, 0x28, &got_bytes),
                TestSection::progbits(IMAGE_OFFSET_SECTION, 0x0, &[0; 4]),
                TestSection {
                    name: ".rel.text",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 3,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &text_rel,
                },
                TestSection {
                    name: ".rel.vescpkg.image_offsets",
                    sh_type: 9,
                    sh_flags: 0,
                    sh_addr: 0,
                    sh_info: 5,
                    sh_entsize: 8,
                    link_symtab: true,
                    data: &oob_marker_rel,
                },
            ],
            &[
                ("prog_ptr", 0, 1, 1),
                ("init", 5, 2, 2),
                ("callback", callback_addr, 3, 2),
            ],
        );
        assert!(audit_elf_bytes(&oob_marker, false).is_err());
    }

    #[test]
    fn demangle_backreference_dag_respects_step_budget() {
        // Exponential v0 backreference DAGs must terminate safely under the step budget.
        let encode_b62_off = |offset: usize| -> String {
            let mut val = offset - 1;
            let mut chars = Vec::new();
            loop {
                let d = u8::try_from(val % 62).expect("digit < 62");
                let ch = match d {
                    0..=9 => b'0' + d,
                    10..=35 => b'a' + (d - 10),
                    _ => b'A' + (d - 36),
                };
                chars.push(char::from(ch));
                val /= 62;
                if val == 0 {
                    break;
                }
            }
            chars.into_iter().rev().collect()
        };
        let mut dag = String::from("_RIC4coreu");
        let mut prev_pos = 7usize;
        for _ in 0..16 {
            let b62 = encode_b62_off(prev_pos);
            let next_pos = dag.len() - 2;
            let _ = write!(dag, "TB{b62}_B{b62}_E");
            prev_pos = next_pos;
        }
        dag.push('E');
        assert!(demangle_rust_symbol(&dag).is_none());
    }

    #[test]
    fn prefer_symbol_alias_preserves_func_and_breaks_ties_deterministically() {
        assert!(
            super::prefer_symbol_alias("__aeabi_dadd", true, "short", false),
            "STT_FUNC must beat shorter STT_NOTYPE alias"
        );
        assert!(
            !super::prefer_symbol_alias("short", false, "__aeabi_dadd", true),
            "STT_NOTYPE must not displace STT_FUNC"
        );
        assert!(
            super::prefer_symbol_alias("__adddf3", true, "__subdf3", true),
            "equal-length aliases must tie-break lexicographically"
        );
        assert!(!super::prefer_symbol_alias(
            "__subdf3", true, "__adddf3", true
        ));
    }

    #[test]
    fn stack_audit_section_parsing_and_validation() {
        let mut records_data = Vec::new();
        // Record 0: PacketCallback targeting 0x1001 (in-place Thumb bit set)
        records_data.extend_from_slice(&1_u32.to_le_bytes());
        records_data.extend_from_slice(&0_u32.to_le_bytes());
        records_data.extend_from_slice(&0x1001_u32.to_le_bytes());
        // Record 1: ImuCallback targeting sym via R_ARM_ABS32 relocation (raw field = 0)
        records_data.extend_from_slice(&2_u32.to_le_bytes());
        records_data.extend_from_slice(&0_u32.to_le_bytes());
        records_data.extend_from_slice(&0_u32.to_le_bytes());
        // Record 2: ThreadSpawn with 3072-byte working area
        records_data.extend_from_slice(&3_u32.to_le_bytes());
        records_data.extend_from_slice(&3_072_u32.to_le_bytes());
        records_data.extend_from_slice(&0x1081_u32.to_le_bytes());

        let mut audit_rel = Vec::new();
        // Reloc at offset 12 + 8 = 20 pointing to symbol index 3 (imu_cb) with R_ARM_ABS32 (2).
        audit_rel.extend_from_slice(&20_u32.to_le_bytes());
        audit_rel.extend_from_slice(&((3_u32 << 8) | u32::from(R_ARM_ABS32)).to_le_bytes());

        let base = valid_sections();
        let sections = [
            base[0],
            base[1],
            base[2],
            TestSection::progbits(super::STACK_AUDIT_SECTION, 0x0, &records_data),
            TestSection {
                name: ".rel.vescpkg.stack_audit",
                sh_type: 9,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 4,
                sh_entsize: 8,
                link_symtab: true,
                data: &audit_rel,
            },
        ];
        let symbols = [
            ("prog_ptr", 0, 1, 1),
            ("init", 5, 2, 2),
            ("imu_cb", 0x1041, 3, 2),
        ];
        let elf = build_arm_elf(2, 40, &sections, &symbols);
        audit_elf_bytes(&elf, false).expect("non-alloc .vescpkg.stack_audit must pass ELF audit");
        let parsed = super::inspect_elf_stack_audit(&elf).expect("parse stack audit records");
        assert_eq!(
            parsed,
            vec![
                super::ElfStackAuditRecord {
                    kind: super::ElfStackAuditKind::PacketCallback,
                    func_addr: 0x1000,
                },
                super::ElfStackAuditRecord {
                    kind: super::ElfStackAuditKind::ImuCallback,
                    func_addr: 0x1040,
                },
                super::ElfStackAuditRecord {
                    kind: super::ElfStackAuditKind::ThreadSpawn {
                        working_area_bytes: 3_072,
                    },
                    func_addr: 0x1080,
                },
            ]
        );

        let bad_alloc = [
            base[0],
            base[1],
            base[2],
            TestSection::alloc(super::STACK_AUDIT_SECTION, 0x2, 0x40, &records_data),
        ];
        let alloc_elf = build_arm_elf(2, 40, &bad_alloc, &symbols[..2]);
        assert!(audit_elf_bytes(&alloc_elf, false).is_err());
        assert!(super::inspect_elf_stack_audit(&alloc_elf).is_err());

        let bad_len = [
            base[0],
            base[1],
            base[2],
            TestSection::progbits(super::STACK_AUDIT_SECTION, 0x0, &[1, 2, 3, 4]),
        ];
        let len_elf = build_arm_elf(2, 40, &bad_len, &symbols[..2]);
        assert!(super::inspect_elf_stack_audit(&len_elf).is_err());

        let bad_nobits = [
            base[0],
            base[1],
            base[2],
            TestSection {
                name: super::STACK_AUDIT_SECTION,
                sh_type: super::SHT_NOBITS,
                sh_flags: 0,
                sh_addr: 0,
                sh_info: 0,
                sh_entsize: 0,
                link_symtab: false,
                data: &records_data,
            },
        ];
        let nobits_elf = build_arm_elf(2, 40, &bad_nobits, &symbols[..2]);
        assert!(super::inspect_elf_stack_audit(&nobits_elf).is_err());
    }
}
