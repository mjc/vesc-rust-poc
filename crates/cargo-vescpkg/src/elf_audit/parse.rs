//! Zero-copy ARM ELF32 boundary parser and typed section/symbol/relocation model.

use std::collections::HashMap;

pub(super) const ELF_MAGIC: [u8; 4] = *b"\x7fELF";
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
pub(super) const SHT_NOBITS: u32 = 8;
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

pub(super) const R_ARM_ABS32: u8 = 2;
const R_ARM_ABS16: u8 = 5;
const R_ARM_ABS12: u8 = 6;
const R_ARM_THM_ABS5: u8 = 7;
const R_ARM_ABS8: u8 = 8;
const R_ARM_RELATIVE: u8 = 23;
pub(super) const R_ARM_GOTOFF32: u8 = 24;
const R_ARM_GOTPC: u8 = 25;
const R_ARM_GOT_BREL: u8 = 26;
pub(super) const R_ARM_BASE_ABS: u8 = 31;
const R_ARM_TARGET1: u8 = 38;
const R_ARM_MOVW_ABS_NC: u8 = 43;
const R_ARM_MOVT_ABS: u8 = 44;
pub(super) const R_ARM_THM_MOVW_ABS_NC: u8 = 47;
pub(super) const R_ARM_THM_MOVT_ABS: u8 = 48;
const R_ARM_ABS32_NOI: u8 = 55;
const R_ARM_TLS_GOTDESC: u8 = 90;
const R_ARM_GOT_ABS: u8 = 95;
pub(super) const R_ARM_GOT_PREL: u8 = 96;
const R_ARM_GOT_BREL12: u8 = 97;
const R_ARM_GOTOFF12: u8 = 98;
const R_ARM_GOTRELAX: u8 = 99;
pub(super) const R_ARM_THM_GOT_BREL12: u8 = 131;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(super) struct SectionIndex(pub(super) usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(super) struct SymbolRef {
    pub(super) symtab: SectionIndex,
    pub(super) index: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct SectionFlags(u32);

impl SectionFlags {
    pub(super) const fn raw(self) -> u32 {
        self.0
    }

    pub(super) const fn is_alloc(self) -> bool {
        (self.0 & SHF_ALLOC) != 0
    }

    pub(super) const fn is_writable(self) -> bool {
        (self.0 & SHF_WRITE) != 0
    }

    pub(super) const fn is_executable(self) -> bool {
        (self.0 & SHF_EXECINSTR) != 0
    }

    pub(super) const fn is_alloc_exec(self) -> bool {
        self.is_alloc() && self.is_executable()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum RelocTableKind {
    Rel,
    Rela,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SectionKind {
    Null,
    ProgBits,
    SymTab,
    StrTab,
    Rel,
    Rela,
    NoBits,
    ArmExidx,
    Other(u32),
}

impl SectionKind {
    const fn from_raw(raw: u32) -> Self {
        match raw {
            SHT_NULL => Self::Null,
            SHT_PROGBITS => Self::ProgBits,
            SHT_SYMTAB => Self::SymTab,
            SHT_STRTAB => Self::StrTab,
            SHT_REL => Self::Rel,
            SHT_RELA => Self::Rela,
            SHT_NOBITS => Self::NoBits,
            SHT_ARM_EXIDX => Self::ArmExidx,
            other => Self::Other(other),
        }
    }

    pub(super) const fn raw(self) -> u32 {
        match self {
            Self::Null => SHT_NULL,
            Self::ProgBits => SHT_PROGBITS,
            Self::SymTab => SHT_SYMTAB,
            Self::StrTab => SHT_STRTAB,
            Self::Rel => SHT_REL,
            Self::Rela => SHT_RELA,
            Self::NoBits => SHT_NOBITS,
            Self::ArmExidx => SHT_ARM_EXIDX,
            Self::Other(raw) => raw,
        }
    }

    pub(super) const fn reloc_kind(self) -> Option<RelocTableKind> {
        match self {
            Self::Rel => Some(RelocTableKind::Rel),
            Self::Rela => Some(RelocTableKind::Rela),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SymbolSection {
    Undefined,
    Absolute,
    Reserved(u16),
    Section(SectionIndex),
}

impl SymbolSection {
    const fn from_raw(shndx: u16) -> Self {
        match shndx {
            SHN_UNDEF => Self::Undefined,
            SHN_ABS => Self::Absolute,
            other if other >= SHN_LORESERVE => Self::Reserved(other),
            index => Self::Section(SectionIndex(index as usize)),
        }
    }

    pub(super) const fn raw(self) -> u16 {
        match self {
            Self::Undefined => SHN_UNDEF,
            Self::Absolute => SHN_ABS,
            Self::Reserved(raw) => raw,
            #[allow(
                clippy::cast_possible_truncation,
                reason = "SectionIndex in SymbolSection always originates from a u16 shndx"
            )]
            Self::Section(SectionIndex(index)) => index as u16,
        }
    }

    pub(super) const fn is_undefined(self) -> bool {
        matches!(self, Self::Undefined)
    }

    pub(super) const fn section_index(self) -> Option<SectionIndex> {
        match self {
            Self::Section(index) => Some(index),
            Self::Undefined | Self::Absolute | Self::Reserved(_) => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SymbolKind {
    Object,
    Func,
    Section,
    File,
    Other(u8),
}

impl SymbolKind {
    const fn from_st_info(st_info: u8) -> Self {
        match st_info & 0x0f {
            STT_OBJECT => Self::Object,
            STT_FUNC => Self::Func,
            STT_SECTION => Self::Section,
            STT_FILE => Self::File,
            other => Self::Other(other),
        }
    }

    pub(super) const fn raw(self) -> u8 {
        match self {
            Self::Object => STT_OBJECT,
            Self::Func => STT_FUNC,
            Self::Section => STT_SECTION,
            Self::File => STT_FILE,
            Self::Other(raw) => raw,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ArmRelocation {
    Abs32,
    OtherAbsolute(u8),
    GotPrel,
    UnsupportedGot(u8),
    Other(u8),
}

impl ArmRelocation {
    const fn from_raw(raw: u8) -> Self {
        match raw {
            R_ARM_ABS32 => Self::Abs32,
            R_ARM_ABS16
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
            | R_ARM_ABS32_NOI => Self::OtherAbsolute(raw),
            R_ARM_GOT_PREL => Self::GotPrel,
            R_ARM_GOTOFF32 | R_ARM_GOTPC | R_ARM_GOT_BREL | R_ARM_TLS_GOTDESC | R_ARM_GOT_ABS
            | R_ARM_GOT_BREL12 | R_ARM_GOTOFF12 | R_ARM_GOTRELAX | R_ARM_THM_GOT_BREL12 => {
                Self::UnsupportedGot(raw)
            }
            other => Self::Other(other),
        }
    }

    pub(super) const fn raw(self) -> u8 {
        match self {
            Self::Abs32 => R_ARM_ABS32,
            Self::GotPrel => R_ARM_GOT_PREL,
            Self::OtherAbsolute(raw) | Self::UnsupportedGot(raw) | Self::Other(raw) => raw,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(super) struct ElfSection<'a> {
    pub(super) index: SectionIndex,
    pub(super) name: &'a str,
    pub(super) kind: SectionKind,
    pub(super) flags: SectionFlags,
    pub(super) addr: u32,
    pub(super) size: u32,
    pub(super) link: u32,
    pub(super) info: u32,
    pub(super) entsize: u32,
    pub(super) data: &'a [u8],
}

#[derive(Debug, Clone, Copy)]
pub(super) struct ElfSymbol<'a> {
    pub(super) name: &'a str,
    pub(super) value: u32,
    #[cfg(feature = "cli")]
    pub(super) size: u32,
    pub(super) kind: SymbolKind,
    pub(super) section: SymbolSection,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct ParsedReloc {
    pub(super) offset: u32,
    pub(super) sym_index: usize,
    pub(super) kind: ArmRelocation,
}

pub(super) struct Elf32Image<'a> {
    sections: Vec<ElfSection<'a>>,
    symtabs: HashMap<SectionIndex, Vec<ElfSymbol<'a>>>,
}

impl<'a> Elf32Image<'a> {
    pub(super) fn parse(bytes: &'a [u8]) -> Result<Self, String> {
        let header = Elf32Header::parse(bytes)?;
        validate_program_headers(bytes, &header)?;
        let raw_headers = parse_raw_section_headers(bytes, &header)?;

        if raw_headers[0].kind != SHT_NULL || raw_headers[0].size != 0 {
            return Err("section header 0 must be SHT_NULL with size 0".to_owned());
        }

        let shstr = &raw_headers[header.shstrndx];
        if shstr.kind != SHT_STRTAB {
            return Err("e_shstrndx does not point to SHT_STRTAB".to_owned());
        }
        let shstr_data = section_slice(bytes, shstr)?;

        let mut sections = Vec::with_capacity(raw_headers.len());
        for (index, raw) in raw_headers.iter().enumerate() {
            if raw.kind == SHT_DYNAMIC || raw.kind == SHT_DYNSYM {
                return Err(format!(
                    "dynamic ELF section type ({}) is forbidden in flat package images",
                    raw.kind
                ));
            }
            let data = if raw.kind == SHT_NOBITS {
                &[]
            } else {
                section_slice(bytes, raw)?
            };
            let name = cstr_at(shstr_data, raw.name)?;
            sections.push(ElfSection {
                index: SectionIndex(index),
                name,
                kind: SectionKind::from_raw(raw.kind),
                flags: SectionFlags(raw.flags),
                addr: raw.addr,
                size: raw.size,
                link: raw.link,
                info: raw.info,
                entsize: raw.entsize,
                data,
            });
        }

        let mut symtabs = HashMap::new();
        for section in &sections {
            if section.kind == SectionKind::SymTab {
                let symbols = parse_symtab_entries(&sections, section)?;
                symtabs.insert(section.index, symbols);
            }
        }

        Ok(Self { sections, symtabs })
    }

    pub(super) fn sections(&self) -> &[ElfSection<'a>] {
        &self.sections
    }

    pub(super) fn section(&self, index: SectionIndex) -> Option<&ElfSection<'a>> {
        self.sections.get(index.0)
    }

    pub(super) fn section_index_by_name(&self, name: &str) -> Option<SectionIndex> {
        self.sections
            .iter()
            .find(|section| section.name == name)
            .map(|section| section.index)
    }

    pub(super) fn symtabs(&self) -> impl Iterator<Item = (SectionIndex, &[ElfSymbol<'a>])> {
        self.sections.iter().filter_map(|section| {
            self.symtabs
                .get(&section.index)
                .map(|symbols| (section.index, symbols.as_slice()))
        })
    }

    #[cfg(feature = "cli")]
    pub(super) fn has_symtabs(&self) -> bool {
        !self.symtabs.is_empty()
    }

    pub(super) fn relocation_sections(
        &self,
    ) -> impl Iterator<Item = (&ElfSection<'a>, RelocTableKind)> {
        self.sections
            .iter()
            .filter_map(|section| section.kind.reloc_kind().map(|kind| (section, kind)))
    }

    pub(super) fn resolve_reloc_target_and_symtab(
        &self,
        section: &ElfSection<'a>,
    ) -> Result<(&ElfSection<'a>, SectionIndex, &[ElfSymbol<'a>]), String> {
        let target_index = SectionIndex(
            usize::try_from(section.info)
                .map_err(|_| format!("relocation sh_info overflow in `{}`", section.name))?,
        );
        let target = self.section(target_index).ok_or_else(|| {
            format!(
                "relocation `{}` targets missing section index {}",
                section.name, target_index.0
            )
        })?;
        let symtab_index = SectionIndex(
            usize::try_from(section.link)
                .map_err(|_| format!("relocation sh_link overflow in `{}`", section.name))?,
        );
        let symbols = self
            .symtabs
            .get(&symtab_index)
            .map(Vec::as_slice)
            .ok_or_else(|| {
                format!(
                    "relocation `{}` links invalid symtab {}",
                    section.name, symtab_index.0
                )
            })?;
        Ok((target, symtab_index, symbols))
    }

    pub(super) fn is_defined_exec_func(&self, sym: &ElfSymbol<'_>) -> bool {
        sym.kind == SymbolKind::Func
            && sym
                .section
                .section_index()
                .and_then(|index| self.section(index))
                .is_some_and(|section| section.flags.is_alloc_exec())
    }
}

pub(super) fn parse_reloc_section(
    section: &ElfSection<'_>,
    table_kind: RelocTableKind,
) -> Result<Vec<ParsedReloc>, String> {
    match table_kind {
        RelocTableKind::Rel => {
            if usize::try_from(section.entsize).ok() != Some(REL_ENTRY_SIZE) {
                return Err(format!(
                    "malformed relocation entry size in `{}`",
                    section.name
                ));
            }
            let (entries, []) = section.data.as_chunks::<REL_ENTRY_SIZE>() else {
                return Err(format!(
                    "malformed relocation entry size in `{}`",
                    section.name
                ));
            };
            Ok(entries
                .iter()
                .map(|entry| decode_reloc_head(&entry[..8]))
                .collect())
        }
        RelocTableKind::Rela => {
            if usize::try_from(section.entsize).ok() != Some(RELA_ENTRY_SIZE) {
                return Err(format!(
                    "malformed relocation entry size in `{}`",
                    section.name
                ));
            }
            let (entries, []) = section.data.as_chunks::<RELA_ENTRY_SIZE>() else {
                return Err(format!(
                    "malformed relocation entry size in `{}`",
                    section.name
                ));
            };
            Ok(entries
                .iter()
                .map(|entry| decode_reloc_head(&entry[..8]))
                .collect())
        }
    }
}

fn decode_reloc_head(bytes: &[u8]) -> ParsedReloc {
    let mut cursor = LeCursor::new(bytes);
    let offset = cursor.read_u32().unwrap_or(0);
    let r_info = cursor.read_u32().unwrap_or(0);
    ParsedReloc {
        offset,
        sym_index: (r_info >> 8) as usize,
        kind: ArmRelocation::from_raw((r_info & 0xff) as u8),
    }
}

struct LeCursor<'a> {
    rest: &'a [u8],
}

impl<'a> LeCursor<'a> {
    const fn new(bytes: &'a [u8]) -> Self {
        Self { rest: bytes }
    }

    fn read_bytes<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let (head, tail) = self
            .rest
            .split_first_chunk::<N>()
            .ok_or_else(|| "unexpected end of ELF header/table".to_owned())?;
        self.rest = tail;
        Ok(*head)
    }

    fn read_u8(&mut self) -> Result<u8, String> {
        Ok(self.read_bytes::<1>()?[0])
    }

    fn read_u16(&mut self) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.read_bytes::<2>()?))
    }

    fn read_u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.read_bytes::<4>()?))
    }

    fn skip(&mut self, count: usize) -> Result<(), String> {
        self.rest = self
            .rest
            .get(count..)
            .ok_or_else(|| "unexpected end of ELF header/table".to_owned())?;
        Ok(())
    }
}

struct Elf32Header {
    eh_size: usize,
    ph_offset: usize,
    ph_entsize: usize,
    ph_count: usize,
    sh_offset: usize,
    sh_entsize: usize,
    sh_count: usize,
    shstrndx: usize,
}

impl Elf32Header {
    fn parse(bytes: &[u8]) -> Result<Self, String> {
        let Some((header_bytes, _)) = bytes.split_first_chunk::<ELF_HEADER_MIN_SIZE>() else {
            return Err("file is smaller than an ELF32 header".to_owned());
        };
        let mut cursor = LeCursor::new(header_bytes);
        if cursor.read_bytes::<4>()? != ELF_MAGIC {
            return Err("missing ELF magic header".to_owned());
        }
        let class = cursor.read_u8()?;
        let data = cursor.read_u8()?;
        let ident_version = cursor.read_u8()?;
        if class != ELFCLASS32 || data != ELFDATA2LSB || ident_version != EV_CURRENT {
            return Err("not a little-endian ELF32 object".to_owned());
        }
        cursor.skip(9)?; // EI_OSABI..EI_NIDENT

        let e_type = cursor.read_u16()?;
        if e_type != ET_EXEC {
            return Err(format!(
                "expected ET_EXEC ({ET_EXEC}), found e_type={e_type}"
            ));
        }
        let e_machine = cursor.read_u16()?;
        if e_machine != EM_ARM {
            return Err(format!(
                "expected EM_ARM ({EM_ARM}), found e_machine={e_machine}"
            ));
        }
        let e_version = cursor.read_u32()?;
        if e_version != u32::from(EV_CURRENT) {
            return Err(format!("unsupported ELF version {e_version}"));
        }
        let _e_entry = cursor.read_u32()?;
        let ph_offset = usize::try_from(cursor.read_u32()?)
            .map_err(|_| "program header offset overflow".to_owned())?;
        let sh_offset = usize::try_from(cursor.read_u32()?)
            .map_err(|_| "section header offset overflow".to_owned())?;
        let _e_flags = cursor.read_u32()?;
        let eh_size = usize::from(cursor.read_u16()?);
        if eh_size < ELF_HEADER_MIN_SIZE || eh_size > bytes.len() {
            return Err(format!("invalid ELF header size {eh_size}"));
        }
        let ph_entsize = usize::from(cursor.read_u16()?);
        let ph_count = usize::from(cursor.read_u16()?);
        let sh_entsize = usize::from(cursor.read_u16()?);
        let sh_count = usize::from(cursor.read_u16()?);
        let shstrndx = usize::from(cursor.read_u16()?);

        Ok(Self {
            eh_size,
            ph_offset,
            ph_entsize,
            ph_count,
            sh_offset,
            sh_entsize,
            sh_count,
            shstrndx,
        })
    }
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

impl RawSectionHeader {
    fn decode(chunk: &[u8; SECTION_HEADER_SIZE]) -> Result<Self, String> {
        let mut cursor = LeCursor::new(chunk);
        let name = cursor.read_u32()?;
        let kind = cursor.read_u32()?;
        let flags = cursor.read_u32()?;
        let addr = cursor.read_u32()?;
        let offset = cursor.read_u32()?;
        let size = cursor.read_u32()?;
        let link = cursor.read_u32()?;
        let info = cursor.read_u32()?;
        let _addralign = cursor.read_u32()?;
        let entsize = cursor.read_u32()?;
        Ok(Self {
            name,
            kind,
            flags,
            addr,
            offset,
            size,
            link,
            info,
            entsize,
        })
    }
}

fn validate_program_headers(bytes: &[u8], header: &Elf32Header) -> Result<(), String> {
    if header.ph_count == 0 {
        return Ok(());
    }
    if header.ph_entsize != PROGRAM_HEADER_SIZE {
        return Err(format!(
            "expected {PROGRAM_HEADER_SIZE}-byte program headers, found {}",
            header.ph_entsize
        ));
    }
    if header.ph_offset < header.eh_size {
        return Err(format!(
            "program header table offset {} overlaps ELF header ({})",
            header.ph_offset, header.eh_size
        ));
    }
    let table_len = header
        .ph_count
        .checked_mul(PROGRAM_HEADER_SIZE)
        .ok_or_else(|| "program header table size overflow".to_owned())?;
    let table_end = header
        .ph_offset
        .checked_add(table_len)
        .ok_or_else(|| "program header table end overflow".to_owned())?;
    let table = bytes
        .get(header.ph_offset..table_end)
        .ok_or_else(|| "program header table extends past end of file".to_owned())?;
    let (entries, []) = table.as_chunks::<PROGRAM_HEADER_SIZE>() else {
        return Err("program header table size mismatch".to_owned());
    };
    for entry in entries {
        let p_type = LeCursor::new(entry).read_u32()?;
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
    header: &Elf32Header,
) -> Result<Vec<RawSectionHeader>, String> {
    if header.sh_entsize != SECTION_HEADER_SIZE {
        return Err(format!(
            "expected {SECTION_HEADER_SIZE}-byte section headers, found {}",
            header.sh_entsize
        ));
    }
    if header.sh_count == 0 || header.shstrndx == 0 || header.shstrndx >= header.sh_count {
        return Err(format!(
            "invalid section table metadata: shnum={}, shstrndx={}",
            header.sh_count, header.shstrndx
        ));
    }
    if header.sh_offset < header.eh_size {
        return Err(format!(
            "section header table offset {} overlaps ELF header ({})",
            header.sh_offset, header.eh_size
        ));
    }
    let table_len = header
        .sh_count
        .checked_mul(SECTION_HEADER_SIZE)
        .ok_or_else(|| "section header table size overflow".to_owned())?;
    let table_end = header
        .sh_offset
        .checked_add(table_len)
        .ok_or_else(|| "section header table end overflow".to_owned())?;
    let table = bytes
        .get(header.sh_offset..table_end)
        .ok_or_else(|| "section header table extends past end of file".to_owned())?;
    let (entries, []) = table.as_chunks::<SECTION_HEADER_SIZE>() else {
        return Err("section header table size mismatch".to_owned());
    };
    entries.iter().map(RawSectionHeader::decode).collect()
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

fn parse_symtab_entries<'a>(
    sections: &[ElfSection<'a>],
    symtab: &ElfSection<'a>,
) -> Result<Vec<ElfSymbol<'a>>, String> {
    if usize::try_from(symtab.entsize).ok() != Some(SYMBOL_ENTRY_SIZE) {
        return Err("malformed SHT_SYMTAB entry size".to_owned());
    }
    let (entries, []) = symtab.data.as_chunks::<SYMBOL_ENTRY_SIZE>() else {
        return Err("malformed SHT_SYMTAB entry size".to_owned());
    };
    let strtab_index =
        usize::try_from(symtab.link).map_err(|_| "symtab sh_link overflow".to_owned())?;
    let strtab = sections
        .get(strtab_index)
        .filter(|candidate| candidate.kind == SectionKind::StrTab)
        .ok_or_else(|| format!("symtab sh_link {strtab_index} is not SHT_STRTAB"))?;

    let mut symbols = Vec::with_capacity(entries.len());
    for entry in entries {
        let mut cursor = LeCursor::new(entry);
        let st_name = cursor.read_u32()?;
        let value = cursor.read_u32()?;
        let size = cursor.read_u32()?;
        #[cfg(not(feature = "cli"))]
        let _ = size;
        let st_info = cursor.read_u8()?;
        let _st_other = cursor.read_u8()?;
        let st_shndx = cursor.read_u16()?;
        let name = cstr_at(strtab.data, st_name)?;
        symbols.push(ElfSymbol {
            name,
            value,
            #[cfg(feature = "cli")]
            size,
            kind: SymbolKind::from_st_info(st_info),
            section: SymbolSection::from_raw(st_shndx),
        });
    }
    Ok(symbols)
}
