//! Pure-Rust ELF32 ARM section and native builtin symbol auditor.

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
const SECTION_HEADER_SIZE: usize = 40;
const SYMBOL_ENTRY_SIZE: usize = 16;

const SHT_PROGBITS: u32 = 1;
const SHT_SYMTAB: u32 = 2;
const SHT_STRTAB: u32 = 3;
const SHT_NOBITS: u32 = 8;
const SHT_ARM_EXIDX: u32 = 0x7000_0001;

const SHF_WRITE: u32 = 0x1;
const SHF_ALLOC: u32 = 0x2;

const SHN_UNDEF: u16 = 0;
const SHN_LORESERVE: u16 = 0xff00;
const SHN_ABS: u16 = 0xfff1;

const STT_SECTION: u8 = 3;
const STT_FILE: u8 = 4;

struct ElfSection<'a> {
    name: &'a str,
    sh_type: u32,
    sh_flags: u32,
    sh_size: u32,
    sh_link: u32,
    sh_entsize: u32,
    data: &'a [u8],
}

struct RawSectionHeader {
    name: u32,
    kind: u32,
    flags: u32,
    offset: u32,
    size: u32,
    link: u32,
    entsize: u32,
}

/// Audit the ARM ELF file at `path`.
///
/// When `audit_builtins` is true, also verify that the symbol table is
/// non-empty and free of forbidden soft-float, 64-bit div/mod, `memmove`,
/// replaced `libm`, formatting, unwind, vtable, and non-sink panic symbols.
pub(crate) fn audit_elf_path(path: &Path, audit_builtins: bool) -> Result<(), BuildError> {
    audit_elf_path_with_options(path, audit_builtins, false)
}

/// Audit the ARM ELF file at `path`, optionally permitting a non-empty `.got`
/// section when the relocation check already verified marked image offsets.
pub(crate) fn audit_elf_path_with_options(
    path: &Path,
    audit_builtins: bool,
    allow_got: bool,
) -> Result<(), BuildError> {
    let bytes = fs::read(path)
        .map_err(|error| BuildError(format!("failed to read ELF `{}`: {error}", path.display())))?;
    audit_elf_bytes_with_options(&bytes, audit_builtins, allow_got).map_err(|reason| {
        BuildError(format!(
            "ELF audit failed for `{}`: {reason}",
            path.display()
        ))
    })
}

/// Audit raw ARM ELF32 image bytes in memory.
#[cfg(test)]
pub(crate) fn audit_elf_bytes(bytes: &[u8], audit_builtins: bool) -> Result<(), String> {
    audit_elf_bytes_with_options(bytes, audit_builtins, false)
}

/// Audit raw ARM ELF32 image bytes in memory with optional `.got` allowance.
pub(crate) fn audit_elf_bytes_with_options(
    bytes: &[u8],
    audit_builtins: bool,
    allow_got: bool,
) -> Result<(), String> {
    let sections = parse_elf32(bytes)?;
    validate_sections(&sections, allow_got)?;
    if audit_builtins {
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
    let e_shoff = usize::try_from(read_u32_le(bytes, 32)?)
        .map_err(|_| "section header offset overflow".to_owned())?;
    let e_ehsize = usize::from(read_u16_le(bytes, 40)?);
    if e_ehsize < ELF_HEADER_MIN_SIZE || e_ehsize > bytes.len() {
        return Err(format!("invalid ELF header size {e_ehsize}"));
    }
    let e_shentsize = usize::from(read_u16_le(bytes, 46)?);
    if e_shentsize != SECTION_HEADER_SIZE {
        return Err(format!(
            "expected {SECTION_HEADER_SIZE}-byte section headers, found {e_shentsize}"
        ));
    }
    let e_shnum = usize::from(read_u16_le(bytes, 48)?);
    let e_shstrndx = usize::from(read_u16_le(bytes, 50)?);
    if e_shnum == 0 || e_shstrndx >= e_shnum {
        return Err(format!(
            "invalid section table metadata: shnum={e_shnum}, shstrndx={e_shstrndx}"
        ));
    }
    let table_len = e_shnum
        .checked_mul(SECTION_HEADER_SIZE)
        .ok_or_else(|| "section header table size overflow".to_owned())?;
    let table_end = e_shoff
        .checked_add(table_len)
        .ok_or_else(|| "section header table end overflow".to_owned())?;
    if table_end > bytes.len() {
        return Err("section header table extends past end of file".to_owned());
    }

    let mut raw_headers = Vec::with_capacity(e_shnum);
    for index in 0..e_shnum {
        let base = e_shoff + index * SECTION_HEADER_SIZE;
        raw_headers.push(RawSectionHeader {
            name: read_u32_le(bytes, base)?,
            kind: read_u32_le(bytes, base + 4)?,
            flags: read_u32_le(bytes, base + 8)?,
            offset: read_u32_le(bytes, base + 16)?,
            size: read_u32_le(bytes, base + 20)?,
            link: read_u32_le(bytes, base + 24)?,
            entsize: read_u32_le(bytes, base + 36)?,
        });
    }

    let shstr = &raw_headers[e_shstrndx];
    if shstr.kind != SHT_STRTAB {
        return Err("e_shstrndx does not point to SHT_STRTAB".to_owned());
    }
    let shstr_data = section_slice(bytes, shstr)?;

    let mut sections = Vec::with_capacity(raw_headers.len());
    for header in &raw_headers {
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
            sh_size: header.size,
            sh_link: header.link,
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

fn validate_sections(sections: &[ElfSection<'_>], allow_got: bool) -> Result<(), String> {
    let mut seen_program_ptr = 0usize;
    let mut seen_init_fun = 0usize;
    let mut seen_text = 0usize;
    let mut problems = Vec::new();

    for section in sections {
        let is_alloc = (section.sh_flags & SHF_ALLOC) != 0;
        let is_write = (section.sh_flags & SHF_WRITE) != 0;
        if matches!(section.name, ".program_ptr" | ".init_fun" | ".text") {
            match section.name {
                ".program_ptr" => seen_program_ptr += 1,
                ".init_fun" => seen_init_fun += 1,
                ".text" => seen_text += 1,
                _ => {}
            }
            if section.sh_type != SHT_PROGBITS || is_write || !is_alloc || section.sh_size == 0 {
                problems.push(format!(
                    "required section `{}` has invalid attributes (type={}, flags={:#x}, size={})",
                    section.name, section.sh_type, section.sh_flags, section.sh_size
                ));
            }
        }
        if is_write && section.sh_size > 0 && !(allow_got && section.name == ".got") {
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

    if seen_program_ptr != 1 {
        problems.push(format!(
            "expected exactly 1 `.program_ptr` section, found {seen_program_ptr}"
        ));
    }
    if seen_init_fun != 1 {
        problems.push(format!(
            "expected exactly 1 `.init_fun` section, found {seen_init_fun}"
        ));
    }
    if seen_text != 1 {
        problems.push(format!(
            "expected exactly 1 `.text` section, found {seen_text}"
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
        if usize::try_from(section.sh_entsize).ok() != Some(SYMBOL_ENTRY_SIZE)
            || section.data.len() % SYMBOL_ENTRY_SIZE != 0
        {
            return Err("malformed SHT_SYMTAB entry size".to_owned());
        }
        let strtab_index =
            usize::try_from(section.sh_link).map_err(|_| "symtab sh_link overflow".to_owned())?;
        let strtab = sections
            .get(strtab_index)
            .filter(|candidate| candidate.sh_type == SHT_STRTAB)
            .ok_or_else(|| format!("symtab sh_link {strtab_index} is not SHT_STRTAB"))?;

        for entry in section.data.chunks_exact(SYMBOL_ENTRY_SIZE) {
            let st_name = u32::from_le_bytes([entry[0], entry[1], entry[2], entry[3]]);
            let st_info = entry[12];
            let st_shndx = u16::from_le_bytes([entry[14], entry[15]]);
            if st_shndx == SHN_UNDEF {
                continue;
            }
            if st_shndx != SHN_ABS
                && (st_shndx >= SHN_LORESERVE || usize::from(st_shndx) >= sections.len())
            {
                let raw = cstr_at(strtab.data, st_name)?;
                return Err(format!(
                    "defined symbol `{raw}` uses unsupported section index {st_shndx:#x}"
                ));
            }
            let sym_type = st_info & 0x0f;
            if matches!(sym_type, STT_SECTION | STT_FILE) {
                continue;
            }
            let raw_name = cstr_at(strtab.data, st_name)?;
            if raw_name.is_empty() {
                continue;
            }
            defined_count += 1;
            if raw_name.starts_with(".L") {
                continue;
            }
            if is_forbidden_symbol(raw_name) {
                forbidden.push(raw_name.to_owned());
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

fn strip_llvm_suffix(symbol: &str) -> &str {
    if let Some((stem, suffix)) = symbol.rsplit_once(".llvm.")
        && !suffix.is_empty()
        && suffix
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_')
    {
        stem
    } else {
        symbol
    }
}

fn is_allowed_panic_fmt(symbol: &str) -> bool {
    if symbol == "core::panicking::panic_fmt" {
        return true;
    }
    if let Some(hash) = symbol
        .strip_prefix("_ZN4core9panicking9panic_fmt17h")
        .and_then(|rest| rest.strip_suffix('E'))
        && is_hex16(hash)
    {
        return true;
    }
    exact_v0_simple_path(symbol)
        .is_some_and(|segments| segments.as_slice() == ["core", "panicking", "panic_fmt"])
}

fn is_hex16(text: &str) -> bool {
    text.len() == 16 && text.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn exact_v0_simple_path(symbol: &str) -> Option<Vec<&str>> {
    let bytes = symbol.as_bytes();
    if !bytes.starts_with(b"_R") {
        return None;
    }
    let mut pos = 2;
    while pos < bytes.len() && bytes[pos].is_ascii_digit() {
        pos += 1;
    }
    let (segments, next) = parse_v0_plain_path(bytes, pos)?;
    (next == bytes.len()).then_some(segments)
}

fn parse_v0_plain_path(bytes: &[u8], pos: usize) -> Option<(Vec<&str>, usize)> {
    match *bytes.get(pos)? {
        b'C' => {
            let mut next = pos + 1;
            if bytes.get(next) == Some(&b's') {
                next = skip_v0_disambiguator(bytes, next + 1)?;
            }
            let (ident, end) = parse_v0_ident(bytes, next)?;
            Some((vec![ident], end))
        }
        b'N' => {
            let ns = *bytes.get(pos + 1)?;
            if !ns.is_ascii_alphabetic() {
                return None;
            }
            let (mut segments, mid) = parse_v0_plain_path(bytes, pos + 2)?;
            let (ident, end) = parse_v0_ident(bytes, mid)?;
            segments.push(ident);
            Some((segments, end))
        }
        _ => None,
    }
}

fn skip_v0_disambiguator(bytes: &[u8], mut pos: usize) -> Option<usize> {
    while let Some(&byte) = bytes.get(pos) {
        pos += 1;
        if byte == b'_' {
            return Some(pos);
        }
        if !byte.is_ascii_alphanumeric() {
            return None;
        }
    }
    None
}

fn parse_v0_ident(bytes: &[u8], pos: usize) -> Option<(&str, usize)> {
    parse_prefixed_ident(bytes, pos, true)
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

fn extract_mangled_segments(symbol: &str) -> Vec<&str> {
    let bytes = symbol.as_bytes();
    let mut segments = Vec::new();
    let mut pos = if bytes.starts_with(b"_ZN") {
        3
    } else if bytes.starts_with(b"_R") {
        2
    } else {
        return segments;
    };

    if bytes.starts_with(b"_ZN") {
        while let Some(&byte) = bytes.get(pos) {
            if byte == b'E' {
                break;
            }
            if !byte.is_ascii_digit() {
                break;
            }
            let Some((ident, next)) = parse_legacy_ident(bytes, pos) else {
                break;
            };
            segments.push(ident);
            pos = next;
        }
        if let Some(last) = segments.last().copied()
            && let Some(hash) = last.strip_prefix('h')
            && is_hex16(hash)
        {
            segments.pop();
        }
        return segments;
    }

    // For Rust v0 symbols (including closures, generics, and impls), extract every
    // bounded `<len>[_]<ident>` token in stream order.
    let mut at_token_boundary = true;
    while pos < bytes.len() {
        if at_token_boundary
            && bytes[pos].is_ascii_digit()
            && let Some((ident, next)) = parse_v0_ident(bytes, pos)
            && ident
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'$')
        {
            segments.push(ident);
            pos = next;
            at_token_boundary = true;
            continue;
        }
        at_token_boundary = !bytes[pos].is_ascii_alphanumeric();
        pos += 1;
    }
    segments
}

fn parse_legacy_ident(bytes: &[u8], pos: usize) -> Option<(&str, usize)> {
    parse_prefixed_ident(bytes, pos, false)
}

fn contains_segment_window(segments: &[&str], expected: &[&str]) -> bool {
    segments
        .windows(expected.len())
        .any(|window| window == expected)
}

fn is_forbidden_symbol(symbol: &str) -> bool {
    let symbol = strip_llvm_suffix(symbol);
    if is_allowed_panic_fmt(symbol) {
        return false;
    }

    let segments = extract_mangled_segments(symbol);
    if !segments.is_empty() {
        if contains_segment_window(&segments, &["core", "fmt"])
            || contains_segment_window(&segments, &["core", "panicking"])
            || contains_segment_window(&segments, &["compiler_builtins", "mem", "memmove"])
            || segments.contains(&"vtable")
        {
            return true;
        }
        if contains_segment_window(&segments, &["libm", "math"])
            && segments.iter().any(|segment| {
                matches!(
                    *segment,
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
                        | "rem_pio2"
                        | "RSQRT_TAB"
                )
            })
        {
            return true;
        }
        if segments.first() == Some(&"vescpkg_rs")
            && contains_segment_window(&segments, &["vescpkg_rs", "math"])
            && segments
                .iter()
                .any(|segment| matches!(*segment, "pow" | "sin" | "cos" | "tan"))
        {
            return true;
        }
        return segments.iter().any(|segment| is_forbidden_leaf(segment));
    }

    is_forbidden_leaf(symbol)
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

#[cfg(test)]
mod tests {
    use super::{audit_elf_bytes, is_forbidden_symbol};

    #[derive(Clone, Copy)]
    struct TestSection<'a> {
        name: &'a str,
        sh_type: u32,
        sh_flags: u32,
        data: &'a [u8],
    }

    fn build_symtab_and_strtab(symbols: &[(&str, u16, u8)]) -> (Vec<u8>, Vec<u8>) {
        const SYM_LEN: usize = 16;

        let mut strtab = vec![0u8];
        let mut symtab = vec![0u8; SYM_LEN];
        for (name, shndx, st_info) in symbols {
            let name_off = u32::try_from(strtab.len()).expect("strtab offset");
            strtab.extend_from_slice(name.as_bytes());
            strtab.push(0);
            symtab.extend_from_slice(&name_off.to_le_bytes());
            symtab.extend_from_slice(&0u32.to_le_bytes());
            symtab.extend_from_slice(&0u32.to_le_bytes());
            symtab.push(*st_info);
            symtab.push(0);
            symtab.extend_from_slice(&shndx.to_le_bytes());
        }
        (symtab, strtab)
    }

    fn build_arm_elf(
        e_type: u16,
        e_machine: u16,
        sections: &[TestSection<'_>],
        symbols: &[(&str, u16, u8)],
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

        let (symtab, strtab) = build_symtab_and_strtab(symbols);

        // Section layout: 0=NULL, 1..=sections, optional symtab+strtab, final .shstrtab
        let shstrndx = 1 + sections.len() + usize::from(include_symtab) * 2;
        let total_sections = shstrndx + 1;

        let mut image = vec![0u8; ET_HEADER_LEN];
        let mut shdrs = Vec::new();
        // Index 0: SHT_NULL
        shdrs.push([0u8; SHDR_LEN]);

        for (index, section) in sections.iter().enumerate() {
            let offset = if section.sh_type == 8 {
                0
            } else {
                let off = image.len();
                image.extend_from_slice(section.data);
                off
            };
            let size = u32::try_from(section.data.len()).expect("section len");
            shdrs.push(encode_shdr(
                sh_names[index],
                section.sh_type,
                section.sh_flags,
                u32::try_from(offset).expect("offset"),
                size,
                0,
                0,
            ));
        }

        if include_symtab {
            let sym_off = u32::try_from(image.len()).expect("symtab offset");
            image.extend_from_slice(&symtab);
            let sym_size = u32::try_from(symtab.len()).expect("symtab size");
            let str_idx = u32::try_from(1 + sections.len() + 1).expect("strtab idx");
            shdrs.push(encode_shdr(
                symtab_name,
                2,
                0,
                sym_off,
                sym_size,
                str_idx,
                16,
            ));

            let str_off = u32::try_from(image.len()).expect("strtab offset");
            image.extend_from_slice(&strtab);
            let str_size = u32::try_from(strtab.len()).expect("strtab size");
            shdrs.push(encode_shdr(strtab_name, 3, 0, str_off, str_size, 0, 0));
        }

        let shstr_off = u32::try_from(image.len()).expect("shstr offset");
        image.extend_from_slice(&shstrtab);
        shdrs.push(encode_shdr(
            shstrtab_name,
            3,
            0,
            shstr_off,
            u32::try_from(shstrtab.len()).expect("shstr len"),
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

    fn encode_shdr(
        name: u32,
        sh_type: u32,
        sh_flags: u32,
        sh_offset: u32,
        sh_size: u32,
        sh_link: u32,
        sh_entsize: u32,
    ) -> [u8; 40] {
        let mut buf = [0u8; 40];
        buf[0..4].copy_from_slice(&name.to_le_bytes());
        buf[4..8].copy_from_slice(&sh_type.to_le_bytes());
        buf[8..12].copy_from_slice(&sh_flags.to_le_bytes());
        buf[16..20].copy_from_slice(&sh_offset.to_le_bytes());
        buf[20..24].copy_from_slice(&sh_size.to_le_bytes());
        buf[24..28].copy_from_slice(&sh_link.to_le_bytes());
        buf[36..40].copy_from_slice(&sh_entsize.to_le_bytes());
        buf
    }

    fn valid_sections() -> [TestSection<'static>; 3] {
        [
            TestSection {
                name: ".program_ptr",
                sh_type: 1,
                sh_flags: 0x2,
                data: &[1, 2, 3, 4],
            },
            TestSection {
                name: ".init_fun",
                sh_type: 1,
                sh_flags: 0x6,
                data: &[5, 6, 7, 8],
            },
            TestSection {
                name: ".text",
                sh_type: 1,
                sh_flags: 0x6,
                data: &[9, 10, 11, 12],
            },
        ]
    }

    #[test]
    fn accepts_clean_arm_elf_with_panic_fmt_and_safe_helpers() {
        let elf = build_arm_elf(
            2,
            40,
            &valid_sections(),
            &[
                ("_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt", 3, 2),
                (
                    "_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt.llvm.123456",
                    3,
                    2,
                ),
                ("_ZN4core9panicking9panic_fmt17h0123456789abcdefE", 3, 2),
                (
                    "_RNvNtCsbQ0wusAtIYn_26vesc_example_float_out_boy4leds8pow_unit",
                    3,
                    2,
                ),
                (
                    "_RNvMs6_NtNtCsjbIMIXEk0Ax_10vescpkg_rs5types6configINtB5_17CustomConfigImageKj11a_E22read_scaled_be16_pow10",
                    3,
                    2,
                ),
                ("_RNvNtCsjbIMIXEk0Ax_10vescpkg_rs4math9remainder", 3, 2),
            ],
        );
        audit_elf_bytes(&elf, true).expect("clean ARM ELF should pass audit");
    }

    #[test]
    fn rejects_non_executable_wrong_machine_and_stripped_elfs() {
        let shared = build_arm_elf(3, 40, &valid_sections(), &[("foo", 3, 2)]);
        assert!(audit_elf_bytes(&shared, true).is_err());

        let x86 = build_arm_elf(2, 62, &valid_sections(), &[("foo", 3, 2)]);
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
                    data: &[1, 2, 3, 4],
                },
                TestSection {
                    name: ".init_fun",
                    sh_type: 1,
                    sh_flags: 0x6,
                    data: &[5, 6, 7, 8],
                },
                TestSection {
                    name: ".text",
                    sh_type: 1,
                    sh_flags: 0x6,
                    data: &[9, 10, 11, 12],
                },
            ],
            &[("foo", 3, 2)],
        );
        assert!(audit_elf_bytes(&nobits_loader, true).is_err());

        let writable_sdata = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: ".sdata",
                    sh_type: 1,
                    sh_flags: 0x3,
                    data: &[0, 0, 0, 0],
                },
            ],
            &[("foo", 3, 2)],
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
                    data: &[1, 2, 3, 4],
                },
            ],
            &[("foo", 3, 2)],
        );
        assert!(audit_elf_bytes(&exidx_named_text, true).is_err());

        let eh_frame_hdr = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: ".eh_frame_hdr",
                    sh_type: 1,
                    sh_flags: 0x2,
                    data: &[1, 2, 3, 4],
                },
            ],
            &[("foo", 3, 2)],
        );
        assert!(audit_elf_bytes(&eh_frame_hdr, true).is_err());

        let newline_writable = build_arm_elf(
            2,
            40,
            &[
                valid_sections()[0],
                valid_sections()[1],
                valid_sections()[2],
                TestSection {
                    name: "x (0)\n    Size: 0\n  }\n]\n",
                    sh_type: 1,
                    sh_flags: 0x3,
                    data: &[0u8; 64],
                },
            ],
            &[("foo", 3, 2)],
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
            "_ZN4core9panicking18panic_bounds_check17h0123456789abcdefE",
            "_RNvNtCs1234_4core3fmt5write",
            "_RNvNtCs1234_10vescpkg_rs4math3sin.llvm.999",
            "_ZN10vescpkg_rs4math3pow17h0123456789abcdefE",
            "_RNvNtNtCs1234_4libm4math4sinf4sinf",
            "_RNvNtCs1234_17compiler_builtins3mem7memmove",
        ] {
            assert!(
                is_forbidden_symbol(forbidden),
                "expected `{forbidden}` to be forbidden"
            );
        }

        for allowed in [
            "core::panicking::panic_fmt",
            "_RNvNtCs2Y5aVkZPKTG_4core9panicking9panic_fmt",
            "_ZN4core9panicking9panic_fmt17h0123456789abcdefE",
            "_RNvNtCsbQ0wusAtIYn_26vesc_example_float_out_boy4leds8pow_unit",
            "_RNvMs6_NtNtCsjbIMIXEk0Ax_10vescpkg_rs5types6configINtB5_17CustomConfigImageKj11a_E22read_scaled_be16_pow10",
            "_RNvNtCsjbIMIXEk0Ax_10vescpkg_rs4math9remainder",
            "__aeabi_memcpy4",
            "__aeabi_memclr8",
        ] {
            assert!(
                !is_forbidden_symbol(allowed),
                "expected `{allowed}` to be allowed"
            );
        }
    }
}
