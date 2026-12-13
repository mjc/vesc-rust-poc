//! Builtin symbol validation, Rust symbol demangling, and forbidden-symbol checks.

use std::fmt::Write as _;

use super::{
    ElfSection, SHN_ABS, SHN_LORESERVE, SHN_UNDEF, SHT_SYMTAB, STT_FILE, STT_SECTION,
    symtab_entries,
};

const MAX_DEMANGLE_DEPTH: usize = 64;
const MAX_DEMANGLE_STEPS: usize = 4096;

pub(super) fn validate_builtin_symbols(sections: &[ElfSection<'_>]) -> Result<(), String> {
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

pub(super) fn validate_no_panic_symbols(sections: &[ElfSection<'_>]) -> Result<(), String> {
    let mut forbidden = Vec::new();
    for section in sections {
        if section.sh_type != SHT_SYMTAB {
            continue;
        }
        for sym in symtab_entries(sections, section)? {
            if !sym.name.is_empty() && is_panic_symbol(sym.name) {
                forbidden.push(sym.name.to_owned());
            }
        }
    }
    forbidden.sort();
    forbidden.dedup();
    if forbidden.is_empty() {
        return Ok(());
    }
    let mut message = String::from("panic symbols are forbidden:");
    for symbol in forbidden {
        let _ = write!(message, " {symbol}");
    }
    Err(message)
}

fn is_panic_symbol(symbol: &str) -> bool {
    let raw = strip_compiler_suffixes(symbol);
    let demangled = demangle_rust_symbol(raw);
    let name = demangled.as_deref().unwrap_or(raw);
    name.contains("panic")
        || name.contains("unwind")
        || name.contains("len_mismatch_fail")
        || name == "__vescpkg_panic_is_forbidden"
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

pub(super) fn is_forbidden_symbol(symbol: &str) -> bool {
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

pub(super) fn is_forbidden_demangled(demangled: &str) -> bool {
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
