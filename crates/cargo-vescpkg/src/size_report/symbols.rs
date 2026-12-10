use crate::elf_audit::ElfLoadedSymbol;

use super::SymbolCategory;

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

pub(super) fn is_config_xml_symbol(symbol: &ElfLoadedSymbol) -> bool {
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

pub(super) fn is_thread_or_callback_symbol(symbol: &ElfLoadedSymbol) -> bool {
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
pub(super) fn classify_symbol(symbol: &ElfLoadedSymbol) -> SymbolCategory {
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

pub(super) fn strip_rust_hash(name: &str) -> &str {
    if let Some((stem, hash)) = name.rsplit_once("::h")
        && hash.len() == 16
        && hash.bytes().all(|byte| byte.is_ascii_hexdigit())
    {
        stem
    } else {
        name
    }
}
