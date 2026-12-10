use std::fmt::Write as _;

use serde_json::{Value, json};

use super::archive::VESC_LISP_DATA_LIMIT_BYTES;
use super::{DisassemblyStatus, PackageSizeSummary, SizeReport};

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
