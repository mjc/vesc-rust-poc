use std::fs;
use std::path::PathBuf;

use crate::elf_audit::{ElfLoadedSymbol, ElfSectionSize, ElfSizeInspection, inspect_elf_sizes};
use crate::package_format::{PackageCompression, VescPackageInput, build_vesc_package};

use super::archive::parse_lisp_data_imports;
use super::symbols::classify_symbol;
use super::{
    CalleeSize, DisassemblyStatus, SizeReportParts, SizeReportRequest, SymbolCategory,
    VescpkgInput, build_size_report_from_parts, format_text_report, generate_size_report,
    inspect_vescpkg_bytes, report_to_json, sha256_hex,
};

#[test]
fn builder_only_creates_complete_artifact_subreports() {
    let report = build_size_report_from_parts(SizeReportParts {
        label: "artifacts".to_owned(),
        elf_path: None,
        flat_bin: None,
        package: None,
        elf: None,
        disassembly: None,
        disassembly_status: DisassemblyStatus::NotApplicable,
        compare: None,
        top_symbols_limit: 0,
    });
    assert!(report.elf().is_none());
    assert!(report.flat_binary().is_none());

    let path = PathBuf::from("package_lib.bin");
    let report = build_size_report_from_parts(SizeReportParts {
        label: "flat only".to_owned(),
        elf_path: None,
        flat_bin: Some((path.clone(), 3, "digest".to_owned())),
        package: None,
        elf: None,
        disassembly: None,
        disassembly_status: DisassemblyStatus::NotApplicable,
        compare: None,
        top_symbols_limit: 0,
    });
    let flat = report.flat_binary().expect("complete flat report");
    assert_eq!(flat.path(), path);
    assert_eq!(flat.bytes(), 3);
    assert_eq!(flat.sha256(), "digest");
    assert!(report.elf().is_none());
}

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

    let elf_report = report.elf().expect("ELF report present");
    assert_eq!(elf_report.config_xml_symbol_count(), 1);
    assert_eq!(elf_report.double_soft_float_bytes(), 864);
    assert_eq!(elf_report.double_float_call_paths().len(), 1);
    assert_eq!(
        elf_report.double_float_call_paths()[0].direct_callers,
        vec!["vesc_example_float_out_boy::balance::balance_step"]
    );
    assert_eq!(
        elf_report.double_float_call_paths()[0].call_chains,
        vec![vec![
            "vescpkg_rs::thread::firmware_thread_entry".to_owned(),
            "vesc_example_float_out_boy::balance::balance_step".to_owned(),
            "__adddf3".to_owned(),
        ]]
    );
    assert_eq!(elf_report.thread_entries().len(), 1);
    assert_eq!(
        elf_report.thread_entries()[0].top_children,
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
    let cmp = report.comparison().expect("comparison present");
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
        report
            .elf()
            .expect("ELF report present")
            .thread_entries()
            .is_empty(),
        "non-func symbol must not be emitted as a thread entry"
    );
    assert_eq!(report.elf().unwrap().double_float_call_paths().len(), 2);
    for entry in report.elf().unwrap().double_float_call_paths() {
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
    assert!(!stripped_report.elf().unwrap().has_symbol_table());
    assert_eq!(
        stripped_report.elf().unwrap().disassembly_status(),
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

    assert_eq!(report.elf().unwrap().thread_entries().len(), 1);
    assert_eq!(
        report.elf().unwrap().thread_entries()[0].top_children,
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
    assert_eq!(report.elf().unwrap().double_float_call_paths().len(), 1);
    assert_eq!(
        report.elf().unwrap().double_float_call_paths()[0].call_chains,
        vec![vec![
            "vescpkg_rs::thread::firmware_thread_entry".to_owned(),
            "pkg::helper".to_owned(),
            "__adddf3".to_owned(),
        ]]
    );
}
