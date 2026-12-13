use std::fmt::Write as _;
use std::fs;

use super::{
    AuditOptions, IMAGE_OFFSET_MARKER_PREFIX, IMAGE_OFFSET_SECTION, R_ARM_ABS32, R_ARM_GOT_PREL,
    R_ARM_GOTOFF32, R_ARM_THM_MOVT_ABS, R_ARM_THM_MOVW_ABS_NC, demangle_rust_symbol,
    is_forbidden_symbol,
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
fn contract_section_is_non_loadable_audited_and_decoded() {
    let records =
        vescpkg_schema::contract::decode_contract_section(&[]).expect("empty valid contract");
    let data = vescpkg_schema::contract::encode_contract_record(
        vescpkg_schema::contract::ContractRecordKind::Package,
        &records,
    )
    .expect("encode package record");
    let sections = [
        valid_sections().as_slice(),
        &[TestSection::progbits(
            vescpkg_schema::contract::CONTRACT_SECTION_NAME,
            0,
            &data,
        )],
    ]
    .concat();
    let elf = build_arm_elf(
        2,
        40,
        &sections,
        &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)],
    );
    audit_elf_bytes(&elf, false).expect("non-alloc contract is accepted");
    let decoded = super::extract_contract_section(&elf)
        .expect("extract contract")
        .expect("contract present");
    assert_eq!(
        decoded,
        vescpkg_schema::contract::decode_contract_section(&data).unwrap()
    );
    assert_eq!(
        decoded.digest,
        vescpkg_schema::contract::decode_contract_section(&data)
            .unwrap()
            .digest
    );

    let alloc = [
        valid_sections().as_slice(),
        &[TestSection::alloc(
            vescpkg_schema::contract::CONTRACT_SECTION_NAME,
            2,
            0x20,
            &data,
        )],
    ]
    .concat();
    let alloc_elf = build_arm_elf(2, 40, &alloc, &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)]);
    assert!(audit_elf_bytes(&alloc_elf, false).is_err());

    let corrupt = [
        valid_sections().as_slice(),
        &[TestSection::progbits(
            vescpkg_schema::contract::CONTRACT_SECTION_NAME,
            0,
            b"bad",
        )],
    ]
    .concat();
    let corrupt_elf = build_arm_elf(2, 40, &corrupt, &[("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)]);
    assert!(super::extract_contract_section(&corrupt_elf).is_err());
}

#[test]
fn contract_metadata_does_not_change_objcopy_flattened_loadable_image() {
    use std::process::Command;

    let base = valid_sections();
    let symbols = [("prog_ptr", 0, 1, 1), ("init", 5, 2, 2)];
    let short = [
        base.as_slice(),
        &[TestSection::progbits(
            vescpkg_schema::contract::CONTRACT_SECTION_NAME,
            0,
            b"x",
        )],
    ]
    .concat();
    let long = [
        base.as_slice(),
        &[TestSection::progbits(
            vescpkg_schema::contract::CONTRACT_SECTION_NAME,
            0,
            &[0x5a; 4096],
        )],
    ]
    .concat();
    let temp = tempfile::tempdir().expect("tempdir");
    let flatten = |sections: &[TestSection<'_>], name: &str| {
        let elf = temp.path().join(format!("{name}.elf"));
        let bin = temp.path().join(format!("{name}.bin"));
        fs::write(&elf, build_arm_elf(2, 40, sections, &symbols)).expect("write fixture ELF");
        let result = Command::new("arm-none-eabi-objcopy")
            .arg(&elf)
            .args(["-O", "binary"])
            .arg(&bin)
            .output()
            .expect("arm-none-eabi-objcopy is installed for cargo-vescpkg tests");
        assert!(
            result.status.success(),
            "objcopy failed: {}",
            String::from_utf8_lossy(&result.stderr)
        );
        fs::read(bin).expect("read flattened image")
    };
    let baseline = flatten(&base, "baseline");
    let with_short_contract = flatten(&short, "short");
    let with_long_contract = flatten(&long, "long");
    assert!(
        !baseline.is_empty(),
        "fixture must contain a loadable image"
    );
    assert_eq!(with_short_contract, baseline);
    assert_eq!(with_long_contract, baseline);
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
                "_RNvNtC4core9panicking9panic_fmtCsbQ0wusAtIYn_13float_out_boy",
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
                "_RNvNtCsbQ0wusAtIYn_13float_out_boy4leds8pow_unit",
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
    audit_elf_bytes(&marked_via_section, false).expect("marked GOT passes normal package audit");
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
    let shoff = u32::from_le_bytes([bad_sh0[32], bad_sh0[33], bad_sh0[34], bad_sh0[35]]) as usize;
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
        "_RNvNtCsbQ0wusAtIYn_13float_out_boy4leds8pow_unit",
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

#[test]
fn only_writable_loaded_compiler_tables_qualify_for_a_rebuild() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("app.elf");
    let table = ".Lswitch.table.reply";
    for (name, flags, expected) in [
        (table, 0x3, true),
        ("app_table", 0x3, false),
        (table, 0x2, false),
        (table, 0x1, false),
    ] {
        let mut sections = valid_sections().to_vec();
        sections.push(TestSection::progbits(".data", flags, &[0; 12]));
        let elf = build_arm_elf(2, 40, &sections, &[(name, 0, 4, 1)]);
        std::fs::write(&path, elf).unwrap();
        assert_eq!(
            super::has_writable_switch_table(&path),
            expected,
            "{name} flags {flags}"
        );
    }
}
