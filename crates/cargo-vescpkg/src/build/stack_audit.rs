use std::collections::{BTreeSet, HashMap, VecDeque};

use super::BuildError;
use crate::elf_audit::{ElfStackAuditKind, ElfStackAuditRecord};

// VESC declares the Lisp evaluator with THD_WORKING_AREA(eval_thread_wa, 2048)
// in lispBM/lispif.c. LispBM's eval loop, native-lib loader, and firmware
// callees already occupy roughly half of that stack before calling `init`, so
// the entire package init call chain must stay within the remaining 1024 bytes.
const VESC_EVALUATOR_USABLE_STACK_BYTES: usize = 2048;
const VESC_EVALUATOR_FIRMWARE_STACK_RESERVE_BYTES: usize = 1024;
const LOADER_INIT_STACK_BUDGET: usize =
    VESC_EVALUATOR_USABLE_STACK_BYTES - VESC_EVALUATOR_FIRMWARE_STACK_RESERVE_BYTES;
// VESC bldc 9ff7e2ef runs UART and USB packet processing on 2048-byte threads
// and invokes native app-data and custom-config callbacks synchronously from
// that stack.
pub(super) const VESC_PACKET_THREAD_STACK_BYTES: usize = 2048;
// This is cargo-vescpkg's safety reserve for the firmware packet parser,
// command dispatcher, and callback caller frames, not a VESC-defined limit.
pub(super) const VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES: usize = 512;
pub(super) const APP_DATA_CALLBACK_STACK_BUDGET: usize =
    VESC_PACKET_THREAD_STACK_BYTES - VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES;
const VESC_IMU_THREAD_STACK_BYTES: usize = 1024;
// Firmware keeps its sensor-thread and IMU/AHRS frames live while it invokes
// the package callback. Reserve bounded caller headroom and leave the
// remainder for package code.
const VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES: usize = 384;
const VESC_IMU_CALLBACK_STACK_BUDGET: usize =
    VESC_IMU_THREAD_STACK_BYTES - VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES;
// Spawned package threads share their working area with ChibiOS thread context,
// firmware FFI callees, and Cortex-M4F FPU interrupt frames. `working_area_bytes - 416`
// measures usable thread stack capacity above OS metadata/context/IRQ overhead;
// callers must still leave headroom inside that usable budget for indirect
// `VESC_IF` firmware C callees invoked through function pointers.
const FIRMWARE_THREAD_STACK_BUDGET: usize = 2048;
const F407_THREAD_OVERHEAD_BYTES: usize = 416;

#[derive(Debug, Clone)]
pub(super) struct DisassembledCallee {
    live_stack_bytes: usize,
    entry_address: Option<u64>,
    target_address: Option<u64>,
    name: String,
}

pub(super) enum DisassembledFunction {
    Parsed(ParsedFunction),
    Unparsed(UnparsedFunction),
}

pub(super) struct ParsedFunction {
    pub(super) address: Option<u64>,
    pub(super) name: String,
    pub(super) instructions: Vec<ParsedInstruction>,
    pub(super) stack_bytes: usize,
    pub(super) callees: Vec<DisassembledCallee>,
}

pub(super) struct UnparsedFunction {
    pub(super) address: Option<u64>,
    pub(super) name: String,
    pub(super) error: String,
}

impl DisassembledFunction {
    fn name(&self) -> &str {
        match self {
            Self::Parsed(function) => &function.name,
            Self::Unparsed(function) => &function.name,
        }
    }
    fn address(&self) -> Option<u64> {
        match self {
            Self::Parsed(function) => function.address,
            Self::Unparsed(function) => function.address,
        }
    }
    fn instructions(&self) -> &[ParsedInstruction] {
        match self {
            Self::Parsed(function) => &function.instructions,
            Self::Unparsed(_) => &[],
        }
    }
}

#[derive(Default)]
struct FunctionBuilder {
    address: Option<u64>,
    name: String,
    instructions: Vec<ParsedInstruction>,
    parse_error: Option<String>,
}

pub(super) fn validate_native_stack_report(
    report: &str,
    audit_records: &[ElfStackAuditRecord],
) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_loader_init_stack_functions(&functions, &mut cache)?;
    validate_app_data_callback_stack_functions(&functions, audit_records, &mut cache)?;
    validate_imu_callback_stack_functions(&functions, audit_records, &mut cache)?;
    validate_firmware_thread_stack_functions(&functions, audit_records, true, &mut cache)?;
    validate_lbm_extension_stack_functions(&functions, &mut cache)
}

fn report_stack(entry: &DisassembledFunction, bytes: usize, budget: usize) {
    if std::env::var_os("VESCPKG_REPORT_STACK").is_some() {
        eprintln!("package stack: {} {bytes}/{budget} bytes", entry.name());
    }
}

fn strip_thumb_width_suffix(mnemonic: &str) -> &str {
    mnemonic
        .strip_suffix(".w")
        .or_else(|| mnemonic.strip_suffix(".n"))
        .unwrap_or(mnemonic)
}

fn is_branch_mnemonic(mnemonic: &str) -> Option<bool> {
    const COND_CODES: &[&str] = &[
        "eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt",
        "le",
    ];
    let base = strip_thumb_width_suffix(mnemonic);
    if base == "bl"
        || base
            .strip_prefix("bl")
            .is_some_and(|cond| COND_CODES.contains(&cond))
    {
        return Some(false);
    }
    if ["b", "cbz", "cbnz"].contains(&base)
        || base
            .strip_prefix('b')
            .is_some_and(|cond| COND_CODES.contains(&cond))
    {
        return Some(true);
    }
    None
}

fn instruction_mnemonic<'a>(fields: &[&'a str]) -> Option<(usize, &'a str)> {
    let mut index = 1;
    while let Some(field) = fields.get(index) {
        if [2, 4, 8].contains(&field.len()) && field.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            index += 1;
            continue;
        }
        return Some((index, *field));
    }
    None
}

fn numbered_register(register: &str) -> Option<(char, usize)> {
    let mut characters = register.chars();
    let class = characters.next()?;
    match class {
        'r' | 's' | 'd' | 'q' => characters
            .as_str()
            .parse()
            .ok()
            .map(|number| (class, number)),
        _ => None,
    }
}

fn register_width(class: char) -> usize {
    match class {
        'd' => 8,
        'q' => 16,
        _ => std::mem::size_of::<u32>(),
    }
}

fn saved_register_bytes(registers: &str) -> usize {
    registers
        .split(',')
        .map(str::trim)
        .map(|register| {
            register
                .split_once('-')
                .and_then(|(first, last)| {
                    let (first_class, first) = numbered_register(first)?;
                    let (last_class, last) = numbered_register(last)?;
                    (first_class == last_class && first <= last).then(|| {
                        last.saturating_sub(first)
                            .saturating_add(1)
                            .saturating_mul(register_width(first_class))
                    })
                })
                .or_else(|| numbered_register(register).map(|(class, _)| register_width(class)))
                .unwrap_or(std::mem::size_of::<u32>())
        })
        .sum()
}

fn is_unconditional_branch(mnemonic: &str) -> bool {
    ["b", "b.w", "b.n"].contains(&mnemonic)
}

fn parse_stack_immediate_digits(raw: &str, digits: &str) -> Result<usize, BuildError> {
    digits
        .strip_prefix("0x")
        .map_or_else(|| digits.parse(), |value| usize::from_str_radix(value, 16))
        .map_err(|_| BuildError(format!("could not read loader stack size `{raw}`")))
}

fn parse_stack_immediate(immediate: &str) -> Result<Option<usize>, BuildError> {
    let Some(immediate) = immediate.strip_prefix('#') else {
        return Ok(None);
    };
    parse_stack_immediate_digits(immediate, immediate).map(Some)
}

enum SignedStackImmediate {
    Push(usize),
    Pop(usize),
}

fn parse_signed_stack_immediate(operand: &str) -> Result<Option<SignedStackImmediate>, BuildError> {
    let operand = operand.trim();
    let Some(raw) = operand.strip_prefix('#') else {
        return Ok(None);
    };
    let (is_negative, digits) = if let Some(rest) = raw.strip_prefix('-') {
        (true, rest)
    } else if let Some(rest) = raw.strip_prefix('+') {
        (false, rest)
    } else {
        (false, raw)
    };
    let bytes = parse_stack_immediate_digits(raw, digits)?;
    Ok(Some(if is_negative {
        SignedStackImmediate::Push(bytes)
    } else {
        SignedStackImmediate::Pop(bytes)
    }))
}

struct ParsedBranch {
    is_tail_branch: bool,
    target_address: Option<u64>,
    raw_target: String,
}

#[derive(Clone, Copy)]
enum TableDispatchKind {
    Byte,
    Halfword,
}

#[derive(Clone, Copy)]
struct ItMask {
    /// `true` = Then slot (base condition holds), `false` = Else slot (inverse condition holds).
    slots: [bool; 4],
    len: usize,
}

fn parse_it_mask(mnemonic: &str) -> Option<ItMask> {
    let suffix = mnemonic.strip_prefix("it")?;
    if suffix.len() > 3 || !suffix.bytes().all(|byte| byte == b't' || byte == b'e') {
        return None;
    }
    let mut slots = [false; 4];
    slots[0] = true;
    for (idx, byte) in suffix.bytes().enumerate() {
        slots[idx + 1] = byte == b't';
    }
    Some(ItMask {
        slots,
        len: 1 + suffix.len(),
    })
}

pub(super) struct ParsedInstruction {
    address: Option<u64>,
    push_bytes: usize,
    pop_bytes: usize,
    predicated_pop_bytes: usize,
    predicated_terminates: bool,
    terminates_block: bool,
    is_data: bool,
    it_mask: Option<ItMask>,
    branch: Option<ParsedBranch>,
    table_dispatch: Option<TableDispatchKind>,
    data_bytes: Vec<u8>,
}

enum BranchEdge<'a> {
    Intra(Option<usize>),
    External {
        entry_address: Option<u64>,
        target_address: Option<u64>,
        name: &'a str,
    },
}

fn parse_data_directive_bytes(mnemonic: &str, operand: Option<&str>) -> Option<Vec<u8>> {
    let hex = operand?.strip_prefix("0x")?;
    match mnemonic {
        ".byte" => u8::from_str_radix(hex, 16).ok().map(|v| vec![v]),
        ".short" => u16::from_str_radix(hex, 16)
            .ok()
            .map(|v| v.to_le_bytes().to_vec()),
        ".word" => u32::from_str_radix(hex, 16)
            .ok()
            .map(|v| v.to_le_bytes().to_vec()),
        _ => None,
    }
}

const THUMB_COND_CODES: &[&str] = &[
    "eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le",
];

fn matches_thumb_mnemonic_stem(mnemonic: &str, stems: &[&str]) -> bool {
    let base = strip_thumb_width_suffix(mnemonic);
    stems.contains(&base)
        || THUMB_COND_CODES.iter().any(|cond| {
            base.strip_suffix(cond)
                .is_some_and(|stem| stems.contains(&stem))
        })
}

fn is_read_only_sp_mnemonic(mnemonic: &str) -> bool {
    const READ_ONLY_STEMS: &[&str] = &[
        "cmp", "cmn", "tst", "teq", "str", "strb", "strh", "strd", "vstr", "stm", "stmdb", "stmia",
        "vstm", "vstmdb", "vstmia",
    ];
    matches_thumb_mnemonic_stem(mnemonic, READ_ONLY_STEMS)
}

fn parse_instruction_line(
    function_name: &str,
    line: &str,
) -> Result<Option<ParsedInstruction>, BuildError> {
    let fields = line.split_whitespace().collect::<Vec<_>>();
    let Some((mnemonic_index, mnemonic)) = instruction_mnemonic(&fields) else {
        return Ok(None);
    };
    let address = fields
        .first()
        .and_then(|field| field.strip_suffix(':'))
        .and_then(|hex| u64::from_str_radix(hex, 16).ok());

    if [".byte", ".short", ".word"].contains(&mnemonic) {
        let data_bytes =
            parse_data_directive_bytes(mnemonic, fields.get(mnemonic_index + 1).copied())
                .unwrap_or_default();
        return Ok(Some(ParsedInstruction {
            address,
            push_bytes: 0,
            pop_bytes: 0,
            predicated_pop_bytes: 0,
            predicated_terminates: false,
            terminates_block: true,
            is_data: true,
            it_mask: None,
            branch: None,
            table_dispatch: None,
            data_bytes,
        }));
    }

    if let Some(it_mask) = parse_it_mask(mnemonic) {
        return Ok(Some(ParsedInstruction {
            address,
            push_bytes: 0,
            pop_bytes: 0,
            predicated_pop_bytes: 0,
            predicated_terminates: false,
            terminates_block: false,
            is_data: false,
            it_mask: Some(it_mask),
            branch: None,
            table_dispatch: None,
            data_bytes: Vec::new(),
        }));
    }

    let mut push_bytes = 0usize;
    let mut pop_bytes = 0usize;
    let mut predicated_pop_bytes = 0usize;
    let mut predicated_terminates = false;
    let mut modeled_sp_write = false;

    let saves_registers = mnemonic.starts_with("push")
        || mnemonic.starts_with("vpush")
        || (mnemonic.starts_with("stmdb") && fields.get(mnemonic_index + 1) == Some(&"sp!,"));
    if saves_registers
        && let Some(registers) = line
            .split_once('{')
            .and_then(|(_, registers)| registers.split_once('}'))
            .map(|(registers, _)| registers)
    {
        push_bytes += saved_register_bytes(registers);
        modeled_sp_write = true;
    }

    if (mnemonic.starts_with("str")
        || mnemonic.starts_with("vstr")
        || mnemonic.starts_with("ldr")
        || mnemonic.starts_with("vldr"))
        && let Some((_, bracket_rest)) = line.split_once("[sp,")
        && let Some((offset_str, _)) = bracket_rest.split_once("]!")
    {
        modeled_sp_write = true;
        match parse_signed_stack_immediate(offset_str)? {
            Some(SignedStackImmediate::Push(bytes)) => {
                push_bytes += bytes;
            }
            Some(SignedStackImmediate::Pop(bytes)) => {
                if ["ldr", "ldr.w", "ldrd", "str", "str.w", "strd"].contains(&mnemonic) {
                    pop_bytes += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["ldr", "ldrd", "str", "strd"]) {
                    predicated_pop_bytes += bytes;
                }
            }
            None => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack allocation in {function_name}: `{}`",
                    line.trim()
                )));
            }
        }
    }

    if mnemonic.starts_with("sub")
        && let Some(operands) = fields.get(mnemonic_index + 1..)
    {
        match operands {
            ["sp,", "sp,", operand, ..] => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack allocation in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                push_bytes += bytes;
                modeled_sp_write = true;
            }
            ["sp,", operand, ..] if !operand.ends_with(',') => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack allocation in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                push_bytes += bytes;
                modeled_sp_write = true;
            }
            ["sp,", ..] => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack adjustment in {function_name}: `{}`",
                    line.trim()
                )));
            }
            _ => {}
        }
    }

    const SP_ADD_MNEMONICS: &[&str] =
        &["add", "add.n", "add.w", "adds", "adds.n", "adds.w", "addw"];
    if mnemonic.starts_with("add")
        && let Some(operands) = fields.get(mnemonic_index + 1..)
    {
        match operands {
            ["sp,", "sp,", operand, ..] => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack adjustment in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                if SP_ADD_MNEMONICS.contains(&mnemonic) {
                    pop_bytes += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["add", "adds", "addw"]) {
                    predicated_pop_bytes += bytes;
                }
                modeled_sp_write = true;
            }
            ["sp,", operand, ..] if !operand.ends_with(',') => {
                let Some(bytes) = parse_stack_immediate(operand)? else {
                    return Err(BuildError(format!(
                        "unsupported dynamic stack adjustment in {function_name}: `{}`",
                        line.trim()
                    )));
                };
                if SP_ADD_MNEMONICS.contains(&mnemonic) {
                    pop_bytes += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["add", "adds", "addw"]) {
                    predicated_pop_bytes += bytes;
                }
                modeled_sp_write = true;
            }
            ["sp,", ..] => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack adjustment in {function_name}: `{}`",
                    line.trim()
                )));
            }
            _ => {}
        }
    }

    const LDM_POP_MNEMONICS: &[&str] =
        &["ldmia", "ldmia.n", "ldmia.w", "ldmfd", "ldmfd.n", "ldmfd.w"];
    let restores_registers = ["pop", "pop.w", "vpop"].contains(&mnemonic)
        || (LDM_POP_MNEMONICS.contains(&mnemonic)
            && fields.get(mnemonic_index + 1) == Some(&"sp!,"));
    let mut pops_pc = false;
    if let Some(registers) = line
        .split_once('{')
        .and_then(|(_, registers)| registers.split_once('}'))
        .map(|(registers, _)| registers)
        && (restores_registers || mnemonic.starts_with("ldm") || mnemonic.starts_with("pop"))
        && registers
            .split(',')
            .map(str::trim)
            .any(|register| register == "sp")
    {
        return Err(BuildError(format!(
            "unsupported unmodeled stack-pointer write in {function_name}: `{}`",
            line.trim()
        )));
    }
    if restores_registers
        && let Some(registers) = line
            .split_once('{')
            .and_then(|(_, registers)| registers.split_once('}'))
            .map(|(registers, _)| registers)
    {
        pop_bytes += saved_register_bytes(registers);
        pops_pc = registers
            .split(',')
            .map(str::trim)
            .any(|register| register == "pc");
        modeled_sp_write = true;
    } else if let Some(registers) = line
        .split_once('{')
        .and_then(|(_, registers)| registers.split_once('}'))
        .map(|(registers, _)| registers)
        && (matches_thumb_mnemonic_stem(mnemonic, &["pop", "vpop"])
            || (fields.get(mnemonic_index + 1) == Some(&"sp!,")
                && matches_thumb_mnemonic_stem(mnemonic, &["ldm", "ldmia", "ldmfd", "vldmia"])))
    {
        // Predicated pop / load-multiple releases SP only on the active IT-block path;
        // its register list already passed the `sp` check above.
        predicated_pop_bytes += saved_register_bytes(registers);
        if registers
            .split(',')
            .map(str::trim)
            .any(|register| register == "pc")
        {
            predicated_terminates = true;
        }
        modeled_sp_write = true;
    }

    if (mnemonic.starts_with("ldr")
        || mnemonic.starts_with("vldr")
        || mnemonic.starts_with("str")
        || mnemonic.starts_with("vstr"))
        && let Some((before_sp, after_sp)) = line.split_once("[sp],")
        && let Some(imm_token) = after_sp.split_whitespace().next()
    {
        modeled_sp_write = true;
        let token = imm_token.trim_end_matches(',');
        match parse_signed_stack_immediate(token)? {
            Some(SignedStackImmediate::Push(bytes)) => {
                push_bytes += bytes;
            }
            Some(SignedStackImmediate::Pop(bytes)) => {
                let loads_pc = mnemonic.starts_with("ldr")
                    && before_sp
                        .split_whitespace()
                        .last()
                        .is_some_and(|tok| tok.trim_end_matches(',') == "pc");
                if ["ldr", "ldr.w", "ldrd", "str", "str.w", "strd"].contains(&mnemonic) {
                    pop_bytes += bytes;
                    if loads_pc {
                        pops_pc = true;
                    }
                } else if matches_thumb_mnemonic_stem(mnemonic, &["ldr", "ldrd", "str", "strd"]) {
                    predicated_pop_bytes += bytes;
                    if loads_pc {
                        predicated_terminates = true;
                    }
                }
            }
            None => {
                return Err(BuildError(format!(
                    "unsupported dynamic stack adjustment in {function_name}: `{}`",
                    line.trim()
                )));
            }
        }
    }

    let first_operand = fields.get(mnemonic_index + 1).copied();
    if !modeled_sp_write
        && (first_operand == Some("sp!,")
            || (first_operand == Some("sp,") && !is_read_only_sp_mnemonic(mnemonic)))
    {
        return Err(BuildError(format!(
            "unsupported unmodeled stack-pointer write in {function_name}: `{}`",
            line.trim()
        )));
    }

    let base_mnemonic = strip_thumb_width_suffix(mnemonic);
    let table_dispatch = match base_mnemonic {
        "tbb" | "tbh" => {
            if !line.contains("[pc,") {
                return Err(BuildError(format!(
                    "unsupported non-PC jump table in {function_name}: `{}`",
                    line.trim()
                )));
            }
            Some(if base_mnemonic == "tbb" {
                TableDispatchKind::Byte
            } else {
                TableDispatchKind::Halfword
            })
        }
        _ => None,
    };

    let branch = if let Some(is_tail_branch) = is_branch_mnemonic(mnemonic)
        && let (Some(start), Some(end)) = (line.find('<'), line.rfind('>'))
        && start < end
    {
        let target_address_index = if ["cbz", "cbnz"].contains(&base_mnemonic) {
            mnemonic_index + 2
        } else {
            mnemonic_index + 1
        };
        let target_address = fields
            .get(target_address_index)
            .and_then(|value| u64::from_str_radix(value, 16).ok());
        Some(ParsedBranch {
            is_tail_branch,
            target_address,
            raw_target: line[start + 1..end].to_owned(),
        })
    } else {
        None
    };

    // Any unconditional `bx` (including indirect tail calls like `bx r3` / `bx ip`)
    // terminates the current basic block; predicated `bxeq`/`bxne` terminate only
    // their active IT-block path.
    let is_unconditional_bx = base_mnemonic == "bx";
    let is_predicated_bx = !is_unconditional_bx && matches_thumb_mnemonic_stem(mnemonic, &["bx"]);
    let is_predicated_tail_branch = branch.as_ref().is_some_and(|b| b.is_tail_branch);
    let terminates_block = pops_pc
        || is_unconditional_bx
        || is_unconditional_branch(mnemonic)
        || table_dispatch.is_some();
    predicated_terminates |= is_predicated_bx || is_predicated_tail_branch;

    Ok(Some(ParsedInstruction {
        address,
        push_bytes,
        pop_bytes,
        predicated_pop_bytes,
        predicated_terminates,
        terminates_block,
        is_data: false,
        it_mask: None,
        branch,
        table_dispatch,
        data_bytes: Vec::new(),
    }))
}

fn resolve_table_dispatch_targets(
    function_name: &str,
    idx: usize,
    instructions: &[ParsedInstruction],
    addr_to_idx: &HashMap<u64, usize>,
    kind: TableDispatchKind,
) -> Result<Vec<usize>, BuildError> {
    let tbb_addr = instructions[idx].address.ok_or_else(|| {
        BuildError(format!(
            "missing instruction address for jump table in `{function_name}`"
        ))
    })?;
    let table_base = tbb_addr + 4;
    let mut table_bytes = Vec::new();
    let mut expected_addr = table_base;
    for insn in instructions.iter().skip(idx + 1) {
        if insn.data_bytes.is_empty() || insn.address != Some(expected_addr) {
            break;
        }
        expected_addr += u64::try_from(insn.data_bytes.len()).unwrap_or(0);
        table_bytes.extend_from_slice(&insn.data_bytes);
    }
    if table_bytes.is_empty() {
        return Err(BuildError(format!(
            "missing jump-table data bytes after dispatch at {tbb_addr:#x} in `{function_name}`"
        )));
    }
    let mut targets = Vec::new();
    match kind {
        TableDispatchKind::Byte => {
            for (pos, &delta) in table_bytes.iter().enumerate() {
                if delta == 0 && pos + 1 == table_bytes.len() {
                    // Odd-length `tbb` tables are zero-padded to maintain 2-byte alignment.
                    continue;
                }
                let target_addr = table_base + 2 * u64::from(delta);
                let target_idx = addr_to_idx.get(&target_addr).copied().ok_or_else(|| {
                    BuildError(format!(
                        "unresolved jump-table target {target_addr:#x} in `{function_name}`"
                    ))
                })?;
                if !targets.contains(&target_idx) {
                    targets.push(target_idx);
                }
            }
        }
        TableDispatchKind::Halfword => {
            let (entries, []) = table_bytes.as_chunks::<2>() else {
                return Err(BuildError(format!(
                    "misaligned `tbh` jump table at {tbb_addr:#x} in `{function_name}`"
                )));
            };
            for &chunk in entries {
                let delta = u16::from_le_bytes(chunk);
                let target_addr = table_base + 2 * u64::from(delta);
                let target_idx = addr_to_idx.get(&target_addr).copied().ok_or_else(|| {
                    BuildError(format!(
                        "unresolved jump-table target {target_addr:#x} in `{function_name}`"
                    ))
                })?;
                if !targets.contains(&target_idx) {
                    targets.push(target_idx);
                }
            }
        }
    }
    Ok(targets)
}

fn classify_branch<'a>(
    function_name: &str,
    function_address: Option<u64>,
    addr_to_idx: &HashMap<u64, usize>,
    branch: &'a ParsedBranch,
) -> BranchEdge<'a> {
    let (callee, symbol_offset) = match branch.raw_target.split_once("+0x") {
        Some((name, hex)) => (name, u64::from_str_radix(hex, 16).ok()),
        None => (branch.raw_target.as_str(), None),
    };
    let entry_address = match symbol_offset {
        Some(offset) => branch
            .target_address
            .and_then(|addr| addr.checked_sub(offset)),
        None => branch.target_address,
    };
    if !branch.is_tail_branch {
        return BranchEdge::External {
            entry_address,
            target_address: branch.target_address,
            name: callee,
        };
    }
    if let Some(target_idx) = branch
        .target_address
        .and_then(|addr| addr_to_idx.get(&addr).copied())
    {
        return BranchEdge::Intra(Some(target_idx));
    }
    if callee == function_name
        && symbol_offset.is_some()
        && (entry_address.is_none() || entry_address == function_address)
    {
        return BranchEdge::Intra(None);
    }
    if callee == function_name
        && (branch.target_address.is_none() || branch.target_address == function_address)
    {
        return BranchEdge::Intra(Some(0));
    }
    BranchEdge::External {
        entry_address,
        target_address: branch.target_address,
        name: callee,
    }
}

fn relax_cfg_depth(
    function_name: &str,
    depth_in: &mut [Option<usize>],
    relax_counts: &mut [usize],
    queue: &mut VecDeque<usize>,
    max_relaxations: usize,
    target: usize,
    new_depth: usize,
) -> Result<(), BuildError> {
    let should_update = match depth_in[target] {
        None => true,
        Some(existing) => new_depth > existing,
    };
    if should_update {
        if depth_in[target].is_some() {
            relax_counts[target] += 1;
            if relax_counts[target] > max_relaxations {
                return Err(BuildError(format!(
                    "unbounded intra-function stack growth in `{function_name}`"
                )));
            }
        }
        depth_in[target] = Some(new_depth);
        queue.push_back(target);
    }
    Ok(())
}

fn solve_function_stack_cfg_from(
    function_name: &str,
    function_address: Option<u64>,
    instructions: &[ParsedInstruction],
    start_idx: usize,
) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
    if instructions.is_empty() || start_idx >= instructions.len() {
        return Ok((0, Vec::new()));
    }
    let count = instructions.len();
    let mut addr_to_idx = HashMap::with_capacity(count);
    for (idx, insn) in instructions.iter().enumerate() {
        if let Some(addr) = insn.address {
            addr_to_idx.entry(addr).or_insert(idx);
        }
    }
    let edges: Vec<Option<BranchEdge<'_>>> = instructions
        .iter()
        .map(|insn| {
            insn.branch.as_ref().map(|branch| {
                classify_branch(function_name, function_address, &addr_to_idx, branch)
            })
        })
        .collect();
    let table_edges: Vec<Vec<usize>> = instructions
        .iter()
        .enumerate()
        .map(|(idx, insn)| match insn.table_dispatch {
            Some(kind) => {
                resolve_table_dispatch_targets(function_name, idx, instructions, &addr_to_idx, kind)
            }
            None => Ok(Vec::new()),
        })
        .collect::<Result<Vec<_>, _>>()?;

    let mut depth_in: Vec<Option<usize>> = vec![None; count];
    let mut it_active_depth: Vec<Option<usize>> = vec![None; count];
    let mut it_interior = vec![false; count];
    let mut relax_counts = vec![0usize; count];
    let mut queue = VecDeque::new();
    let max_relaxations = count.saturating_mul(4).max(32);

    depth_in[start_idx] = Some(0);
    queue.push_back(start_idx);
    let mut max_stack = 0usize;

    loop {
        while let Some(idx) = queue.pop_front() {
            let entry_depth = depth_in[idx].unwrap_or(0);
            if let Some(mask) = instructions[idx].it_mask {
                let mut then_depth = Some(entry_depth);
                let mut else_depth = Some(entry_depth);
                let mut end_idx = idx + 1;
                for (slot_idx, &is_then) in mask.slots.iter().take(mask.len).enumerate() {
                    let cur = idx + 1 + slot_idx;
                    if cur >= count || instructions[cur].is_data {
                        break;
                    }
                    it_interior[cur] = true;
                    end_idx = cur + 1;
                    let active = if is_then {
                        &mut then_depth
                    } else {
                        &mut else_depth
                    };
                    if let Some(cur_depth) = *active {
                        let after_push = cur_depth.saturating_add(instructions[cur].push_bytes);
                        max_stack = max_stack.max(after_push);
                        it_active_depth[cur] = Some(
                            it_active_depth[cur].map_or(cur_depth, |prev| prev.max(cur_depth)),
                        );
                        let pop = instructions[cur]
                            .pop_bytes
                            .saturating_add(instructions[cur].predicated_pop_bytes);
                        let after_pop = after_push.saturating_sub(pop);
                        if let Some(BranchEdge::Intra(Some(target_idx))) = &edges[cur] {
                            relax_cfg_depth(
                                function_name,
                                &mut depth_in,
                                &mut relax_counts,
                                &mut queue,
                                max_relaxations,
                                *target_idx,
                                after_pop,
                            )?;
                        }
                        for &target_idx in &table_edges[cur] {
                            relax_cfg_depth(
                                function_name,
                                &mut depth_in,
                                &mut relax_counts,
                                &mut queue,
                                max_relaxations,
                                target_idx,
                                after_pop,
                            )?;
                        }
                        if instructions[cur].terminates_block
                            || instructions[cur].predicated_terminates
                        {
                            *active = None;
                        } else {
                            *active = Some(after_pop);
                        }
                    }
                }
                if end_idx < count {
                    if let Some(depth) = then_depth {
                        relax_cfg_depth(
                            function_name,
                            &mut depth_in,
                            &mut relax_counts,
                            &mut queue,
                            max_relaxations,
                            end_idx,
                            depth,
                        )?;
                    }
                    if let Some(depth) = else_depth {
                        relax_cfg_depth(
                            function_name,
                            &mut depth_in,
                            &mut relax_counts,
                            &mut queue,
                            max_relaxations,
                            end_idx,
                            depth,
                        )?;
                    }
                }
                continue;
            }

            let after_push = entry_depth.saturating_add(instructions[idx].push_bytes);
            max_stack = max_stack.max(after_push);
            let depth_out = after_push.saturating_sub(instructions[idx].pop_bytes);

            if let Some(BranchEdge::Intra(Some(target_idx))) = &edges[idx] {
                relax_cfg_depth(
                    function_name,
                    &mut depth_in,
                    &mut relax_counts,
                    &mut queue,
                    max_relaxations,
                    *target_idx,
                    depth_out,
                )?;
            }
            for &target_idx in &table_edges[idx] {
                relax_cfg_depth(
                    function_name,
                    &mut depth_in,
                    &mut relax_counts,
                    &mut queue,
                    max_relaxations,
                    target_idx,
                    depth_out,
                )?;
            }
            if !instructions[idx].terminates_block && idx + 1 < count {
                relax_cfg_depth(
                    function_name,
                    &mut depth_in,
                    &mut relax_counts,
                    &mut queue,
                    max_relaxations,
                    idx + 1,
                    depth_out,
                )?;
            }
        }

        // Preserve conservative accounting for indirect jump-table blocks or detached
        // basic blocks when analyzing a full function entry (`start_idx == 0`).
        // Mid-function cross-symbol entries must not pull in unreachable prologue blocks.
        if start_idx == 0
            && let Some(unreached) = depth_in.iter().enumerate().position(|(idx, depth)| {
                depth.is_none() && !instructions[idx].is_data && !it_interior[idx]
            })
        {
            depth_in[unreached] = Some(max_stack);
            queue.push_back(unreached);
        } else {
            break;
        }
    }

    let mut stack_bytes = 0usize;
    let mut callees = Vec::new();
    for (idx, edge) in edges.into_iter().enumerate() {
        let effective_in = depth_in[idx].into_iter().chain(it_active_depth[idx]).max();
        let Some(entry_depth) = effective_in else {
            continue;
        };
        let live_stack_bytes = entry_depth.saturating_add(instructions[idx].push_bytes);
        stack_bytes = stack_bytes.max(live_stack_bytes);
        if let Some(BranchEdge::External {
            entry_address,
            target_address,
            name,
        }) = edge
        {
            callees.push(DisassembledCallee {
                live_stack_bytes,
                entry_address,
                target_address,
                name: name.to_owned(),
            });
        }
    }

    Ok((stack_bytes, callees))
}

fn finalize_disassembled_function(function: FunctionBuilder) -> DisassembledFunction {
    if let Some(error) = function.parse_error {
        return DisassembledFunction::Unparsed(UnparsedFunction {
            address: function.address,
            name: function.name,
            error,
        });
    }
    match solve_function_stack_cfg_from(&function.name, function.address, &function.instructions, 0)
    {
        Ok((stack_bytes, callees)) => DisassembledFunction::Parsed(ParsedFunction {
            address: function.address,
            name: function.name,
            instructions: function.instructions,
            stack_bytes,
            callees,
        }),
        Err(BuildError(error)) => DisassembledFunction::Unparsed(UnparsedFunction {
            address: function.address,
            name: function.name,
            error,
        }),
    }
}

pub(super) fn disassembled_functions(report: &str) -> Vec<DisassembledFunction> {
    let mut functions = Vec::new();
    let mut current: Option<FunctionBuilder> = None;

    for line in report.lines() {
        let line = line.trim_end();
        if let Some((address, name)) = line.split_once(" <")
            && !address.is_empty()
            && address
                .chars()
                .all(|character| character.is_ascii_hexdigit())
            && let Some(name) = name.strip_suffix(">:")
        {
            if let Some(prev) = current.take() {
                functions.push(finalize_disassembled_function(prev));
            }
            current = Some(FunctionBuilder {
                address: u64::from_str_radix(address, 16).ok(),
                name: name.to_owned(),
                ..FunctionBuilder::default()
            });
            continue;
        }

        let Some(function) = current.as_mut() else {
            continue;
        };
        if function.parse_error.is_some() {
            continue;
        }
        match parse_instruction_line(&function.name, line) {
            Ok(Some(parsed)) => function.instructions.push(parsed),
            Ok(None) => {}
            Err(BuildError(error)) => {
                function.parse_error = Some(error);
            }
        }
    }

    if let Some(last) = current {
        functions.push(finalize_disassembled_function(last));
    }

    functions
}

fn strip_rust_symbol_hash(name: &str) -> &str {
    if let Some((stem, hash)) = name.rsplit_once("::h")
        && hash.len() == 16
        && hash.bytes().all(|byte| byte.is_ascii_hexdigit())
    {
        stem
    } else {
        name
    }
}

type CallNode = (usize, usize);

struct NodeSummary {
    stack_bytes: usize,
    callees: Vec<DisassembledCallee>,
}

#[derive(Default)]
pub(super) struct StackAuditCache {
    memo: HashMap<CallNode, usize>,
    sub_entries: HashMap<CallNode, Result<NodeSummary, String>>,
}

impl StackAuditCache {
    fn node_summary(
        &mut self,
        node: CallNode,
        functions: &[DisassembledFunction],
    ) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
        let Some(function) = functions.get(node.0) else {
            return Ok((0, Vec::new()));
        };
        let parsed = match function {
            DisassembledFunction::Parsed(parsed) => parsed,
            DisassembledFunction::Unparsed(unparsed) => {
                return Err(BuildError(unparsed.error.clone()));
            }
        };
        if node.1 == 0 {
            return Ok((parsed.stack_bytes, parsed.callees.clone()));
        }
        let cached = self.sub_entries.entry(node).or_insert_with(|| {
            solve_function_stack_cfg_from(
                &parsed.name,
                parsed.address,
                &parsed.instructions,
                node.1,
            )
            .map(|(stack_bytes, callees)| NodeSummary {
                stack_bytes,
                callees,
            })
            .map_err(|BuildError(err)| err)
        });
        match cached {
            Ok(summary) => Ok((summary.stack_bytes, summary.callees.clone())),
            Err(error) => Err(BuildError(error.clone())),
        }
    }

    fn resolve_callee(
        callee: &DisassembledCallee,
        functions: &[DisassembledFunction],
    ) -> Option<CallNode> {
        let target_fn_idx = callee
            .entry_address
            .and_then(|addr| {
                functions
                    .iter()
                    .position(|candidate| candidate.address() == Some(addr))
            })
            .or_else(|| {
                callee.target_address.and_then(|addr| {
                    functions.iter().position(|candidate| {
                        candidate
                            .instructions()
                            .iter()
                            .any(|insn| insn.address == Some(addr))
                    })
                })
            })
            .or_else(|| {
                functions
                    .iter()
                    .position(|candidate| candidate.name() == callee.name)
            })?;
        let target_fn = &functions[target_fn_idx];
        let start_idx = callee
            .target_address
            .filter(|&addr| Some(addr) != target_fn.address())
            .and_then(|addr| {
                target_fn
                    .instructions()
                    .iter()
                    .position(|insn| insn.address == Some(addr))
            })
            .unwrap_or(0);
        Some((target_fn_idx, start_idx))
    }

    pub(super) fn stack_through_index(
        &mut self,
        root_fn: usize,
        functions: &[DisassembledFunction],
    ) -> Result<usize, BuildError> {
        let root = (root_fn, 0);
        if let Some(&cached) = self.memo.get(&root) {
            return Ok(cached);
        }

        struct TarjanState {
            next_index: usize,
            indices: HashMap<CallNode, usize>,
            lowlink: HashMap<CallNode, usize>,
            stack: Vec<CallNode>,
            on_stack: std::collections::HashSet<CallNode>,
            summaries: HashMap<CallNode, (usize, Vec<(usize, CallNode)>)>,
        }

        fn strongconnect(
            v: CallNode,
            functions: &[DisassembledFunction],
            cache: &mut StackAuditCache,
            state: &mut TarjanState,
        ) -> Result<(), BuildError> {
            let idx = state.next_index;
            state.next_index += 1;
            state.indices.insert(v, idx);
            state.lowlink.insert(v, idx);
            state.stack.push(v);
            state.on_stack.insert(v);

            let (local_stack, raw_callees) = cache.node_summary(v, functions)?;
            let mut resolved_edges = Vec::with_capacity(raw_callees.len());
            for callee in &raw_callees {
                if let Some(target) = StackAuditCache::resolve_callee(callee, functions) {
                    resolved_edges.push((callee.live_stack_bytes, target));
                }
            }

            for &(_, target) in &resolved_edges {
                if cache.memo.contains_key(&target) {
                    continue;
                }
                if !state.indices.contains_key(&target) {
                    strongconnect(target, functions, cache, state)?;
                    if let Some(&target_low) = state.lowlink.get(&target)
                        && let Some(v_low) = state.lowlink.get_mut(&v)
                    {
                        *v_low = (*v_low).min(target_low);
                    }
                } else if state.on_stack.contains(&target)
                    && let Some(&target_idx) = state.indices.get(&target)
                    && let Some(v_low) = state.lowlink.get_mut(&v)
                {
                    *v_low = (*v_low).min(target_idx);
                }
            }

            state.summaries.insert(v, (local_stack, resolved_edges));

            if state.indices.contains_key(&v)
                && state.lowlink.get(&v).copied() == state.indices.get(&v).copied()
            {
                let mut scc_members = Vec::new();
                while let Some(member) = state.stack.pop() {
                    state.on_stack.remove(&member);
                    scc_members.push(member);
                    if member == v {
                        break;
                    }
                }
                let scc_set: std::collections::HashSet<CallNode> =
                    scc_members.iter().copied().collect();
                let mut scc_max = 0usize;
                for &member in &scc_members {
                    let Some((member_stack, edges)) = state.summaries.get(&member) else {
                        continue;
                    };
                    scc_max = scc_max.max(*member_stack);
                    for &(edge_live, target) in edges {
                        if scc_set.contains(&target) {
                            if edge_live > 0 {
                                let name = functions
                                    .get(member.0)
                                    .map_or("<unknown>", DisassembledFunction::name);
                                return Err(BuildError(format!(
                                    "recursive call cycle through `{name}` adds {edge_live} bytes of stack per iteration"
                                )));
                            }
                        } else {
                            let target_stack = cache.memo.get(&target).copied().unwrap_or(0);
                            scc_max = scc_max.max(edge_live.saturating_add(target_stack));
                        }
                    }
                }
                for member in scc_members {
                    cache.memo.insert(member, scc_max);
                }
            }
            Ok(())
        }

        let mut tarjan = TarjanState {
            next_index: 0,
            indices: HashMap::new(),
            lowlink: HashMap::new(),
            stack: Vec::new(),
            on_stack: std::collections::HashSet::new(),
            summaries: HashMap::new(),
        };
        strongconnect(root, functions, self, &mut tarjan)?;
        Ok(self.memo.get(&root).copied().unwrap_or(0))
    }
}

fn find_function_by_audit_addr(
    functions: &[DisassembledFunction],
    func_addr: u32,
) -> Result<usize, BuildError> {
    let target = u64::from(func_addr);
    functions
        .iter()
        .position(|function| function.address() == Some(target))
        .ok_or_else(|| {
            BuildError(format!(
                "stack-audit record references missing function at address {func_addr:#x}"
            ))
        })
}

#[cfg(test)]
pub(super) fn validate_loader_init_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_loader_init_stack_functions(&functions, &mut cache)
}

pub(super) fn validate_loader_init_stack_functions(
    functions: &[DisassembledFunction],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut checked = false;
    for (index, initializer) in functions
        .iter()
        .enumerate()
        .filter(|(_, function)| ["init", "package_lib_init"].contains(&function.name()))
    {
        checked = true;
        let parsed = match initializer {
            DisassembledFunction::Parsed(parsed) => parsed,
            DisassembledFunction::Unparsed(unparsed) => {
                return Err(BuildError(unparsed.error.clone()));
            }
        };
        if parsed.stack_bytes > LOADER_INIT_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} uses {} bytes of stack; VESC native library init permits at most the {LOADER_INIT_STACK_BUDGET}-byte package budget within its {VESC_EVALUATOR_USABLE_STACK_BYTES} bytes of usable stack",
                parsed.name, parsed.stack_bytes,
            )));
        }

        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > LOADER_INIT_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack, exceeding the {LOADER_INIT_STACK_BUDGET}-byte package init budget ({VESC_EVALUATOR_FIRMWARE_STACK_RESERVE_BYTES} bytes reserved for LispBM within VESC's {VESC_EVALUATOR_USABLE_STACK_BYTES}-byte eval_thread_wa)",
                parsed.name,
            )));
        }
    }

    if !checked {
        return Err(BuildError(
            "could not find native init entrypoint in loader disassembly".to_owned(),
        ));
    }
    Ok(())
}

#[cfg(test)]
pub(super) fn validate_app_data_callback_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_app_data_callback_stack_functions(&functions, &[], &mut cache)
}

pub(super) fn validate_app_data_callback_stack_functions(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut indices = BTreeSet::new();
    for record in audit_records {
        if record.kind == ElfStackAuditKind::PacketCallback {
            indices.insert(find_function_by_audit_addr(functions, record.func_addr)?);
        }
    }
    for (index, function) in functions.iter().enumerate() {
        let stem = strip_rust_symbol_hash(function.name());
        if stem.ends_with("app_data_callback")
            || stem.ends_with("custom_config_set")
            || stem.ends_with("custom_config_get")
        {
            indices.insert(index);
        }
    }
    for index in indices {
        let callback = &functions[index];
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        report_stack(callback, call_chain_bytes, APP_DATA_CALLBACK_STACK_BUDGET);
        if call_chain_bytes > APP_DATA_CALLBACK_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack; cargo-vescpkg permits at most {APP_DATA_CALLBACK_STACK_BUDGET} package bytes so {VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES} bytes remain within VESC's {VESC_PACKET_THREAD_STACK_BYTES}-byte UART/USB packet thread",
                callback.name(),
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
pub(super) fn validate_imu_callback_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_imu_callback_stack_functions(&functions, &[], &mut cache)
}

pub(super) fn validate_imu_callback_stack_functions(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut indices = BTreeSet::new();
    for record in audit_records {
        if record.kind == ElfStackAuditKind::ImuCallback {
            indices.insert(find_function_by_audit_addr(functions, record.func_addr)?);
        }
    }
    for (index, function) in functions.iter().enumerate() {
        if strip_rust_symbol_hash(function.name()).ends_with("imu_read_callback") {
            indices.insert(index);
        }
    }
    for index in indices {
        let callback = &functions[index];
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        report_stack(callback, call_chain_bytes, VESC_IMU_CALLBACK_STACK_BUDGET);
        if call_chain_bytes > VESC_IMU_CALLBACK_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding cargo-vescpkg's {VESC_IMU_CALLBACK_STACK_BUDGET}-byte IMU callback budget; {VESC_IMU_FIRMWARE_STACK_RESERVE_BYTES} bytes remain within VESC's {VESC_IMU_THREAD_STACK_BYTES}-byte IMU thread",
                callback.name(),
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
pub(super) fn validate_firmware_thread_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_firmware_thread_stack_functions(&functions, &[], false, &mut cache)
}

pub(super) fn validate_firmware_thread_stack_functions(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    require_thread_audit: bool,
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    let mut audited_indices = BTreeSet::new();
    for record in audit_records {
        let ElfStackAuditKind::ThreadSpawn { working_area_bytes } = record.kind else {
            continue;
        };
        let index = find_function_by_audit_addr(functions, record.func_addr)?;
        let thread = &functions[index];
        let working_area = usize::try_from(working_area_bytes)
            .map_err(|_| BuildError("thread working area exceeds usize".to_owned()))?;
        let usable_budget = working_area
            .checked_sub(F407_THREAD_OVERHEAD_BYTES)
            .ok_or_else(|| {
                BuildError(format!(
                    "{} declares a {working_area_bytes}-byte working area below the {F407_THREAD_OVERHEAD_BYTES}-byte ChibiOS overhead",
                    thread.name()
                ))
            })?;
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        report_stack(thread, call_chain_bytes, usable_budget);
        if call_chain_bytes > usable_budget {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding its {usable_budget}-byte usable stack budget ({working_area_bytes}-byte working area minus {F407_THREAD_OVERHEAD_BYTES}-byte ChibiOS overhead)",
                thread.name(),
            )));
        }
        audited_indices.insert(index);
    }

    for (index, thread) in functions.iter().enumerate().filter(|(idx, function)| {
        !audited_indices.contains(idx) && function.name().contains("firmware_thread_entry")
    }) {
        if require_thread_audit {
            return Err(BuildError(format!(
                "firmware thread entrypoint `{}` is missing a `.vescpkg.stack_audit` ThreadSpawn record",
                thread.name()
            )));
        }
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > FIRMWARE_THREAD_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of package stack, exceeding cargo-vescpkg's {FIRMWARE_THREAD_STACK_BUDGET}-byte spawned thread budget",
                thread.name(),
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
pub(super) fn validate_lbm_extension_stack_report(report: &str) -> Result<(), BuildError> {
    let functions = disassembled_functions(report);
    let mut cache = StackAuditCache::default();
    validate_lbm_extension_stack_functions(&functions, &mut cache)
}

pub(super) fn validate_lbm_extension_stack_functions(
    functions: &[DisassembledFunction],
    cache: &mut StackAuditCache,
) -> Result<(), BuildError> {
    for (index, extension) in functions
        .iter()
        .enumerate()
        .filter(|(_, function)| function.name().contains("lbm_extension_handler"))
    {
        let call_chain_bytes = cache.stack_through_index(index, functions)?;
        if call_chain_bytes > LOADER_INIT_STACK_BUDGET {
            return Err(BuildError(format!(
                "{} call chain uses {call_chain_bytes} bytes of stack, exceeding the {LOADER_INIT_STACK_BUDGET}-byte LispBM extension budget within VESC's {VESC_EVALUATOR_USABLE_STACK_BYTES}-byte eval_thread_wa",
                extension.name(),
            )));
        }
    }
    Ok(())
}
