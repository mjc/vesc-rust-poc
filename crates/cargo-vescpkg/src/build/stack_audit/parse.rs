//! ARM Thumb disassembly parser for stack-usage auditing.

use super::super::BuildError;

const THUMB_COND_CODES: &[&str] = &[
    "eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le",
];

const UNCONDITIONAL_SP_MEM_MNEMONICS: &[&str] = &["ldr", "ldr.w", "ldrd", "str", "str.w", "strd"];
const SP_ADD_MNEMONICS: &[&str] = &["add", "add.n", "add.w", "adds", "adds.n", "adds.w", "addw"];
const LDM_POP_MNEMONICS: &[&str] = &["ldmia", "ldmia.n", "ldmia.w", "ldmfd", "ldmfd.n", "ldmfd.w"];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum BranchKind {
    Call,
    Branch,
}

#[derive(Debug, Clone)]
pub(super) struct ParsedBranch {
    pub(super) kind: BranchKind,
    pub(super) target_address: Option<u64>,
    pub(super) raw_target: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum TableDispatchKind {
    Byte,
    Halfword,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ItSlot {
    Then,
    Else,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct ItMask {
    slots: [ItSlot; 4],
    len: usize,
}

impl ItMask {
    pub(super) fn slots(&self) -> &[ItSlot] {
        &self.slots[..self.len]
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct DataDirective {
    bytes: [u8; 4],
    len: u8,
}

impl DataDirective {
    fn from_bytes(src: &[u8]) -> Self {
        let mut bytes = [0u8; 4];
        let len = src.len().min(4);
        bytes[..len].copy_from_slice(&src[..len]);
        #[allow(
            clippy::cast_possible_truncation,
            reason = "len is bounded to at most 4 bytes"
        )]
        Self {
            bytes,
            len: len as u8,
        }
    }

    pub(super) fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct StackEffect {
    pub(super) push: usize,
    pub(super) pop: usize,
    pub(super) predicated_pop: usize,
}

#[derive(Debug, Clone)]
pub(super) struct OpInstruction {
    pub(super) stack: StackEffect,
    pub(super) terminates_block: bool,
    pub(super) predicated_terminates: bool,
    pub(super) branch: Option<ParsedBranch>,
    pub(super) table_dispatch: Option<TableDispatchKind>,
    pub(super) literal_pool_target: Option<u64>,
}

#[derive(Debug, Clone)]
pub(super) enum InstructionKind {
    Data(DataDirective),
    ItBlock(ItMask),
    Op(OpInstruction),
}

#[derive(Debug, Clone)]
pub(super) struct ParsedInstruction {
    pub(super) address: Option<u64>,
    pub(super) kind: InstructionKind,
}

impl ParsedInstruction {
    pub(super) const fn is_data(&self) -> bool {
        matches!(self.kind, InstructionKind::Data(_))
    }

    pub(super) fn data_bytes(&self) -> &[u8] {
        match &self.kind {
            InstructionKind::Data(data) => data.as_bytes(),
            InstructionKind::ItBlock(_) | InstructionKind::Op(_) => &[],
        }
    }

    pub(super) const fn as_op(&self) -> Option<&OpInstruction> {
        match &self.kind {
            InstructionKind::Op(op) => Some(op),
            InstructionKind::Data(_) | InstructionKind::ItBlock(_) => None,
        }
    }
}

#[derive(Default)]
struct SpParseOutcome {
    stack: StackEffect,
    pops_pc: bool,
    predicated_terminates: bool,
    modeled_sp_write: bool,
}

enum SignedStackImmediate {
    Push(usize),
    Pop(usize),
}

fn strip_thumb_width_suffix(mnemonic: &str) -> &str {
    mnemonic
        .strip_suffix(".w")
        .or_else(|| mnemonic.strip_suffix(".n"))
        .unwrap_or(mnemonic)
}

fn matches_thumb_mnemonic_stem(mnemonic: &str, stems: &[&str]) -> bool {
    let base = strip_thumb_width_suffix(mnemonic);
    stems.contains(&base)
        || THUMB_COND_CODES.iter().any(|cond| {
            base.strip_suffix(cond)
                .is_some_and(|stem| stems.contains(&stem))
        })
}

fn classify_branch_mnemonic(mnemonic: &str) -> Option<BranchKind> {
    let base = strip_thumb_width_suffix(mnemonic);
    if base == "bl"
        || base
            .strip_prefix("bl")
            .is_some_and(|cond| THUMB_COND_CODES.contains(&cond))
    {
        return Some(BranchKind::Call);
    }
    if ["b", "cbz", "cbnz"].contains(&base)
        || base
            .strip_prefix('b')
            .is_some_and(|cond| THUMB_COND_CODES.contains(&cond))
    {
        return Some(BranchKind::Branch);
    }
    None
}

fn is_unconditional_branch(mnemonic: &str) -> bool {
    ["b", "b.w", "b.n"].contains(&mnemonic)
}

fn is_read_only_sp_mnemonic(mnemonic: &str) -> bool {
    const READ_ONLY_STEMS: &[&str] = &[
        "cmp", "cmn", "tst", "teq", "str", "strb", "strh", "strd", "vstr", "stm", "stmdb", "stmia",
        "vstm", "vstmdb", "vstmia",
    ];
    matches_thumb_mnemonic_stem(mnemonic, READ_ONLY_STEMS)
}

fn instruction_mnemonic<'a>(fields: &[&'a str]) -> Option<(usize, &'a str)> {
    fields
        .iter()
        .enumerate()
        .skip(1)
        .find(|(_, field)| {
            !([2, 4, 8].contains(&field.len()) && field.bytes().all(|b| b.is_ascii_hexdigit()))
        })
        .map(|(index, &field)| (index, field))
}

fn extract_register_list(line: &str) -> Option<&str> {
    let (_, after_open) = line.split_once('{')?;
    let (registers, _) = after_open.split_once('}')?;
    Some(registers)
}

fn register_list_contains(registers: &str, needle: &str) -> bool {
    registers
        .split(',')
        .map(str::trim)
        .any(|register| register == needle)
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

fn parse_data_directive(mnemonic: &str, operand: Option<&str>) -> Option<DataDirective> {
    let hex = operand?.strip_prefix("0x")?;
    match mnemonic {
        ".byte" => u8::from_str_radix(hex, 16)
            .ok()
            .map(|v| DataDirective::from_bytes(&[v])),
        ".short" => u16::from_str_radix(hex, 16)
            .ok()
            .map(|v| DataDirective::from_bytes(&v.to_le_bytes())),
        ".word" => u32::from_str_radix(hex, 16)
            .ok()
            .map(|v| DataDirective::from_bytes(&v.to_le_bytes())),
        _ => None,
    }
}

fn parse_it_mask(mnemonic: &str) -> Option<ItMask> {
    let suffix = mnemonic.strip_prefix("it")?;
    if suffix.len() > 3 || !suffix.bytes().all(|byte| byte == b't' || byte == b'e') {
        return None;
    }
    let mut slots = [ItSlot::Else; 4];
    slots[0] = ItSlot::Then;
    for (slot, byte) in slots[1..].iter_mut().zip(suffix.bytes()) {
        *slot = if byte == b't' {
            ItSlot::Then
        } else {
            ItSlot::Else
        };
    }
    Some(ItMask {
        slots,
        len: 1 + suffix.len(),
    })
}

fn sp_immediate_operand<'a>(operands: &[&'a str]) -> Option<&'a str> {
    match operands {
        ["sp,", "sp,", operand, ..] => Some(*operand),
        ["sp,", operand, ..] if !operand.ends_with(',') => Some(*operand),
        _ => None,
    }
}

fn is_sp_mem_mnemonic(mnemonic: &str) -> bool {
    mnemonic.starts_with("str")
        || mnemonic.starts_with("vstr")
        || mnemonic.starts_with("ldr")
        || mnemonic.starts_with("vldr")
}

fn parse_sp_arithmetic(
    function_name: &str,
    line: &str,
    mnemonic: &str,
    operands: &[&str],
    outcome: &mut SpParseOutcome,
) -> Result<(), BuildError> {
    if !operands.starts_with(&["sp,"]) {
        return Ok(());
    }
    if mnemonic.starts_with("sub") {
        let Some(operand) = sp_immediate_operand(operands) else {
            return Err(BuildError(format!(
                "unsupported dynamic stack adjustment in {function_name}: `{}`",
                line.trim()
            )));
        };
        let Some(bytes) = parse_stack_immediate(operand)? else {
            return Err(BuildError(format!(
                "unsupported dynamic stack allocation in {function_name}: `{}`",
                line.trim()
            )));
        };
        outcome.stack.push += bytes;
        outcome.modeled_sp_write = true;
    } else if mnemonic.starts_with("add") {
        let Some(operand) = sp_immediate_operand(operands) else {
            return Err(BuildError(format!(
                "unsupported dynamic stack adjustment in {function_name}: `{}`",
                line.trim()
            )));
        };
        let Some(bytes) = parse_stack_immediate(operand)? else {
            return Err(BuildError(format!(
                "unsupported dynamic stack adjustment in {function_name}: `{}`",
                line.trim()
            )));
        };
        if SP_ADD_MNEMONICS.contains(&mnemonic) {
            outcome.stack.pop += bytes;
        } else if matches_thumb_mnemonic_stem(mnemonic, &["add", "adds", "addw"]) {
            outcome.stack.predicated_pop += bytes;
        }
        outcome.modeled_sp_write = true;
    }
    Ok(())
}

fn parse_sp_mem_writeback(
    function_name: &str,
    line: &str,
    mnemonic: &str,
    outcome: &mut SpParseOutcome,
) -> Result<(), BuildError> {
    if !is_sp_mem_mnemonic(mnemonic) {
        return Ok(());
    }
    // Pre-indexed: `str/ldr ..., [sp, #-imm]!`
    if let Some((_, bracket_rest)) = line.split_once("[sp,")
        && let Some((offset_str, _)) = bracket_rest.split_once("]!")
    {
        outcome.modeled_sp_write = true;
        match parse_signed_stack_immediate(offset_str)? {
            Some(SignedStackImmediate::Push(bytes)) => outcome.stack.push += bytes,
            Some(SignedStackImmediate::Pop(bytes)) => {
                if UNCONDITIONAL_SP_MEM_MNEMONICS.contains(&mnemonic) {
                    outcome.stack.pop += bytes;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["ldr", "ldrd", "str", "strd"]) {
                    outcome.stack.predicated_pop += bytes;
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
    // Post-indexed: `ldr/str ..., [sp], #imm`
    if let Some((before_sp, after_sp)) = line.split_once("[sp],")
        && let Some(imm_token) = after_sp.split_whitespace().next()
    {
        outcome.modeled_sp_write = true;
        let token = imm_token.trim_end_matches(',');
        match parse_signed_stack_immediate(token)? {
            Some(SignedStackImmediate::Push(bytes)) => outcome.stack.push += bytes,
            Some(SignedStackImmediate::Pop(bytes)) => {
                let loads_pc = mnemonic.starts_with("ldr")
                    && before_sp
                        .split_whitespace()
                        .last()
                        .is_some_and(|tok| tok.trim_end_matches(',') == "pc");
                if UNCONDITIONAL_SP_MEM_MNEMONICS.contains(&mnemonic) {
                    outcome.stack.pop += bytes;
                    outcome.pops_pc |= loads_pc;
                } else if matches_thumb_mnemonic_stem(mnemonic, &["ldr", "ldrd", "str", "strd"]) {
                    outcome.stack.predicated_pop += bytes;
                    outcome.predicated_terminates |= loads_pc;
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
    Ok(())
}

fn parse_register_list_sp_effect(
    function_name: &str,
    line: &str,
    mnemonic: &str,
    first_operand: Option<&str>,
    outcome: &mut SpParseOutcome,
) -> Result<(), BuildError> {
    let Some(registers) = extract_register_list(line) else {
        return Ok(());
    };
    let saves_registers = mnemonic.starts_with("push")
        || mnemonic.starts_with("vpush")
        || (mnemonic.starts_with("stmdb") && first_operand == Some("sp!,"));
    if saves_registers {
        outcome.stack.push += saved_register_bytes(registers);
        outcome.modeled_sp_write = true;
    }

    let restores_registers = ["pop", "pop.w", "vpop"].contains(&mnemonic)
        || (LDM_POP_MNEMONICS.contains(&mnemonic) && first_operand == Some("sp!,"));
    if (restores_registers || mnemonic.starts_with("ldm") || mnemonic.starts_with("pop"))
        && register_list_contains(registers, "sp")
    {
        return Err(BuildError(format!(
            "unsupported unmodeled stack-pointer write in {function_name}: `{}`",
            line.trim()
        )));
    }
    if restores_registers {
        outcome.stack.pop += saved_register_bytes(registers);
        outcome.pops_pc |= register_list_contains(registers, "pc");
        outcome.modeled_sp_write = true;
    } else if matches_thumb_mnemonic_stem(mnemonic, &["pop", "vpop"])
        || (first_operand == Some("sp!,")
            && matches_thumb_mnemonic_stem(mnemonic, &["ldm", "ldmia", "ldmfd", "vldmia"]))
    {
        outcome.stack.predicated_pop += saved_register_bytes(registers);
        outcome.predicated_terminates |= register_list_contains(registers, "pc");
        outcome.modeled_sp_write = true;
    }
    Ok(())
}

fn parse_table_dispatch(
    function_name: &str,
    line: &str,
    base_mnemonic: &str,
) -> Result<Option<TableDispatchKind>, BuildError> {
    match base_mnemonic {
        "tbb" | "tbh" => {
            if !line.contains("[pc,") {
                return Err(BuildError(format!(
                    "unsupported non-PC jump table in {function_name}: `{}`",
                    line.trim()
                )));
            }
            Ok(Some(if base_mnemonic == "tbb" {
                TableDispatchKind::Byte
            } else {
                TableDispatchKind::Halfword
            }))
        }
        _ => Ok(None),
    }
}

fn parse_literal_pool_target(line: &str, table_dispatch: Option<TableDispatchKind>) -> Option<u64> {
    if table_dispatch.is_some() || !line.contains("[pc,") {
        return None;
    }
    let comment = line.split_once('@')?.1.trim_start();
    let token = comment
        .strip_prefix('(')
        .unwrap_or(comment)
        .split(|ch: char| ch.is_whitespace() || ch == ')')
        .next()?;
    let hex = token
        .strip_prefix("0x")
        .or_else(|| token.strip_prefix("0X"))
        .unwrap_or(token);
    u64::from_str_radix(hex, 16).ok()
}

fn parse_branch(
    line: &str,
    fields: &[&str],
    mnemonic: &str,
    mnemonic_index: usize,
    base_mnemonic: &str,
) -> Option<ParsedBranch> {
    let kind = classify_branch_mnemonic(mnemonic)?;
    let (start, end) = (line.find('<')?, line.rfind('>')?);
    if start >= end {
        return None;
    }
    let target_address_index = if ["cbz", "cbnz"].contains(&base_mnemonic) {
        mnemonic_index + 2
    } else {
        mnemonic_index + 1
    };
    let target_address = fields
        .get(target_address_index)
        .and_then(|value| u64::from_str_radix(value, 16).ok());
    Some(ParsedBranch {
        kind,
        target_address,
        raw_target: line[start + 1..end].to_owned(),
    })
}

pub(super) fn parse_instruction_line(
    function_name: &str,
    line: &str,
) -> Result<Option<ParsedInstruction>, BuildError> {
    let fields: Vec<&str> = line.split_whitespace().collect();
    let Some((mnemonic_index, mnemonic)) = instruction_mnemonic(&fields) else {
        return Ok(None);
    };
    let address = fields
        .first()
        .and_then(|field| field.strip_suffix(':'))
        .and_then(|hex| u64::from_str_radix(hex, 16).ok());

    if [".byte", ".short", ".word"].contains(&mnemonic) {
        let data = parse_data_directive(mnemonic, fields.get(mnemonic_index + 1).copied())
            .unwrap_or_default();
        return Ok(Some(ParsedInstruction {
            address,
            kind: InstructionKind::Data(data),
        }));
    }

    if let Some(it_mask) = parse_it_mask(mnemonic) {
        return Ok(Some(ParsedInstruction {
            address,
            kind: InstructionKind::ItBlock(it_mask),
        }));
    }

    let operands = fields.get(mnemonic_index + 1..).unwrap_or(&[]);
    let first_operand = operands.first().copied();
    let mut sp = SpParseOutcome::default();
    parse_register_list_sp_effect(function_name, line, mnemonic, first_operand, &mut sp)?;
    parse_sp_mem_writeback(function_name, line, mnemonic, &mut sp)?;
    parse_sp_arithmetic(function_name, line, mnemonic, operands, &mut sp)?;

    if !sp.modeled_sp_write
        && (first_operand == Some("sp!,")
            || (first_operand == Some("sp,") && !is_read_only_sp_mnemonic(mnemonic)))
    {
        return Err(BuildError(format!(
            "unsupported unmodeled stack-pointer write in {function_name}: `{}`",
            line.trim()
        )));
    }

    let base_mnemonic = strip_thumb_width_suffix(mnemonic);
    let table_dispatch = parse_table_dispatch(function_name, line, base_mnemonic)?;
    let literal_pool_target = parse_literal_pool_target(line, table_dispatch);
    let branch = parse_branch(line, &fields, mnemonic, mnemonic_index, base_mnemonic);

    // Any unconditional `bx` (including indirect tail calls like `bx r3` / `bx ip`)
    // terminates the current basic block; predicated `bxeq`/`bxne` terminate only
    // their active IT-block path.
    let is_unconditional_bx = base_mnemonic == "bx";
    let is_predicated_bx = !is_unconditional_bx && matches_thumb_mnemonic_stem(mnemonic, &["bx"]);
    let is_predicated_tail_branch = branch
        .as_ref()
        .is_some_and(|b| b.kind == BranchKind::Branch);
    let terminates_block = sp.pops_pc
        || is_unconditional_bx
        || is_unconditional_branch(mnemonic)
        || table_dispatch.is_some();
    let predicated_terminates =
        sp.predicated_terminates || is_predicated_bx || is_predicated_tail_branch;

    Ok(Some(ParsedInstruction {
        address,
        kind: InstructionKind::Op(OpInstruction {
            stack: sp.stack,
            terminates_block,
            predicated_terminates,
            branch,
            table_dispatch,
            literal_pool_target,
        }),
    }))
}
