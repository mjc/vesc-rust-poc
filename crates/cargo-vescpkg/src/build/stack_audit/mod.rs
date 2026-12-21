//! Static stack-usage auditing for ARM Thumb VESC native packages.

use std::collections::BTreeSet;

use super::BuildError;
use crate::elf_audit::{ElfStackAuditKind, ElfStackAuditRecord};

mod call_graph;
mod cfg;
mod parse;

pub(super) use call_graph::StackAuditCache;
use cfg::solve_function_stack_cfg_from;
use parse::{ParsedInstruction, parse_instruction_line};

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
    instructions: Vec<ParsedInstruction>,
    pub(super) stack_bytes: usize,
    callees: Vec<DisassembledCallee>,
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

fn collect_callback_indices(
    functions: &[DisassembledFunction],
    audit_records: &[ElfStackAuditRecord],
    record_kind: ElfStackAuditKind,
    matches_name: impl Fn(&str) -> bool,
) -> Result<BTreeSet<usize>, BuildError> {
    let mut indices = BTreeSet::new();
    for record in audit_records {
        if record.kind == record_kind {
            indices.insert(find_function_by_audit_addr(functions, record.func_addr)?);
        }
    }
    for (index, function) in functions.iter().enumerate() {
        if matches_name(strip_rust_symbol_hash(function.name())) {
            indices.insert(index);
        }
    }
    Ok(indices)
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
    let indices = collect_callback_indices(
        functions,
        audit_records,
        ElfStackAuditKind::PacketCallback,
        |stem| {
            stem.ends_with("app_data_callback")
                || stem.ends_with("custom_config_set")
                || stem.ends_with("custom_config_get")
        },
    )?;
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
    let indices = collect_callback_indices(
        functions,
        audit_records,
        ElfStackAuditKind::ImuCallback,
        |stem| stem.ends_with("imu_read_callback"),
    )?;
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
