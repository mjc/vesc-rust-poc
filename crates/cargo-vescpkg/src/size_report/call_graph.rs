use std::collections::{HashMap, HashSet, VecDeque};
use std::path::Path;
use std::process::Command;

use crate::elf_audit::ElfLoadedSymbol;

use super::symbols::{is_thread_or_callback_symbol, strip_rust_hash};
use super::{
    CalleeSize, CategorizedSymbol, DisassemblyStatus, DoubleFloatCallPath, SymbolCategory,
    ThreadEntryBreakdown,
};

#[derive(Debug, Default)]
pub(super) struct DisasmNode {
    address: Option<u32>,
    name: String,
    callees: Vec<(Option<u32>, String)>,
}

pub(super) fn parse_disassembly_call_graph(report: &str) -> Vec<DisasmNode> {
    let mut nodes = Vec::new();
    for line in report.lines() {
        let line = line.trim_end();
        if let Some((address, name)) = line.split_once(" <")
            && !address.is_empty()
            && address.chars().all(|ch| ch.is_ascii_hexdigit())
            && let Some(name) = name.strip_suffix(">:")
        {
            nodes.push(DisasmNode {
                address: u32::from_str_radix(address, 16).ok(),
                name: strip_rust_hash(name).to_owned(),
                callees: Vec::new(),
            });
            continue;
        }
        let Some(node) = nodes.last_mut() else {
            continue;
        };
        let fields: Vec<&str> = line.split_whitespace().collect();
        let Some((mnemonic_index, mnemonic)) = instruction_mnemonic(&fields) else {
            continue;
        };
        let base = mnemonic
            .strip_suffix(".w")
            .or_else(|| mnemonic.strip_suffix(".n"))
            .unwrap_or(mnemonic);
        const TAIL_BRANCHES: &[&str] = &[
            "b", "beq", "bne", "bcs", "bhs", "bcc", "blo", "bmi", "bpl", "bvs", "bvc", "bhi",
            "bls", "bge", "blt", "bgt", "ble", "cbz", "cbnz",
        ];
        let is_call = base == "bl";
        let is_tail_branch = TAIL_BRANCHES.contains(&base);
        if !(is_call || is_tail_branch) {
            continue;
        }
        let (Some(start), Some(end)) = (line.find('<'), line.rfind('>')) else {
            continue;
        };
        if start >= end {
            continue;
        }
        let raw_target = &line[start + 1..end];
        if is_tail_branch && raw_target.contains("+0x") {
            continue;
        }
        let target_idx = match base {
            "cbz" | "cbnz" => mnemonic_index + 2,
            _ => mnemonic_index + 1,
        };
        let target_addr = fields
            .get(target_idx)
            .and_then(|value| u32::from_str_radix(value, 16).ok());
        let callee_raw = raw_target
            .split_once("+0x")
            .map_or(raw_target, |(stem, _)| stem);
        let callee = strip_rust_hash(callee_raw);
        if is_tail_branch && callee == node.name {
            continue;
        }
        node.callees.push((target_addr, callee.to_owned()));
    }
    nodes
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

pub(super) fn run_arm_objdump(elf_path: &Path) -> (DisassemblyStatus, Option<String>) {
    let Ok(output) = Command::new("arm-none-eabi-objdump")
        .args(["--disassemble", "--demangle=rust"])
        .arg(elf_path)
        .output()
    else {
        return (DisassemblyStatus::ToolUnavailable, None);
    };
    if output.status.success() {
        (
            DisassemblyStatus::Available,
            Some(String::from_utf8_lossy(&output.stdout).into_owned()),
        )
    } else {
        (DisassemblyStatus::CommandFailed, None)
    }
}

struct ReverseCallGraph<'a> {
    nodes: &'a [DisasmNode],
    known_node_addrs: HashSet<u32>,
    by_addr: HashMap<u32, Vec<usize>>,
    by_name: HashMap<&'a str, Vec<usize>>,
}

impl<'a> ReverseCallGraph<'a> {
    fn build(nodes: &'a [DisasmNode]) -> Self {
        let mut known_node_addrs: HashSet<u32> = HashSet::new();
        let mut by_addr: HashMap<u32, Vec<usize>> = HashMap::new();
        let mut by_name: HashMap<&'a str, Vec<usize>> = HashMap::new();
        for (caller_idx, node) in nodes.iter().enumerate() {
            if let Some(addr) = node.address {
                known_node_addrs.insert(addr);
            }
            for (callee_addr, callee_name) in &node.callees {
                if let Some(addr) = *callee_addr {
                    let entry = by_addr.entry(addr).or_default();
                    if !entry.contains(&caller_idx) {
                        entry.push(caller_idx);
                    }
                }
                let entry = by_name.entry(callee_name.as_str()).or_default();
                if !entry.contains(&caller_idx) {
                    entry.push(caller_idx);
                }
            }
        }
        Self {
            nodes,
            known_node_addrs,
            by_addr,
            by_name,
        }
    }

    fn parents(&self, addr: Option<u32>, names: &[&str]) -> Vec<usize> {
        let mut parents = Vec::new();
        if let Some(address) = addr
            && let Some(found) = self.by_addr.get(&address)
        {
            for &idx in found {
                if !parents.contains(&idx) {
                    parents.push(idx);
                }
            }
        }
        let use_name_fallback =
            !addr.is_some_and(|address| self.known_node_addrs.contains(&address));
        if use_name_fallback {
            for &name in names {
                if let Some(found) = self.by_name.get(name) {
                    for &idx in found {
                        if !parents.contains(&idx) {
                            parents.push(idx);
                        }
                    }
                }
            }
        }
        parents.sort_by(|left, right| {
            self.nodes[*left]
                .name
                .cmp(&self.nodes[*right].name)
                .then_with(|| left.cmp(right))
        });
        parents
    }

    fn format_chain(&self, caller_path: &[usize], leaf_name: &str) -> Vec<String> {
        let mut forward: Vec<String> = caller_path
            .iter()
            .rev()
            .map(|&idx| self.nodes[idx].name.clone())
            .collect();
        forward.push(leaf_name.to_owned());
        forward.dedup();
        forward
    }
}

pub(super) fn trace_double_float_call_paths(
    symbols: &[CategorizedSymbol],
    disasm_nodes: &[DisasmNode],
) -> Vec<DoubleFloatCallPath> {
    const MAX_CHAINS: usize = 5;
    const MAX_CHAIN_LEN: usize = 6;
    const MAX_BFS_STATES: usize = 2048;

    let double_syms: Vec<&CategorizedSymbol> = symbols
        .iter()
        .filter(|sym| sym.category == SymbolCategory::DoubleSoftFloat)
        .collect();
    if double_syms.is_empty() {
        return Vec::new();
    }

    let graph = ReverseCallGraph::build(disasm_nodes);
    double_syms
        .into_iter()
        .map(|sym| {
            let leaf_name = strip_rust_hash(&sym.demangled_name);
            let lookup_keys = [leaf_name, strip_rust_hash(&sym.raw_name)];
            let direct_indices = graph.parents(Some(sym.addr), &lookup_keys);
            let mut direct: Vec<String> = direct_indices
                .iter()
                .map(|&idx| disasm_nodes[idx].name.clone())
                .collect();
            direct.sort();
            direct.dedup();

            let mut chains: Vec<Vec<String>> = Vec::new();
            let mut queue: VecDeque<Vec<usize>> =
                direct_indices.into_iter().map(|idx| vec![idx]).collect();
            let mut expanded = 0_usize;

            while let Some(path) = queue.pop_front() {
                if chains.len() >= MAX_CHAINS || expanded >= MAX_BFS_STATES {
                    break;
                }
                expanded += 1;
                let Some(current_node) = path.last().and_then(|&idx| disasm_nodes.get(idx)) else {
                    continue;
                };
                let parents = graph.parents(current_node.address, &[current_node.name.as_str()]);
                if parents.is_empty() || path.len() + 1 >= MAX_CHAIN_LEN {
                    let forward = graph.format_chain(&path, leaf_name);
                    if !chains.contains(&forward) {
                        chains.push(forward);
                    }
                    continue;
                }
                let mut pushed = false;
                for parent_idx in parents {
                    if path.contains(&parent_idx) {
                        continue;
                    }
                    if expanded + queue.len() >= MAX_BFS_STATES {
                        break;
                    }
                    let mut next = path.clone();
                    next.push(parent_idx);
                    queue.push_back(next);
                    pushed = true;
                }
                if !pushed {
                    let forward = graph.format_chain(&path, leaf_name);
                    if !chains.contains(&forward) {
                        chains.push(forward);
                    }
                }
            }

            DoubleFloatCallPath {
                symbol: sym.demangled_name.clone(),
                size: sym.size,
                direct_callers: direct,
                call_chains: chains,
            }
        })
        .collect()
}

pub(super) fn collect_thread_entry_breakdowns(
    raw_symbols: &[ElfLoadedSymbol],
    disasm_nodes: &[DisasmNode],
) -> Vec<ThreadEntryBreakdown> {
    let mut size_by_addr: HashMap<u32, u32> = HashMap::new();
    let mut size_by_name: HashMap<&str, u32> = HashMap::new();
    for sym in raw_symbols {
        size_by_addr
            .entry(sym.addr)
            .and_modify(|existing| *existing = (*existing).max(sym.size))
            .or_insert(sym.size);
        let key = strip_rust_hash(&sym.demangled_name);
        size_by_name
            .entry(key)
            .and_modify(|existing| *existing = (*existing).max(sym.size))
            .or_insert(sym.size);
    }

    let mut entries = Vec::new();
    for sym in raw_symbols
        .iter()
        .filter(|sym| is_thread_or_callback_symbol(sym))
    {
        let sym_stem = strip_rust_hash(&sym.demangled_name);
        let matching_node = disasm_nodes
            .iter()
            .find(|node| node.address == Some(sym.addr))
            .or_else(|| disasm_nodes.iter().find(|node| node.name == sym_stem));

        let mut seen: HashSet<(Option<u32>, String)> = HashSet::new();
        let mut children = Vec::new();
        if let Some(node) = matching_node {
            for (addr, callee) in &node.callees {
                if !seen.insert((*addr, callee.clone())) {
                    continue;
                }
                let size = addr
                    .and_then(|address| size_by_addr.get(&address).copied())
                    .or_else(|| size_by_name.get(callee.as_str()).copied());
                children.push(CalleeSize {
                    name: callee.clone(),
                    size,
                });
            }
        }
        children.sort_by(|left, right| {
            right
                .size
                .unwrap_or(0)
                .cmp(&left.size.unwrap_or(0))
                .then_with(|| left.name.cmp(&right.name))
        });
        children.truncate(8);

        entries.push(ThreadEntryBreakdown {
            name: sym.demangled_name.clone(),
            own_bytes: sym.size,
            top_children: children,
        });
    }
    entries.sort_by(|left, right| {
        right
            .own_bytes
            .cmp(&left.own_bytes)
            .then_with(|| left.name.cmp(&right.name))
    });
    entries
}
