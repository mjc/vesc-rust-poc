//! Intra-function stack-depth CFG solver for disassembled ARM Thumb functions.

use std::collections::{HashMap, HashSet, VecDeque};

use super::super::BuildError;
use super::DisassembledCallee;
use super::parse::{
    BranchKind, InstructionKind, ItMask, ItSlot, OpInstruction, ParsedBranch, ParsedInstruction,
    TableDispatchKind,
};

enum BranchEdge<'a> {
    Intra(Option<usize>),
    External {
        entry_address: Option<u64>,
        target_address: Option<u64>,
        name: &'a str,
    },
}

struct CfgNode<'a> {
    edge: Option<BranchEdge<'a>>,
    table_edges: Vec<usize>,
    depth_in: Option<usize>,
    it_active_depth: Option<usize>,
    it_interior: bool,
    relax_count: usize,
}

struct CfgSolver<'a> {
    function_name: &'a str,
    instructions: &'a [ParsedInstruction],
    nodes: Vec<CfgNode<'a>>,
    queue: VecDeque<usize>,
    max_relaxations: usize,
    max_stack: usize,
}

impl<'a> CfgSolver<'a> {
    fn new(
        function_name: &'a str,
        function_address: Option<u64>,
        instructions: &'a [ParsedInstruction],
    ) -> Result<Self, BuildError> {
        let count = instructions.len();
        let mut addr_to_idx = HashMap::with_capacity(count);
        let mut literal_pool_addrs = HashSet::new();
        for (idx, insn) in instructions.iter().enumerate() {
            if let Some(addr) = insn.address {
                addr_to_idx.entry(addr).or_insert(idx);
            }
            if let Some(target) = insn.as_op().and_then(|op| op.literal_pool_target) {
                literal_pool_addrs.insert(target);
            }
        }

        let mut nodes = Vec::with_capacity(count);
        for (idx, insn) in instructions.iter().enumerate() {
            let (edge, table_edges) = match insn.as_op() {
                Some(op) => {
                    let edge = op.branch.as_ref().map(|branch| {
                        classify_branch(function_name, function_address, &addr_to_idx, branch)
                    });
                    let table_edges = match op.table_dispatch {
                        Some(kind) => resolve_table_dispatch_targets(
                            function_name,
                            idx,
                            instructions,
                            &addr_to_idx,
                            &literal_pool_addrs,
                            kind,
                        )?,
                        None => Vec::new(),
                    };
                    (edge, table_edges)
                }
                None => (None, Vec::new()),
            };
            nodes.push(CfgNode {
                edge,
                table_edges,
                depth_in: None,
                it_active_depth: None,
                it_interior: false,
                relax_count: 0,
            });
        }

        Ok(Self {
            function_name,
            instructions,
            nodes,
            queue: VecDeque::new(),
            max_relaxations: count.saturating_mul(4).max(32),
            max_stack: 0,
        })
    }

    fn relax(&mut self, target: usize, new_depth: usize) -> Result<(), BuildError> {
        let node = &mut self.nodes[target];
        let should_update = node.depth_in.is_none_or(|existing| new_depth > existing);
        if should_update {
            if node.depth_in.is_some() {
                node.relax_count += 1;
                if node.relax_count > self.max_relaxations {
                    return Err(BuildError(format!(
                        "unbounded intra-function stack growth in `{}`",
                        self.function_name
                    )));
                }
            }
            node.depth_in = Some(new_depth);
            self.queue.push_back(target);
        }
        Ok(())
    }

    fn relax_outgoing(&mut self, idx: usize, depth_out: usize) -> Result<(), BuildError> {
        if let Some(BranchEdge::Intra(Some(target_idx))) = self.nodes[idx].edge {
            self.relax(target_idx, depth_out)?;
        }
        let table_targets = self.nodes[idx].table_edges.len();
        for edge_pos in 0..table_targets {
            let target_idx = self.nodes[idx].table_edges[edge_pos];
            self.relax(target_idx, depth_out)?;
        }
        Ok(())
    }

    fn step_it_block(
        &mut self,
        idx: usize,
        entry_depth: usize,
        mask: ItMask,
    ) -> Result<(), BuildError> {
        let count = self.instructions.len();
        let mut then_depth = Some(entry_depth);
        let mut else_depth = Some(entry_depth);
        let mut end_idx = idx + 1;

        for (slot_idx, &slot) in mask.slots().iter().enumerate() {
            let cur = idx + 1 + slot_idx;
            if cur >= count || self.instructions[cur].is_data() {
                break;
            }
            self.nodes[cur].it_interior = true;
            end_idx = cur + 1;
            let active = match slot {
                ItSlot::Then => &mut then_depth,
                ItSlot::Else => &mut else_depth,
            };
            let Some(cur_depth) = *active else {
                continue;
            };
            let (push_bytes, pop_bytes, terminates) = match self.instructions[cur].as_op() {
                Some(op) => (
                    op.stack.push,
                    op.stack.pop.saturating_add(op.stack.predicated_pop),
                    op.terminates_block || op.predicated_terminates,
                ),
                None => (0, 0, false),
            };
            let after_push = cur_depth.saturating_add(push_bytes);
            self.max_stack = self.max_stack.max(after_push);
            self.nodes[cur].it_active_depth = Some(
                self.nodes[cur]
                    .it_active_depth
                    .map_or(cur_depth, |prev| prev.max(cur_depth)),
            );
            let after_pop = after_push.saturating_sub(pop_bytes);
            self.relax_outgoing(cur, after_pop)?;
            *active = (!terminates).then_some(after_pop);
        }

        if end_idx < count {
            for depth in [then_depth, else_depth].into_iter().flatten() {
                self.relax(end_idx, depth)?;
            }
        }
        Ok(())
    }

    fn step_op(
        &mut self,
        idx: usize,
        entry_depth: usize,
        op: &OpInstruction,
    ) -> Result<(), BuildError> {
        let after_push = entry_depth.saturating_add(op.stack.push);
        self.max_stack = self.max_stack.max(after_push);
        let depth_out = after_push.saturating_sub(op.stack.pop);
        self.relax_outgoing(idx, depth_out)?;
        if !op.terminates_block && idx + 1 < self.instructions.len() {
            self.relax(idx + 1, depth_out)?;
        }
        Ok(())
    }

    fn solve(mut self, start_idx: usize) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
        self.nodes[start_idx].depth_in = Some(0);
        self.queue.push_back(start_idx);

        loop {
            while let Some(idx) = self.queue.pop_front() {
                let entry_depth = self.nodes[idx].depth_in.unwrap_or(0);
                match &self.instructions[idx].kind {
                    InstructionKind::ItBlock(mask) => {
                        self.step_it_block(idx, entry_depth, *mask)?;
                    }
                    InstructionKind::Op(op) => {
                        self.step_op(idx, entry_depth, op)?;
                    }
                    InstructionKind::Data(_) => {}
                }
            }

            // Preserve conservative accounting for indirect jump-table blocks or detached
            // basic blocks when analyzing a full function entry (`start_idx == 0`).
            // Mid-function cross-symbol entries must not pull in unreachable prologue blocks.
            if start_idx == 0
                && let Some(unreached) =
                    self.nodes
                        .iter()
                        .zip(self.instructions)
                        .position(|(node, insn)| {
                            node.depth_in.is_none() && !insn.is_data() && !node.it_interior
                        })
            {
                self.nodes[unreached].depth_in = Some(self.max_stack);
                self.queue.push_back(unreached);
            } else {
                break;
            }
        }

        let mut stack_bytes = 0usize;
        let mut callees = Vec::new();
        for (node, insn) in self.nodes.into_iter().zip(self.instructions) {
            let Some(entry_depth) = node.depth_in.into_iter().chain(node.it_active_depth).max()
            else {
                continue;
            };
            let push_bytes = insn.as_op().map_or(0, |op| op.stack.push);
            let live_stack_bytes = entry_depth.saturating_add(push_bytes);
            stack_bytes = stack_bytes.max(live_stack_bytes);
            if let Some(BranchEdge::External {
                entry_address,
                target_address,
                name,
            }) = node.edge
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
}

pub(super) fn solve_function_stack_cfg_from(
    function_name: &str,
    function_address: Option<u64>,
    instructions: &[ParsedInstruction],
    start_idx: usize,
) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
    if instructions.is_empty() || start_idx >= instructions.len() {
        return Ok((0, Vec::new()));
    }
    CfgSolver::new(function_name, function_address, instructions)?.solve(start_idx)
}

fn resolve_table_dispatch_targets(
    function_name: &str,
    idx: usize,
    instructions: &[ParsedInstruction],
    addr_to_idx: &HashMap<u64, usize>,
    literal_pool_addrs: &HashSet<u64>,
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
    let mut stopped_at_literal_pool = false;
    for insn in &instructions[idx + 1..] {
        let data = insn.data_bytes();
        let Some(addr) = insn.address else {
            break;
        };
        if data.is_empty() || addr != expected_addr {
            break;
        }
        // LLVM's ARM ConstantIslandPass can place a PC-relative literal pool
        // immediately after a `tbb`/`tbh` table with no intervening instruction.
        if literal_pool_addrs.contains(&addr) {
            stopped_at_literal_pool = true;
            break;
        }
        expected_addr += u64::try_from(data.len()).unwrap_or(0);
        table_bytes.extend_from_slice(data);
    }
    if table_bytes.is_empty() {
        return Err(BuildError(format!(
            "missing jump-table data bytes after dispatch at {tbb_addr:#x} in `{function_name}`"
        )));
    }

    let deltas: Vec<u64> = match kind {
        TableDispatchKind::Byte => {
            // Odd-length `tbb` tables are zero-padded to maintain 2-byte alignment.
            let active = match table_bytes.as_slice() {
                [prefix @ .., 0] => prefix,
                all => all,
            };
            active.iter().map(|&delta| u64::from(delta)).collect()
        }
        TableDispatchKind::Halfword => {
            let (entries, []) = table_bytes.as_chunks::<2>() else {
                return Err(BuildError(format!(
                    "misaligned `tbh` jump table at {tbb_addr:#x} in `{function_name}`"
                )));
            };
            // An odd-length `tbh` table before a 4-byte-aligned literal pool may end
            // with a 2-byte zero alignment halfword.
            let active = if stopped_at_literal_pool {
                match entries {
                    [prefix @ .., [0, 0]] => prefix,
                    all => all,
                }
            } else {
                entries
            };
            active
                .iter()
                .map(|&chunk| u64::from(u16::from_le_bytes(chunk)))
                .collect()
        }
    };

    let mut targets = Vec::new();
    for delta in deltas {
        let target_addr = table_base + 2 * delta;
        let target_idx = addr_to_idx.get(&target_addr).copied().ok_or_else(|| {
            BuildError(format!(
                "unresolved jump-table target {target_addr:#x} in `{function_name}`"
            ))
        })?;
        if !targets.contains(&target_idx) {
            targets.push(target_idx);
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
    if branch.kind == BranchKind::Call {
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
