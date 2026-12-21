//! Inter-function call-graph stack solver using Tarjan strongly connected components.

use std::collections::{HashMap, HashSet};

use super::super::BuildError;
use super::cfg::solve_function_stack_cfg_from;
use super::{DisassembledCallee, DisassembledFunction};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct CallNode {
    fn_idx: usize,
    insn_idx: usize,
}

struct NodeSummary {
    stack_bytes: usize,
    callees: Vec<DisassembledCallee>,
}

#[derive(Default)]
pub(in crate::build) struct StackAuditCache {
    memo: HashMap<CallNode, usize>,
    sub_entries: HashMap<CallNode, Result<NodeSummary, String>>,
}

impl StackAuditCache {
    fn node_summary(
        &mut self,
        node: CallNode,
        functions: &[DisassembledFunction],
    ) -> Result<(usize, Vec<DisassembledCallee>), BuildError> {
        let Some(function) = functions.get(node.fn_idx) else {
            return Ok((0, Vec::new()));
        };
        let parsed = match function {
            DisassembledFunction::Parsed(parsed) => parsed,
            DisassembledFunction::Unparsed(unparsed) => {
                return Err(BuildError(unparsed.error.clone()));
            }
        };
        if node.insn_idx == 0 {
            return Ok((parsed.stack_bytes, parsed.callees.clone()));
        }
        let cached = self.sub_entries.entry(node).or_insert_with(|| {
            solve_function_stack_cfg_from(
                &parsed.name,
                parsed.address,
                &parsed.instructions,
                node.insn_idx,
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
        let insn_idx = callee
            .target_address
            .filter(|&addr| Some(addr) != target_fn.address())
            .and_then(|addr| {
                target_fn
                    .instructions()
                    .iter()
                    .position(|insn| insn.address == Some(addr))
            })
            .unwrap_or(0);
        Some(CallNode {
            fn_idx: target_fn_idx,
            insn_idx,
        })
    }

    pub(in crate::build) fn stack_through_index(
        &mut self,
        root_fn: usize,
        functions: &[DisassembledFunction],
    ) -> Result<usize, BuildError> {
        let root = CallNode {
            fn_idx: root_fn,
            insn_idx: 0,
        };
        if let Some(&cached) = self.memo.get(&root) {
            return Ok(cached);
        }

        let mut solver = TarjanSolver::new(functions, self);
        solver.strongconnect(root)?;
        Ok(self.memo.get(&root).copied().unwrap_or(0))
    }
}

struct TarjanSolver<'a> {
    functions: &'a [DisassembledFunction],
    cache: &'a mut StackAuditCache,
    next_index: usize,
    indices: HashMap<CallNode, usize>,
    lowlink: HashMap<CallNode, usize>,
    stack: Vec<CallNode>,
    on_stack: HashSet<CallNode>,
    summaries: HashMap<CallNode, (usize, Vec<(usize, CallNode)>)>,
}

impl<'a> TarjanSolver<'a> {
    fn new(functions: &'a [DisassembledFunction], cache: &'a mut StackAuditCache) -> Self {
        Self {
            functions,
            cache,
            next_index: 0,
            indices: HashMap::new(),
            lowlink: HashMap::new(),
            stack: Vec::new(),
            on_stack: HashSet::new(),
            summaries: HashMap::new(),
        }
    }

    fn strongconnect(&mut self, node: CallNode) -> Result<(), BuildError> {
        let idx = self.next_index;
        self.next_index += 1;
        self.indices.insert(node, idx);
        self.lowlink.insert(node, idx);
        self.stack.push(node);
        self.on_stack.insert(node);

        let (local_stack, raw_callees) = self.cache.node_summary(node, self.functions)?;
        let resolved_edges: Vec<(usize, CallNode)> = raw_callees
            .iter()
            .filter_map(|callee| {
                StackAuditCache::resolve_callee(callee, self.functions)
                    .map(|target| (callee.live_stack_bytes, target))
            })
            .collect();

        for &(_, target) in &resolved_edges {
            if self.cache.memo.contains_key(&target) {
                continue;
            }
            if !self.indices.contains_key(&target) {
                self.strongconnect(target)?;
                if let Some(&target_low) = self.lowlink.get(&target)
                    && let Some(node_low) = self.lowlink.get_mut(&node)
                {
                    *node_low = (*node_low).min(target_low);
                }
            } else if self.on_stack.contains(&target)
                && let Some(&target_idx) = self.indices.get(&target)
                && let Some(node_low) = self.lowlink.get_mut(&node)
            {
                *node_low = (*node_low).min(target_idx);
            }
        }

        self.summaries.insert(node, (local_stack, resolved_edges));

        if self.indices.contains_key(&node)
            && self.lowlink.get(&node).copied() == self.indices.get(&node).copied()
        {
            self.resolve_scc(node)?;
        }
        Ok(())
    }

    fn resolve_scc(&mut self, root: CallNode) -> Result<(), BuildError> {
        let mut scc_members = Vec::new();
        while let Some(member) = self.stack.pop() {
            self.on_stack.remove(&member);
            scc_members.push(member);
            if member == root {
                break;
            }
        }
        let scc_set: HashSet<CallNode> = scc_members.iter().copied().collect();
        let mut scc_max = 0usize;
        for &member in &scc_members {
            let Some((member_stack, edges)) = self.summaries.get(&member) else {
                continue;
            };
            scc_max = scc_max.max(*member_stack);
            for &(edge_live, target) in edges {
                if scc_set.contains(&target) {
                    if edge_live > 0 {
                        let name = self
                            .functions
                            .get(member.fn_idx)
                            .map_or("<unknown>", DisassembledFunction::name);
                        return Err(BuildError(format!(
                            "recursive call cycle through `{name}` adds {edge_live} bytes of stack per iteration"
                        )));
                    }
                } else {
                    let target_stack = self.cache.memo.get(&target).copied().unwrap_or(0);
                    scc_max = scc_max.max(edge_live.saturating_add(target_stack));
                }
            }
        }
        for member in scc_members {
            self.cache.memo.insert(member, scc_max);
        }
        Ok(())
    }
}
