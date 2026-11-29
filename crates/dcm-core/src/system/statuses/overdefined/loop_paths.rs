//! `DCM2_constraint_loop::add_path(from, to, comp)` (0x318e10) and the walk of
//! `DCM2_g_node::stack_equivalence_path` (0x27f510, with its part 0x27bc70) that gives its d nodes.
//!
//! `add_path` reads the graph at the time of the call. Thus each rule that makes a loop resolves its path steps
//! ([`System::add_path_steps`]) before its make, and the loop records keep only d nodes.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::system::System;
use crate::system::graph_rules::CircleLoopStep;
use crate::system::nodes::{DNode, GNode};
use crate::system::type_classes::GComp;

/// The bit 0 of the d node flag word +296: an identity d node.
const D_IDENTITY: u32 = 1;
/// The geometry types for which a DIRECTION path takes an identity d node (the clear bits 3, 6, and 16 of the mask
/// −65609 at 0x27bd7c): the ellipse, the type 6, and the linear pattern.
const DIRECTION_IDENTITY_TYPES: u64 = 0x1_0048;
/// The last geometry type of the mask test of the DIRECTION path (`cmp eax, 0x10` with `ja`).
const DIRECTION_LAST_TYPE: u32 = 16;

impl<F: Application> System<F> {
    /// The calls `steps` on a loop at the time of the rule: each [`CircleLoopStep::Path`] becomes one
    /// [`CircleLoopStep::Add`] for each d node of [`Self::equivalence_path`], in the sequence of `add_path`. O(s·(n +
    /// b)) for s steps, n nodes, and b active bonds of the walks.
    #[must_use]
    pub fn add_path_steps(&self, steps: Vec<CircleLoopStep>) -> Vec<CircleLoopStep> {
        let mut out = Vec::with_capacity(steps.len());
        for step in steps {
            match step {
                CircleLoopStep::Add(_) => out.push(step),
                CircleLoopStep::Path(from, to, comp) => out.extend(
                    self.equivalence_path(from, to, comp)
                        .into_iter()
                        .map(CircleLoopStep::Add),
                ),
            }
        }
        out
    }

    /// The d nodes that `add_path(from, to, comp)` (0x318e10) adds: the stack of
    /// `stack_equivalence_path(to, comp, stack, true, false, false)` (0x27f510) of `from`, from the top. The d3_stl
    /// stack grows down and `add_path` reads it from the top pointer (+1032), thus the first d node is the d node
    /// at `from`. The result is empty if there is no path, or if `from` is `to`. O(n + b) for the nodes and the active
    /// bonds of the walk.
    ///
    /// The component 1025 (a line) becomes 1024. The flag set of the walk (a `DCM2_flagged_nodes`) first holds
    /// `from`. `add_path` gives each d node to `add` (0x3174e0 has the same star test), and
    /// `DCM2_flagged_nodes_base::push` keeps each member one time: the caller of the steps does these two steps.
    #[must_use]
    pub fn equivalence_path(&self, from: Id<GNode>, to: Id<GNode>, comp: GComp) -> Vec<Id<DNode>> {
        let comp = if comp == GComp::LINE { GComp::LINE_OFFSET } else { comp };
        let mut flagged = HashSet::from([from]);
        let mut stack = Vec::new();
        if from != to {
            self.equivalence_path_from(from, to, comp, &mut flagged, &mut stack);
        }
        stack.reverse();
        stack
    }

    /// The part of `stack_equivalence_path` (0x27bc70) with `a6` true and `a7`, `a8` false, from the g node `g`: `true`
    /// if the walk finds `to`. For each of the active bonds of `g` from the head (the count +16, because `a7` is
    /// false), the d node goes on if [`Self::equivalence_step`] takes it. Then the other node goes on if it has no
    /// flag: if it is `to`, or if the walk from it finds `to`, the d node goes on `stack` (after the deeper ones), and
    /// the walk stops. O(n + b).
    fn equivalence_path_from(
        &self,
        g: Id<GNode>,
        to: Id<GNode>,
        comp: GComp,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<DNode>>,
    ) -> bool {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if !self.equivalence_step(d, comp) {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.insert(other) {
                continue;
            }
            if other == to || self.equivalence_path_from(other, to, comp, flagged, stack) {
                stack.push(d);
                return true;
            }
        }
        false
    }

    /// The test of one d node in the walk of 0x27bc70 for the component c (with `a6` true and `a8` false). O(1).
    ///
    /// With t = `applies_to` of the first bond (+120), the d node is a step if c is in t and:
    ///
    /// - c = 1: the type 4 (PARALLEL). Else, not for a line g node of the first bond: an identity (bit 0 of +296) with
    ///   a g node of the type 3, 6, or 16. Else the type 5 (PERPENDICULAR), because `a6` is true.
    /// - c = 2: the types 12 and 44, or an identity. c = 4: the type 45, or an identity.
    /// - c = 512: an identity, or a CONCENTRIC (2). c = 519 and 520: an identity.
    /// - c = 0x40000: the types 17 and 72 (and no other d node).
    /// - c = 647, 4481, 8321, and 16513: c is in `equivalence_constraining(false)` of the d node.
    /// - c = 6, 8, 9, 266, 514, 1024, 1025, 4353, 8193, 16385, 0x8000, and 196608: an identity.
    ///
    /// If c is not in t, only c = 1 continues, with the test of the type 5. Each other component gives no step.
    fn equivalence_step(&self, d: Id<DNode>, comp: GComp) -> bool {
        let node = &self.d_nodes[d];
        let c = comp.0;
        let identity = node.flags & D_IDENTITY != 0;
        let perpendicular = node.kind == ConstraintKind::PERPENDICULAR;
        if self.applies_to(node.bonds[0]).0 & c != c {
            return c == 1 && perpendicular;
        }
        let constraining = || self.equivalence_constraining(d, false).is_some_and(|e| e.0 & c == c);
        match c {
            1 => {
                if node.kind == ConstraintKind::PARALLEL {
                    return true;
                }
                let first = self.bonds[node.bonds[0]].g_node;
                let kind = self.geometry(first).kind.0;
                if kind == 1 {
                    return perpendicular;
                }
                let mask_type = u32::try_from(kind).unwrap_or(u32::MAX);
                let typed = mask_type <= DIRECTION_LAST_TYPE && DIRECTION_IDENTITY_TYPES >> mask_type & 1 != 0;
                (identity && typed) || perpendicular
            }
            2 => matches!(node.kind.0, 12 | 44) || identity,
            4 => node.kind.0 == 45 || identity,
            512 => identity || node.kind == ConstraintKind::CONCENTRIC,
            519 | 520 => identity,
            0x4_0000 => matches!(node.kind.0, 17 | 72),
            647 | 4481 | 8321 | 16513 => constraining(),
            6 | 8 | 9 | 266 | 514 | 1024 | 1025 | 4353 | 8193 | 16385 | 0x8000 | 196_608 => identity,
            _ => false,
        }
    }
}
