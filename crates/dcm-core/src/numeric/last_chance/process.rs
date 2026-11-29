//! `DCM2_last_chance_subdiag::process` (0x67a4b0): the stacks of the records of the subdiagram.
//!
//! `collect` (0x67b480) gives `process` the four stacks of `build` and the flag A. `process` reads each stack from its
//! top and pushes the items that the subdiagram keeps onto three new stacks ([`LcRecords`]). Then `collect` makes
//! the arrays of the subdiagram from the tops of these stacks (`initialise_arrays`, 0xaa67c0). Thus each array has
//! the sequence of its input stack of `build`, from the top.
//!
//! Measured with `gdb` in `x2_comsol_polygon` (step 633, the two calls of `process` at the aborts 3401 and 3505):
//! the new stacks are the reversed copies of the stacks of `build`, 22 g nodes (the two equal sizes at the bottom),
//! 18 v nodes, and 2 fixed supports. No renormalised d node goes onto the v stack. Slot 164 of a renormalised d node
//! is `DCM2_renormalise_d_node::defining` (0x3fe4e0, the byte +320), and slot 162 is `renormalise_partner`
//! (0x3fe4f0). Of the 10 renormalised d nodes, 4 have the byte 0 and their partner on the d stack, and 6 have the
//! byte 1. The port gives the same stacks, bytes, and partners.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::dependants::{LcFlags, LcStacks};
use super::not_ported;
use crate::model::arena::Id;
use crate::numeric::subdiagram::VRecord;
use crate::system::System;
use crate::system::nodes::{DNode, GNode, RNode, VNode};

/// The geometry type 10: `process` does not keep a d node inside one set of this type
const SET_TYPE_10: i32 = 10;
/// The constraint type 46 (`PARAMETER_VALUE`): `an_internal_equal_parameter_value` (0x40caa0) reads it
const PARAMETER_VALUE: i32 = 46;

/// The three stacks of `process` (0x67a4b0), which give the arrays of the subdiagram. The last item of each `Vec` is
/// the top.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct LcRecords {
    /// The g nodes of the records +56 (`numericg`, the stack `a6`)
    pub g: Vec<Id<GNode>>,
    /// The v nodes of the records +72 (`numericv`, the stack `a7`): d nodes, r nodes, and e nodes
    pub v: Vec<VRecord>,
    /// The fixed supports of the records +88 (the stack `a8`)
    pub fixed: Vec<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::process(g, v, d, fixed, A, g', v', fixed')` (0x67a4b0) of the stacks `input` of
    /// `build`, with the flag A of `flags`. O(n log n) in the items.
    ///
    /// 1. Each g node from the top with no set (`my_set`) goes onto the new g stack, and each fixed support from the
    ///    top goes onto the new fixed stack.
    /// 2. The flags `gflag` (the fixed supports and the g nodes) and `gsflag` (the g nodes). Only the branch of a
    ///    renormalised r node reads and writes `gflag` ([`Self::lc_process_keeps_r`]).
    /// 3. Each v node from the top goes onto the new v stack, except: a d node that does not define its equal size,
    ///    whose two ends are in the same set of the type 10; a d node with a variable that has no flag A; an
    ///    internal equal parameter value (`an_internal_equal_parameter_value`, 0x40caa0) with no end in `gsflag`;
    ///    and a d node whose replacement (`replaced_by`) has the flag A. Slot 103 (`numeric_v`) and
    ///    `DCM2_numeric_v::partially_occ` occur with no effect. Slot 7 (`an_r_node`, 0xb85550) gives `false` for a d
    ///    node, thus the d node goes onto the stack.
    /// 4. A flag goes onto each renormalised d node of the d stack whose two ends are not in the same set. Then each
    ///    renormalised d node from the top with the flag, that is not defining (slot 164, the byte +320), whose
    ///    partner (slot 162) has no flag, and that has no flag +18520, goes onto the new v stack. `add_internal_bonds`
    ///    gives the flag +18520 to no d node in the port.
    ///
    /// # Panics
    ///
    /// For the branches that no scenario measured (task N.6, part b): an internal equal parameter value in step 3
    /// (0x67aa40, the test of its ends in `gsflag`), a d node whose replacement has the flag A (0x67a875), and the
    /// push of a renormalised d node in step 4 (0x67acf0).
    pub(crate) fn lc_process(&self, input: &LcStacks, flags: &LcFlags) -> LcRecords {
        let mut out = LcRecords::default();
        out.g
            .extend(input.g.iter().rev().copied().filter(|&g| self.my_set(g).is_none()));
        out.fixed.extend(input.fixed.iter().rev().copied());
        let mut gflag: BTreeSet<Id<GNode>> = input.fixed.iter().chain(&input.g).copied().collect();
        for &v in input.v.iter().rev() {
            let keep = match v {
                VRecord::V(VNode::D(d)) => self.lc_process_keeps(d, flags),
                VRecord::V(VNode::R(r)) => self.lc_process_keeps_r(r, flags, &mut gflag),
                // The slots 65 (`actual_d_node`) and 7 (`an_r_node`) of an e node give null and `false`, and its
                // variable (`variable_g`, the cf node +128) is null. Thus the e node goes onto the stack.
                VRecord::E(_) => true,
            };
            if keep {
                out.v.push(v);
            }
        }
        let ends = |d: Id<DNode>| self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let in_one_set = |d: Id<DNode>| {
            let [g0, g1] = ends(d);
            self.my_set(g0).is_some() && self.my_set(g0) == self.my_set(g1)
        };
        let flagged: BTreeSet<Id<DNode>> = input.d.iter().copied().filter(|&d| !in_one_set(d)).collect();
        for &d in input.d.iter().rev() {
            let r = &self.split_nodes.renormalised[&d];
            if !r.active && flagged.contains(&d) && !flagged.contains(&r.partner) {
                not_ported(
                    "process of a renormalised d node that is not defining, with no partner on the d stack",
                    0x67_acf0,
                    "N.6 (part b)",
                );
            }
        }
        out
    }

    /// The tests of step 3 of [`Self::lc_process`] for the d node `d` of the v stack: `true` if `d` goes onto the new
    /// v stack. O(log n).
    ///
    /// # Panics
    ///
    /// Refer to [`Self::lc_process`].
    fn lc_process_keeps(&self, d: Id<DNode>, flags: &LcFlags) -> bool {
        let node = &self.d_nodes[d];
        let [g0, g1] = node.bonds.map(|h| self.bonds[h].g_node);
        if !self.lc_defining_equal_size(d)
            && let Some(set) = self.my_set(g0)
            && self.my_set(g1) == Some(set)
            && self.geometry(set).kind.0 == SET_TYPE_10
        {
            return false;
        }
        if let Some(variable) = self.v_variable_g(VNode::D(d))
            && !flags.a_g.contains(&variable)
        {
            return false;
        }
        if node.equal.is_some() && node.kind.0 == PARAMETER_VALUE {
            not_ported(
                "process of an internal equal parameter value",
                0x67_aa40,
                "N.6 (part b)",
            );
        }
        let replacement = self.lc_replaced_by(d);
        if replacement != d && flags.a_d.contains(&replacement) {
            not_ported(
                "process of a d node whose replacement has the flag A",
                0x67_a875,
                "N.6 (part b)",
            );
        }
        true
    }

    /// The tests of step 3 of [`Self::lc_process`] for the r node `r` of the v stack: `true` if `r` goes onto the new
    /// v stack. O(1).
    ///
    /// Slot 65 (`actual_d_node`) of an r node gives null, thus only the variable test and slot 7 apply. Slot 7
    /// (`an_r_node`, 0xb85550) gives `true`, and slot 82 (`renormalised`) of `actual_r_node` (slot 67, the node
    /// itself) gives 0 for `DCM2_r_node`, `DCM2_lock_r_node`, and `DCM2_directed_r_node` (0x93dd40). Thus such an
    /// r node goes onto the stack.
    ///
    /// For a `DCM2_renormalise_r_node` (slot 82 is 0x93dec0, which gives 1, decompiled lines 302 thru 326): an
    /// original (slot 62) of the g node of the radius bond (+120, then +8 and +24) with `gflag` gives `false`. Else
    /// a radius freedom (slot 163, `radius_freedom`, 0x93e5c0) with `gflag`, or slot 160 (`defining`, 0x93efb0) that
    /// gives `true`, gives `false`. Else the radius freedom gets `gflag`, and the result is `true`. `gflag` starts on
    /// the fixed supports and the g nodes of `build`.
    fn lc_process_keeps_r(&self, r: Id<RNode>, flags: &LcFlags, gflag: &mut BTreeSet<Id<GNode>>) -> bool {
        if let Some(variable) = self.v_variable_g(VNode::R(r))
            && !flags.a_g.contains(&variable)
        {
            return false;
        }
        if !self.r_renormalised(r) {
            return true;
        }
        if gflag.contains(&self.split_original(self.radius_bond_owner(r))) {
            return false;
        }
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        if gflag.contains(&freedom) || self.r_defining(r) {
            return false;
        }
        gflag.insert(freedom);
        true
    }

    /// `DCM2_d_node::replaced_by()`: the end of the chain of the replacements (+272) from `d`, or `d` itself with no
    /// replacement. In the port, only the original of a directed distance has a replacement
    /// ([`Self::directed_d_node_of`]). O(k) in the length of the chain.
    fn lc_replaced_by(&self, d: Id<DNode>) -> Id<DNode> {
        let mut last = d;
        while let Some(next) = self.directed_d_node_of(last) {
            last = next;
        }
        last
    }
}
