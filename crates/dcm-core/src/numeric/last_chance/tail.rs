//! The steps of `DCM2_last_chance_subdiag::execute` (0x67c830) after a `compute` with the result 0:
//! `erase_radius_garbage` (0x66ed90), the passive transient bonds of the nodes before the root, and
//! `DCM2_lc_sub_dependants::compute` (0x673760) with `DCM2_idimension_system::lc_compute_flagged` (0x671790).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::{LastChance, LcReturn, not_ported};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::numeric::subdiagram::VRecord;
use crate::system::nodes::{GNode, VNode};
use crate::system::{Partition, System};

/// The internal status `RESOLVED` (11)
const RESOLVED: i32 = 11;
/// The internal status `UNDER_DEF` (13)
const UNDER_DEF: i32 = 13;
/// The geometry type 22 (a chain, `DCM2_chain_g_node`): `lc_compute_flagged` calls `recompute_chain` for it
const CHAIN: i32 = 22;

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::erase_radius_garbage()` (0x66ed90). O(v) in the v records.
    ///
    /// The function acts only on the r node +3672 ([`LastChance::radius`]), which `constrain_circle_radii` makes for
    /// the one circle whose radius is free. Each v record of the r node gets the null v node (`set_v_node(null)`).
    /// The r node leaves the stack +5800 with its flag +17416, if it is on the stack. Then slot 21 deletes it
    /// (`DCM2_r_node::erase`, [`Self::erase_r_node`]), and +3672 becomes null.
    ///
    /// The port removes the v records of the r node: the next `collect` makes new arrays before a reader of the v
    /// records, and the record counts of `execute` come after that `collect`.
    pub(super) fn lc_erase_radius_garbage(&mut self, lc: &mut LastChance) {
        let Some(r) = lc.radius.take() else {
            return;
        };
        let s = &mut lc.sub;
        while let Some(at) = s.v.iter().position(|v| v.node == VNode::R(r)) {
            s.v.remove(at);
            for slot in &mut s.equation_slots {
                if *slot > at {
                    *slot -= 1;
                }
            }
        }
        if let Some(at) = lc.dimensions.iter().position(|&v| v == VRecord::V(VNode::R(r))) {
            lc.dimensions.remove(at);
            lc.flagged_r.retain(|&f| f != r);
        }
        self.erase_r_node(r);
    }

    /// The end of `execute` (0x67c830, LABEL_30, decompiled lines 311 thru 445) after a `compute` with the result 0.
    /// O(n·b) in the nodes of the resolved list and their bonds, and the cost of the computes.
    ///
    /// 1. A flag goes onto the node of each g record (`set_flag_on_gnodes(flag, false, true, false)`, 0xaaf760).
    /// 2. For each node of the resolved list of the root, from the head, until the root: a node with no flag gets
    ///    slot 213 (`passify_transient_bonds`, [`Self::passify_transient_bonds_of_node`]) and the flag P.
    /// 3. `DCM2_lc_sub_dependants::compute(normal, incremental, P)` ([`Self::lc_sub_dependants_compute`]). With
    ///    `false`, the count of `result` becomes the loop index `pass` and the code 1.
    /// 4. Else the three flags +17416, +18520, and +20680 lose their nodes, and the stack of the internal bonds
    ///    (+8936, empty in the port: refer to [`Self::lc_add_internal_bonds`]) is popped. With an empty stack of the
    ///    extra split markers (+11048, [`LastChance::extra`]), the code is 0. Else `lc_compute_flagged(normal,
    ///    incremental, extra, new flag, false)` gives the code 0 or 2.
    ///
    /// # Panics
    ///
    /// Where the steps panic.
    pub(super) fn lc_execute_solved(
        &mut self,
        p: Id<Partition>,
        lc: &mut LastChance,
        flags: [bool; 2],
        pass: i32,
        result: &mut LcReturn,
    ) {
        let [normal, incremental] = flags;
        let members: BTreeSet<Id<GNode>> = lc.sub.g.iter().map(|r| r.node).collect();
        let list = self.partitions[self.partition_of(lc.root)].resolved;
        let mut passive = BTreeSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if g == lc.root {
                break;
            }
            if !members.contains(&g) {
                self.passify_transient_bonds_of_node(g);
                passive.insert(g);
            }
        }
        if !self.lc_sub_dependants_compute(p, lc, normal, incremental, &mut passive) {
            result.count = pass;
            result.code = 1;
            return;
        }
        lc.flagged_g.clear();
        lc.flagged_d.clear();
        lc.flagged_r.clear();
        lc.sympatt.clear();
        if lc.extra.is_empty() {
            result.code = 0;
            return;
        }
        let extra: BTreeSet<Id<GNode>> = lc.extra.iter().copied().collect();
        let computed = self.lc_compute_flagged(p, [normal, incremental], &extra, &mut BTreeSet::new(), false);
        result.code = if computed { 0 } else { 2 };
    }

    /// `DCM2_lc_sub_dependants::compute(normal, incremental, P)` (0x673760) for the stack of the sub-dependants
    /// ([`LastChance::sub_dependants`]) and the flag P of `execute` (`passive`). O(n) in the nodes of the resolved
    /// list, and the cost of the computes.
    ///
    /// With an empty stack, each node of the resolved list with the flag P, from the head, gets slot 214
    /// (`activate_transient_bonds`, [`Self::activate_transient_bonds_of_node`]) and loses the flag. The result is
    /// `true`. Else each sub-dependant gets slot 29 with the status 11, then `lc_compute_flagged(normal, incremental,
    /// +1056, P, true)` ([`Self::lc_compute_flagged`]). With `false`, each sub-dependant gets slot 29 with the status
    /// 13.
    ///
    /// # Panics
    ///
    /// Where [`Self::lc_compute_flagged`] panics.
    fn lc_sub_dependants_compute(
        &mut self,
        p: Id<Partition>,
        lc: &LastChance,
        normal: bool,
        incremental: bool,
        passive: &mut BTreeSet<Id<GNode>>,
    ) -> bool {
        if lc.sub_dependants.is_empty() {
            let list = self.partitions[p].resolved;
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                if passive.remove(&g) {
                    self.activate_transient_bonds_of_node(g);
                }
            }
            return true;
        }
        for &g in lc.sub_dependants.iter().rev() {
            self.set_node_status(g, RESOLVED);
        }
        let flag: BTreeSet<Id<GNode>> = lc.sub_dependants.iter().copied().collect();
        if self.lc_compute_flagged(p, [normal, incremental], &flag, passive, true) {
            return true;
        }
        for &g in lc.sub_dependants.iter().rev() {
            self.set_node_status(g, UNDER_DEF);
        }
        false
    }

    /// `DCM2_idimension_system::lc_compute_flagged(normal, incremental, A, B, status_only)` (0x671790) with the flag A
    /// (`compute`) and the flag B (`activate`). The result is `false` if a compute fails. O(n) in the nodes of the
    /// resolved list, and the cost of the computes.
    ///
    /// The byte +2721 is 0 during the walk, thus a failed compute does not try a last chance again. For each node of
    /// the resolved list, from the head:
    ///
    /// 1. A node with the flag B gets slot 214 (`activate_transient_bonds`) and loses the flag.
    /// 2. A node with the flag A gets slot 54 (`reset_positioned_splits`) and slot 101 (`reset_status`), and then the
    ///    compute: `compute_node(node, normal, incremental, status_only)` ([`Self::compute_node`]), or
    ///    `recompute_chain` for a chain (the type 22). A failure makes the result `false`, and without `status_only`
    ///    it clears +2813.
    ///
    /// Slot 54 is empty for a plain node and a resolved set. The markers have their own slot 54 (0x9b4af0 and
    /// 0x9b1a10), which calls slot 53 (`reset_positioned`) of the split nodes: that slot clears the "positioned" flag
    /// of the split data, which the port does not keep. Slot 101 is the base (0x5edf90) for the classes of the port:
    /// slot 29 with the status 11, then slot 96 (`set_member_statuses`), which has no body. A success gives the node
    /// the flag +3112 of the system ([`crate::system::Partition::computed`]), and a failure clears it.
    ///
    /// # Panics
    ///
    /// For a chain: `DCM2_chain_g_node::recompute_chain` comes with task N.6, part b. Also where `compute_node`
    /// panics.
    fn lc_compute_flagged(
        &mut self,
        p: Id<Partition>,
        flags: [bool; 2],
        compute: &BTreeSet<Id<GNode>>,
        activate: &mut BTreeSet<Id<GNode>>,
        status_only: bool,
    ) -> bool {
        let [normal, incremental] = flags;
        self.partitions[p].walked = false;
        let mut ok = true;
        let list = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if activate.remove(&g) {
                self.activate_transient_bonds_of_node(g);
            }
            if !compute.contains(&g) {
                continue;
            }
            self.set_node_status(g, RESOLVED);
            if self.geometry(g).kind.0 == CHAIN {
                not_ported(
                    "DCM2_chain_g_node::recompute_chain in lc_compute_flagged",
                    0x67_1790,
                    "N.6 (part b)",
                );
            }
            let computed = self.compute_node(p, g, normal, incremental, status_only);
            self.mark_computed(p, g, computed);
            if !computed {
                ok = false;
                if !status_only {
                    self.partitions[p].compute_complete = false;
                }
            }
        }
        self.partitions[p].walked = true;
        ok
    }
}
