//! `DCM2_last_chance_subdiag::compute(normal, prop, incremental)` (0x678490): the numeric solve of the subdiagram of
//! the last chance, and its helpers `activate_passive` (0x66f030), `passify_active` (0x66f1e0), and
//! `lc_not_resolvable` (0x677cc0).
//!
//! Measured with `gdb` in `x2_comsol_polygon` (step 633, the call at the abort 3401; the call at the abort 3505 was
//! measured only for `lc_not_resolvable`, the result 3, and the 6 aborts): the stacks +15272,
//! +16328, +17384, +11048, and +8936 are empty at the start, and +96, +356, and +372 are 0. `activate_passive` makes
//! the bonds of the v records active, and each activation moves the bond to the head of its list. Thus the bonds of
//! the node 8 change from 8 43 7 (all passive) to 43 8 7, and `passify_active` gives 7 8 43 (all passive). That is the
//! new sequence of the bonds of the nodes 8, 10, and 4 in the second call of `build`. `lc_not_resolvable` gives 0.
//! Then `DCM2_subdiagram::compute(normal, prop, true, true)` calls slot 6 (`lc_modify_transforms`, 0x679c70), the
//! limited-dof pass gives 0, and the pass 4 applies (n 20, m 17, s 20). The solve takes 5 Newton steps with 6
//! aborts, `update_last_chance_cost` (slot 4) adds n·m·m, and the result is 3.

use dcm_frustum::app::Application;

use super::{LastChance, not_ported};
use crate::model::arena::Id;
use crate::system::nodes::{DNode, GNode, VNode};
use crate::system::{Partition, System};

/// The constraint type 7 of a d node (+236): `compute` keeps the circle root of such a d node of a circle
const TYPE_7: i32 = 7;
/// The constraint type 6 of a d node (+236): `compute` reads a passive bond of this type from a circle to a point
const TYPE_6: i32 = 6;

/// The activation codes of `activate_passive` (0x66f030), the arrays +26032 and +26040: for each item of the stack
/// of the v nodes from the top, 0 (no change), 1 (the two bonds), 2 (the second bond), or 3 (the first bond).
#[derive(Debug, Default)]
pub(super) struct Activations {
    /// The code of each v node, from the top of the stack +23888
    pub(super) v: Vec<(Id<DNode>, i32)>,
}

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::compute(normal, prop, incremental)` (0x678490). The result is 0 (a solve), 1 (no
    /// solve), or 2 (a v record is not satisfied). O(n + m) and the cost of the numeric solve.
    ///
    /// 1. The stack of the members (+24944) gets the node of each g record from the record 0, and the stack +26000
    ///    gets the cf nodes of the list +344 of each member. In the port only a public variable has a cf list, and
    ///    such a member stops by name. Thus the stack stays empty.
    ///
    /// `lc_not_resolvable` stops by name for the types 4 to 6: `DCM2_g_node::active_dependees` (0x795e50) gives
    /// `false` for each other type.
    /// 2. The stack of the v nodes (+23888) gets the node of each v record from the record 0. A d node of the type 7
    ///    with a circle end (the types 2 and 12) keeps its circle root (`set_circle_root`). If the root changes, the
    ///    two ends get the flag +19600.
    /// 3. The auto-reset flag `fl_subdiag_member` on the members. A circle member with a passive bond of the type 6 to
    ///    a point with the flag asks `circle_point_root_changed` (0x6704d0).
    /// 4. `activate_passive`, `set_minimized` (0xaa9230), and `DCM2_lc_equal_para_unlocker` (0x677710). The port
    ///    makes no `DCM2_equal_para` node, thus the unlocker has no p node.
    /// 5. With `lc_not_resolvable`, `passify_active` and the result 1. Else the object `DCM2_removed_components`
    ///    (0x840 bytes, empty stacks) and `DCM2_subdiagram::compute(normal, prop, true, true)`. The increment of the
    ///    counter +2400 of the manager has no reader in the port.
    ///
    /// # Panics
    ///
    /// For a member with a cf list, for an r node record, for a circle root of step 2 and step 3, for an active dependee of
    /// `lc_not_resolvable`, for the result 0 of the compute (the loop of the removed components), and at the slot 107
    /// (`satisfied`) of the v records after a solve: task N.6, part b. Also where the compute panics.
    pub(crate) fn lc_compute(
        &mut self,
        p: Id<Partition>,
        lc: &mut LastChance,
        normal: bool,
        propagate: bool,
        incremental: bool,
    ) -> i32 {
        let _ = incremental;
        lc.member_stack = lc.sub.g.iter().map(|r| r.node).collect();
        // Only a public variable has a cf list (+344) in the port (`PublicVariable::equations` and the cf node of a
        // dimension variable).
        if lc.member_stack.iter().any(|&g| self.is_public_variable(g)) {
            not_ported(
                "the cf nodes (the list +344) of a member in the compute of the last chance (the stack +26000)",
                0x67_856f,
                "N.6 (part b)",
            );
        }
        lc.v_stack = lc.sub.v.iter().map(|r| r.node).collect();
        for &v in &lc.v_stack {
            let VNode::D(d) = v else {
                not_ported(
                    "slot 65 (actual_d_node) of an r node record in the compute of the last chance",
                    0x67_87c1,
                    "N.6 (part b)",
                )
            };
            let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
            if self.d_nodes[d].kind.0 == TYPE_7 && self.d_ends(d).into_iter().any(circle) {
                not_ported(
                    "set_circle_root of a d node of the type 7 of a circle in the compute of the last chance",
                    0x67_88ff,
                    "N.6 (part b)",
                );
            }
        }
        for &g in &lc.member_stack {
            if !matches!(self.geometry(g).kind.0, 2 | 12) {
                continue;
            }
            for h in crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                let other = self.bonds[pair].g_node;
                let d = self.bonds[h].d_node;
                // The flag `fl_subdiag_member` (`set_flag_on_gnodes(flag, 1, 1, 0)`) can also be on the fixed
                // records, thus the test includes them, so that each possible case stops by name.
                let flagged = lc.member_stack.contains(&other) || lc.sub.fixed.iter().any(|r| r.node == other);
                let point_member = self.geometry(other).kind.0 == 0 && flagged;
                if self.bonds[h].passive && self.bonds[pair].passive && self.d_nodes[d].kind.0 == TYPE_6 && point_member
                {
                    not_ported(
                        "DCM2_last_chance_subdiag::circle_point_root_changed (from 0x678a1b)",
                        0x67_04d0,
                        "N.6 (part b)",
                    );
                }
            }
        }
        let activations = self.lc_activate_passive(lc);
        Self::lc_set_minimized(self, lc);
        if self.lc_not_resolvable(lc) {
            self.lc_passify_active(&activations);
            return 1;
        }
        let modify = super::modify::LcModify::of(lc);
        lc.sub.last_chance_cost = lc.cost;
        let result = self.subdiagram_compute(p, &mut lc.sub, normal, propagate, true, true, Some(&modify));
        lc.cost = lc.sub.last_chance_cost;
        if result == 0 {
            not_ported(
                "a_localised_solving_mode and the loop of the removed components after the result 0 in the compute of \
                 the last chance",
                0x67_8c80,
                "N.6 (part b)",
            );
        }
        self.lc_passify_active(&activations);
        if result <= 1 {
            return 1;
        }
        not_ported(
            "slot 107 (satisfied) of the v records after the solve of the last chance",
            0x67_8cf2,
            "N.6 (part b)",
        )
    }

    /// `DCM2_last_chance_subdiag::activate_passive()` (0x66f030): for each d node of the stack +23888 from the top,
    /// the passive bonds become active (`DCM2_h_node::activate`, which moves the bond to the head of its list). The
    /// code of each d node tells `passify_active` which bonds to make passive again. The stack +26000 of the cf nodes
    /// is empty in the port. O(m).
    pub(super) fn lc_activate_passive(&mut self, lc: &LastChance) -> Activations {
        let mut codes = Activations::default();
        for &v in lc.v_stack.iter().rev() {
            let VNode::D(d) = v else { continue };
            let [h0, h1] = self.d_nodes[d].bonds;
            let code = match (self.bonds[h0].passive, self.bonds[h1].passive) {
                (true, true) => {
                    self.activate_bond(h0);
                    self.activate_bond(h1);
                    1
                }
                (true, false) => {
                    self.activate_bond(h0);
                    3
                }
                (false, true) => {
                    self.activate_bond(h1);
                    2
                }
                (false, false) => 0,
            };
            codes.v.push((d, code));
        }
        codes
    }

    /// `DCM2_last_chance_subdiag::passify_active()` (0x66f1e0): for each d node in the sequence of
    /// `activate_passive`, the code 1 makes the two bonds passive (the first bond first), the code 2 the second bond,
    /// and the code 3 the first bond. `DCM2_h_node::passify` moves the bond to the tail of its list. O(m).
    pub(super) fn lc_passify_active(&mut self, codes: &Activations) {
        for &(d, code) in &codes.v {
            let [h0, h1] = self.d_nodes[d].bonds;
            match code {
                1 => {
                    self.passify_bond(h0);
                    self.passify_bond(h1);
                }
                2 => self.passify_bond(h1),
                3 => self.passify_bond(h0),
                _ => {}
            }
        }
    }

    /// `DCM2_subdiagram::set_minimized()` (0xaa9230): +356 is `true` if the d node of a v record (slot 3, then slot
    /// 65) is a minimum (slot 122, `is_a_minimum`). O(m).
    fn lc_set_minimized(&self, lc: &mut LastChance) {
        let minimum = (lc.sub.v.iter()).any(|r| matches!(r.node, VNode::D(d) if self.is_a_minimum(d)));
        lc.sub.minimum = minimum;
    }

    /// `DCM2_last_chance_subdiag::lc_not_resolvable()` (0x677cc0). O(n + m).
    ///
    /// The original (slot 62) of each member with active dependees gets a flag. Then a v record whose d node gives
    /// slot 204 and has an end whose original has the flag gives `true`, and a fixed record whose slot 304 gives
    /// `true` and whose slot 303 has the flag gives `true`. With "use best code" or with no v record, the v records
    /// give no `true`.
    ///
    /// `DCM2_g_node::active_dependees` (0x795e50) gives `false` for a type that is not 4, 5, or 6. For these types it
    /// looks for a bond of a d node of the type 15 or 24 whose first bond is on the node. With no flag, the result is
    /// `false`.
    ///
    /// # Panics
    ///
    /// For a member of the types 4 to 6: the slots 204, 303, and 304 come with task N.6, part b.
    fn lc_not_resolvable(&self, lc: &LastChance) -> bool {
        if lc.sub.g.iter().any(|r| (4..=6).contains(&self.geometry(r.node).kind.0)) {
            not_ported(
                "lc_not_resolvable with a member that has active dependees",
                0x67_7cc0,
                "N.6 (part b)",
            );
        }
        false
    }
}
