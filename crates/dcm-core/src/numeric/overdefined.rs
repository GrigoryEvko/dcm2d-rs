//! The partly over-defined set of a subdiagram: `DCM2_subdiagram::store_part_od_set` (0xaca180) and its steps,
//! `DCM2_subdiagram::set_status` (0xaaa2d0), slot 408 of a row (`set_overdefined`), `propagate_overdef` (0xac33a0),
//! and `set_overdef_on_path` (0xaa99a0).
//!
//! The call 3 of `resolvable` in `o4_tangent_circles` runs `store_part_od_set` (measured with `gdb`). The status 3
//! of the walks also goes to the fixed neighbours line 1 and point 4, and the last `set_status(1)` does not change
//! them back. The marks of the row dependence are 1 for the four rows, and the result is 0.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::RowDependence;
use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::e_node::ENode;
use crate::system::edit::status_slot;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, RNode, VNode};

/// The internal status 1 (`UNRESOLVED`): the last `set_status` of `store_part_od_set`.
const UNRESOLVED: i32 = 1;

/// The internal status 3: an over-defined node.
const OVER_DEFINED: i32 = 3;

/// The internal status 10 (`NOT_CHANGED`): the first `set_status` of `store_part_od_set`.
const NOT_CHANGED: i32 = 10;

/// The largest status that `set_status` (0xaaa2d0) gives to a v record: `NOT_CONSISTENT_PENDING | NOT_RESOLVABLE`.
const LARGEST_V_STATUS: i32 = 11;

/// The statuses of `DCM2_not_consistent` (0x7310c0): `status − 6 ≤ 3`, unsigned.
const NOT_CONSISTENT: core::ops::RangeInclusive<i32> = 6..=9;

/// The bond type 1 of `propagate_overdef`: the concentric class (+152) and the property bit 1 (CONCENTRIC).
pub const CONCENTRIC_BONDS: u32 = 1;

/// The bond type 3 of `propagate_overdef`: the parallel class (+148) and the property bit 3 (the types 4 and 5).
pub const PARALLEL_BONDS: u32 = 3;

/// The geometry types of a set (7 thru 10): `DCM2_g_node::my_set` and slot 96 (`set_member_statuses`) need sets.
const SET_TYPES: core::ops::RangeInclusive<i32> = 7..=10;

/// The set type 10 that `DCM2_d_node::pseudo_fixed` (0x404c60) accepts for a d node inside a set.
const SET_TYPE_10: i32 = 10;

impl<F: Application> System<F> {
    /// The internal status of a node in the present state: `DCM2_s_node::status` (0x9d6f90). O(1).
    fn node_status(&self, v: VNode) -> i32 {
        let k = status_slot(self.globals.apply_state.0);
        match v {
            VNode::D(d) => self.d_nodes[d].s_status[k],
            VNode::R(r) => self.r_nodes[r].s_status[k],
        }
    }

    /// Slot 232 of a v node: `DCM2_d_node::set_status` (0x4132e0) and `DCM2_r_node::set_status` (0x942a30). The
    /// two call `DCM2_s_node::set_status` (0x9d6660), which writes the status into the slot of the present state.
    /// O(1).
    fn set_v_node_status(&mut self, v: VNode, status: i32) {
        let k = status_slot(self.globals.apply_state.0);
        match v {
            VNode::D(d) => self.d_nodes[d].s_status[k] = status,
            VNode::R(r) => self.r_nodes[r].s_status[k] = status,
        }
    }

    /// `DCM2_subdiagram::set_non_algebraic(unresolvable, unknown)` (0xaaa5f0) of `seek_numerical` (0x648f90) for a
    /// subdiagram of the state 1 with no numeric solve. O(n + m) and the radius bonds of the members.
    ///
    /// 1. Each member (the g records, +56 and the count +48) gets `set_g_node_status(0)` (0xaa3540: slot 29, the
    ///    statuses of the members of a set, and slot 29 of the r node of each active radius bond), then slot 20
    ///    (`move_to_list(unresolvable, null)`).
    /// 2. Each v record (+72 and the count +64) gets slot 99 (`numerical_resolve(0, s)`): a d node with no equal
    ///    handler (+288) gets the status 0 and the bit 0x8000 of +296, and slot 61 (`free_subgraph`, 0x400cc0) acts
    ///    only for the status 11. An r node (0x942b30) and an e node (0x458150) get the status 0.
    /// 3. Each v record gets slot 101 with `unknown`: `DCM2_d_node::numerical_move_dependent` (0x3fe820) does nothing
    ///    with no equal handler, `DCM2_r_node::numerical_move_dependent` (0x93e8a0) calls slot 63 (`move_dependent`,
    ///    [`Self::r_move_dependent`]) for an r node with no variable (+128), and slot 101 of an e node is empty.
    ///
    /// # Panics
    ///
    /// For a v record of a star d node, a renormalised d node, a d node with an equal handler, or a renormalise r
    /// node: their slots 99 and 101 have their own steps (task N.7).
    pub fn subdiagram_set_non_algebraic(
        &mut self,
        p: Id<crate::system::Partition>,
        s: &Subdiagram,
        unresolvable: Id<crate::model::list::NodeList<GNode>>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) {
        use super::subdiagram::VRecord;
        for r in &s.g {
            let g = r.node;
            self.set_node_status(g, 0);
            if SET_TYPES.contains(&self.geometry(g).kind.0) {
                for m in self.set_members(g) {
                    self.set_node_status(m, 0);
                }
            }
            for n in self.active_radius_nodes(g) {
                self.set_v_node_status(VNode::R(n), 0);
            }
            crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unresolvable), None);
        }
        let records = s.v_array();
        for &record in &records {
            match record {
                VRecord::V(VNode::D(d)) => {
                    assert!(
                        self.star_of_d(d).is_none()
                            && !self.renormalised_v_record(d)
                            && self.d_nodes[d].equal.is_none(),
                        "numerical_resolve (slot 99) of a star d node, a renormalised d node, or a d node with an \
                         equal handler in DCM2_subdiagram::set_non_algebraic (0xaaa5f0) comes with task N.7"
                    );
                    self.set_v_node_status(VNode::D(d), 0);
                    self.d_nodes[d].flags |= super::node::D_NUMERICALLY_RESOLVED;
                }
                VRecord::V(VNode::R(n)) => {
                    assert!(
                        !self.r_renormalised(n),
                        "numerical_resolve (slot 99) of a renormalise r node in DCM2_subdiagram::set_non_algebraic \
                         (0xaaa5f0) comes with task N.7"
                    );
                    self.set_v_node_status(VNode::R(n), 0);
                }
                VRecord::E(e) => self.set_e_status(e, 0),
            }
        }
        for &record in &records {
            if let VRecord::V(VNode::R(n)) = record
                && self.r_nodes[n].variable.is_none()
            {
                self.r_move_dependent(p, n, unknown);
            }
        }
    }

    /// `DCM2_subdiagram::set_status(status, null)` (0xaaa2d0). O(n + m) and the radius bonds of the members.
    ///
    /// 1. Each member gets `set_g_node_status` (0xaa3540): slot 29 (`DCM2_g_node::set_status`, 0x930f20), which
    ///    does not write the statuses 4, 5, 14, and 15. Then slot 96 (`set_member_statuses`), which has no body for
    ///    a member that is not a set, and gives slot 29 to each member of a set (0x95c830). Then slot 29 of the r node
    ///    of each active radius bond (+176).
    /// 2. The second walk of the same radius bonds (0xaaa568 thru 0xaaa57f): an r node that slot 120 allows and whose
    ///    slot 82 (`renormalised`) is true gets slot 29 with `min(status, 11)`. Slot 82 gives 0 for a plain r node
    ///    (0x93dd40) and 1 for a `DCM2_renormalise_r_node` (0x93dec0). Thus the status 13 of a last chance gives 11
    ///    to the renormalise r node of a member circle, as `gdb` measured in the CAD session 6900 (the drag 2): the
    ///    first walk writes 13 (0xaa35ac), and the second walk writes 11 (0xaaa585).
    /// 3. Each v record gets slot 232 with `min(status, 11)`, then `DCM2_subdiagram::set_p_node_compute_statuses`
    ///    (0xaaa0e0, `subdiagram_set_p_node_compute_statuses`) with `status`.
    ///
    /// For a status of `DCM2_not_consistent` (6 thru 9, 0x7310c0), the original has a second branch without step 2.
    ///
    /// Slot 120 of the subdiagram is the base `allowed_to_overwrite_status`, thus each node gets its status. For a
    /// last-chance subdiagram, the slot is `DCM2_last_chance_subdiag::allowed_to_overwrite_status` (0x66d400): a
    /// member or a v node with the status 1 or 2 keeps its status (`status − 1 > 1`, unsigned).
    pub fn subdiagram_set_status(&mut self, s: &Subdiagram, status: i32) {
        self.subdiagram_write_statuses(s, status, true);
    }

    /// The writes of [`Self::subdiagram_set_status`]. With `p_nodes` false, the d records do not get
    /// `DCM2_subdiagram::set_p_node_compute_statuses`: the first loops of
    /// `DCM2_subdiagram::set_od_statuses_from_row_dependence` (0xac3570) write only the members (with
    /// `set_g_node_status`, 0xaa3540) and the v records (slot 232). These loops do not ask slot 120, thus a
    /// last-chance subdiagram also writes each status. O(n + m) and the radius bonds of the members.
    pub(crate) fn subdiagram_write_statuses(&mut self, s: &Subdiagram, status: i32, p_nodes: bool) {
        let allowed = |old: i32| !(p_nodes && s.last_chance && matches!(old, 1 | 2));
        // The branch of a status that is not `DCM2_not_consistent` (0xaaa4a0 thru 0xaaa585) has the second walk.
        let second_walk = p_nodes && !NOT_CONSISTENT.contains(&status);
        for r in &s.g {
            let g = r.node;
            if !allowed(self.s_status(g)) {
                continue;
            }
            self.set_node_status(g, status);
            // Slot 96 of a set (`DCM2_set_g_node::set_member_statuses(status, true)`, 0x95c830): slot 29 of each
            // member, from the head of the member list.
            if SET_TYPES.contains(&self.geometry(g).kind.0) {
                for m in self.set_members(g) {
                    self.set_node_status(m, status);
                }
            }
            let radii = self.active_radius_nodes(g);
            for &n in &radii {
                self.set_v_node_status(VNode::R(n), status);
            }
            if second_walk {
                for n in radii {
                    if allowed(self.node_status(VNode::R(n))) && self.r_renormalised(n) {
                        self.set_v_node_status(VNode::R(n), status.min(LARGEST_V_STATUS));
                    }
                }
            }
        }
        for v in &s.v {
            if allowed(self.v_node_status(v.node)) {
                self.set_v_node_status(v.node, status.min(LARGEST_V_STATUS));
                if let VNode::D(d) = v.node
                    && p_nodes
                {
                    self.subdiagram_set_p_node_compute_statuses(s, d, status);
                }
            }
        }
        // The e records of the v array get slot 29 (the base `DCM2_s_node::set_status`, 0x9d6660, of the e node vtable
        // 0xdbea40). The writes have no callback, thus their sequence after the d and r records changes no result.
        let k = status_slot(self.globals.apply_state.0);
        for &e in &s.equations {
            if allowed(self.e_nodes[e].s_status[k]) {
                self.set_e_status(e, status.min(LARGEST_V_STATUS));
            }
        }
    }

    /// `DCM2_subdiagram::set_p_node_compute_statuses(v, status)` (0xaaa0e0) of the d node `d`. O(n + f) in the
    /// members and the fixed records.
    ///
    /// A d node (slot 3, `a_d_node`) with the bit 0x10 of +296 (a p node on a bond) gets `find_pnodes` (0x8564b0).
    /// The p node of the first bond (+120) gets slot 232 (`DCM2_s_node::set_status(status, false)`) if the g node of
    /// that bond is a member (or `my_set` of it is a member) or a fixed record. Then the same for the p node of the
    /// other bond (+64). The status has no limit of 11, unlike the status of the v record.
    fn subdiagram_set_p_node_compute_statuses(&mut self, s: &Subdiagram, d: Id<DNode>, status: i32) {
        if self.d_nodes[d].flags & crate::system::p_node::D_HAS_P_NODE == 0 {
            return;
        }
        let first = self.d_nodes[d].bonds[0];
        let other = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let k = status_slot(self.globals.apply_state.0);
        for (p, h) in self.find_pnodes(d).into_iter().zip([first, other]) {
            if let Some(p) = p
                && Self::subdiagram_contains(s, self.bonds[h].g_node)
            {
                self.p_nodes.nodes[p].s_status[k] = status;
            }
        }
    }

    /// The status of a v node in the present state (`DCM2_s_node::status`). O(1).
    fn v_node_status(&self, v: VNode) -> i32 {
        let k = status_slot(self.globals.apply_state.0);
        match v {
            VNode::D(d) => self.d_nodes[d].s_status[k],
            VNode::R(r) => self.r_nodes[r].s_status[k],
        }
    }

    /// The r nodes of the active radius bonds (+176, the count at its +16) of a g node, from the head. O(r).
    pub(crate) fn active_radius_nodes(&self, g: Id<GNode>) -> Vec<Id<RNode>> {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return Vec::new();
        };
        let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(active)
            .map(|h| self.radius_bonds[h].r_node)
            .collect()
    }

    /// Slot 408 of a row, `set_overdefined`. O(1).
    ///
    /// - `DCM2_dimension_row::set_overdefined` (0x6d60f0): slot 232 with the status 3 for the graph node
    ///   (`DCM2_h_node::graph_node`, the set of a member) of the first bond (+120), for the graph node of its pair
    ///   (+64), and for the d node. An internal equal dimension (+288) also
    ///   writes the status 3 into its equal size g node, if the node has a record in `s`.
    /// - `DCM2_star_row::set_overdefined` (0x6d1f50) for a pattern row: [`Self::star_row_set_overdefined`].
    /// - `DCM2_radius_row::set_overdefined` (0x6cf860): slot 232 of the r node with the status 3.
    /// - `DCM2_singular_tangent_row::set_overdefined` (0x6d20a0): [`Self::singular_tangent_row_set_overdefined`].
    pub fn row_set_overdefined(&mut self, s: &Subdiagram, row: &MatrixRow) {
        // Slot 408 of a scale row and of a loop row is 0x6cf370, one `retn`.
        if row.scale.is_some() || row.loop_row.is_some() {
            return;
        }
        if let Some(pp) = &row.pp_on_l {
            let VNode::D(d) = row.d else {
                panic!("a DCM2_pp_on_l_row has a d node")
            };
            self.pp_on_l_set_overdefined(s, d, pp);
            return;
        }
        if let Some(singular) = &row.singular {
            self.singular_tangent_row_set_overdefined(s, singular);
            return;
        }
        if let Some(star) = row.pattern {
            self.star_row_set_overdefined(star);
            return;
        }
        let VNode::D(d) = row.d else {
            self.set_v_node_status(row.d, OVER_DEFINED);
            return;
        };
        self.dimension_row_set_overdefined(s, d);
    }

    /// `DCM2_equation_row::set_overdefined()` (slot 408, 0x6d1dd0) of the row of the e node `e`. The
    /// `DCM2_nl_equation_row` has the same slot. O(t · (n + f)) in the terms, the members, and the fixed records.
    ///
    /// 1. Slot 232 of the e node (`DCM2_s_node::set_status(3, false)`).
    /// 2. Each cf node of the stack (+240, the array +1032 with the count +1040) from the index 0: the owner (+24) of
    ///    the list (+8) of the cf node is a g node (a variable, or a geometry of a non-linear equation). If
    ///    `DCM2_subdiagram::contains(g, true, true)` (0xaafea0) is true, slot 232 of the g node with the status 3.
    /// 3. Then for a variable g node (slot 309, `variable_g`): if its v node (`variable_v`, 0xb7c0c0) is not null
    ///    and its slot 104 (`pseudo_fixed`) is true, the set of the v node gets the status 3:
    ///    - A d node (slot 7, `an_r_node`, is false, and slot 3, `a_d_node`, is true): slot 65 (`actual_d_node`)
    ///      gives the d node. If its slot 262 (`internal_to_set`) is true, the graph node of its first bond (+120).
    ///    - An r node (slot 67, `actual_r_node`): `my_set` of the g node of its radius bond (+120), if not null.
    ///
    /// The port has no set (`my_set` is null), thus the step 3 of an r node writes nothing. The port then does not
    /// call its `pseudo_fixed` (0x93e480), which only reads.
    pub fn equation_row_set_overdefined(&mut self, s: &Subdiagram, e: Id<ENode>) {
        self.set_e_status(e, OVER_DEFINED);
        let terms: Vec<Id<GNode>> = self.e_nodes[e].terms.iter().map(|t| t.variable).collect();
        for g in terms {
            if !Self::subdiagram_contains(s, g) {
                continue;
            }
            self.set_node_status(g, OVER_DEFINED);
            if !self.is_variable_g(g) {
                continue;
            }
            match self.variable_v(g) {
                Some(VNode::D(d)) => {
                    if self.d_pseudo_fixed(d) && self.internal_to_set(d) {
                        let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                        self.set_node_status(first, OVER_DEFINED);
                    }
                }
                Some(VNode::R(r)) => {
                    let circle = self.radius_bonds[self.r_nodes[r].bond].g_node;
                    if let Some(set) = self.my_set(circle) {
                        self.set_node_status(set, OVER_DEFINED);
                    }
                }
                None => {}
            }
        }
    }

    /// `DCM2_subdiagram::contains(g, true, true)` (0xaafea0): `true` if `g` (or `my_set` of `g`) is a member, or if
    /// `g` is a fixed record. The port has no set. O(n + f).
    fn subdiagram_contains(s: &Subdiagram, g: Id<GNode>) -> bool {
        s.g.iter().chain(&s.fixed).any(|r| r.node == g)
    }

    /// `DCM2_variable_g_node::variable_v()` (0xb7c0c0) of the variable g node `v`: the owner (+56) of the first
    /// active cf node of the cf list (+344) whose slot 4 (`an_e_node`) is false, else the owner of the cf node +528.
    /// The only cf node of a variable whose owner is not an e node is the cf node of its dimension, thus the result
    /// is that dimension. `None` for a free variable. O(1).
    pub(crate) fn variable_v(&self, v: Id<GNode>) -> Option<VNode> {
        let node = &self.g_nodes[v];
        if let Some(public) = node.public_variable.as_ref() {
            return public.dimension;
        }
        node.variable.as_ref().map(|chain| VNode::D(chain.d_node))
    }

    /// `DCM2_d_node::pseudo_fixed()` (slot 104, 0x404c60). Each d node class of the port has this slot. O(k) in the
    /// directed chain (+272), and O(n) for the variable test.
    ///
    /// 1. A d node with no variable (+128) gives `true`.
    /// 2. A d node with a directed d node (+272) gives `pseudo_fixed` of the last node of the chain.
    /// 3. If the g nodes of the first bond (+120) and of its pair (+64) have the fixed state 0 (+140), `true`.
    /// 4. Else slot 262 (`internal_to_set`) must be true, and the graph node of the first bond must have the type 10.
    ///    The inline copy of `internal_to_set` (for the class with the base slot) gives the type test directly for a
    ///    d node that is not of the type 46.
    fn d_pseudo_fixed(&self, d: Id<DNode>) -> bool {
        if !self.dimension_has_variable(d) {
            return true;
        }
        let mut last = d;
        while let Some(crate::system::directed::DirectedClass::Original { directed }) =
            self.d_nodes[last].directed_class
        {
            last = directed;
        }
        if last != d {
            return self.d_pseudo_fixed(last);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.g_nodes[g1].fixed == FixedState::FIXED && self.g_nodes[g2].fixed == FixedState::FIXED {
            return true;
        }
        self.internal_to_set(d) && self.geometry(g1).kind.0 == SET_TYPE_10
    }
    ///
    /// Slot 232 (`set_status(3, false)`) goes to `gact_node`, `goth_node`, the g node of the first bond (+120) of the
    /// star d node +544, the star, and then the star d nodes +528, +536, and +544, in that order. Slot 232 of the
    /// pattern star, of the pattern node, and of the star d nodes is the base `set_status` of the class: `gdb` measured
    /// 0x930f20 for the four g nodes and 0x4132e0 for the three d nodes in the CAD seed 11493.
    pub fn star_row_set_overdefined(&mut self, star: Id<GNode>) {
        for g in [
            self.gact_node(star),
            self.goth_node(star),
            self.star_third_node(star),
            star,
        ] {
            self.set_node_status(g, OVER_DEFINED);
        }
        for d in self.star_d_nodes(star) {
            self.set_v_node_status(VNode::D(d), OVER_DEFINED);
        }
    }

    /// Slot 232 with the status 3 (over-defined) for the d node of the bond `h`, then for the graph node of `h`, then
    /// for the graph node of its pair (+64), as `DCM2_pp_on_l_row::set_overdefined` (0x6d3ea0) marks a COINCIDENT.
    /// The graph node (`DCM2_h_node::graph_node`) of a set member is its set. O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no pair.
    pub(super) fn bond_set_overdefined(&mut self, h: Id<Bond>) {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        self.set_v_node_status(VNode::D(self.bonds[h].d_node), OVER_DEFINED);
        self.set_node_status(self.graph_node(self.bonds[h].g_node), OVER_DEFINED);
        self.set_node_status(self.graph_node(self.bonds[pair].g_node), OVER_DEFINED);
    }

    /// `DCM2_dimension_row::set_overdefined` (0x6d60f0) of the d node `d`: refer to [`Self::row_set_overdefined`].
    /// O(n) in the records.
    ///
    /// An internal equal dimension (`an_internal_equal_dimension`) then takes the owner (+24) of the list (+8) of its
    /// hes node (slot 76, `hes_node`): the equal size g node. If that node has a numeric record (+296), its slot 232
    /// (the base `DCM2_g_node::set_status`, 0x930f20, for a `DCM2_equal_dist`) gets the status 3. The port takes the
    /// record of the node in `s`, and only while `s` holds its numerics ([`Subdiagram::numerics`]):
    /// `init_numerics` (0xacc330) writes the pointer +296 and `reset_flags` (0xabb690) at the end of `resolvable`
    /// writes null. `gdb` measured the equal size of an EQUAL in the `wide` model of the seed 10666: the
    /// `store_part_od_set` of `resolvable` gives it the status 3, but `set_od_statuses_from_row_dependence` of the
    /// partly over-defined node (its constructor and its compute) finds +296 null, and the status stays 10.
    pub(super) fn dimension_row_set_overdefined(&mut self, s: &Subdiagram, d: Id<DNode>) {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        // `DCM2_h_node::graph_node` of the two bonds: the set of a member gets the status (measured with `gdb` in the
        // drag of a member of an over-defined scalable set, the API seed 2509).
        let (g1, g2) = (
            self.graph_node(self.bonds[first].g_node),
            self.graph_node(self.bonds[pair].g_node),
        );
        self.set_node_status(g1, OVER_DEFINED);
        self.set_node_status(g2, OVER_DEFINED);
        self.set_v_node_status(VNode::D(d), OVER_DEFINED);
        if let Some(
            EqualLink::Handler { size, .. } | EqualLink::Derivative { size, .. } | EqualLink::Parameter { size, .. },
        ) = self.d_nodes[d].equal
            && s.numerics
            && Self::subdiagram_record(s, size).is_some()
        {
            self.set_node_status(size, OVER_DEFINED);
        }
    }

    /// `DCM2_singular_tangent_row::set_overdefined()` (slot 408, 0x6d20a0) of the row `row`. O(b) in the active bonds of
    /// the point and of the first curve.
    ///
    /// With the bonds of the sing tang data (the COINCIDENT of the search +120, the other COINCIDENT +128, and the
    /// TANGENT +136) and the point, the first curve, and the second curve of the row (+152, +160, +168):
    ///
    /// 1. If `DCM2_subdiagram::contains` (0xab0370) gives the d node of the COINCIDENT +120: slot 232 with the status 3
    ///    of the graph node of the first bond (+120) of the d node, then of the graph node of its pair (+64), then of
    ///    the d node. The same for the COINCIDENT +128.
    /// 2. The same three statuses for the TANGENT +136, with no test.
    /// 3. The active COINCIDENT bonds of the point (`store_all_active(6)`, from the top): the first bond whose
    ///    partner has a graph node with an identity class (+144) more than 0 that is the class of the second curve
    ///    gives the status 3 to its d node, to the graph node of the bond, and to the graph node of the partner.
    /// 4. The same for the active TANGENT bonds of the first curve (`store_all_active(7)`).
    ///
    /// # Panics
    ///
    /// If the sing tang data has no TANGENT bond.
    pub fn singular_tangent_row_set_overdefined(
        &mut self,
        s: &Subdiagram,
        row: &crate::numeric::singular_tangent_row::SingularTangentRow,
    ) {
        let data = &row.data;
        for h in [data.coincident, data.other].into_iter().flatten() {
            let d = self.bonds[h].d_node;
            if super::allow_fixed::subdiagram_contains(s, self, d) {
                self.d_node_ends_overdefined(d);
            }
        }
        let tangent = data
            .tangent
            .expect("a singular tangent row has the TANGENT bond of its sing tang data (+136)");
        self.d_node_ends_overdefined(self.bonds[tangent].d_node);
        let class = self.g_nodes[row.g[2]].identity_class;
        for (g, kind) in [
            (row.g[0], ConstraintKind::COINCIDENT),
            (row.g[1], ConstraintKind::TANGENT),
        ] {
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(g, kind, None, &mut stack);
            let found = stack.iter().rev().copied().find(|&h| {
                let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                let c = self.g_nodes[self.graph_node(self.bonds[pair].g_node)].identity_class;
                c > 0 && c == class
            });
            if let Some(h) = found {
                let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                self.set_v_node_status(VNode::D(self.bonds[h].d_node), OVER_DEFINED);
                self.set_node_status(self.graph_node(self.bonds[h].g_node), OVER_DEFINED);
                self.set_node_status(self.graph_node(self.bonds[pair].g_node), OVER_DEFINED);
            }
        }
    }

    /// The three statuses of a bond of the sing tang data in [`Self::singular_tangent_row_set_overdefined`]: slot 232
    /// with the status 3 of the graph node (`DCM2_h_node::graph_node`) of the first bond (+120) of `d`, of the graph
    /// node of its pair (+64), and of `d`. O(1).
    fn d_node_ends_overdefined(&mut self, d: Id<DNode>) {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        self.set_node_status(self.graph_node(self.bonds[first].g_node), OVER_DEFINED);
        self.set_node_status(self.graph_node(self.bonds[pair].g_node), OVER_DEFINED);
        self.set_v_node_status(VNode::D(d), OVER_DEFINED);
    }

    /// The record of a g node in a subdiagram (g node +296): a member record or a fixed record. O(n).
    fn subdiagram_record(s: &Subdiagram, g: Id<GNode>) -> Option<&NumericG> {
        s.g.iter().chain(&s.fixed).find(|r| r.node == g)
    }

    /// The node of the record that a record +60 gives: the member `p − 1` for `p > 0`, and the fixed record `!p`
    /// for `p < 0`. O(1).
    fn record_at(s: &Subdiagram, p: i32) -> Id<GNode> {
        if p < 0 {
            s.fixed[usize::try_from(!p).expect("a fixed index")].node
        } else {
            s.g[usize::try_from(p - 1).expect("a member index")].node
        }
    }

    /// The node whose status `propagate_overdef` (0xac33a0) and `set_overdef_on_path` (0xaa99a0) read for a g node:
    /// the node itself if it is unmovable (slot 94) or in a set (`my_set`), or if its record +60 is 0. Else the
    /// node of the record that +60 gives. O(n).
    ///
    /// The port keeps +60 in [`NumericG::children`]. The original uses +60 as the index of a parent record, and no
    /// step of the port writes it.
    ///
    /// # Panics
    ///
    /// For a movable node with no record in the subdiagram: the original reads the null pointer +296.
    #[must_use]
    pub fn overdef_representative(&self, s: &Subdiagram, g: Id<GNode>) -> Id<GNode> {
        if self.unmovable(g) || SET_TYPES.contains(&self.geometry(g).kind.0) {
            return g;
        }
        let record = Self::subdiagram_record(s, g).expect("a node of a v record has a record in the subdiagram");
        if record.children == 0 {
            g
        } else {
            Self::record_at(s, record.children)
        }
    }

    /// `DCM2_g_node::equivalent_by_bond_type(g, g, t)` (0x48cdf0) of a node with itself: the class of the bond type
    /// is not 0. The type 2 reads the identity class (+144, more than 0), 3 the parallel class (+148), and 1 the
    /// concentric class (+152). O(1).
    #[must_use]
    pub fn equivalent_to_itself(&self, g: Id<GNode>, bond_type: u32) -> bool {
        let node = &self.g_nodes[g];
        match bond_type {
            2 => node.identity_class > 0,
            3 => node.classes[0] != 0,
            1 => node.classes[1] != 0,
            _ => false,
        }
    }

    /// `DCM2_subdiagram::propagate_overdef(t)` (0xac33a0): from each member with the status 3, the walk of
    /// [`Self::set_overdef_on_path`] through the bonds of the type t. The flags of the walk are common to all the
    /// members. O(n · (n + b)) in the members and the bonds.
    ///
    /// A member starts a walk if the status of [`Self::overdef_representative`] is 3, the member has no flag, and
    /// [`Self::equivalent_to_itself`] is true for t.
    pub fn propagate_overdef(&mut self, s: &Subdiagram, bond_type: u32) {
        let mut flagged = HashSet::new();
        for r in &s.g {
            let g = r.node;
            let representative = self.overdef_representative(s, g);
            if self.s_status(representative) == OVER_DEFINED
                && !flagged.contains(&g)
                && self.equivalent_to_itself(g, bond_type)
            {
                let mut stack = Vec::new();
                self.set_overdef_on_path(s, g, &mut stack, bond_type, &mut flagged);
            }
        }
    }

    /// `DCM2_subdiagram::set_overdef_on_path(g, stack, t, flags)` (0xaa99a0): the walk through the bonds of the type
    /// t. Each node gets a flag one time. O(n + b) in the nodes and the bonds of the walk, with the recursion.
    ///
    /// 1. A node that has a flag stops the walk. Else it gets the flag.
    /// 2. The bonds from the head: a movable node (+140 not 0) uses each bond that is not passive (+52), and a fixed
    ///    node each bond whose pair is not passive. A bond counts if its d node has the property bit t (+284) and a v
    ///    record in the subdiagram (slot 824, `numeric_v`), and if the partner node has no flag.
    /// 3. The d node goes onto the stack. If the status of the representative of the partner is 3 (the manager globals
    ///    byte +29 is 0), each d node of the stack, the two ends of its first bond (with their representatives), and
    ///    the owners of the two bond lists get the status 3. Then the walk continues at the partner, and the d node
    ///    goes off the stack.
    /// 4. A fixed node stops after its bonds. A movable node with no record stops. A record with the +60 value 0
    ///    walks each later member whose +60 is the index (+64) of the record. A record with a value p continues at the
    ///    record p, with a flag test for a member.
    pub fn set_overdef_on_path(
        &mut self,
        s: &Subdiagram,
        start: Id<GNode>,
        stack: &mut Vec<Id<DNode>>,
        bond_type: u32,
        flagged: &mut HashSet<Id<GNode>>,
    ) {
        let mut g = start;
        if !flagged.insert(g) {
            return;
        }
        loop {
            let movable = self.g_nodes[g].fixed != FixedState::FIXED;
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let pair = self.bonds[h].pair.expect("a bond has a pair");
                let passive = if movable {
                    self.bonds[h].passive
                } else {
                    self.bonds[pair].passive
                };
                if !passive {
                    self.overdef_bond(s, h, stack, bond_type, flagged);
                }
            }
            if !movable {
                return;
            }
            let Some(record) = Self::subdiagram_record(s, g) else {
                return;
            };
            let parent = record.children;
            if parent == 0 {
                let own = record.index;
                let first = usize::try_from(own.max(0)).unwrap_or(0);
                for i in first..s.g.len() {
                    if s.g[i].children == own {
                        let member = s.g[i].node;
                        self.set_overdef_on_path(s, member, stack, bond_type, flagged);
                    }
                }
                return;
            }
            g = Self::record_at(s, parent);
            if !flagged.insert(g) {
                return;
            }
        }
    }

    /// One bond of [`Self::set_overdef_on_path`] (0xaa99a0, LABEL_12): the test of the d node and the partner, the
    /// status 3 of the stack, and the walk from the partner. O(k) in the stack, and the cost of the walk.
    fn overdef_bond(
        &mut self,
        s: &Subdiagram,
        h: Id<Bond>,
        stack: &mut Vec<Id<DNode>>,
        bond_type: u32,
        flagged: &mut HashSet<Id<GNode>>,
    ) {
        let d = self.bonds[h].d_node;
        let numeric_v = s.v.iter().any(|v| v.node == VNode::D(d));
        if self.d_nodes[d].properties & (1 << bond_type) == 0 || !numeric_v {
            return;
        }
        let pair = self.bonds[h].pair.expect("a bond has a pair");
        let partner = self.bonds[pair].g_node;
        if flagged.contains(&partner) {
            return;
        }
        stack.push(d);
        let representative = self.overdef_representative(s, partner);
        if self.s_status(representative) == OVER_DEFINED {
            for &x in stack.iter().rev() {
                self.set_v_node_status(VNode::D(x), OVER_DEFINED);
                for end in self.d_nodes[x].bonds {
                    let g = self.bonds[end].g_node;
                    let representative = self.overdef_representative(s, g);
                    self.set_node_status(representative, OVER_DEFINED);
                    self.set_node_status(g, OVER_DEFINED);
                }
            }
        }
        self.set_overdef_on_path(s, partner, stack, bond_type, flagged);
        stack.pop();
    }

    /// `DCM2_subdiagram::store_part_od_set()` (0xaca180): the result is `true` if the over-defined rows do not
    /// cover the subdiagram. O(n + m) and the cost of the jiggle, of the rank, and of the walks.
    ///
    /// 1. `jiggle_and_restart(0.1, false)`, and a local `DCM2_row_dependence` with
    ///    `matrix_rank(local, null, null, false, 0)` (0x765090).
    /// 2. [`Self::subdiagram_set_status`] with the status 10.
    /// 3. Each row from the head of the list +304 (the reverse order of the construction): if a row number that is
    ///    not negative is dependent in the dependence +200 (slot 3) or in the local dependence, slot 408
    ///    ([`Self::row_set_overdefined`]). The equation row of an e record gets
    ///    [`Self::equation_row_set_overdefined`].
    /// 4. [`Self::propagate_overdef`] with the bond types 1 and 3.
    /// 5. Each v record (with the e records) with the status 3 marks the row numbers of its row in the dependence +200
    ///    (`DCM2_subdiagram_row_dependence::mark_dependent`, 0x948850). The record +52 of the port is −1 (no step
    ///    writes it), thus the row is the row of the record itself.
    /// 6. The result is `true` if a member or a v record (with the e records) has the status 10. Then
    ///    `set_status(1)`.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn store_part_od_set(&mut self, s: &mut Subdiagram) -> bool {
        let _ = self.jiggle_and_restart(s, 0.1, false);
        let local = RowDependence::of_values(self.globals.resolutions.angular, self.subdiagram_row_dependence(s));
        self.subdiagram_set_status(s, NOT_CHANGED);
        for row in s.rows.iter().rev() {
            let dependent = row
                .numbers
                .iter()
                .filter_map(|&k| usize::try_from(k).ok())
                .any(|k| !s.dependence.independent(k) || !local.base_independent(k));
            if dependent {
                self.row_set_overdefined(s, row);
            }
        }
        // The equation rows are in the row list at their positions. Each write of slot 408 is the status 3 with no
        // callback, thus their sequence after the other rows changes no result.
        for (i, &k) in s.nl_rows.iter().enumerate() {
            if usize::try_from(k).is_ok_and(|k| !s.dependence.independent(k) || !local.base_independent(k)) {
                self.equation_row_set_overdefined(s, s.equations[i]);
            }
        }
        self.propagate_overdef(s, CONCENTRIC_BONDS);
        self.propagate_overdef(s, PARALLEL_BONDS);
        for (i, v) in s.v.iter().enumerate() {
            if self.node_status(v.node) != OVER_DEFINED {
                continue;
            }
            if let Some(row) = s.row_of_record(i).map(|row| &s.rows[row]) {
                for k in row.numbers.iter().filter_map(|&k| usize::try_from(k).ok()) {
                    s.dependence.mark_dependent(k);
                }
            }
        }
        // The e records are in the v array (+72) of the original, each with its equation row.
        let k = status_slot(self.globals.apply_state.0);
        for (i, &e) in s.equations.iter().enumerate() {
            if self.e_nodes[e].s_status[k] == OVER_DEFINED
                && let Some(number) = s.nl_rows.get(i).and_then(|&n| usize::try_from(n).ok())
            {
                s.dependence.mark_dependent(number);
            }
        }
        let open = s.g.iter().any(|r| self.s_status(r.node) == NOT_CHANGED)
            || s.v.iter().any(|v| self.node_status(v.node) == NOT_CHANGED)
            || s.equations.iter().any(|&e| self.e_nodes[e].s_status[k] == NOT_CHANGED);
        self.subdiagram_set_status(s, UNRESOLVED);
        open
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::circle_2_alone;

    /// The counter +20 counts the values that are not 1.0. A mark makes the row dependent, and the first mark makes
    /// the byte array.
    #[test]
    fn the_row_dependence_counts_and_marks_its_rows() {
        let mut d = RowDependence::of_values(1.0e-3, vec![0.0, 1.0, 0.5, 1.0e-4]);
        assert_eq!(d.counter, 3);
        assert_eq!(d.n_independent(), 2);
        assert!(d.independent(3) && d.base_independent(3));
        d.mark_dependent(3);
        assert_eq!(d.marks, Some(vec![false, false, false, true]));
        assert!(!d.independent(3) && d.base_independent(3));
        assert_eq!(d.n_independent(), 1);
        assert_eq!(RowDependence::empty(1.0).n_independent(), 0);
    }

    /// The dependent values 0.5, 0.3, and 1.0e-4 (the value 1.0 does not count) have the mean 0.2667. Thus the limit
    /// is 2.667e-4, and only the value 1.0e-4 becomes −1.0. With no dependent value, nothing changes.
    #[test]
    fn eliminate_weak_dependences_frees_the_rows_below_a_thousandth_of_the_mean() {
        let mut d = RowDependence::of_values(1.0e-5, vec![0.5, 1.0, 0.3, 1.0e-4, 0.0]);
        d.eliminate_weak_dependences();
        assert_eq!(d.values, vec![0.5, 1.0, 0.3, -1.0, 0.0]);
        let mut free = RowDependence::of_values(1.0, vec![0.5, 0.25]);
        free.eliminate_weak_dependences();
        assert_eq!(free.values, vec![0.5, 0.25]);
    }

    /// `set_status(10)` gives 10 to the circle 2, to the r node of its radius bond, and to the v records, as in the
    /// call 3 of `o4_tangent_circles`. The fixed neighbours do not change.
    #[test]
    fn set_status_writes_the_members_their_radius_nodes_and_the_v_records() {
        let (mut s, sub, _) = circle_2_alone();
        let fixed: Vec<i32> = sub.fixed.iter().map(|r| s.s_status(r.node)).collect();
        s.subdiagram_set_status(&sub, NOT_CHANGED);
        assert_eq!(s.s_status(sub.g[0].node), NOT_CHANGED);
        assert!(sub.v.iter().all(|v| s.node_status(v.node) == NOT_CHANGED));
        let radius = s.active_radius_nodes(sub.g[0].node);
        assert_eq!(radius.len(), 1);
        assert_eq!(s.node_status(VNode::R(radius[0])), NOT_CHANGED);
        assert_eq!(sub.fixed.iter().map(|r| s.s_status(r.node)).collect::<Vec<_>>(), fixed);
        s.subdiagram_set_status(&sub, 13);
        assert!(sub.v.iter().all(|v| s.node_status(v.node) == LARGEST_V_STATUS));
    }

    /// The call 3 of `o4_tangent_circles` (the parameters 01 01 01 00 01 01 00) with the facts that `gdb` measures
    /// in `store_part_od_set` (0xaca180): the three rows are over-defined, the walk of the bond type 1 goes from the
    /// circle 2 through the concentric 15 to the point 4, the marks are 1 for the four rows, and the result is 0.
    /// Thus the state stays 0. The circle and the v records get the status 1 again, but the fixed line 1 and point
    /// 4 keep the status 3.
    #[test]
    fn the_call_3_of_the_tangent_circles_marks_the_four_rows() {
        let (mut s, mut sub, d) = circle_2_alone();
        let mut params = SubResolvabilityParameters([true, true, true, false, true, true, false]);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, false, None), 0);
        assert_eq!((sub.n, sub.m, sub.state), (3, 4, 0));
        assert_eq!(sub.dependence.marks, Some(vec![true; 4]));
        assert_eq!(sub.dependence.counter, 4);
        assert_eq!(s.s_status(sub.g[0].node), UNRESOLVED);
        assert!(sub.v.iter().all(|v| s.node_status(v.node) == UNRESOLVED));
        assert!(sub.fixed.iter().all(|r| s.s_status(r.node) == OVER_DEFINED));
        // The concentric 15 has the property bit 1, and the tangent 10 has not.
        assert_ne!(s.d_nodes[d[3]].properties & 1 << CONCENTRIC_BONDS, 0);
        assert_eq!(s.d_nodes[d[0]].properties & 1 << CONCENTRIC_BONDS, 0);
    }

    /// `set_overdefined` of an equation row (0x6d1dd0) gives the status 3 to the e node and to each variable of its
    /// terms that is a member, as `gdb` measured in `store_part_od_set` of the CAD seeds 5880, 14589, 9306, and 7858
    /// (the statuses 10 become 3). A free variable has no v node, thus no other node changes. A variable that is not
    /// a member keeps its status.
    #[test]
    fn set_overdefined_of_an_equation_row_marks_the_e_node_and_its_member_variables() {
        let (mut s, mut sub, _) = circle_2_alone();
        s.app.variables.borrow_mut().extend([(97, 1.0), (98, 2.0)]);
        s.app.equations.insert(96, (0, 0.0));
        s.app.coefficients.extend([(95, 1.0), (94, 1.0)]);
        let member = s.add_free_variable(dcm_types::AppPtr::from_addr(97));
        let other = s.add_free_variable(dcm_types::AppPtr::from_addr(98));
        let e = s
            .add_equation(dcm_types::AppPtr::from_addr(96))
            .expect("a linear equation");
        assert_eq!(s.add_term(dcm_types::AppPtr::from_addr(95), e, member), 1);
        assert_eq!(s.add_term(dcm_types::AppPtr::from_addr(94), e, other), 1);
        sub.g.push(NumericG::new(member));
        for g in [member, other] {
            s.set_node_status(g, NOT_CHANGED);
        }
        s.set_e_status(e, NOT_CHANGED);
        s.equation_row_set_overdefined(&sub, e);
        let k = status_slot(s.globals.apply_state.0);
        assert_eq!(s.e_nodes[e].s_status[k], OVER_DEFINED);
        assert_eq!((s.s_status(member), s.s_status(other)), (OVER_DEFINED, NOT_CHANGED));
        assert!(s.variable_v(member).is_none());
    }

    /// A record +60 (the port field `children`) that is not 0 gives the node of the member `p − 1` or of the fixed
    /// record `!p`. An unmovable node is its own representative.
    #[test]
    fn the_record_60_selects_the_representative() {
        let (s, mut sub, _) = circle_2_alone();
        let c2 = sub.g[0].node;
        assert_eq!(s.overdef_representative(&sub, c2), c2);
        sub.g[0].children = -2;
        assert_eq!(s.overdef_representative(&sub, c2), sub.fixed[1].node);
        sub.g[0].children = -1;
        assert_eq!(s.overdef_representative(&sub, c2), sub.fixed[0].node);
        sub.g[0].children = 1;
        assert_eq!(s.overdef_representative(&sub, c2), c2);
        let p4 = sub.fixed[1].node;
        sub.fixed[1].children = 1;
        assert_eq!(s.overdef_representative(&sub, p4), p4);
    }

    /// A member whose record +60 is the index of the record of the start continues the walk from the start, and a
    /// start whose +60 gives a fixed record goes to that record.
    #[test]
    fn the_walk_continues_at_the_records_of_the_record_60() {
        let (mut s, [_, c2, ..], _, _) = crate::numeric::subdiagram::tests::tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        for (i, r) in sub.g.iter_mut().enumerate() {
            r.index = i32::try_from(i).expect("a small index") + 1;
        }
        for (j, r) in sub.fixed.iter_mut().enumerate() {
            r.index = !i32::try_from(j).expect("a small index");
        }
        let (first, second) = (sub.g[0].node, sub.g[1].node);
        sub.g[0].children = 0;
        sub.g[1].children = sub.g[0].index;
        let mut flagged = HashSet::new();
        s.set_overdef_on_path(&sub, first, &mut Vec::new(), CONCENTRIC_BONDS, &mut flagged);
        assert!(flagged.contains(&first) && flagged.contains(&second));
        sub.g[1].children = !1;
        let mut flagged = HashSet::new();
        s.set_overdef_on_path(&sub, second, &mut Vec::new(), PARALLEL_BONDS, &mut flagged);
        assert!(flagged.contains(&sub.fixed[1].node));
        assert!(!flagged.contains(&first));
    }

    /// The walk of the bond type 1 from the circle 2 with the status 3: the concentric 15 to the point 4 with the
    /// status 3 gives the status 3 to the d node and its two ends. The tangent 10 has no bit 1, thus the line 1
    /// keeps its status. The bond type 3 starts no walk, because the circle has no parallel class.
    #[test]
    fn propagate_overdef_follows_the_concentric() {
        let (mut s, sub, d) = circle_2_alone();
        let (c2, [l1, p4]) = (sub.g[0].node, [sub.fixed[0].node, sub.fixed[1].node]);
        let other = if s.geometry(l1).kind.0 == 1 { [l1, p4] } else { [p4, l1] };
        s.set_node_status(c2, OVER_DEFINED);
        s.set_node_status(other[1], OVER_DEFINED);
        s.set_node_status(other[0], UNRESOLVED);
        s.propagate_overdef(&sub, PARALLEL_BONDS);
        assert_eq!(s.node_status(VNode::D(d[3])), UNRESOLVED);
        s.propagate_overdef(&sub, CONCENTRIC_BONDS);
        assert_eq!(s.node_status(VNode::D(d[3])), OVER_DEFINED);
        assert_eq!(s.node_status(VNode::D(d[0])), UNRESOLVED);
        assert_eq!(s.s_status(other[0]), UNRESOLVED);
        assert_eq!((s.s_status(c2), s.s_status(other[1])), (OVER_DEFINED, OVER_DEFINED));
    }

    /// The row of a distance between two members of a scalable set gives the status 3 to the set (the graph node of
    /// the two bonds) and to the d node. The members keep their status, as `gdb` measured in the drag of a member of
    /// an over-defined scalable set (the API seed 2509).
    #[test]
    fn the_dimension_row_of_two_members_marks_their_set() {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::{DType, GType};
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::ScalableSet));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let p = [2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let d = s.add_d(AppPtr::from_addr(10), p[0], p[1]).expect("a dimension");
        s.add_to_set(p[0], set);
        s.add_to_set(p[1], set);
        for g in [set, p[0], p[1]] {
            s.set_node_status(g, UNRESOLVED);
        }
        let sub = Subdiagram::new(set, true);
        s.dimension_row_set_overdefined(&sub, d);
        assert_eq!(s.s_status(set), OVER_DEFINED);
        assert_eq!(s.node_status(VNode::D(d)), OVER_DEFINED);
        assert_eq!(p.map(|g| s.s_status(g)), [UNRESOLVED; 2]);
    }
}
