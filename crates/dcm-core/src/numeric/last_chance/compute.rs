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

use std::collections::BTreeSet;

use super::{LastChance, LcCf};
use crate::model::arena::Id;
use crate::model::status::TStatus;
use crate::numeric::subdiagram::VRecord;
use crate::system::nodes::{DNode, GNode, VNode};
use crate::system::variable_solve::Cf;
use crate::system::{Partition, System};

/// The constraint type 7 of a d node (+236): `compute` keeps the circle root of such a d node of a circle
const TYPE_7: i32 = 7;
/// The constraint type 6 of a d node (+236): `compute` reads a passive bond of this type from a circle to a point
const TYPE_6: i32 = 6;
/// The internal status `UNDER_DEF` (13)
const UNDER_DEF: i32 = 13;

/// The activation codes of `activate_passive` (0x66f030), the arrays +26032 and +26040: for each item of the stack
/// of the v nodes from the top, 0 (no change), 1 (the two bonds), 2 (the second bond), or 3 (the first bond).
#[derive(Debug, Default)]
pub(super) struct Activations {
    /// The code of each v node, from the top of the stack +23888
    pub(super) v: Vec<(Id<DNode>, i32)>,
    /// The code of each cf node, from the top of the stack +26000: the member, the cf node, and `true` for the code 1
    pub(super) cf: Vec<(Id<GNode>, LcCf, bool)>,
}

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::compute(normal, prop, incremental)` (0x678490). The result is 0 (a solve), 1 (no
    /// solve), or 2 (a v record is not satisfied). O(n + m) and the cost of the numeric solve.
    ///
    /// 1. The stack of the members (+24944) gets the node of each g record from the record 0, and the stack +26000
    ///    gets the cf nodes of the list +344 of each member, from the head ([`Self::lc_cf_list`]).
    /// 2. The stack of the v nodes (+23888) gets the node of each v record from the record 0. A d node of the type 7
    ///    with a circle end (the types 2 and 12) keeps its circle root ([`Self::lc_circle_root_changed`]). If the root
    ///    changes, the two ends get the flag +19600 ([`LastChance::circle_roots`]).
    /// 3. The auto-reset flag `fl_subdiag_member` on the members. A circle member with a passive bond of the type 6 to
    ///    a point with the flag asks `circle_point_root_changed` ([`Self::lc_circle_point_root_changed`]). The first
    ///    `true` gives the flag +19600 to each g record, and stops the walk.
    /// 4. `activate_passive`, `set_minimized` (0xaa9230), and `DCM2_lc_equal_para_unlocker` (0x677710,
    ///    [`Self::equal_para_unlock_help_objects`]). Its destructor (0x6763c0) locks the help objects again after each
    ///    path of the steps 5 and 6 ([`Self::equal_para_relock_help_objects`]).
    /// 5. With `lc_not_resolvable`, `passify_active` and the result 1. Else the object `DCM2_removed_components`
    ///    (0x840 bytes, empty stacks) and `DCM2_subdiagram::compute(normal, prop, true, true)`. The increment of the
    ///    counter +2400 of the manager has no reader in the port. After the result 0, the loop of the removed
    ///    components occurs only if `a_localised_solving_mode` (0x635b20) of the system of the seed gives `true`: the
    ///    solving mode (+2432) is 4 or 5. Each pass of the loop calls `DCM2_removed_components::remove` (0x6765a0) and
    ///    computes again, until the stack "to be removed" is empty, the cost (+26064) is more than half of the cost
    ///    limit (+26060), or the result is 1, 2, or 3.
    /// 6. `passify_active`. The result 0 or 1 of the compute gives 1, and the results 2 and 3 go to
    ///    [`Self::lc_solved`].
    ///
    /// # Panics
    ///
    /// Where the compute and [`Self::lc_solved`] panic.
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
        lc.cf_stack = lc
            .member_stack
            .iter()
            .flat_map(|&g| self.lc_cf_list(g).into_iter().map(move |cf| (g, cf)))
            .collect();
        lc.v_stack = lc.sub.v_array();
        for i in 0..lc.v_stack.len() {
            // Slot 65 (`actual_d_node`) of an r node and of an e node gives null (0xb85430), thus such a record has no
            // circle root.
            let VRecord::V(VNode::D(d)) = lc.v_stack[i] else {
                continue;
            };
            let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
            if self.d_nodes[d].kind.0 == TYPE_7
                && self.d_ends(d).into_iter().any(circle)
                && self.lc_circle_root_changed(d)
            {
                for g in self.d_ends(d) {
                    if !lc.circle_roots.contains(&g) {
                        lc.circle_roots.push(g);
                    }
                }
            }
        }
        'members: for &g in &lc.member_stack {
            if !matches!(self.geometry(g).kind.0, 2 | 12) {
                continue;
            }
            for h in crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                let other = self.bonds[pair].g_node;
                let d = self.bonds[h].d_node;
                // The flag `fl_subdiag_member` (`set_flag_on_gnodes(flag, 1, 1, 0)`) is on the g records and on the
                // fixed records (0xaaf760).
                let flagged = lc.member_stack.contains(&other) || lc.sub.fixed.iter().any(|r| r.node == other);
                let point_member = self.geometry(other).kind.0 == 0 && flagged;
                if self.bonds[h].passive
                    && self.bonds[pair].passive
                    && self.d_nodes[d].kind.0 == TYPE_6
                    && point_member
                    && self.lc_circle_point_root_changed(g, other)
                {
                    // Decompiled lines 359 thru 384 of 0x678490: each g record from the record 0 gets the flag
                    // +19600, and the walk of the members stops.
                    for r in &lc.sub.g {
                        if !lc.circle_roots.contains(&r.node) {
                            lc.circle_roots.push(r.node);
                        }
                    }
                    break 'members;
                }
            }
        }
        let activations = self.lc_activate_passive(lc);
        Self::lc_set_minimized(self, lc);
        let members: Vec<Id<GNode>> = lc.sub.g.iter().map(|r| r.node).collect();
        let v_records: BTreeSet<Id<DNode>> = lc
            .v_stack
            .iter()
            .filter_map(|v| match v {
                VRecord::V(VNode::D(d)) => Some(*d),
                _ => None,
            })
            .collect();
        let unlocked = self.equal_para_unlock_help_objects(&members, &v_records);
        let result = self.lc_compute_unlocked(p, lc, &activations, normal, propagate, incremental);
        // The destructor of the unlocker (0x6763c0) at the label 63 of 0x678490, after each path.
        self.equal_para_relock_help_objects(&unlocked);
        result
    }

    /// The part of `compute` (0x678490) from `lc_not_resolvable` to the end, while the unlocker of
    /// [`Self::lc_compute`] holds the help objects of the equal parameters open. O(n + m) and the cost of the numeric
    /// solve.
    ///
    /// # Panics
    ///
    /// Refer to [`Self::lc_compute`].
    fn lc_compute_unlocked(
        &mut self,
        p: Id<Partition>,
        lc: &mut LastChance,
        activations: &Activations,
        normal: bool,
        propagate: bool,
        incremental: bool,
    ) -> i32 {
        if self.lc_not_resolvable(lc) {
            self.lc_passify_active(activations);
            return 1;
        }
        let modify = super::modify::LcModify::of(lc);
        lc.sub.last_chance_cost = lc.cost;
        lc.sub.last_chance_drag_mode = lc.drag_mode;
        lc.sub.removed_components = Some(crate::numeric::subdiagram::RemovedComponents::default());
        let mut result = self.subdiagram_compute(p, &mut lc.sub, normal, propagate, true, true, Some(&modify));
        let seed = self.partition_of(lc.sub.seed);
        if result == 0 && matches!(self.partitions[seed].mode, 4 | 5) {
            // The loop of the removed components: each pass moves the top of the stack "to be removed" to the stack
            // "removed", which `process_for_compute` fixes, and computes again. A cost (+26064) more than half of the
            // cost limit (+26060), or a result 1 thru 3, stops the loop.
            let mut stop = false;
            while !stop
                && lc
                    .sub
                    .removed_components
                    .as_mut()
                    .is_some_and(crate::numeric::subdiagram::RemovedComponents::remove)
            {
                result = self.subdiagram_compute(p, &mut lc.sub, normal, propagate, true, true, Some(&modify));
                stop = lc.sub.last_chance_cost > lc.cost_limit / 2 || (1..=3).contains(&result);
            }
        }
        lc.cost = lc.sub.last_chance_cost;
        lc.sub.removed_components = None;
        self.lc_passify_active(activations);
        if result <= 1 {
            return 1;
        }
        self.lc_solved(lc, result, incremental)
    }

    /// The end of `compute` (0x678490, decompiled lines 455 thru 494) after a solve with the result 2 or 3. The result
    /// is 0, or 2 if a v record is not satisfied. O(n + m), and the walks of `set_increm`.
    ///
    /// 1. Slot 107 (`satisfied(0, 1, false)`) of the node of each item of the stack +23888, from the top. The first
    ///    item that is not satisfied gives 2. The second argument 1 only stops the warning of an r node.
    /// 2. With `main_compute` (0x634bc0: the state is 1 or 4), the counts of the g and v records go into the solve
    ///    statuses of the partition of the seed (`set_used_last_chance_solving`, 0x981f70).
    /// 3. The t status t: with the result 3, 1 if a fixed record has the t status 1, else 2. With the result 2, 1.
    ///    Each member of the stack +24944 and the root get t (`DCM2_g_node::set_t_status`, 0x5f54f0).
    /// 4. `set_increm` ([`Self::lc_set_increm`]), slot 29 of the root with the status 13 (`UNDER_DEF`), and
    ///    `DCM2_subdiagram::set_status(UNDER_DEF, null)` ([`Self::subdiagram_set_status`]).
    ///
    /// # Panics
    ///
    /// Where slot 107 and `set_increm` panic.
    fn lc_solved(&mut self, lc: &mut LastChance, result: i32, incremental: bool) -> i32 {
        for &v in lc.v_stack.iter().rev() {
            let satisfied = match v {
                VRecord::V(VNode::D(d)) => self.d_node_satisfied(d),
                VRecord::V(VNode::R(r)) => self.r_node_satisfied(r),
                VRecord::E(e) => self.e_node_satisfied(e),
            };
            if !satisfied {
                return 2;
            }
        }
        // `main_compute` (0x634bc0) of the dimension system (+32): the apply state 1 or 4. Then the statuses of the
        // partition of the seed (+40, slot 224) get the g and the v record counts (+48, +64). The v records of the
        // original also hold the e records (`Subdiagram::v_array`).
        if matches!(self.globals.apply_state.0, 1 | 4) {
            let count = |n: usize| i32::try_from(n).unwrap_or(i32::MAX);
            let v = lc.sub.v.len() + lc.sub.equations.len();
            self.subdiagram_statuses(&lc.sub)
                .set_used_last_chance_solving(count(lc.sub.g.len()), count(v));
        }
        let resolution = lc
            .sub
            .fixed
            .iter()
            .any(|r| self.t_status(r.node) == TStatus::Resolution);
        let t = if result != 3 || resolution {
            TStatus::Resolution
        } else {
            TStatus::Exact
        };
        let k = self.globals.apply_state.slot();
        for &g in lc.member_stack.iter().rev().chain(std::iter::once(&lc.root)) {
            self.g_nodes[g].t_status[k] = t;
        }
        self.lc_set_increm(lc, incremental);
        self.set_node_status(lc.root, UNDER_DEF);
        self.subdiagram_set_status(&lc.sub, UNDER_DEF);
        0
    }

    /// The circle root test of `compute` (0x678490, decompiled lines 274 thru 283) for the d node `d`: `true` if
    /// `DCM2_d_node::set_circle_root()` (0x407160, [`Self::set_circle_root`]) changes the root of the chirality 1
    /// (+244). O(1).
    ///
    /// `DCM2_preserve_full_root_information` (0x43a750) keeps the two circle roots (+240 and +244), and its part
    /// `DCM2_preserve_base_root_information` (0x2b6f20) keeps the two roots of the dimension data (slot 40) and the
    /// bits 0x20000, 0x40000, 0x10000, and 0x10 of its flag word (+120). The two destructors (0x43a7c0 and 0x2b6fd0)
    /// write them back: `set_circle_root(r, b, ch)` (0x405b40) with the chirality 0 then 1, `set_root` with the
    /// chirality 0 then 1, and then the four bits. `b` is the byte g2 globals +138, which also limits the writes.
    /// Thus the root lock and the other changes of `set_circle_root` stay.
    fn lc_circle_root_changed(&mut self, d: Id<DNode>) -> bool {
        const KEPT_BITS: u32 = 0x2_0000 | 0x4_0000 | 0x1_0000 | 0x10;
        let apply = self.globals.root_writes;
        let circle_roots = self.d_nodes[d].circle_roots;
        let (roots, bits) = (self.d_nodes[d].data.roots, self.d_nodes[d].data.flags & KEPT_BITS);
        self.set_circle_root(d);
        let after = self.d_nodes[d].circle_roots[1];
        self.set_circle_root_to(d, circle_roots[0], apply, 0);
        self.set_circle_root_to(d, circle_roots[1], apply, 1);
        let data = &mut self.d_nodes[d].data;
        data.set_root(roots[0], apply, 0);
        data.set_root(roots[1], apply, 1);
        data.flags = (data.flags & !KEPT_BITS) | bits;
        circle_roots[1] != after
    }

    /// `DCM2_last_chance_subdiag::circle_point_root_changed(circle, point)` (0x6704d0): `true` if the point is on the
    /// other side of the centre of the circle in the apply state 0. O(1).
    ///
    /// 1. v = p − c in the present apply state, with c the centre of the circle (slot 53 with `true`) and p the
    ///    position of the point (slot 50 with `true`). If |v| is not more than L (the linear resolution, manager
    ///    globals +88), the result is `false`.
    /// 2. In the apply state 0 (`DCM2_apply_transforms(0, g2 globals, true)`, which writes the state back at its
    ///    end): w = p − c again. If |w| is not more than L, the result is `false`.
    /// 3. Else the result is −A > `normalise(v) % normalise(w)` (the scalar product), with A the angular resolution
    ///    (+96). A NaN gives `false`.
    ///
    /// The reads of a point and of a circle record nothing (refer to `BondGeometry::value`).
    pub(super) fn lc_circle_point_root_changed(&mut self, circle: Id<GNode>, point: Id<GNode>) -> bool {
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let offset = |s: &Self| {
            let view = s.bond_globals().view;
            let c = s.bond_geometry(circle).value(&view);
            let p = s.bond_geometry(point).value(&view);
            p - c
        };
        let v = offset(self);
        if crate::branch::jbe(v.length(), linear) {
            return false;
        }
        let state = std::mem::take(&mut self.globals.apply_state);
        let w = offset(self);
        self.globals.apply_state = state;
        if crate::branch::jbe(w.length(), linear) {
            return false;
        }
        -angular > v.normalised().dot(w.normalised())
    }

    /// `DCM2_last_chance_subdiag::activate_passive()` (0x66f030): for each d node of the stack +23888 from the top,
    /// the passive bonds become active (`DCM2_h_node::activate`, which moves the bond to the head of its list). The
    /// code of each d node tells `passify_active` which bonds to make passive again. Then each cf node of the stack
    /// +26000 from the top: a passive cf node (+52 is 1) gets the code 1, and `DCM2_ap_node::activate` (0x61d9f0)
    /// makes it active if `DCM2_cf_node::variable_v_replaced` (0x2d56b0) gives `false` ([`Self::lc_cf_replaced`]).
    /// Each other cf node gets the code 0. O(m + c).
    pub(super) fn lc_activate_passive(&mut self, lc: &LastChance) -> Activations {
        let mut codes = Activations::default();
        for &v in lc.v_stack.iter().rev() {
            let VRecord::V(VNode::D(d)) = v else { continue };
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
        for &(g, cf) in lc.cf_stack.iter().rev() {
            if cf.passive && !self.lc_cf_replaced(g, cf) {
                self.lc_set_cf_passive(g, cf, false);
            }
            codes.cf.push((g, cf, cf.passive));
        }
        codes
    }

    /// `DCM2_cf_node::variable_v_replaced()` (0x2d56b0) of the cf node `cf` of `g`: `true` if `g` is a variable g
    /// node (slot 309) with a v node (`variable_v`), and the owner of the cf node (+56) is not that v node. O(1).
    fn lc_cf_replaced(&self, g: Id<GNode>, cf: LcCf) -> bool {
        if !self.is_variable_g(g) {
            return false;
        }
        match self.lc_variable_v(g) {
            None => false,
            Some(VNode::D(d)) => cf.owner != Cf::Dimension(d),
            Some(VNode::R(r)) => cf.owner != Cf::Radius(r),
        }
    }

    /// The passive dword (+52) of the cf node `cf` of `g` becomes `passive`: `DCM2_ap_node::activate` (0x61d9f0) or
    /// `DCM2_ap_node::passify` (0x61da80). The port keeps the state in the term of the e node (the term of the cf node
    /// of a geometry, else the first term of `g`), or in the byte of the cf node of the d node of a public variable.
    /// O(t) in the terms of the e node.
    ///
    /// # Panics
    ///
    /// For the cf node of the d node of the variable of a chain: the last chance of a chain variable comes with task
    /// N.6 (part b).
    fn lc_set_cf_passive(&mut self, g: Id<GNode>, cf: LcCf, passive: bool) {
        match cf.owner {
            Cf::Equation(e) => {
                // Each term of a geometry has its own cf node (measured with `gdb` in `api_266_30`: the last chance
                // activates the term of the radius of a circle, and its finite difference steps the component 2).
                let index = cf.term.unwrap_or_else(|| {
                    self.e_nodes[e]
                        .terms
                        .iter()
                        .position(|t| t.variable == g)
                        .expect("the g node of a cf node of an e node is a term of the e node")
                });
                self.set_term_cf_passive(e, index, passive);
            }
            Cf::Dimension(_) => {
                assert!(
                    self.is_public_variable(g),
                    "the activation of the cf node of a chain variable (0x66f030) comes with task N.6 (part b)"
                );
                self.set_dimension_cf_passive(g, passive);
            }
            // The cf node of the r node of a public variable (`DCM_add_vr`).
            Cf::Radius(_) => self.set_dimension_cf_passive(g, passive),
        }
    }

    /// `DCM2_last_chance_subdiag::passify_active()` (0x66f1e0): for each d node in the sequence of
    /// `activate_passive`, the code 1 makes the two bonds passive (the first bond first), the code 2 the second bond,
    /// and the code 3 the first bond. `DCM2_h_node::passify` moves the bond to the tail of its list. Then each cf node
    /// with the code 1 becomes passive (`DCM2_ap_node::passify`), in the same sequence. O(m + c).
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
        for &(g, cf, code) in &codes.cf {
            if code {
                self.lc_set_cf_passive(g, cf, true);
            }
        }
    }

    /// The part of `DCM2_last_chance_subdiag::init_numerics()` (slot 0, 0x677a50) after `DCM2_subdiagram::init_numerics`
    /// ([`Self::init_numerics`] calls it for a last chance). O(n·m) in the members and the v records.
    ///
    /// The v records of `s` get a flag. For each member from the record 0, slot 124 (`numerical_g_node`) of the
    /// computing object (+304) gives a node only for a numeric node (the base 0x2772d0 gives null). Each numeric node
    /// is read one time. If each v record of its subdiagram (slot 125, `get_subdiagram`) has the flag, each one gives
    /// its row statuses to the record of `s` of the same node (`DCM2_numeric_v::set_nv_status`, 0x74e600, on the
    /// record of slot 103 of the v node, which is the last record of the node: the record of `s`).
    ///
    /// `set_nv_status` with a source that has rows: the record gets the number of rows of the source and its
    /// statuses. A source with no row changes nothing.
    pub(crate) fn lc_numeric_statuses(&self, s: &mut super::super::subdiagram::Subdiagram) {
        let mut seen = Vec::new();
        for i in 0..s.g.len() {
            let Some(c) = self.g_nodes[s.g[i].node].computing_object else {
                continue;
            };
            let Some(sub) = self.g_nodes[c].subdiagram.as_deref() else {
                continue;
            };
            if seen.contains(&c) {
                continue;
            }
            seen.push(c);
            let flagged = |v: VNode| s.v.iter().any(|r| r.node == v);
            if sub.v.is_empty() || !sub.v.iter().all(|r| flagged(r.node)) {
                continue;
            }
            for source in &sub.v {
                if source.statuses.is_empty() {
                    continue;
                }
                if let Some(target) = s.v.iter_mut().rev().find(|r| r.node == source.node) {
                    target.statuses.clone_from(&source.statuses);
                }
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
    /// looks for an active bond (the count +16 of the list +168, from the head) of a d node of the type 15 or 24
    /// whose first bond is on the node. With no flag, the result is `false`.
    ///
    /// The v records: slot 3 (`a_d_node`) and slot 65 give the d node, and slot 204 is `angle(false)`
    /// ([`Self::lc_d_angle`]). The fixed records: slot 304 (`a_copy_g_node`, 0x31d7c0) gives 0, because the port makes
    /// no `DCM2_copy_g_node`, thus slot 303 (`copy_parent`) is not read.
    fn lc_not_resolvable(&self, lc: &LastChance) -> bool {
        let mut flag = std::collections::BTreeSet::new();
        for r in &lc.sub.g {
            if self.lc_active_dependees(r.node) {
                flag.insert(self.split_original(r.node));
            }
        }
        if self.globals.use_best_code {
            return false;
        }
        lc.sub.v.iter().any(|r| {
            let VNode::D(d) = r.node else { return false };
            self.lc_d_angle(d)
                && self
                    .d_ends(d)
                    .into_iter()
                    .any(|g| flag.contains(&self.split_original(g)))
        })
    }

    /// `DCM2_g_node::active_dependees()` (0x795e50). O(b) in the active bonds of `g`.
    fn lc_active_dependees(&self, g: Id<GNode>) -> bool {
        if !(4..=6).contains(&self.geometry(g).kind.0) {
            return false;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            matches!(self.d_nodes[d].kind.0, 15 | 24) && self.bonds[self.d_nodes[d].bonds[0]].g_node == g
        })
    }

    /// Slot 204 of a d node, `angle(false)`: the types 1, 4, 5, and 63 for the base (0x3fe120). A rigid star d node
    /// (`DCM2_rigid_star_d_node::angle`, 0x9cb970: the pattern, symmetry, 2D pattern, and ERT star d nodes) gives
    /// `an_angular_geometry(false)` of the node of its first bond and the component 2 (+552) of its rigid star. O(1).
    fn lc_d_angle(&self, d: Id<DNode>) -> bool {
        if let Some(star) = self.star_of_d(d)
            && let Some(rigid) = self.g_nodes[star].rigid_star
        {
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            return self.an_angular_geometry(first) && rigid.component == 2;
        }
        matches!(self.d_nodes[d].kind.0, 1 | 4 | 5 | 63)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::system::System;
    use crate::system::e_node::Term;
    use crate::system::test_app::{Shape, TestApp};

    /// A circle with one term for each of its three components in one e node: the activation of each cf node of the
    /// cf list makes its own term active.
    #[test]
    fn the_activation_of_a_cf_node_of_a_geometry_acts_on_its_own_term() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        s.app.variables.borrow_mut().insert(2, 1.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let e = s.add_e_value(1.0);
        assert_eq!(s.add_v_to_e_value(1.0, e, v), 1);
        let first = s.e_nodes[e].terms[0];
        let terms = (0..3).map(|k| Term {
            variable: c,
            component: Some(k),
            passive: true,
            ..first
        });
        s.e_nodes[e].terms = terms.collect();
        let cfs = s.lc_cf_list(c);
        let indices: Vec<Option<usize>> = cfs.iter().map(|cf| cf.term).collect();
        assert_eq!(indices, [Some(0), Some(1), Some(2)]);
        s.lc_set_cf_passive(c, cfs[2], false);
        let passive: Vec<bool> = s.e_nodes[e].terms.iter().map(|t| t.passive).collect();
        assert_eq!(passive, [true, true, false]);
        for cf in cfs {
            s.lc_set_cf_passive(c, cf, false);
        }
        assert!(s.e_nodes[e].terms.iter().all(|t| !t.passive));
    }
}
