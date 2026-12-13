//! The analysis of one node in step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_node` (0x4f60c0) and the order
//! of its bonds (`sort_bonds_in_importance`, 0x4d2080, with `rate_constraint`, 0x4d1310, `fixed_occ_sort_fn`,
//! 0x4cce30, and `sort_bonds_l_pp`, 0x4d1610).
//!
//! A stack of the original (`d3_stl::stack`) is a `Vec` with its top at the end, as in the module `analysis`.

use std::collections::HashSet;

use super::equivalences::{Make, RIGID_DIMENSIONS};
use super::{bond_type, comp, not_ported};
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, RNode, RadiusBond};
use dcm_frustum::app::Application;

/// Bit 0 of the flag word +296 of a d node: an identity (`DCM2_g_node::identity_dnode`, 0x5ead40)
const D_IDENTITY: u32 = 1;

/// Bit 1 of the flag word +296 of a d node: the bond walk of `analyse_node` skips the node
const D_SKIP: u32 = 2;

/// The internal status that `DCM2_r_node::prune` (0x942a40) writes
const R_PRUNED: i32 = 11;

/// The result of `analyse_bond` (0x4efb40): what `analyse_node` does with the bond.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum BondResult {
    /// 0: the bond solves nothing. Its other node can change.
    Nothing,
    /// 1: the bond solves a component of the node
    Solved,
    /// 2: the bond is redundant: `prune` after the simultaneous case
    Prune,
    /// 3: the angle component of a rigid star d node is redundant: slot 268 (`prune_angle_component`) after the
    /// simultaneous case, if slot 303 (`active_angle_component`) is still true
    AngleComponent,
    /// 4: the centre component of a rigid star d node is redundant: slot 269 (`prune_non_angle_component`) after the
    /// simultaneous case, if slot 304 (`active_centre_component`) is still true
    CentreComponent,
    /// 5: the bond is not consistent with the fixed geometries. The analysis of the node stops.
    Inconsistent,
    /// 6: the bond can solve the node only together with other bonds (`solve_simultaneous_case`)
    Simultaneous,
}

/// The d node stacks of `analyse_node` that the simultaneous case also fills: the d nodes to prune (the results 2, 3,
/// and 4 of `analyse_bond`). A stack of the original is a `Vec` with its top at the end.
#[derive(Default, Debug)]
pub(super) struct Prunes {
    /// The result 2: `prune`
    pub(super) whole: Vec<Id<DNode>>,
    /// The result 3: the angle component
    pub(super) angle: Vec<Id<DNode>>,
    /// The result 4: the centre component
    pub(super) centre: Vec<Id<DNode>>,
}

impl Prunes {
    /// Push the d node of a result 2, 3, or 4 onto its stack. Each other result does nothing. O(1).
    pub(super) fn push(&mut self, result: BondResult, d: Id<DNode>) {
        match result {
            BondResult::Prune => self.whole.push(d),
            BondResult::AngleComponent => self.angle.push(d),
            BondResult::CentreComponent => self.centre.push(d),
            _ => {}
        }
    }
}

/// The result of `solve_simultaneous_case` (0x4f2480) that stops the analysis of the node
pub(super) const SIMULTANEOUS_STOP: i32 = -1;

/// One `DCM2_h_heap_object` (40 bytes) of `sort_bonds_in_importance`: the bond (+16) and its rate (+24). The byte
/// +32 (the manager globals byte +246) is not read by `fixed_occ_sort_fn`.
#[derive(Debug)]
struct RatedBond {
    /// The bond
    h: Id<Bond>,
    /// The rate of `rate_constraint`. The original keeps it as a double and compares `(int)(rate + 0.5)`, which is the
    /// rate for each rate of `rate_constraint` (0 thru 26).
    rate: i32,
    /// The index in the heap
    index: i32,
}

impl HeapItem for RatedBond {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_node(g, identicals, solved, used)` (0x4f60c0). O(b² · n) for b bonds:
    /// each bond analysis can walk the equivalences of the node.
    ///
    /// 1. The integer +48 of `g` at the entry is n0. If not all the components of `g` are fixed:
    ///    `solve_equivalences_matching(g, IDENTICAL, make_identical, 0, null, null)`.
    /// 2. A regenerated parametric gives [`Self::ctf_analyse_dependence_bonds`]. For a circle, an ellipse, a
    ///    fixed radius circle, or a linear pattern (the types 2, 3, 12, 16, with the manager globals byte +235 and the
    ///    byte +24 of the analysis, which is 1): the rigid r nodes of the active radius bonds of `g` and of its
    ///    identicals with no mark go to `analyse_rigid_rnode` ([`Self::ctf_rigid_radii`]).
    /// 3. The bond stack B: the bonds of `g` (the active count of the list +168, from the head). The bonds of an
    ///    identity d node give the filtered bonds of the other node ([`Self::ctf_store_filtered`]), and each other bond
    ///    that passes [`Self::ctf_analyse_node_filter`] goes on B. Then [`Self::ctf_sort_bonds_in_importance`].
    /// 4. Each bond of B, from the top, with a d node that is not all used ([`Self::ctf_is_all_used`]), and with no
    ///    direction component (`applies_to` bit 0) or a specified alignment (`alignment_specified(g, own node, true)`):
    ///    `analyse_bond`. The result 0 pushes the other node (and the equal size node of a d node with a class number)
    ///    onto the stack O, 1 pushes the d node onto `used` (and the other node onto O if the d node is not all
    ///    used), 2, 3, and 4 push the d node onto P, A, and C ([`Prunes`]), 5 writes 0 into the integer +48 of each
    ///    identical and stops, and 6 pushes the bond onto S.
    /// 5. The bonds of S, in their push sequence, go to `analyse_bond` again. 1 thru 5 act as in step 4 (1 does not
    ///    push the equal size node), 6 pushes the bond onto S again, and 0 does nothing.
    /// 6. `solve_simultaneous_case(g, S, identicals, used, P, A, C, solved)`. The result −1 stops.
    /// 7. Each d node of P, from the top: `prune`. Each d node of A, from the top, with slot 303 true: slot 268
    ///    (`prune_angle_component`). Each d node of C, from the top, with slot 304 true: slot 269
    ///    (`prune_non_angle_component`). If the integer +48 of `g` is not n0: the graph node of each node of O (the
    ///    set of a member), from the top, goes onto `solved` once. Then the set of the other node of each active
    ///    identity bond of `g` goes onto `solved` once if it does not have all its components fixed. If all the
    ///    components of `g` are fixed: `analyse_symmetry_ladders(g, used)`.
    ///
    /// Measured with `callgrind` in the seeds and the agreeing models of the generator: the first walk gives the
    /// results 0, 1, 2, and 6, and the second walk 0 and 6.
    ///
    /// # Panics
    ///
    /// Where [`Self::ctf_analyse_rigid_rnode`] panics, and for the panics of the analyses of the bonds.
    pub(super) fn ctf_analyse_node(
        &mut self,
        g: Id<GNode>,
        identicals: &[Id<GNode>],
        solved: &mut Vec<Id<GNode>>,
        used: &mut Vec<Id<DNode>>,
    ) {
        let number0 = self.g_nodes[g].number;
        if !self.ctf_all_components_fixed(g) {
            self.ctf_matching_one(g, bond_type::IDENTICAL, Make::Identical, 0, None);
        }
        if self.a_regenerated_parametric(g, false) {
            self.ctf_analyse_dependence_bonds(g);
        }
        // 0x4f6427: the manager globals byte +235 and the byte +24 of the analysis (the constructor writes 1). The type
        // bits 0x11008 are the types 3, 12, and 16.
        if RIGID_DIMENSIONS && matches!(self.geometry(g).kind.0, 2 | 3 | 12 | 16) {
            self.ctf_rigid_radii(g, identicals);
        }
        let mut bonds = Vec::new();
        let set = self.my_set(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.ctf_store_filtered(self.other_node(h), set, Some(d), &mut bonds);
            } else if self.ctf_analyse_node_filter(h, set) {
                bonds.push(h);
            }
        }
        self.ctf_sort_bonds_in_importance(&mut bonds);
        let mut others = Vec::new();
        let mut prunes = Prunes::default();
        let mut simultaneous = Vec::new();
        for &h in bonds.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.ctf_is_all_used(d)
                || (self.applies_to(h).0 & 1 != 0 && !self.ctf_alignment_specified(g, self.bonds[h].g_node, true))
            {
                continue;
            }
            match self.ctf_analyse_bond(h, identicals) {
                BondResult::Nothing => {
                    self.ctf_push_other(h, &mut others);
                    if self.class_number(d) != 0 {
                        others.push(
                            self.equal_size_of_d(d)
                                .expect("a d node with a class number has an equal size"),
                        );
                    }
                }
                BondResult::Solved => {
                    used.push(d);
                    if !self.ctf_is_all_used(d) {
                        self.ctf_push_other(h, &mut others);
                    }
                }
                BondResult::Inconsistent => {
                    self.ctf_inconsistent(identicals);
                    return;
                }
                BondResult::Simultaneous => simultaneous.push(h),
                result => prunes.push(result, d),
            }
        }
        if !simultaneous.is_empty() {
            for h in std::mem::take(&mut simultaneous) {
                let d = self.bonds[h].d_node;
                match self.ctf_analyse_bond(h, identicals) {
                    BondResult::Nothing => {}
                    BondResult::Solved => {
                        used.push(d);
                        if !self.ctf_is_all_used(d) {
                            self.ctf_push_other(h, &mut others);
                        }
                    }
                    BondResult::Simultaneous => simultaneous.push(h),
                    BondResult::Inconsistent => {
                        self.ctf_inconsistent(identicals);
                        return;
                    }
                    result => prunes.push(result, d),
                }
            }
        }
        let result = self.ctf_solve_simultaneous_case(g, &mut simultaneous, identicals, used, &mut prunes, solved);
        if result == SIMULTANEOUS_STOP {
            return;
        }
        while let Some(d) = prunes.whole.pop() {
            self.ctf_prune(d);
        }
        while let Some(d) = prunes.angle.pop() {
            if self.ctf_rigid_star_of(d).active_angle() {
                self.ctf_prune_angle_component(d);
            }
        }
        while let Some(d) = prunes.centre.pop() {
            if self.ctf_rigid_star_of(d).active_centre() {
                self.ctf_prune_non_angle_component(d);
            }
        }
        if number0 != self.g_nodes[g].number {
            let mut flag = HashSet::new();
            while let Some(n) = others.pop() {
                let n = self.my_set(n).unwrap_or(n);
                if flag.insert(n) {
                    solved.push(n);
                }
            }
            for h in self.active_bonds(g) {
                if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                    continue;
                }
                if let Some(set) = self.my_set(self.other_node(h))
                    && !flag.contains(&set)
                    && !self.ctf_all_components_fixed(set)
                {
                    flag.insert(set);
                    solved.push(set);
                }
            }
        }
        if self.ctf_all_components_fixed(g) {
            self.ctf_analyse_symmetry_ladders(g, used);
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_dependence_bonds(g)` (0x4f4040): a regenerated parametric whose
    /// dependees are all fixed, with two fixed points or more among them, becomes fixed. O(n + b) in the dependees.
    ///
    /// If all the components of `g` are fixed, nothing occurs. Else each dependee from the top of the stack of
    /// [`Self::ctf_stack_all_dependees`]: a dependee that is not fixed ([`Self::ctf_all_components_fixed`]) stops the
    /// function with no change. A fixed point with no flag counts 1, and its identicals get the flag
    /// (`set_flag_on_identicals(F, null, null, false)`). With a count of 2 or more, the integer +48 of `g` becomes 1
    /// (`set_int` with the occ stacks, [`Self::ctf_set_int`]).
    pub(super) fn ctf_analyse_dependence_bonds(&mut self, g: Id<GNode>) {
        if self.ctf_all_components_fixed(g) {
            return;
        }
        let dependees = self.ctf_stack_all_dependees(g);
        let mut flag = HashSet::new();
        let mut points = 0;
        for &x in dependees.iter().rev() {
            if !self.ctf_all_components_fixed(x) {
                return;
            }
            if self.geometry(x).kind == GeometryKind::POINT && !flag.contains(&x) {
                points += 1;
                self.ctf_set_flag_on_identicals(x, None, false, &mut flag);
            }
        }
        if points > 1 {
            self.ctf_set_int(g, 1);
        }
    }

    /// `DCM2_g_node::stack_all_dependees(stack, false)` (0x5f6590): the dependees of `g` in the sequence of the stack
    /// (the index 0 is the bottom). O(n + b) in the dependees.
    ///
    /// The walk of the active bonds of a node (the count +16 of the list +168, from the head): the dependee
    /// (`DCM2_d_node::dependee`, the second end) of each DEPENDENCE (15) or the type 24 that has no flag and is not the
    /// node gets the flag and goes onto a local stack. A parametric curve (the type 4) gets the same walk at once
    /// (`stack_all_unmarked_dependees`). Then the nodes leave the local stack from its top, and each node that is
    /// not of the type 4 goes onto the result: the top of the result is the first dependee of the walk.
    pub(crate) fn ctf_stack_all_dependees(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flag = HashSet::new();
        let mut local = Vec::new();
        self.ctf_stack_unmarked_dependees(g, &mut flag, &mut local);
        let mut out = Vec::with_capacity(local.len());
        while let Some(x) = local.pop() {
            if self.geometry(x).kind.0 != 4 {
                out.push(x);
            }
        }
        out
    }

    /// The walk of [`Self::ctf_stack_all_dependees`] from the node `g`. O(n + b) in the dependees.
    fn ctf_stack_unmarked_dependees(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>, out: &mut Vec<Id<GNode>>) {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            let x = self
                .d_dependee(d)
                .expect("a d node of the type 15 or 24 has a dependee");
            if x == g || !flag.insert(x) {
                continue;
            }
            out.push(x);
            if self.geometry(x).kind.0 == 4 {
                self.ctf_stack_unmarked_dependees(x, flag, out);
            }
        }
    }

    /// The result 5 of `analyse_bond` in `analyse_node`: the integer +48 of each identical becomes 0. O(n).
    fn ctf_inconsistent(&mut self, identicals: &[Id<GNode>]) {
        for &n in identicals {
            self.g_nodes[n].number = 0;
        }
    }

    /// The rigid r nodes of `analyse_node` (0x4f6432 thru 0x4f64c0): `store_all_active_radii(g)` (0x5ed4d0), then
    /// each active radius bond, from the top, whose r node is rigid, has no variable (+128), and has no used mark (bit 0
    /// of +48) goes to [`Self::ctf_analyse_rigid_rnode`]. The result 2 prunes the r node (slot 58 with the status 14,
    /// `DCM2_r_node::prune`, 0x942a40: `DCM2_hr_node::passify` of its radius bond, then the status 11, `mov esi, 0Bh`,
    /// whatever the argument). The result 5 writes 0 into the integer +48 of each identical, and the walk continues.
    /// O(r) in the radius bonds of the identicals.
    ///
    /// # Panics
    ///
    /// Where [`Self::ctf_analyse_rigid_rnode`] panics.
    fn ctf_rigid_radii(&mut self, g: Id<GNode>, identicals: &[Id<GNode>]) {
        let radii = self.store_all_active_radii(g);
        for &hr in radii.iter().rev() {
            let rn = self.radius_bonds[hr].r_node;
            let r = &self.r_nodes[rn];
            if self.radius_bonds[hr].passive || !r.rigid || r.variable.is_some() || r.number & 1 != 0 {
                continue;
            }
            match self.ctf_analyse_rigid_rnode(g, rn, identicals) {
                2 => {
                    let bond = self.r_nodes[rn].bond;
                    self.passify_radius_bond(bond);
                    self.set_r_status(rn, R_PRUNED);
                }
                5 => self.ctf_inconsistent(identicals),
                _ => {}
            }
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_rigid_rnode(g, r, identicals)` (0x4dd290). The result is 1, 2 (the r node
    /// is redundant), or 5 (the r node is not consistent). O(n + b) in the identicals and the walk of the
    /// equivalences.
    ///
    /// 1. If the components of `g` that the integer +48 marks already fix the size: the result is 2 if slot 107 of the
    ///    r node (`satisfied(0, 0, false)`, [`Self::r_node_satisfied`]) gives `true`, else 5. The size is fixed for
    ///    the mark 1 (all), and else by the geometry type: bit 1 for a point and a fixed radius circle (0 and 12), 68
    ///    for a line and a rigid set (1 and 10), 10 for a circle (2), 54 for an ellipse (3), 1 for the types 4 thru 9,
    ///    132 for a linear pattern (16), 130 for a circular pattern (17), and bit 7 for the type 27.
    /// 2. Else, for a RADIUS (3): T is the identity with the offset 1 equal to v − r, with v slot 95 of the r node
    ///    (`solved_value`, [`Self::r_solved_value`]) and r slot 54 of the geometry of `g` (`radius(true)`).
    ///    `transform_stack(identicals, T)`, then `solve_equivalences_matching(g, RADII, make_radii_equal, 8, null,
    ///    null)`, then `mark_single_bond_used(r, null)` (bit 0 of the integer +48 of the r node). The result is 1.
    /// 3. Other r node types give 1 with no change.
    ///
    /// Measured with `gdb` in the CAD model 13921: the circles with the mark 2 (a fixed centre) and a rigid RADIUS
    /// take the step 2.
    ///
    /// # Panics
    ///
    /// For a MAJOR_RADIUS (10), a MINOR_RADIUS (11), and the type 27 (the slots 57 and 58 of an ellipse, and the
    /// pattern value, task K.3).
    fn ctf_analyse_rigid_rnode(&mut self, g: Id<GNode>, r: Id<RNode>, identicals: &[Id<GNode>]) -> i32 {
        let mark = self.g_nodes[g].number;
        let fixed = mark & 1 != 0
            || match self.geometry(g).kind.0 {
                0 | 12 => mark & 2 != 0,
                1 | 10 => mark == 68,
                2 => mark == 10,
                3 => mark == 54,
                4..=9 => mark == 1,
                16 => mark == 132,
                17 => mark == 130,
                27 => mark & 0x80 != 0,
                _ => false,
            };
        if fixed {
            return if self.r_node_satisfied(r) { 2 } else { 5 };
        }
        let kind = self.r_nodes[r].kind.0;
        assert!(
            !matches!(kind, 10 | 11 | 27),
            "analyse_rigid_rnode (0x4dd290) of the r node type {kind} comes with task K.3"
        );
        if kind != 3 {
            return 1;
        }
        let value = self.r_solved_value(r);
        let view = self.bond_globals().view;
        let radius = self.bond_geometry(g).radius(&view);
        let mut t = Transform2d::IDENTITY;
        t.offset_1 = value - radius;
        self.ctf_transform_stack(identicals, &t);
        self.ctf_matching_one(g, bond_type::RADII, Make::RadiiEqual, comp::RADIUS, None);
        self.ctf_mark_r_used(r);
        1
    }

    /// `DCM2_g_node::store_all_active_radii(stack)` (0x5ed4d0) on `g`: a `DCM2_flagged_nodes` and
    /// [`Self::ctf_store_active_radii`]. The result is the stack, from the bottom. O(n + b) in the identicals.
    #[must_use]
    pub(crate) fn store_all_active_radii(&self, g: Id<GNode>) -> Vec<Id<RadiusBond>> {
        let mut radii = Vec::new();
        self.ctf_store_active_radii(g, &mut HashSet::new(), &mut radii);
        radii
    }

    /// `store_all_active_radii_internal(g, stack, flagged)` (0x5e0030): the active radius bonds of `g` (the list +176,
    /// from the head), then the same for the other node of each active identity bond (bit 0 of d +296), each node one
    /// time. O(n + b) in the identicals.
    fn ctf_store_active_radii(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, out: &mut Vec<Id<RadiusBond>>) {
        if !flagged.insert(g) {
            return;
        }
        if let Some(list) = self.g_nodes[g].radius_bonds {
            out.extend(
                nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                    .into_iter()
                    .take_while(|&hr| !self.radius_bonds[hr].passive),
            );
        }
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0 {
                self.ctf_store_active_radii(self.other_node(h), flagged, out);
            }
        }
    }

    /// `DCM2_g_node::store_all_active<DCM2_filter_for_analyse_node>(filter, stack, d)` (0x4ff290): push the active
    /// bonds of `n` (the active count of the list +168, from the head) that pass [`Self::ctf_analyse_node_filter`],
    /// except the bond of `exclude`. The bonds of an identity d node give the bonds of the other node, without that d
    /// node. O(n + b) in the identicals.
    fn ctf_store_filtered(
        &self,
        n: Id<GNode>,
        set: Option<Id<GNode>>,
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        for h in self.active_bonds(n) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.ctf_store_filtered(self.other_node(h), set, Some(d), out);
            } else if self.ctf_analyse_node_filter(h, set) {
                out.push(h);
            }
        }
    }

    /// The bond filter of `analyse_node` (0x4f6620 thru 0x4f6720, and `DCM2_filter_for_analyse_node`): `true` for a
    /// bond whose d node does not have bit 1 of +296, is not a dimension (`a_dimension`) or is rigid (with the manager
    /// globals byte +235) or has a class number, whose own node is in the set `set` of the analysed node (`my_set`, the
    /// field +0 of the filter: thus a bond of a set member is not taken for a node with no set), and that goes to a
    /// node of a different identity class (+144, if the class of the own node is more than 0). O(1).
    fn ctf_analyse_node_filter(&self, h: Id<Bond>, set: Option<Id<GNode>>) -> bool {
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        if node.flags & D_SKIP != 0 {
            return false;
        }
        let dimension = crate::numeric::cache::a_dimension(node.kind);
        if dimension && !(RIGID_DIMENSIONS && node.rigid) && self.class_number(d) == 0 {
            return false;
        }
        let own = self.bonds[h].g_node;
        if self.my_set(own) != set {
            return false;
        }
        let class = self.g_nodes[own].identity_class;
        class <= 0 || class != self.g_nodes[self.other_node(h)].identity_class
    }

    /// `DCM2_constrained_to_fixed::all_components_fixed(g)` (0x4d0a40): `true` if the integer +48 of `g` has all the
    /// components of its type. O(1).
    pub(super) fn ctf_all_components_fixed(&self, g: Id<GNode>) -> bool {
        let number = self.g_nodes[g].number;
        if number & 1 != 0 {
            return true;
        }
        match self.geometry(g).kind.0 {
            0 | 12 => number & 2 != 0,
            1 | 10 => number == 68,
            2 => number == 10,
            3 => number == 54,
            4..=9 => number == 1,
            16 => number == 132,
            17 => number == 130,
            27 => number & 0x80 != 0,
            _ => false,
        }
    }

    /// `DCM2_constrained_to_fixed::is_all_used(d)` (0x4d4b60): bit 0 of the integer +48 of `d` for a d node with no
    /// rigid star node (slot 280). For a star d node of a rigid star: `false` if its centre component is active (slot
    /// 304) and bit 2 of +48 is clear, else bit 1 of +48 if its angle component is active (slot 303), else `true`. O(1).
    ///
    /// # Panics
    ///
    /// For a PATTERNED d node (`DCM2_patterned_d_node::rigid_star_node`, 0x7bd820): task K.3.
    pub(super) fn ctf_is_all_used(&self, d: Id<DNode>) -> bool {
        let number = self.d_nodes[d].number;
        if self.d_nodes[d].kind == ConstraintKind::PATTERNED {
            not_ported("is_all_used of a PATTERNED d node", 0x4d_4b75);
        }
        let Some(rigid) = self.star_of_d(d).and_then(|star| self.g_nodes[star].rigid_star) else {
            return number & 1 != 0;
        };
        if rigid.active_centre() && number & 4 == 0 {
            return false;
        }
        !rigid.active_angle() || number & 2 != 0
    }

    /// `DCM2_constrained_to_fixed::push_other(h, stack)` (0x4d2380): push the other node of `h`. For a star node (the
    /// type 15), push the other two nodes of the star d node (`DCM2_star_d_node::other_two_nodes`, 0x9cbf10) in their
    /// sequence. O(1).
    fn ctf_push_other(&self, h: Id<Bond>, stack: &mut Vec<Id<GNode>>) {
        let other = self.other_node(h);
        if self.geometry(other).kind == GeometryKind::STAR_NODE {
            let (a, b) = self.star_other_two_nodes(self.bonds[h].d_node);
            stack.push(a);
            stack.push(b);
        } else {
            stack.push(other);
        }
    }

    /// `DCM2_constrained_to_fixed::sort_bonds_in_importance(stack)` (0x4d2080): the bonds in the sequence of their
    /// rates. O(b log b).
    ///
    /// With two bonds or more: each bond, from the top, goes into a `DCM2_h_heap` with [`Self::ctf_rate_constraint`]
    /// as its key, except a bond of a dimension (`a_dimension`) that is not rigid (with the manager globals byte +235)
    /// and has no class number: that bond goes out of the stack. Then the heap gives the bonds back
    /// ([`Self::ctf_fixed_occ_greater`]): the first bond out of the heap goes at the bottom. Then
    /// [`Self::ctf_sort_bonds_l_pp`].
    pub(super) fn ctf_sort_bonds_in_importance(&self, stack: &mut Vec<Id<Bond>>) {
        if i32::try_from(stack.len()).unwrap_or(i32::MAX) <= 1 {
            return;
        }
        let mut items = Arena::new();
        let mut heap = Heap::new();
        while let Some(h) = stack.pop() {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if crate::numeric::cache::a_dimension(node.kind)
                && !(RIGID_DIMENSIONS && node.rigid)
                && self.class_number(d) == 0
            {
                continue;
            }
            let id = items.insert(RatedBond {
                h,
                rate: self.ctf_rate_constraint(h),
                index: -1,
            });
            heap.insert(&mut items, id, |a, b| self.ctf_fixed_occ_greater(a, b));
        }
        while let Some(id) = heap.remove_root(&mut items, |a, b| self.ctf_fixed_occ_greater(a, b)) {
            stack.push(items[id].h);
        }
        self.ctf_sort_bonds_l_pp(stack);
    }

    /// `fixed_occ_sort_fn(a, b)` (0x4cce30), the comparison of the heap (`a_greater_than_b`): `true` if `b` must stay
    /// nearer to the root. The larger rate is greater. With the same rate, the smaller creation number (g node slot 22)
    /// of the own nodes of the bonds is greater, or of the other nodes if the two bonds have the same own node. O(1).
    fn ctf_fixed_occ_greater(&self, a: &RatedBond, b: &RatedBond) -> bool {
        if a.rate != b.rate {
            return a.rate > b.rate;
        }
        let (mut ga, mut gb) = (self.bonds[a.h].g_node, self.bonds[b.h].g_node);
        if ga == gb {
            (ga, gb) = (self.other_node(a.h), self.other_node(b.h));
        }
        self.ctf_creation_number(ga) < self.ctf_creation_number(gb)
    }

    /// Slot 22 of a g node: `DCM2_g_node::creation_number()` (0x5e5290). A geometry with no type bit of 0xA703800
    /// gives the creation number of its geometry. Each other node asks slot 310 (`variable_g`): a variable g node
    /// (`DCM2_variable_g_node::variable_g`, 0x287ba0, gives the node) also gives the creation number, and each other
    /// node (the base function 0x60e5f0, which gives null: a star node or an equal size node) gives 0. O(1).
    fn ctf_creation_number(&self, g: Id<GNode>) -> i32 {
        let geometry = self.geometry(g);
        let node = &self.g_nodes[g];
        if geometry.type_bit & 0xA70_3800 == 0 || node.public_variable.is_some() || node.variable.is_some() {
            geometry.creation_number
        } else {
            0
        }
    }

    /// `DCM2_constrained_to_fixed::rate_constraint(h)` (0x4d1310): the importance of the bond for its d node type.
    /// O(b) in the TANGENT bonds of a line.
    ///
    /// The types: DISTANCE 4, ANGLE, CONCENTRIC, and PARALLEL 20, PERPENDICULAR 12, TANGENT 5, EQUAL_RADIUS 19,
    /// SYMMETRY 2, AXIS_SYMMETRY 1, EQUAL_MAJOR_RADIUS 18, EQUAL_MINOR_RADIUS 17, and 0 for the other types (the
    /// compare is unsigned). A COINCIDENT gives 10, or 25 for an identity (bit 0 of +296), with a for the own node and b
    /// for the other node:
    ///
    /// - A line a and a point b: 11 (or 26) if an active TANGENT of a (`store_all_active(7)`, from the top) goes to a
    ///   circle or a fixed radius circle that b is coincident to (`coincident_to`). Then 1 more if b is fixed (+140 is
    ///   0).
    /// - A point a: 9 (or 24) if the offset base of b (slot 13 of its node data) is a parametric curve, a spline, or a
    ///   conic (the types 4 thru 6). Then 1 more for a line b if a is fixed.
    fn ctf_rate_constraint(&self, h: Id<Bond>) -> i32 {
        let node = &self.d_nodes[self.bonds[h].d_node];
        match u32::try_from(node.kind.0).unwrap_or(u32::MAX) {
            0 => 4,
            1 | 2 | 4 => 20,
            5 => 12,
            6 => {
                let identity = node.flags & D_IDENTITY != 0;
                let (tangent, parametric, plain) = if identity { (26, 24, 25) } else { (11, 9, 10) };
                let (a, b) = (self.bonds[h].g_node, self.other_node(h));
                let fixed = |g: Id<GNode>| i32::from(self.g_nodes[g].fixed == FixedState::FIXED);
                match self.geometry(a).kind {
                    GeometryKind::LINE if self.geometry(b).kind == GeometryKind::POINT => {
                        let mut tangents = Vec::new();
                        self.store_active_bonds_of_kind(a, ConstraintKind::TANGENT, None, &mut tangents);
                        let on_circle = tangents.iter().rev().any(|&t| {
                            let circle = self.other_node(t);
                            matches!(
                                self.geometry(circle).kind,
                                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
                            ) && self.coincident_to(b, circle)
                        });
                        (if on_circle { tangent } else { plain }) + fixed(b)
                    }
                    GeometryKind::POINT => {
                        let base = self.geometry(self.offset_base(b)).kind.0;
                        let rate = if (4..=6).contains(&base) { parametric } else { plain };
                        rate + if self.geometry(b).kind == GeometryKind::LINE {
                            fixed(a)
                        } else {
                            0
                        }
                    }
                    _ => plain,
                }
            }
            7 => 5,
            12 => 19,
            40 => 2,
            41 => 1,
            44 => 18,
            45 => 17,
            _ => 0,
        }
    }

    /// `DCM2_constrained_to_fixed::sort_bonds_l_pp(stack)` (0x4d1610): a line with COINCIDENT bonds to two points or
    /// more takes the two points that are farthest apart first. O(b²).
    ///
    /// The stack must have three bonds or more. The top bond must be a COINCIDENT from a line to a point, and the bond
    /// below it a COINCIDENT to a point. Then for each pair of COINCIDENT bonds to a point (c above h, in the sequence
    /// from the top), the distance between the two points in the present view (slot 50, `value(true)`) is
    /// `|p(c) − p(h)|`. The first pair, then each pair with a larger distance, is the best pair. The two bonds of the
    /// best pair go out of the stack, then h goes on the stack and c on the top.
    fn ctf_sort_bonds_l_pp(&self, stack: &mut Vec<Id<Bond>>) {
        let n = stack.len();
        if i32::try_from(n).unwrap_or(i32::MAX) <= 2 {
            return;
        }
        let top = |i: usize| stack[n - 1 - i];
        let to_point = |h: Id<Bond>| {
            self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT
                && self.geometry(self.other_node(h)).kind == GeometryKind::POINT
        };
        if self.geometry(self.bonds[top(0)].g_node).kind != GeometryKind::LINE || !to_point(top(0)) || !to_point(top(1))
        {
            return;
        }
        let view = self.bond_globals().view;
        let point = |h: Id<Bond>| self.bond_geometry(self.other_node(h)).value(&view);
        let mut best: Option<(Id<Bond>, Id<Bond>, f64)> = None;
        for i in 0..n {
            let c = top(i);
            if !to_point(c) {
                continue;
            }
            let p = point(c);
            for j in i + 1..n {
                let h = top(j);
                if !to_point(h) {
                    continue;
                }
                let distance = (p - point(h)).length();
                if best.is_none_or(|(.., d)| distance > d) {
                    best = Some((c, h, distance));
                }
            }
        }
        let Some((c, h, _)) = best else {
            return;
        };
        stack.retain(|&x| x != c && x != h);
        stack.push(h);
        stack.push(c);
    }
}
