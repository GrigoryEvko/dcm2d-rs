//! The analysis of one node in step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_node` (0x4f60c0) and the order
//! of its bonds (`sort_bonds_in_importance`, 0x4d2080, with `rate_constraint`, 0x4d1310, `fixed_occ_sort_fn`,
//! 0x4cce30, and `sort_bonds_l_pp`, 0x4d1610).
//!
//! A stack of the original (`d3_stl::stack`) is a `Vec` with its top at the end, as in the module `analysis`.
//!
//! The paths of `analyse_node` that the port has are the paths that `callgrind` measured in the seeds and in the
//! agreeing models of the generator (refer to the table in the module documentation of `constrained_to_fixed`). The
//! other paths stop by name.

use std::collections::HashSet;

use super::equivalences::{Make, RIGID_DIMENSIONS};
use super::{Ctf, bond_type, not_ported};
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, RadiusBond};
use crate::system::star::StarKind;
use dcm_frustum::app::Application;

/// Bit 0 of the flag word +296 of a d node: an identity (`DCM2_g_node::identity_dnode`, 0x5ead40)
const D_IDENTITY: u32 = 1;

/// Bit 1 of the flag word +296 of a d node: the bond walk of `analyse_node` skips the node
const D_SKIP: u32 = 2;

/// The result of `analyse_bond` (0x4efb40): what `analyse_node` does with the bond. The results 3 and 4 (the angle
/// and the centre components of a rigid star d node, slots 303 and 304) come only from analyses that the port does not
/// have (`analyse_symmetry` and the others), thus the enum has no variant for them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[expect(dead_code, reason = "analyse_coincident gives these results (task K.3)")]
pub(super) enum BondResult {
    /// 0: the bond solves nothing. Its other node can change.
    Nothing,
    /// 1: the bond solves a component of the node
    Solved,
    /// 2: the bond is redundant: `prune` after the simultaneous case
    Prune,
    /// 5: the bond is not consistent with the fixed geometries. The analysis of the node stops.
    Inconsistent,
    /// 6: the bond can solve the node only together with other bonds (`solve_simultaneous_case`)
    Simultaneous,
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
    /// 2. A regenerated parametric gives `analyse_dependence_bonds` (it stops by name). For a circle, an ellipse, a
    ///    fixed radius circle, or a linear pattern (the types 2, 3, 12, 16, with the manager globals byte +235 and the
    ///    byte +24 of the analysis, which is 1): the rigid r nodes of the active radius bonds of `g` and of its
    ///    identicals with no mark go to `analyse_rigid_rnode` (it stops by name).
    /// 3. The bond stack B: the bonds of `g` (the active count of the list +168, from the head). The bonds of an
    ///    identity d node give the filtered bonds of the other node ([`Self::ctf_store_filtered`]), and each other bond
    ///    that passes [`Self::ctf_analyse_node_filter`] goes on B. Then [`Self::ctf_sort_bonds_in_importance`].
    /// 4. Each bond of B, from the top, with a d node that is not all used ([`Self::ctf_is_all_used`]), and with no
    ///    direction component (`applies_to` bit 0) or a specified alignment (`alignment_specified(g, own node, true)`):
    ///    `analyse_bond`. The result 0 pushes the other node (and the equal size node of a d node with a class number)
    ///    onto the stack O, 1 pushes the d node onto `used` (and the other node onto O if the d node is not all
    ///    used), 2 pushes the d node onto P, 5 writes 0 into the integer +48 of each identical and stops, and 6 pushes
    ///    the bond onto S.
    /// 5. The bonds of S, in their push sequence, go to `analyse_bond` again. 5 stops as in step 4, 6 pushes the bond
    ///    onto S again, and 0 and the other results do nothing.
    /// 6. `solve_simultaneous_case(g, S, identicals, used, P, ., ., solved)`. The result −1 stops.
    /// 7. Each d node of P, from the top: `prune`. If the integer +48 of `g` is not n0: each node of O, from the top,
    ///    goes onto `solved` once. If all the components of `g` are fixed: `analyse_symmetry_ladders(g, used)`.
    ///
    /// # Panics
    ///
    /// For each path that no measured model reaches (task K.3): `analyse_dependence_bonds`, `analyse_rigid_rnode`,
    /// the results 1 and 2 in the walk of the simultaneous bonds, and a set (`my_set`). Measured with `callgrind`: the
    /// first walk gives the results 0, 1, 2, and 6, and the second walk 0 and 6. Also for the functions that the port
    /// does not have yet (refer to [`Self::ctf_analyse_bond`]), `solve_simultaneous_case` with a bond, `prune`, and
    /// `analyse_symmetry_ladders`.
    pub(super) fn ctf_analyse_node(
        &mut self,
        ctf: &Ctf,
        g: Id<GNode>,
        identicals: &[Id<GNode>],
        solved: &mut Vec<Id<GNode>>,
        used: &mut Vec<Id<DNode>>,
    ) {
        let number0 = self.g_nodes[g].number;
        if !self.ctf_all_components_fixed(g) {
            self.ctf_matching_one(g, bond_type::IDENTICAL, Make::Identical, 0);
        }
        if self.a_regenerated_parametric(g, false) {
            not_ported("analyse_dependence_bonds in analyse_node", 0x4f_6caa);
        }
        // 0x4f6427: the manager globals byte +235 and the byte +24 of the analysis (the constructor writes 1). The type
        // bits 0x11008 are the types 3, 12, and 16.
        if RIGID_DIMENSIONS && matches!(self.geometry(g).kind.0, 2 | 3 | 12 | 16) {
            self.ctf_rigid_radii(g);
        }
        let mut bonds = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.ctf_store_filtered(self.other_node(h), Some(d), &mut bonds);
            } else if self.ctf_analyse_node_filter(h) {
                bonds.push(h);
            }
        }
        self.ctf_sort_bonds_in_importance(&mut bonds);
        let mut others = Vec::new();
        let mut prune = Vec::new();
        let mut simultaneous = Vec::new();
        for &h in bonds.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.ctf_is_all_used(d)
                || (self.applies_to(h).0 & 1 != 0 && !self.ctf_alignment_specified(g, self.bonds[h].g_node, true))
            {
                continue;
            }
            match self.ctf_analyse_bond(ctf, h, identicals) {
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
                BondResult::Prune => prune.push(d),
                BondResult::Inconsistent => {
                    self.ctf_inconsistent(identicals);
                    return;
                }
                BondResult::Simultaneous => simultaneous.push(h),
            }
        }
        if !simultaneous.is_empty() {
            for h in std::mem::take(&mut simultaneous) {
                match self.ctf_analyse_bond(ctf, h, identicals) {
                    BondResult::Nothing => {}
                    BondResult::Simultaneous => simultaneous.push(h),
                    BondResult::Inconsistent => {
                        self.ctf_inconsistent(identicals);
                        return;
                    }
                    BondResult::Solved | BondResult::Prune => not_ported(
                        "the results 1 and 2 of analyse_bond in the second walk of analyse_node",
                        0x4f_6ec0,
                    ),
                }
            }
        }
        let result = self.ctf_solve_simultaneous_case(ctf, g, &simultaneous, identicals, used, &mut prune, solved);
        if result == SIMULTANEOUS_STOP {
            return;
        }
        while let Some(d) = prune.pop() {
            self.ctf_prune(ctf, d);
        }
        if number0 != self.g_nodes[g].number {
            let mut flag = HashSet::new();
            while let Some(n) = others.pop() {
                if flag.insert(n) {
                    solved.push(n);
                }
            }
            for h in self.active_bonds(g) {
                if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0
                    && self.my_set(self.other_node(h)).is_some()
                {
                    not_ported("the set of an identical node in analyse_node", 0x4f_69ba);
                }
            }
        }
        if self.ctf_all_components_fixed(g) {
            self.ctf_analyse_symmetry_ladders(ctf, g, used);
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
    /// of +48) goes to `analyse_rigid_rnode` (0x4dd290). O(r) in the radius bonds of the identicals.
    ///
    /// # Panics
    ///
    /// At `analyse_rigid_rnode`: no measured model reaches it (task K.3).
    fn ctf_rigid_radii(&self, g: Id<GNode>) {
        let mut radii = Vec::new();
        self.ctf_store_active_radii(g, &mut HashSet::new(), &mut radii);
        for &hr in radii.iter().rev() {
            let r = &self.r_nodes[self.radius_bonds[hr].r_node];
            if !self.radius_bonds[hr].passive && r.rigid && r.number & 1 == 0 {
                not_ported("analyse_rigid_rnode in analyse_node", 0x4f_64a7);
            }
        }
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
    fn ctf_store_filtered(&self, n: Id<GNode>, exclude: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        for h in self.active_bonds(n) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.ctf_store_filtered(self.other_node(h), Some(d), out);
            } else if self.ctf_analyse_node_filter(h) {
                out.push(h);
            }
        }
    }

    /// The bond filter of `analyse_node` (0x4f6620 thru 0x4f6720, and `DCM2_filter_for_analyse_node`): `true` for a
    /// bond whose d node does not have bit 1 of +296, is not a dimension (`a_dimension`) or is rigid (with the manager
    /// globals byte +235) or has a class number, and goes to a node of a different identity class (+144, if the class
    /// of the own node is more than 0). The sets of the two nodes (`my_set`) are null for each node of the port. O(1).
    fn ctf_analyse_node_filter(&self, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        if node.flags & D_SKIP != 0 {
            return false;
        }
        let dimension = crate::numeric::cache::a_dimension(node.kind);
        if dimension && !(RIGID_DIMENSIONS && node.rigid) && self.class_number(d) == 0 {
            return false;
        }
        let class = self.g_nodes[self.bonds[h].g_node].identity_class;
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

    /// `DCM2_constrained_to_fixed::is_all_used(d)` (0x4d4b60): bit 0 of the integer +48 of `d`, for a d node with no
    /// rigid star node (slot 280). O(1).
    ///
    /// # Panics
    ///
    /// For a rigid star d node: the components of slots 303 and 304 come with task K.3 (8 agreeing COMSOL models reach
    /// them, with `analyse_symmetry`).
    pub(super) fn ctf_is_all_used(&self, d: Id<DNode>) -> bool {
        if self.ctf_rigid_star_d(d) {
            not_ported("is_all_used of a rigid star d node", 0x4d_4b75);
        }
        self.d_nodes[d].number & 1 != 0
    }

    /// `true` if slot 280 (`rigid_star_node`) of `d` is not the base function, which gives null: a star d node of a
    /// symmetry, a pattern, a 2D pattern, or an equal relative transform star (`DCM2_rigid_star_d_node`), or a
    /// PATTERNED d node (`DCM2_patterned_d_node`). A star d node of a MIDPOINT has the base function. O(1).
    fn ctf_rigid_star_d(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind == ConstraintKind::PATTERNED {
            return true;
        }
        self.star_of_d(d)
            .and_then(|star| self.g_nodes[star].star.as_ref())
            .is_some_and(|data| data.kind != StarKind::Midpoint)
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
    ///
    /// # Panics
    ///
    /// For the panic of [`Self::creation_number`].
    fn ctf_fixed_occ_greater(&self, a: &RatedBond, b: &RatedBond) -> bool {
        if a.rate != b.rate {
            return a.rate > b.rate;
        }
        let (mut ga, mut gb) = (self.bonds[a.h].g_node, self.bonds[b.h].g_node);
        if ga == gb {
            (ga, gb) = (self.other_node(a.h), self.other_node(b.h));
        }
        let number = |g| {
            self.creation_number(g)
                .unwrap_or_else(|e| panic!("fixed_occ_sort_fn (0x4cce30): {e}"))
        };
        number(ga) < number(gb)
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

    /// `DCM2_constrained_to_fixed::analyse_bond(h, identicals)` (0x4efb40): the analysis of the bond for its d node
    /// type, with g the own node and o the other node of `h`. O(1) for the measured paths.
    ///
    /// A CONCENTRIC (the components 3), a PARALLEL or a PERPENDICULAR (5), and an EQUAL_RADIUS (9) give 0 if g has
    /// one of the components or o has none of them. A COINCIDENT gives 0 for an identity (bit 0 of +296), else
    /// [`Self::ctf_analyse_coincident`]. The other types of the switch (the compare is unsigned) give 0.
    ///
    /// # Panics
    ///
    /// For each path that no measured model reaches (task K.3): the make functions of the four types above, a rigid
    /// DISTANCE (`analyse_rigid_distance`), an ANGLE (`analyse_angle`), the equal major and minor radii, and the types
    /// 42 (`analyse_pattern`) and 71 (`analyse_t_value`). Also for the analyses that the port does not have yet:
    /// `analyse_equal_distance` (1 seed and 1193 agreeing models), `analyse_tangent` (2 seeds, 350 agreeing models),
    /// `analyse_symmetry`, `analyse_axis_symmetry`, and `analyse_parameter_value`.
    pub(super) fn ctf_analyse_bond(&mut self, ctf: &Ctf, h: Id<Bond>, identicals: &[Id<GNode>]) -> BondResult {
        let d = self.bonds[h].d_node;
        let (g, o) = (self.bonds[h].g_node, self.other_node(h));
        let (gn, on) = (self.g_nodes[g].number, self.g_nodes[o].number);
        let fixed_on_g_or_free_on_o = |mask: i32| gn & mask != 0 || on & mask == 0;
        let node = &self.d_nodes[d];
        match u32::try_from(node.kind.0).unwrap_or(u32::MAX) {
            0 if RIGID_DIMENSIONS && node.rigid => not_ported("analyse_rigid_distance in analyse_bond", 0x4e_fc9b),
            0 => not_ported("analyse_equal_distance in analyse_bond", 0x4f_0050),
            1 => not_ported("analyse_angle in analyse_bond", 0x4e_fcb8),
            2 if fixed_on_g_or_free_on_o(3) => BondResult::Nothing,
            2 => not_ported("DCM2_t_make_concentric in analyse_bond", 0x4e_fcfc),
            4 | 5 if fixed_on_g_or_free_on_o(5) => BondResult::Nothing,
            4 | 5 => not_ported(
                "DCM2_t_make_parallel and DCM2_t_make_perpendicular in analyse_bond",
                0x4e_fd5f,
            ),
            6 if node.flags & D_IDENTITY != 0 => BondResult::Nothing,
            6 => self.ctf_analyse_coincident(ctf, g, h, o, identicals),
            7 => not_ported("analyse_tangent in analyse_bond", 0x4e_fe58),
            12 if fixed_on_g_or_free_on_o(9) => BondResult::Nothing,
            12 => not_ported("DCM2_t_make_radii_equal in analyse_bond", 0x4e_fe94),
            40 => not_ported("analyse_symmetry in analyse_bond", 0x4e_fee5),
            41 => not_ported("analyse_axis_symmetry in analyse_bond", 0x4e_fefd),
            42 => not_ported("analyse_pattern in analyse_bond", 0x4e_ff1a),
            44 | 45 => not_ported("the equal ellipse radii in analyse_bond", 0x4e_ff28),
            46 => not_ported("analyse_parameter_value in analyse_bond", 0x4f_001d),
            71 => not_ported("analyse_t_value in analyse_bond", 0x4f_0040),
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_coincident(g, h, o, identicals)` (0x4e6da0). Not ported (task K.3).
    fn ctf_analyse_coincident(
        &mut self,
        _ctf: &Ctf,
        _g: Id<GNode>,
        _h: Id<Bond>,
        _o: Id<GNode>,
        _identicals: &[Id<GNode>],
    ) -> BondResult {
        not_ported("analyse_coincident", 0x4e_6da0)
    }

    /// `DCM2_constrained_to_fixed::solve_simultaneous_case(g, bonds, identicals, used, prune, ., ., solved)`
    /// (0x4f2480). With no bond (the count as an `int` is 0 or less), the result is 0. O(1).
    ///
    /// # Panics
    ///
    /// With a bond: the body is not ported (task K.3).
    #[allow(clippy::too_many_arguments)]
    fn ctf_solve_simultaneous_case(
        &mut self,
        _ctf: &Ctf,
        _g: Id<GNode>,
        bonds: &[Id<Bond>],
        _identicals: &[Id<GNode>],
        _used: &mut Vec<Id<DNode>>,
        _prune: &mut Vec<Id<DNode>>,
        _solved: &mut Vec<Id<GNode>>,
    ) -> i32 {
        if bonds.is_empty() {
            return 0;
        }
        not_ported("solve_simultaneous_case", 0x4f_2480)
    }

    /// `DCM2_constrained_to_fixed::prune(d)` (0x4d8be0). Not ported (task K.3).
    fn ctf_prune(&mut self, _ctf: &Ctf, _d: Id<DNode>) {
        not_ported("prune", 0x4d_8be0);
    }

    /// `DCM2_constrained_to_fixed::analyse_symmetry_ladders(g, used)` (0x4d57e0). Not ported (task K.3).
    fn ctf_analyse_symmetry_ladders(&mut self, _ctf: &Ctf, _g: Id<GNode>, _used: &mut Vec<Id<DNode>>) {
        not_ported("analyse_symmetry_ladders", 0x4d_57e0);
    }
}
