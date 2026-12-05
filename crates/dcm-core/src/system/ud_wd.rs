//! The check of the solved status of a g node: `DCM2_g_node::check_solved_status` (slot 104, 0xb4f2b0) with the
//! `DCM2_ud_wd` object (task NF.1).
//!
//! `set_solved_statuses` (0xb4ca80) gives each node of the resolved list the status 12 (well defined) or 13 (under
//! defined) from the compare of the normal and the jiggled computes. Then slot 104 of each node runs
//! `DCM2_ud_wd::verify_solved_status` (0xb4e300), which corrects the two statuses from the constraints of the node:
//!
//! - An under-defined node whose constraints remove all its freedoms (`really_well_defined`, 0xb4d020) becomes well
//!   defined (`DCM2_g_node_util::make_well_defined`, 0x60b770), and its neighbours get the same check
//!   (`verify_support_statuses`, 0xb4ee20).
//! - A well-defined line or circle can become under defined (`wd_to_ud_case_1`, `_2`, and `_4`).
//!
//! Measured with `gdb` in the CAD seed 3617: the point app#5 gets the under-defined bits 16 from
//! `set_solved_status`, then `make_well_defined` from `verify_solved_status` writes the status 12 and the bits 0.
//! A census of 150 generated CAD models that agree and of the 72 models whose first difference was a missing
//! `g_status(11, 10)` gives the paths that this port covers: the paths that no model reached are stops.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::e_node::ENode;
use super::edit::status_slot;
use super::nodes::{Bond, DNode, GNode, RNode, VNode};
use super::{System, failure::rig};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::TStatus;

/// The type bits of the nodes that are not a geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The internal status `WELL_DEF`.
const WELL_DEF: i32 = 12;
/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;
/// The d node types that `same_freedom` (0xb47d50) rejects: the bits of 0x4001850000000000 (40, 42, 47, 48, and 62).
const SAME_FREEDOM_REJECTED: u64 = 0x4001_8500_0000_0000;

/// Stop at a path of the check of the solved status that has no port.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task NF.1 (the checks of DCM2_ud_wd)")
}

/// `DCM2_dm_effective_type` (0x38b090) of the type of a d node: 4 and 5 give 1, 6, 7, and 18 give 0, and each other
/// type is its own value. O(1).
const fn effective_type(kind: i32) -> i32 {
    match kind {
        4 | 5 => 1,
        6 | 7 | 18 => 0,
        k => k,
    }
}

/// `DCM2_d_node::angle(a1)` (slot 204, 0x3fe120) with `a1` = `false`: the types 1 (ANGLE), 4 (PARALLEL), 5
/// (PERPENDICULAR), and 63. O(1).
const fn angle_kind(kind: i32) -> bool {
    matches!(kind, 1 | 4 | 5 | 63)
}

/// A constraint of the stack of `stack_all_constraints` (0xb49a60): a `DCM2_v_node` of the three kinds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Constraint {
    /// A d node of a bond
    D(Id<DNode>),
    /// An r node of a radius bond
    R(Id<RNode>),
    /// An e node of a cf node
    E(Id<ENode>),
}

/// The counts of the loop of `really_well_defined` (0xb4d020, `LABEL_5`): the names are those of the decompiled
/// variables.
#[derive(Default)]
struct ConstraintCounts {
    /// The freedoms that the other constraints remove (v8)
    removed: i32,
    /// The r nodes of the type 3 and the d nodes of `i_am` 4 (v9)
    v9: i32,
    /// The r nodes of the type 10 and the d nodes of `i_am` 5 (v112)
    v112: i32,
    /// The r nodes of the type 11 and the d nodes of `i_am` 6 (v107)
    v107: i32,
    /// The d nodes of `i_am` 3, and the types 63 and 1 (v105)
    v105: i32,
    /// The d nodes of `i_am` 1 (v101)
    v101: i32,
    /// The d nodes of `i_am` 0 and 2 (v99)
    v99: i32,
}

impl<F: Application> System<F> {
    /// Slot 104 (`check_solved_status`) of a node of the resolved list in `set_solved_statuses` (0xb4ca80, at
    /// 0xb4cdb7). An angular child has its own slot (0xb4f120, [`Self::check_solved_status`]). Each other class of
    /// g node has the base slot 0xb4f2b0 (measured in the relocations of 15 vtables). O(n·b) in the nodes that the
    /// check reaches and their bonds.
    pub fn check_solved_status_of_node(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].angular.is_some() {
            self.check_solved_status(g);
        } else {
            let mut flagged = BTreeSet::new();
            self.verify_solved_status(g, &mut flagged);
        }
    }

    /// `DCM2_ud_wd::verify_solved_status()` (0xb4e300) of `g`, with `flagged` the flagged nodes of the `DCM2_ud_wd`
    /// object (+16). O(n·b) in the nodes that the check reaches and their bonds.
    ///
    /// 1. A node that is not a geometry (type bits 0xA703800), a fixed node (+140 is 0), or a node with an internal
    ///    status other than 12 and 13 does not change. A regenerated node (slot 126) does not change.
    /// 2. The status 12: `wd_to_ud_case_1`, then `wd_to_ud_case_2`, then `wd_to_ud_case_4`, until one gives `true`.
    /// 3. The status 13 and `well_defined_by_identicals`: [`Self::make_well_defined_and_supports`].
    /// 4. Else T = `local_total_constraints` and F = the freedoms (+136). For a copy node (slot 304, `a_copy_g_node`),
    ///    F is the freedoms of `offset_and_copy_base` (slot 308) if that base is an ellipse. If F ≤ T and
    ///    `really_well_defined`: the same as step 3.
    /// 5. Else the circle branch ([`Self::circle_well_defined_by_point`]).
    fn verify_solved_status(&mut self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>) {
        let geometry = self.geometry(g);
        if geometry.type_bit & NOT_GEOMETRY != 0 || self.g_nodes[g].fixed.0 == 0 {
            return;
        }
        let status = self.s_status(g);
        if status != UNDER_DEF && status != WELL_DEF {
            return;
        }
        if self.regenerated_anywhere(g) {
            return;
        }
        if status == WELL_DEF {
            if !self.wd_to_ud_case_1(g) && !self.wd_to_ud_case_2(g) {
                self.wd_to_ud_case_4(g, flagged);
            }
            return;
        }
        if self.well_defined_by_identicals(g) {
            self.make_well_defined_and_supports(g, flagged);
            return;
        }
        let total = self.local_total_constraints(g);
        let mut freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        // Slot 304 (`a_copy_g_node`) of a copy: the freedoms of `offset_and_copy_base` (slot 308, the offset root of the
        // original) if that base is an ellipse.
        if let Some(original) = self.g_nodes[g].copy_of {
            let base = self.offset_root(original);
            if self.geometry(base).kind == crate::model::kinds::GeometryKind::ELLIPSE {
                freedoms = i32::try_from(self.g_nodes[base].freedoms).unwrap_or(i32::MAX);
            }
        }
        if freedoms <= total && self.really_well_defined(g) {
            self.make_well_defined_and_supports(g, flagged);
            return;
        }
        self.circle_well_defined_by_point(g, total, flagged);
    }

    /// The end of the two paths that make `g` well defined in `verify_solved_status` (0xb4e6d4 and 0xb4e774):
    /// [`Self::make_well_defined`], [`Self::ud_wd_verify_support_statuses`], and `DCM2_p_node::check_solved_status` of
    /// the two p nodes of the d node of each bond of `g` (the full list +168, from the head). O(n·b).
    fn make_well_defined_and_supports(&mut self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>) {
        self.make_well_defined(g);
        self.ud_wd_verify_support_statuses(g, flagged);
        self.check_p_node_statuses_of_g_node(g);
    }

    /// `DCM2_ud_wd_check_p_node_statuses_of_g_node(g)` (0xb4b8d0): `find_pnodes` of the d node of each bond of the
    /// list +168 of `g`, from the head, then `DCM2_p_node::check_solved_status` of the first and of the second p
    /// node. O(b·p).
    pub(crate) fn check_p_node_statuses_of_g_node(&mut self, g: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            for p in self.find_pnodes(self.bonds[h].d_node).into_iter().flatten() {
                self.check_p_node_solved_status(p);
            }
        }
    }

    /// `DCM2_g_node_util::make_well_defined(g)` (0x60b770): `g` and its identicals (`stack_identicals` with `true,
    /// false, false, true`) get slot 29 with the status 12, and the under-defined bits (+508) become 0. O(n + b).
    fn make_well_defined(&mut self, g: Id<GNode>) {
        let mut identicals = BTreeSet::new();
        self.under_defined_identicals(g, &mut identicals);
        for n in identicals {
            self.set_node_status(n, WELL_DEF);
            self.g_nodes[n].underdefined = 0;
        }
    }

    /// `DCM2_g_node_util::stack_identicals(g, flag, stack, null, true, false, false, true)` (0x606310): the stack in its
    /// push sequence. The node goes first. Then, for each bond of the full list +168 from the head that does not
    /// have two passive bonds, the other node of an identity d node (bit 0 of +296) with no flag, with the same
    /// recursion. Then the split children (`child(i)` from the index 0). O(n + b).
    pub(crate) fn ud_wd_identicals(&self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        flagged.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bond_pair(h);
            if self.bonds[h].passive && self.bonds[pair].passive {
                continue;
            }
            if self.d_nodes[self.bonds[h].d_node].flags & 1 == 0 {
                continue;
            }
            let other = self.bonds[pair].g_node;
            if !flagged.contains(&other) {
                self.ud_wd_identicals(other, flagged, stack);
            }
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if c != g && !flagged.contains(&c) {
                self.ud_wd_identicals(c, flagged, stack);
            }
        }
    }

    /// The other bond of the d node of `h` (+64). O(1).
    pub(crate) fn bond_pair(&self, h: Id<Bond>) -> Id<Bond> {
        self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)")
    }

    /// The internal status of an r node in the slot of the apply state. O(1).
    pub(super) fn r_status(&self, r: Id<RNode>) -> i32 {
        self.r_nodes[r].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// `DCM2_ud_wd::well_defined_by_identicals()` (0xb48500): `true` if a node of `DCM2_g_node::stack_identicals(g,
    /// stack, null, false)` (0x5fc540, the util function with `false, false, false, false`: the bonds up to the first
    /// passive bond, no split child) has the internal status 12. O(n + b).
    fn well_defined_by_identicals(&self, g: Id<GNode>) -> bool {
        self.stack_identicals(g)
            .into_iter()
            .any(|n| self.s_status(n) == WELL_DEF)
    }

    /// `DCM2_ud_wd::verify_support_statuses()` (0xb4ee20) of `g`: for each identical I of `g` (`stack_identicals`
    /// with `true, false, false, true`, from the top), each bond of the full list +168 from the head that does not
    /// have two passive bonds, whose d node has no status 14 or 15, is not renormalised (slot 82), and has no
    /// [`Self::ud_wd_ignore_bond`], gives `check_solved_status_flag` (0xb4ed80, thus `verify_solved_status` with the
    /// same flagged nodes) to the original (slot 62) of its other node. Then each e node of the cf list of I (+344)
    /// with no status 14 or 15 gives the same call to the original of the node of each of its terms (+240) that is not
    /// I. O(n·b).
    pub(crate) fn ud_wd_verify_support_statuses(&mut self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>) {
        let mut stack = Vec::new();
        self.ud_wd_identicals(g, &mut BTreeSet::new(), &mut stack);
        for &x in stack.iter().rev() {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                let pair = self.bond_pair(h);
                if self.bonds[h].passive && self.bonds[pair].passive {
                    continue;
                }
                let d = self.bonds[h].d_node;
                if matches!(self.d_status(d), 14 | 15)
                    || self.split_nodes.renormalised.contains_key(&d)
                    || self.ud_wd_ignore_bond(d)
                {
                    continue;
                }
                let other = self.split_original(self.bonds[pair].g_node);
                self.verify_solved_status(other, flagged);
            }
            for e in self.cf_e_nodes(x) {
                if matches!(self.e_status(e), 14 | 15) {
                    continue;
                }
                let others: Vec<Id<GNode>> = self.e_nodes[e]
                    .terms
                    .iter()
                    .map(|t| t.variable)
                    .filter(|&n| n != x)
                    .collect();
                for n in others {
                    let original = self.split_original(n);
                    self.verify_solved_status(original, flagged);
                }
            }
        }
    }

    /// The internal status of an e node in the slot of the apply state. O(1).
    pub(super) fn e_status(&self, e: Id<ENode>) -> i32 {
        self.e_nodes[e].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// `DCM2_ud_wd::wd_to_ud_case_1()` (0xb4b100) of a well-defined `g`: a line with one active bond, an ANGLE that is
    /// not renormalised, to a fixed or frozen node (+140 ≤ 1). If A > |sin(v)|, with v the value of the angle and A
    /// the angular resolution, and `coi_to_well_defined_point` (0xb46be0) gives `false`, the line gets
    /// `make_under_defined(g, 16)` and the result is `true`. The compare is `comisd` with `jbe`: a NaN gives `false`.
    /// O(b) in the bonds of `g`.
    fn wd_to_ud_case_1(&mut self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::LINE || self.g_nodes[g].bond_counts.0[0] != 1 {
            return false;
        }
        let Some(h) = self.bond_lists[self.g_nodes[g].bonds].head() else {
            return false;
        };
        let d = self.bonds[h].d_node;
        let other = self.other_node(h);
        if self.d_nodes[d].kind != ConstraintKind::ANGLE
            || self.split_nodes.renormalised.contains_key(&d)
            || self.g_nodes[other].fixed.0 > 1
        {
            return false;
        }
        let sin = d3u::maths::sin(self.d_nodes[d].data.value()).abs();
        if crate::branch::jbe(self.globals.resolutions.angular, sin) || self.coi_to_well_defined_point(g) {
            return false;
        }
        self.make_under_defined(g, 16);
        true
    }

    /// `coi_to_well_defined_point(g)` (0xb46be0): `true` if a COINCIDENT bond of `g` (`store_all_bonds(6)`, also the
    /// passive bonds, from the top) to a point has a point with the status 12 at its other end. O(b).
    fn coi_to_well_defined_point(&self, g: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.iter().rev().any(|&h| {
            let p = self.other_node(h);
            self.geometry(p).kind == GeometryKind::POINT && self.s_status(p) == WELL_DEF
        })
    }

    /// `DCM2_ud_wd::wd_to_ud_case_2()` (0xb4b210) of a well-defined `g`. The result is `true` after
    /// `make_under_defined`. O(n + b).
    ///
    /// The node must be a line with two active bonds h1 (the head) and h2, with the d nodes d1 and d2 and the other
    /// nodes n1 and n2. A counts the bonds whose d node is an angle (slot 204 with `false`) and whose other node is an
    /// angular geometry (`an_angular_geometry(false)`). One of the two bonds, and only one, must be a COINCIDENT to a
    /// point, and A must be 1. Then the bits are the sum of bit 3 (+508) of each other node with an angle d node and
    /// the internal status 13. A sum that is not 0 gives `make_under_defined(g, sum)`.
    fn wd_to_ud_case_2(&mut self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::LINE || self.g_nodes[g].bond_counts.0[0] != 2 {
            return false;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let (h1, h2) = (bonds[0], bonds[1]);
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let (n1, n2) = (self.other_node(h1), self.other_node(h2));
        let (k1, k2) = (self.d_nodes[d1].kind.0, self.d_nodes[d2].kind.0);
        let mut angular = 0;
        if angle_kind(k1) {
            angular = i32::from(self.an_angular_geometry(n1));
        }
        if angle_kind(k2) {
            angular += i32::from(self.an_angular_geometry(n2));
        }
        let point = GeometryKind::POINT;
        let coincident = |k: i32, n: Id<GNode>| k == ConstraintKind::COINCIDENT.0 && self.geometry(n).kind == point;
        if coincident(k1, n1) == coincident(k2, n2) || angular != 1 {
            return false;
        }
        let bit_3 = |n: Id<GNode>| self.g_nodes[n].underdefined & 8;
        let mut bits = 0;
        if angle_kind(k1) && self.s_status(n1) == UNDER_DEF {
            bits = bit_3(n1);
        }
        if angle_kind(k2) && self.s_status(n2) == UNDER_DEF {
            bits += bit_3(n2);
        }
        if bits == 0 {
            return false;
        }
        self.make_under_defined(g, bits);
        true
    }

    /// `DCM2_ud_wd::wd_to_ud_case_4()` (0xb4b450) of a well-defined `g`: a circle (the types 2 and 12) with the t
    /// status 1 calls `underdef_supports` ([`Self::underdef_supports`]). A result `true` gives each node of the
    /// identical set of `g`, from the top of the stack (the sequence of the pushes), that is not in `flagged` (the
    /// flagged nodes +16 of the `DCM2_ud_wd` object) the flag and `make_under_defined(n, 16)`. O(n·b) in the identical
    /// set.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::underdef_supports`].
    fn wd_to_ud_case_4(&mut self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>) -> bool {
        let kind = self.geometry(g).kind;
        if !matches!(kind.0, 2 | 12) || self.t_status(g) != TStatus::Resolution {
            return false;
        }
        let Some(set) = self.underdef_supports(g) else {
            return false;
        };
        for n in set {
            if flagged.insert(n) {
                self.make_under_defined(n, 16);
            }
        }
        true
    }

    /// `DCM2_ud_wd::collect_identical_set(g, flagged, stack)` (0xb477b0): the nodes of the identical set of `g` in
    /// `set` (the sequence of the pushes), and the bonds that constrain the set in `bonds` (push sequence). O(n² + b)
    /// for the n nodes of the set.
    ///
    /// Each bond of the full list +168 from the head that does not have two passive bonds: an identity d node (bit 0
    /// of +296) that is not a CONCENTRIC adds its other node to the set (with the recursion). A CONCENTRIC adds its
    /// other node if it is not a circle, or if it is a circle with a fixed radius. Each other active bond goes on
    /// `bonds`. Then the split children (`child(i)`) join the set with the recursion.
    fn collect_identical_set(&self, g: Id<GNode>, set: &mut Vec<Id<GNode>>, bonds: &mut Vec<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bond_pair(h);
            if self.bonds[h].passive && self.bonds[pair].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            let identity = self.d_nodes[d].flags & 1 != 0;
            let concentric = self.d_nodes[d].kind == ConstraintKind::CONCENTRIC;
            if !identity && !concentric {
                if !self.bonds[h].passive {
                    bonds.push(h);
                }
                continue;
            }
            let other = self.bonds[pair].g_node;
            if set.contains(&other) {
                continue;
            }
            let joins =
                !concentric || !matches!(self.geometry(other).kind.0, 2 | 12) || self.fixed_radius(other).is_some();
            if joins {
                set.push(other);
                self.collect_identical_set(other, set, bonds);
            }
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if !set.contains(&c) {
                set.push(c);
                self.collect_identical_set(c, set, bonds);
            }
        }
    }

    /// `DCM2_ud_wd::underdef_supports(stack)` (0xb488d0) of `g`: `true` if a support of the identical set of `g` is
    /// under defined in a component that the bond constrains. O(n·b).
    ///
    /// 1. A geometry with the alias 3 or a type bit of 0xE703B80 gives `false`.
    /// 2. [`Self::collect_identical_set`]. A node of the set in a set (`my_set`), fixed or frozen (+140 ≤ 1), with a
    ///    cf list (+344), or with an internal status other than 12 and 13 gives `false`. A circle with a fixed radius
    ///    sets R, and a line with `angle_only` (slot 113) sets A.
    /// 3. F = (+136 of `g`) − 2 + (A is clear) + (R is clear). No bond, or more bonds than F, gives `false`.
    /// 4. A PARALLEL or a PERPENDICULAR to a node with `angle_only` gives `false`. The rows of the d nodes of the
    ///    bonds must not be more than F.
    /// 5. A bond h to a node P that is not a system node (slot 55), is a geometry, has no alias 3 and no set bit
    ///    (0x4000380), has the t status 2 and the internal status 13 is a candidate. With U the under-defined bits of P
    ///    (+508) and h′ the other bond of the d node, the result is `true` for the first candidate with a component in
    ///    `comp(P, U) & applies_to(h′) & comp(N, U) & applies_to(h)`, with N the node of h and comp
    ///    [`Self::underdefined_comp_to_gcomp`] (0xb48610).
    ///
    /// The bonds go from the top of the stack of `collect_identical_set`. The result `true` is the identical set (the
    /// stack argument of the original, in the sequence of the pushes of `collect_identical_set`), else `None`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::underdefined_comp_to_gcomp`].
    fn underdef_supports(&self, g: Id<GNode>) -> Option<Vec<Id<GNode>>> {
        let geometry = self.geometry(g);
        if geometry.kind.class_alias().0 == 3 || geometry.type_bit & 0x0E70_3B80 != 0 {
            return None;
        }
        let mut set = vec![g];
        let mut bonds = Vec::new();
        self.collect_identical_set(g, &mut set, &mut bonds);
        let (mut fixed_radius, mut angle_only) = (false, false);
        for &n in &set {
            let status = self.s_status(n);
            if self.my_set(n).is_some()
                || self.g_nodes[n].fixed.0 <= 1
                || !self.cf_e_nodes(n).is_empty()
                || !matches!(status, WELL_DEF | UNDER_DEF)
            {
                return None;
            }
            let kind = self.geometry(n).kind.0;
            if matches!(kind, 2 | 12) && self.fixed_radius(n).is_some() {
                fixed_radius = true;
            }
            if kind == 1 && self.angle_only(n) {
                angle_only = true;
            }
        }
        let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX) - 2
            + i32::from(!angle_only)
            + i32::from(!fixed_radius);
        let count = i32::try_from(bonds.len()).unwrap_or(i32::MAX);
        if bonds.is_empty() || freedoms < count {
            return None;
        }
        let mut rows = 0;
        for &h in bonds.iter().rev() {
            let d = self.bonds[h].d_node;
            if matches!(self.d_nodes[d].kind.0, 4 | 5) && self.angle_only(self.other_node(h)) {
                return None;
            }
            rows += self.d_nodes[d].rows;
        }
        if freedoms < rows {
            return None;
        }
        let found = bonds.iter().rev().any(|&h| {
            let p = self.other_node(h);
            let pg = self.geometry(p);
            let candidate = !self.system_node(p)
                && pg.type_bit & NOT_GEOMETRY == 0
                && pg.kind.class_alias().0 != 3
                && pg.type_bit & 0x0400_0380 == 0
                && self.t_status(p) == TStatus::Exact
                && self.s_status(p) == UNDER_DEF;
            if !candidate {
                return false;
            }
            let bits = self.g_nodes[p].underdefined;
            let pair = self.bond_pair(h);
            let far = self.underdefined_comp_to_gcomp(p, bits) & self.applies_to(pair).0;
            let near = self.underdefined_comp_to_gcomp(self.bonds[h].g_node, bits);
            far & near & self.applies_to(h).0 != 0
        });
        found.then_some(set)
    }

    /// `DCM2_underdefined_comp_to_gcomp(g, bits)` (0xb48610): the components (`DCM2_g_component` bits) of the geometry
    /// type of `g` that the under-defined bits `bits` (+508) name. The decompiler gives a 16-bit result, but the
    /// caller reads the 32 bits of `eax`: this port follows the disassembly. O(1).
    ///
    /// # Panics
    ///
    /// For the type 26 with a bit of 0x18: `DCM2_g_node::all_components` (0x5f7990) has no port.
    fn underdefined_comp_to_gcomp(&self, g: Id<GNode>, bits: i32) -> u32 {
        // The bits of the register: the shifts of the original are logical shifts of the 32-bit value.
        let b = u32::from_ne_bytes(bits.to_ne_bytes());
        let set = |mask: u32| b & mask != 0;
        let or_if = |r: u32, mask: u32, add: u32| if set(mask) { r | add } else { r };
        // 0xb4868f: the bits 0x20000 and 0x10000 for the bits 8 and 0x10.
        let scalar_tail = |r: u32| or_if(or_if(r, 8, 0x2_0000), 0x10, 0x1_0000);
        // 0xb48802 (the types 4 and 18) and 0xb4885a (the types 5 and 21).
        let curve_tail = |r: u32, shape: u32| {
            let r = or_if(or_if(r, 8, 1), 0x10, shape);
            or_if(r, 0x002F_E000, shape | 1)
        };
        // 0xb487c9 (the types 3 and 19): `eax` for the bit 0x10, else `ecx`.
        let ellipse_tail = |with: u32, without: u32| {
            let r = if set(0x10) { with } else { without };
            or_if(or_if(or_if(r, 8, 1), 2, 2), 4, 4)
        };
        let kind = self.geometry(g).kind.0;
        match kind {
            0 => (b << 5) & 0x200,
            1 => or_if((b >> 3) & 1, 0x10, 0x400),
            2 | 12 => or_if((b << 5) & 0x200, 1, 2),
            3 => ellipse_tail(0x200, 0),
            4 => curve_tail(0, 0x2000),
            18 => curve_tail((b >> 4) & 0x80, 0x2000),
            5 => curve_tail(0, 0x4000),
            21 => curve_tail((b >> 4) & 0x80, 0x4000),
            6 | 20 => {
                // 0xb4877a.
                let r = if kind == 6 { 0 } else { (b >> 4) & 0x80 };
                let r = or_if(or_if(or_if(r, 0x1000, 0x100), 8, 1), 0x10, 0x1000);
                if set(0x002F_E000) { 0x1181 } else { r }
            }
            7 => scalar_tail((b >> 1) & 0x20),
            8 => scalar_tail(b & 0x40),
            9 => scalar_tail(or_if((b << 14) & 0x10_0000, 0x10_0000, 0x20_0000)),
            10 => or_if((b << 14) & 0x2_0000, 0x10, 0x1_0000),
            11 | 13 | 14 | 27 => u32::from(b != 0) << 18,
            16 => or_if((b >> 3) & 1, 0x200, 8),
            17 => or_if((b << 5) & 0x200, 0x200, 8),
            19 => {
                if set(0x800) {
                    ellipse_tail(0x2281, 0x2081)
                } else {
                    ellipse_tail(0x200, 0)
                }
            }
            25 => or_if(or_if(or_if((b >> 3) & 1, 0x20, 0x800), 0x200, 8), 0x400, 0x10),
            26 if set(0x18) => not_ported(
                "DCM2_g_node::all_components of DCM2_underdefined_comp_to_gcomp",
                0xb4_8610,
            ),
            _ => 0,
        }
    }

    /// The circle branch of `verify_solved_status` (0xb4e439 thru 0xb4ec95): an under-defined circle with more than
    /// one active bond, with T = `local_total_constraints` more than 1, and a CONCENTRIC (the type 2, with one of its
    /// two bonds active) to an under-defined point P. O(b).
    ///
    /// The walk goes through the full bond list of the circle from the head, and only the first such point counts.
    /// If P has no active bond, nothing changes. Else the walk of the active bonds of the circle looks for two
    /// TANGENT lines with the status 12: two such lines and [`Self::line_off_tangent_lines`] make the circle well
    /// defined ([`Self::make_well_defined_and_supports`]). Else the walk looks for two COINCIDENT points with the
    /// status 12. Two such points and [`Self::line_through_two_points`] make the circle well defined.
    fn circle_well_defined_by_point(&mut self, g: Id<GNode>, total: i32, flagged: &mut BTreeSet<Id<GNode>>) {
        let circle = matches!(self.geometry(g).kind.0, 2 | 12);
        let active = self.g_nodes[g].bond_counts.0[0];
        if total <= 1 || !circle || self.s_status(g) != UNDER_DEF || active <= 1 {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bond_pair(h);
            let some_active = !self.bonds[h].passive || !self.bonds[pair].passive;
            if !some_active || self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::CONCENTRIC {
                continue;
            }
            let point = self.bonds[pair].g_node;
            if self.geometry(point).kind != GeometryKind::POINT || self.s_status(point) != UNDER_DEF {
                continue;
            }
            if self.g_nodes[point].bond_counts.0[0] == 0 {
                return;
            }
            let tangent: Vec<Id<GNode>> = self
                .active_bonds(g)
                .into_iter()
                .filter(|&b| self.d_nodes[self.bonds[b].d_node].kind == ConstraintKind::TANGENT)
                .map(|b| self.other_node(b))
                .filter(|&n| self.geometry(n).kind == GeometryKind::LINE && self.s_status(n) == WELL_DEF)
                .take(2)
                .collect();
            if let [l1, l2] = tangent[..]
                && self.line_off_tangent_lines(g, point, l1, l2)
            {
                self.make_well_defined_and_supports(g, flagged);
                return;
            }
            let coincident: Vec<Id<GNode>> = self
                .active_bonds(g)
                .into_iter()
                .filter(|&b| self.d_nodes[self.bonds[b].d_node].kind == ConstraintKind::COINCIDENT)
                .map(|b| self.other_node(b))
                .filter(|&n| self.geometry(n).kind == GeometryKind::POINT && self.s_status(n) == WELL_DEF)
                .take(2)
                .collect();
            if let [p1, p2] = coincident[..]
                && self.line_through_two_points(point, p1, p2)
            {
                self.make_well_defined_and_supports(g, flagged);
            }
            return;
        }
    }

    /// The test of the circle branch for the two TANGENT lines `l1` and `l2` of the circle `g` (0xb4e9b1 thru 0xb4ec43,
    /// and 0xb4ecaf thru 0xb4ed42). O(b) in the bonds of `point` and its identicals.
    ///
    /// 1. c is the centre of the circle (slot 53 with `true`). If the two lines intersect (`DCM2_lines_intersect`,
    ///    0x5caa30) at x, v = x − c. If L > |v| (`comisd` with `ja`, thus a NaN does not stop), the result is `false`.
    ///    Else the direction is `D3U_normalise(v)`. Two parallel lines give the direction of `l1` (slot 52 with
    ///    `(true, true)`).
    /// 2. M is a temporary line (`DCM2_line`) through c with that direction: the line from the centre to the
    ///    intersection.
    /// 3. The active COINCIDENT bonds of `point` (`store_all_active(6)`, 0x5ea880), from the top of the stack: the
    ///    result is `true` at the first line with the status 12 that is not identical to M (`DCM2_geometry::identical`
    ///    with L, A, and `false`). Else `false`.
    fn line_off_tangent_lines(&self, g: Id<GNode>, point: Id<GNode>, l1: Id<GNode>, l2: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let centre = self.bond_geometry(g).value(&view);
        let (a, b) = (self.bond_geometry(l1), self.bond_geometry(l2));
        let direction = match crate::construct::midstar::lines_intersect(&a, &b, &view) {
            Some(x) => {
                let v = x - centre;
                if r.linear > v.length() {
                    return false;
                }
                v.normalised()
            }
            None => a.line_direction(&view, true, true),
        };
        let line = crate::construct::geometry::BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: centre,
                direction,
            },
        );
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut stack);
        stack
            .iter()
            .rev()
            .map(|&h| self.other_node(h))
            .filter(|&n| self.geometry(n).kind == GeometryKind::LINE && self.s_status(n) == WELL_DEF)
            .any(|n| !rig::identical(&self.bond_geometry(n), &line, r.linear, r.angular, &view))
    }

    /// The test of the circle branch for the two COINCIDENT points `p1` and `p2` of the circle (0xb4ec08 thru
    /// 0xb4ed3f): the first active COINCIDENT bond of `point` to a line L with the status 12 decides. With v = p1 − p2
    /// (slot 50 with `true`), L must not be perpendicular to v: |v| ≥ L and |(v.y, −v.x)/|v| × u| ≥ A, with u the
    /// direction of L (slot 52 with `(true, true)`) and `×` the cross product (`D3U_vec2::operator*`). The compares are
    /// `comisd`: a NaN gives `true`. O(b).
    fn line_through_two_points(&self, point: Id<GNode>, p1: Id<GNode>, p2: Id<GNode>) -> bool {
        let line = self
            .active_bonds(point)
            .into_iter()
            .filter(|&b| self.d_nodes[self.bonds[b].d_node].kind == ConstraintKind::COINCIDENT)
            .map(|b| self.other_node(b))
            .find(|&n| self.geometry(n).kind == GeometryKind::LINE && self.s_status(n) == WELL_DEF);
        let Some(line) = line else {
            return false;
        };
        let position = |n: Id<GNode>| {
            let Some(GeometryValue::Point { position }) = self.read_value(n) else {
                not_ported(
                    "a point with no cache in the circle branch of verify_solved_status",
                    0xb4_ecc7,
                );
            };
            self.transformed_position(n, position)
        };
        let v = position(p1) - position(p2);
        let length = v.length();
        let r = self.globals.resolutions;
        if r.linear > length {
            return false;
        }
        let Some(GeometryValue::Line { direction, .. }) = self.read_value(line) else {
            not_ported(
                "a line with no cache in the circle branch of verify_solved_status",
                0xb4_ed5e,
            );
        };
        let u = self.line_direction(line, direction);
        // `D3U_vec2::operator/(double)` divides each component, and `operator*` (0xb4e66d) is the cross product.
        let normal = d3u::geom::Vec2::new(v.y / length, -v.x / length);
        crate::branch::jbe(r.angular, normal.cross(u).abs())
    }

    /// `DCM2_ud_wd::stack_all_constraints(g, stack)` (0xb49a60): the constraints that remove freedoms of `g` and of its
    /// identicals, in the push sequence. O(n·b²) in the identicals, their bonds, and the stack.
    ///
    /// For each identical I (`stack_identicals` with `true, false, false, true`, from the top), each d node of the full
    /// list +168 from the head, then each r node of the radius bonds (+176): a node with the status 14 or 15, slot 82
    /// (`renormalised`), slot 109 (`a_scaling_bond`, the base gives `false`), or `ignore_bond` does not count. A node
    /// with `freedoms_removed(I, v)` 0 does not count. A node that is on the stack, or two d nodes with
    /// [`Self::same_freedom`], do not go on the stack again. Then the e nodes of the cf list (+344) with no status 14 or
    /// 15 and with [`Self::e_freedoms_removed`] 1, once each.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::freedoms_removed`].
    fn stack_all_constraints(&self, g: Id<GNode>) -> Vec<Constraint> {
        let mut identicals = Vec::new();
        self.ud_wd_identicals(g, &mut BTreeSet::new(), &mut identicals);
        let mut stack: Vec<Constraint> = Vec::new();
        for &x in identicals.iter().rev() {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                let d = self.bonds[h].d_node;
                if matches!(self.d_status(d), 14 | 15)
                    || self.split_nodes.renormalised.contains_key(&d)
                    || self.ud_wd_ignore_bond(d)
                    || self.freedoms_removed(x, d) == 0
                {
                    continue;
                }
                // The search goes from the top of the stack.
                let known = stack.iter().rev().any(|&v| match v {
                    Constraint::D(e) => e == d || self.same_freedom(x, d, e),
                    Constraint::R(_) | Constraint::E(_) => false,
                });
                if !known {
                    stack.push(Constraint::D(d));
                }
            }
            if let Some(list) = self.g_nodes[x].radius_bonds {
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    let r = self.radius_bonds[h].r_node;
                    if matches!(self.r_status(r), 14 | 15) || self.r_renormalised(r) || self.r_freedoms_removed(r) == 0
                    {
                        continue;
                    }
                    if !stack.contains(&Constraint::R(r)) {
                        stack.push(Constraint::R(r));
                    }
                }
            }
            for e in self.cf_e_nodes(x) {
                if matches!(self.e_status(e), 14 | 15) || self.e_freedoms_removed(x, e) == 0 {
                    continue;
                }
                if !stack.contains(&Constraint::E(e)) {
                    stack.push(Constraint::E(e));
                }
            }
        }
        stack
    }

    /// `DCM2_ud_wd::freedoms_removed(g, r)` (0xb49020) of an r node (slot 7, `an_r_node`): 1, or with a variable
    /// (`variable_g`) 1 only if the variable has the status 12. O(1).
    pub(super) fn r_freedoms_removed(&self, r: Id<RNode>) -> i32 {
        i32::from(
            self.v_variable_g(VNode::R(r))
                .is_none_or(|v| self.s_status(v) == WELL_DEF),
        )
    }

    /// `same_freedom(g, a2, a3)` (0xb47d50): `true` if the d nodes `a2` and `a3` remove the same freedom of `g`. O(1).
    ///
    /// The types of [`SAME_FREEDOM_REJECTED`] give `false`. Let G be the original (slot 62) of `g`. The end E2 of `a2`
    /// is its second end, or its first end if the second end has the identity class of G. The end E3 of `a3` is the
    /// same, but a first end of `a3` without the identity class of G gives `false`. Then, in sequence:
    ///
    /// 1. Two angles (slot 204 with `false`) give `true`.
    /// 2. E2 and E3 with one identity class or identical (`DCM2_geometry::identical`), and two d nodes of one type,
    ///    give `true`.
    /// 3. A circle G: two parallel lines (by class or by geometry) of two d nodes with the effective type 0, with bit
    ///    0 of +508 of G clear, give `true`. Else two circles of two TANGENTs: one class or identical gives `true`,
    ///    and concentric (by class or by geometry) gives `true` if bit 0 of +508 of G is clear.
    /// 4. A line G: two points with one identity class or identical give `true`.
    /// 5. A point G: two parallel lines give `true`. Two points or circles (alias 0) that are concentric give
    ///    `true`. A DISTANCE to a line goes to the directed distance test.
    ///
    /// # Panics
    ///
    /// For a parametric G or E (the types 4 thru 6: `parameter_node` and `locally_parallel`), for a spline E with the
    /// PGM loop, and for the panics of [`Self::d_directed_distance`].
    fn same_freedom(&self, g: Id<GNode>, a2: Id<DNode>, a3: Id<DNode>) -> bool {
        let (k2, k3) = (self.d_nodes[a2].kind.0, self.d_nodes[a3].kind.0);
        let rejected = |k: i32| u32::try_from(k).is_ok_and(|k| k <= 62 && (SAME_FREEDOM_REJECTED >> k) & 1 == 1);
        if rejected(k2) || rejected(k3) {
            return false;
        }
        let original = self.split_original(g);
        let class = self.g_nodes[original].identity_class;
        let same_class = |n: Id<GNode>| {
            let c = self.g_nodes[n].identity_class;
            c > 0 && c == class
        };
        let ends = |d: Id<DNode>| {
            let [h1, h2] = self.d_nodes[d].bonds;
            (self.bonds[h1].g_node, self.bonds[h2].g_node, h1, h2)
        };
        let (f2, s2, h21, h22) = ends(a2);
        let (f3, s3, h31, h32) = ends(a3);
        let mut e2 = self.split_original(s2);
        let mut b2 = h21;
        if same_class(e2) {
            e2 = self.split_original(f2);
            b2 = h22;
        }
        let mut e3 = self.split_original(s3);
        let mut b3 = h31;
        if same_class(e3) {
            e3 = self.split_original(f3);
            b3 = h32;
        } else if !same_class(self.split_original(f3)) {
            return false;
        }
        if angle_kind(k2) && angle_kind(k3) {
            return true;
        }
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        // The geometries are read only where the original reads them: a node that is not a geometry has no cache.
        let identical = || {
            rig::identical(
                &self.bond_geometry(e2),
                &self.bond_geometry(e3),
                r.linear,
                r.angular,
                &view,
            )
        };
        let parallel = || rig::geometries_parallel(&self.bond_geometry(e2), &self.bond_geometry(e3), r.angular, &view);
        let concentric =
            || rig::geometries_concentric(&self.bond_geometry(e2), &self.bond_geometry(e3), r.linear, &view);
        let pair_class = {
            let c = self.g_nodes[e2].identity_class;
            c > 0 && c == self.g_nodes[e3].identity_class
        };
        let geometries =
            self.geometry(e2).type_bit & NOT_GEOMETRY == 0 && self.geometry(e3).type_bit & NOT_GEOMETRY == 0;
        if geometries && (pair_class || identical()) && k2 == k3 {
            return true;
        }
        let (t2, t3) = (self.geometry(e2).kind.0, self.geometry(e3).kind.0);
        let bit_0_clear = self.g_nodes[original].underdefined & 1 == 0;
        match self.geometry(original).kind.0 {
            2 => {
                if t2 == 1 {
                    if t3 != 1 {
                        return false;
                    }
                    if effective_type(k2) == 0
                        && effective_type(k3) == 0
                        && (self.g_parallel(e2, e3) || parallel())
                        && bit_0_clear
                    {
                        return true;
                    }
                }
                let circle = |t: i32| matches!(t, 2 | 12);
                if !circle(t2) || !circle(t3) || k2 != 7 || k3 != 7 {
                    return false;
                }
                if pair_class || identical() {
                    return true;
                }
                if self.concentric(e2, e3) || concentric() {
                    return bit_0_clear;
                }
                false
            }
            4..=6 => {
                let line = |n: Id<GNode>| self.geometry(n).kind == GeometryKind::LINE;
                if (angle_kind(k2) && k3 == 46 && line(e3)) || (angle_kind(k3) && k2 == 46 && line(e2)) {
                    not_ported("parameter_node of same_freedom for a parametric", 0xb4_7d50);
                }
                false
            }
            t if t > 2 => false,
            1 => {
                if t2 == 0 && t3 == 0 {
                    return pair_class || identical();
                }
                false
            }
            0 => self.point_same_freedom(original, (a2, e2, b2), (a3, e3, b3)),
            _ => false,
        }
    }

    /// The point part of `same_freedom` (0xb47d50, from the decompiled line 186): `g` is the original point, and each
    /// triple is a d node, its end E, and the bond at the end of the identical of `g`. O(1).
    fn point_same_freedom(
        &self,
        g: Id<GNode>,
        (a2, e2, _): (Id<DNode>, Id<GNode>, Id<Bond>),
        (a3, e3, _): (Id<DNode>, Id<GNode>, Id<Bond>),
    ) -> bool {
        enum Next {
            L44,
            L45,
            L71(Id<DNode>, Id<GNode>),
        }
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let (t2, t3) = (self.geometry(e2).kind.0, self.geometry(e3).kind.0);
        let (k2, k3) = (self.d_nodes[a2].kind.0, self.d_nodes[a3].kind.0);
        let mut next = if t2 != 1 {
            Next::L44
        } else if t3 == 1 {
            let parallel =
                || rig::geometries_parallel(&self.bond_geometry(e2), &self.bond_geometry(e3), r.angular, &view);
            if self.g_parallel(e2, e3) || parallel() {
                return true;
            }
            if k3 == 0 { Next::L71(a3, e2) } else { Next::L44 }
        } else if k3 == 0 {
            Next::L71(a3, e2)
        } else {
            Next::L45
        };
        if matches!(next, Next::L44) {
            next = if t3 == 1 && k2 == 0 {
                if t2 == 1 { Next::L71(a3, e2) } else { Next::L71(a2, e3) }
            } else {
                Next::L45
            };
        }
        match next {
            Next::L71(d, line) => self.directed_same_freedom(d, line),
            _ => {
                let alias_point = |t: i32| GeometryKind(t).class_alias() == GeometryKind::POINT;
                let concentric =
                    || rig::geometries_concentric(&self.bond_geometry(e2), &self.bond_geometry(e3), r.linear, &view);
                if alias_point(t2) && alias_point(t3) && (self.concentric(e2, e3) || concentric()) {
                    return true;
                }
                let parametric = |t: i32| (4..=6).contains(&t);
                if (t2 == 1 && parametric(t3)) || (parametric(t2) && t3 == 1) {
                    not_ported("locally_parallel of same_freedom for a parametric", 0xb4_6900);
                }
                if t2 == 4 || t3 == 4 {
                    not_ported(
                        "underlying_geometry_of_pgm_loop of same_freedom for a spline",
                        0xb4_73d0,
                    );
                }
                let _ = g;
                false
            }
        }
    }

    /// `LABEL_71` of `same_freedom` (0xb47d50): `DCM2_d_node::directed_distance(d)` (0x408630). The directed type 1
    /// gives `true` if A > |v · u| (`D3U_vec2::operator%`, the scalar product), with v the direction of the record and
    /// u the direction of the line in the apply state (slot 52 with `(true, true)`). The type 0 gives `false`. O(1).
    fn directed_same_freedom(&self, d: Id<DNode>, line: Id<GNode>) -> bool {
        let (kind, v) = self.d_directed_distance(d);
        if kind != 1 {
            return false;
        }
        let Some(GeometryValue::Line { direction, .. }) = self.read_value(line) else {
            not_ported("the direction of a line with no cache in same_freedom", 0xb4_7d50);
        };
        let u = self.line_direction(line, direction);
        self.globals.resolutions.angular > v.dot(u).abs()
    }

    /// `DCM2_ud_wd::really_well_defined()` (0xb4d020): `true` if the constraints of [`Self::stack_all_constraints`]
    /// remove the F freedoms (+136) of `g`. O(n·b²).
    ///
    /// 1. A line with two constraints, a TANGENT to a circle C and a DISTANCE to a point P (in one of the two
    ///    sequences), with C and P concentric (`DCM2_geometries_concentric`), counts only the constraint on the top
    ///    of the stack.
    /// 2. Each r node counts by its type: 3 (v9), 10 (v112), and 11 (v107). Each d node counts by `i_am`: 0 and 2
    ///    (v99), 1 (v101), 3 (v105), 4 (v9), 5 (v112), 6 (v107). The types 63 and 1 count in v105, and each other d
    ///    node adds `freedoms_removed(I, d)` to R, with I the end that has the identity class of the original of `g`,
    ///    else the second end.
    /// 3. A point adds F to R if v99 or v101 is not 0. A line and the types 4 thru 6 add F for v99 and 1 for v105.
    ///    A circle adds F for v99, 2 for v101, and 1 for v9. An ellipse adds F for v99, 2 for v101, 1 for v112, and
    ///    1 for v107. Each other type gives R = 0.
    /// 4. The result is R ≥ F.
    ///
    /// An ellipse first removes the repeated constraints of the stack ([`Self::ellipse_constraints`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::stack_all_constraints`] and [`Self::ellipse_constraints`].
    fn really_well_defined(&self, g: Id<GNode>) -> bool {
        let mut stack = self.stack_all_constraints(g);
        let kind = self.geometry(g).kind.0;
        let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        if kind == 3 {
            stack = self.ellipse_constraints(g, stack);
        }
        if kind == 1 && stack.len() == 2 {
            // The top is the last push.
            if let (Constraint::D(top), Constraint::D(below)) = (stack[1], stack[0])
                && self.tangent_and_centre_distance(g, top, below)
            {
                stack = vec![Constraint::D(top)];
            }
        }
        let counts = self.count_ud_wd_constraints(g, &stack);
        let mut removed = counts.removed;
        match kind {
            0 => {
                if counts.v99 != 0 || counts.v101 != 0 {
                    removed += freedoms;
                }
            }
            1 | 4..=6 => {
                if counts.v99 != 0 {
                    removed += freedoms;
                }
                removed += i32::from(counts.v105 != 0);
            }
            2 => {
                if counts.v99 != 0 {
                    removed += freedoms;
                }
                if counts.v101 != 0 {
                    removed += 2;
                }
                removed += i32::from(counts.v9 != 0);
            }
            3 => {
                if counts.v99 != 0 {
                    removed += freedoms;
                }
                if counts.v101 != 0 {
                    removed += 2;
                }
                removed += i32::from(counts.v112 != 0) + i32::from(counts.v107 != 0);
            }
            _ => removed = 0,
        }
        removed >= freedoms
    }

    /// The ellipse branch of `really_well_defined` (0xb4d020, the decompiled lines 249 thru 669) for the ellipse `g`.
    /// The result is the stack without the constraints that remove a freedom that a constraint nearer the top
    /// removes. O(s²) in the stack.
    ///
    /// 1. The first CONCENTRIC of the stack from the top gives the centre C: the value (slot 169 with `true`) of its
    ///    end that does not have the identity class of `g`. With no CONCENTRIC, the stack does not change.
    /// 2. An ellipse with `|a − b|` (slots 57 and 58 with `true`) less than the linear resolution L: a stop.
    /// 3. Each d node of the stack from the top, with the end E as in step 1 that is a geometry, gives a direction v:
    ///    a COINCIDENT to a point gives `normalise(p − C)` (slot 50 with `true`), and a TANGENT to a line gives
    ///    `(u.y, −u.x)` (slot 52 with `(true, true)`). Each other d node keeps its place.
    /// 4. The records are the pairs (type of E, v) of step 3 that stay. The search goes from the first record: a
    ///    record with `A > |v × w|` and the type of E marks the d node, which leaves the stack. Else the pair becomes a
    ///    record.
    ///
    /// # Panics
    ///
    /// For an ellipse with radii that differ by less than L (the decompiled lines 380 thru 454).
    fn ellipse_constraints(&self, g: Id<GNode>, stack: Vec<Constraint>) -> Vec<Constraint> {
        let class = self.g_nodes[g].identity_class;
        let far_end = |d: Id<DNode>| {
            let [h1, h2] = self.d_nodes[d].bonds;
            let second = self.bonds[h2].g_node;
            let c = self.g_nodes[second].identity_class;
            if c > 0 && c == class {
                self.bonds[h1].g_node
            } else {
                second
            }
        };
        let concentric = stack.iter().rev().find_map(|&v| match v {
            Constraint::D(d) if self.d_nodes[d].kind == ConstraintKind::CONCENTRIC => Some(d),
            _ => None,
        });
        let Some(concentric) = concentric else {
            return stack;
        };
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let centre = self.bond_geometry(far_end(concentric)).value(&view);
        let radii = self.ellipse_reads(g);
        if crate::branch::jbe(r.linear, (radii.major_radius - radii.minor_radius).abs()) {
            let mut records: Vec<(i32, d3u::geom::Vec2)> = Vec::new();
            let mut marked = BTreeSet::new();
            for &v in stack.iter().rev() {
                let Constraint::D(d) = v else {
                    continue;
                };
                let end = far_end(d);
                if self.geometry(end).type_bit & NOT_GEOMETRY != 0 {
                    continue;
                }
                let end_kind = self.geometry(end).kind.0;
                let direction = match (self.d_nodes[d].kind, end_kind) {
                    (ConstraintKind::COINCIDENT, 0) => {
                        let Some(GeometryValue::Point { position }) = self.read_value(end) else {
                            not_ported("the point of the ellipse branch with no cache", 0xb4_d020);
                        };
                        (self.transformed_position(end, position) - centre).normalised()
                    }
                    (ConstraintKind::TANGENT, 1) => {
                        let Some(GeometryValue::Line { direction, .. }) = self.read_value(end) else {
                            not_ported("the line of the ellipse branch with no cache", 0xb4_d020);
                        };
                        let u = self.line_direction(end, direction);
                        d3u::geom::Vec2::new(u.y, -u.x)
                    }
                    _ => continue,
                };
                // `D3U_vec2::operator*` (the decompiled line 505) is the cross product.
                let repeated = records
                    .iter()
                    .any(|&(t, w)| r.angular > direction.cross(w).abs() && t == end_kind);
                if repeated {
                    marked.insert(d);
                } else {
                    records.push((end_kind, direction));
                }
            }
            return stack
                .into_iter()
                .filter(|v| !matches!(v, Constraint::D(d) if marked.contains(d)))
                .collect();
        }
        not_ported(
            "the ellipse branch of DCM2_ud_wd::really_well_defined with two radii that differ by less than L",
            0xb4_d020,
        )
    }

    /// The test of step 1 of [`Self::really_well_defined`] (0xb4d0d0 thru 0xb4d3a0) for a line `g` with the d nodes
    /// `top` and `below` on the stack. O(1).
    fn tangent_and_centre_distance(&self, g: Id<GNode>, top: Id<DNode>, below: Id<DNode>) -> bool {
        let class = self.g_nodes[g].identity_class;
        let same = |n: Id<GNode>| {
            let c = self.g_nodes[n].identity_class;
            c > 0 && c == class
        };
        let [t1, t2] = self.d_nodes[top].bonds;
        let mut far_top = self.bonds[t2].g_node;
        if same(far_top) {
            far_top = self.bonds[t1].g_node;
        }
        let [b1, b2] = self.d_nodes[below].bonds;
        let far_below = if same(self.bonds[b2].g_node) {
            self.bonds[b1].g_node
        } else {
            self.bonds[b2].g_node
        };
        if self.geometry(far_top).type_bit & NOT_GEOMETRY != 0 || self.geometry(far_below).type_bit & NOT_GEOMETRY != 0
        {
            return false;
        }
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let (x_top, x_below) = (self.bond_geometry(far_top), self.bond_geometry(far_below));
        let circle = |n: Id<GNode>| matches!(self.geometry(n).kind.0, 2 | 12);
        let point = |n: Id<GNode>| self.geometry(n).kind == GeometryKind::POINT;
        let (k_top, k_below) = (self.d_nodes[top].kind.0, self.d_nodes[below].kind.0);
        if k_top == 7
            && k_below == 0
            && circle(far_top)
            && point(far_below)
            && rig::geometries_concentric(&x_top, &x_below, r.linear, &view)
        {
            return true;
        }
        k_below == 7
            && k_top == 0
            && circle(far_below)
            && point(far_top)
            && rig::geometries_concentric(&x_below, &x_top, r.linear, &view)
    }

    /// The loop of `really_well_defined` (0xb4d020, `LABEL_5`) over the stack, from the top. O(s).
    fn count_ud_wd_constraints(&self, g: Id<GNode>, stack: &[Constraint]) -> ConstraintCounts {
        let mut c = ConstraintCounts::default();
        let original_class = self.g_nodes[self.split_original(g)].identity_class;
        for &v in stack.iter().rev() {
            match v {
                Constraint::R(r) => match self.r_nodes[r].kind.0 {
                    10 => c.v112 += 1,
                    11 => c.v107 += 1,
                    k => c.v9 += i32::from(k == 3),
                },
                Constraint::E(e) => c.removed += self.e_freedoms_removed(g, e),
                Constraint::D(d) => match self.i_am(d) {
                    0 | 2 => c.v99 += 1,
                    1 => c.v101 += 1,
                    3 => c.v105 += 1,
                    4 => c.v9 += 1,
                    5 => c.v112 += 1,
                    6 => c.v107 += 1,
                    _ => {
                        let kind = self.d_nodes[d].kind.0;
                        if kind == 63 || kind == 1 {
                            c.v105 += 1;
                        } else {
                            let [h1, h2] = self.d_nodes[d].bonds;
                            let first = self.bonds[h1].g_node;
                            let first_class = self.g_nodes[self.split_original(first)].identity_class;
                            let end = if first_class > 0 && first_class == original_class {
                                first
                            } else {
                                self.bonds[h2].g_node
                            };
                            c.removed += self.freedoms_removed(end, d);
                        }
                    }
                },
            }
        }
        c
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Three points: 1 and 2 are well defined, and 3 has a DISTANCE to each of the two (the d nodes 9 and 10, one
    /// row each) and the internal status 13 with the under-defined bits 16. `two` selects the second DISTANCE.
    fn model(two: bool) -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([4.0, 0.0]));
        app.shapes.insert(3, Shape::Point([2.0, 2.0]));
        app.dimensions.insert(9, (DType::Distance, 2.0));
        app.dimensions.insert(10, (DType::Distance, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"));
        let mut d = vec![s.add_d(AppPtr::from_addr(9), g[0], g[2]).expect("a distance")];
        if two {
            d.push(s.add_d(AppPtr::from_addr(10), g[1], g[2]).expect("a distance"));
        }
        for &x in &d {
            s.d_nodes[x].rows = 1;
        }
        // The state of a resolve: each bond is active, and `prune_identity` gave each point its identity class.
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
            s.g_nodes[x].freedoms = 2;
            let bonds = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[x].bonds);
            for &h in &bonds {
                s.bonds[h].passive = false;
            }
            s.g_nodes[x].bond_counts.0[0] = i32::try_from(bonds.len()).expect("a few bonds");
        }
        s.set_node_status(g[0], WELL_DEF);
        s.set_node_status(g[1], WELL_DEF);
        s.set_node_status(g[2], UNDER_DEF);
        s.g_nodes[g[2]].underdefined = 16;
        (s, g)
    }

    #[test]
    fn two_distances_to_well_defined_points_make_the_point_well_defined() {
        let (mut s, g) = model(true);
        assert_eq!(s.local_total_constraints(g[2]), 2);
        assert!(s.really_well_defined(g[2]));
        s.check_solved_status_of_node(g[2]);
        assert_eq!((s.s_status(g[2]), s.g_nodes[g[2]].underdefined), (WELL_DEF, 0));
    }

    #[test]
    fn one_distance_keeps_the_point_under_defined() {
        let (mut s, g) = model(false);
        assert_eq!(s.local_total_constraints(g[2]), 1);
        s.check_solved_status_of_node(g[2]);
        assert_eq!((s.s_status(g[2]), s.g_nodes[g[2]].underdefined), (UNDER_DEF, 16));
    }

    #[test]
    fn a_distance_to_an_under_defined_point_removes_no_freedom() {
        let (mut s, g) = model(true);
        s.set_node_status(g[1], UNDER_DEF);
        assert_eq!(s.local_total_constraints(g[2]), 1);
        assert!(!s.really_well_defined(g[2]));
        s.check_solved_status_of_node(g[2]);
        assert_eq!(s.s_status(g[2]), UNDER_DEF);
    }

    #[test]
    fn the_angle_types_and_the_effective_types_follow_the_original() {
        assert!(angle_kind(1) && angle_kind(4) && angle_kind(5) && angle_kind(63));
        assert!(!angle_kind(0) && !angle_kind(2));
        assert_eq!([0, 4, 5, 6, 7, 18, 3].map(effective_type), [0, 1, 1, 0, 0, 0, 3]);
    }

    #[test]
    fn the_under_defined_bits_give_the_components_of_the_disassembly() {
        let (mut s, g) = model(false);
        s.app.shapes.insert(4, Shape::Circle([0.0, 0.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("a circle");
        // The CAD seed 2586 (measured with `gdb`): a point and a circle with the bits 0x10 give the centre.
        assert_eq!(s.underdefined_comp_to_gcomp(g[2], 0x10), 0x200);
        assert_eq!(s.underdefined_comp_to_gcomp(circle, 0x10), 0x200);
        assert_eq!(s.underdefined_comp_to_gcomp(circle, 0x11), 0x202);
        assert_eq!(s.underdefined_comp_to_gcomp(g[2], 0x8), 0);
    }
}
