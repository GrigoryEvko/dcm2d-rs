//! The part of `DCM2_prune_constrained_to_fixed` (0x4fc030) after the destructor of the analysis (decompiled lines 376
//! thru 1991): the walk of the unknown list with the `fixed_occ_case_*` functions (0x4cbf40 thru 0x4f4320).
//!
//! The walk finds the constraints that the fixed geometries already satisfy, and prunes them (slot 58 of the d node,
//! `prune(14)`). For each node of the unknown list from the head that has no walk flag, the node and its identicals
//! get the flag (`set_flag_on_identicals(F, null, null, false)`), then the type of the node selects the cases:
//!
//! - A point (the type 0): `fixed_occ_case_3`, `fixed_occ_case_18`, then the circle part of the decompiled lines 903
//!   thru 1169 ([`System::fo_point_circles`]).
//! - A line (the type 1): the symmetry part of the lines 1174 thru 1222 ([`System::fo_line_symmetries`]),
//!   `fixed_occ_case_2`, `fixed_occ_case_5_patt` for each linear pattern, `fixed_occ_case_8`, `fixed_occ_case_17`,
//!   and the relative transform parts of the lines 1252 thru 1480.
//! - A circle (the types 2 and 12): `fixed_occ_case_4`, `fixed_occ_case_11`, the tangent part of the lines 1485 thru
//!   1593, and `fixed_occ_case_13` thru `fixed_occ_case_16`.
//! - Another node that is an alias parametric (`an_alias_parametric`): an ellipse gets the part of the lines 1602
//!   thru 1724, then `fixed_occ_case_21` and the parameter part of the lines 1725 thru 1817.
//!
//! After the walk: `fixed_occ_case_6` for each fixed spline (with two or more splines and a SYMMETRIC), then
//! `fixed_occ_case_7` on the list, then the part of the set nodes.
//!
//! ## Measured with `gdb`
//!
//! The census of the walk on the original (the example `play`, the profile `cad`, size 30, at 6f62b276): the 217
//! models of the generator that stopped at the guard of this walk, the 435 models that differ, and the first 400
//! models that agree. No model prunes a d node in the walk (the breakpoints on `DCM2_d_node::prune`, 0x4145f0,
//! `DCM2_star_d_node::prune`, 0x9caf90, and `prune_without_t_nodes`, 0x4144f0, between the calls of `reserve_ints` and
//! `release_ints`). Thus in these models the walk has only one effect: the reads of the part children, which send
//! callbacks. The calls (models with a call / calls): `fixed_occ_case_3` and `fixed_occ_case_18` 1052 / 167058,
//! `fixed_occ_case_2`, `fixed_occ_case_8`, and `fixed_occ_case_17` 938 / 70914, `fixed_occ_case_7` 1052 / 31911, the
//! circle cases 540 / 15535, `fixed_occ_case_21` 498 / 16984, `fixed_occ_case_5_patt` 331 / 6581, `solve_to_fixed`
//! (0x4ecea0) 371 / 7687, and `DCM2_g_node_util::solve_to_fixed` (0x60afb0) 19 / 304.
//!
//! The reads of the part children in the walk (breakpoints on `DCM2_geometry::line_base_point`, 0x5b71c0, and
//! `DCM2_geometry::line_direction`, 0x5b99e0, in the walk) come from `solve_to_fixed` of `fixed_occ_case_18`: one base
//! point and one direction for each fixed part child. In 13 of the models that left the guard and differ, the reads of
//! the port in each walk are the reads of the original, up to the last walk of the port before its difference.
//!
//! ## What the port has
//!
//! The walk, `solve_to_fixed`, `fixed_occ_case_2`, `fixed_occ_case_3`, `fixed_occ_case_8`, `fixed_occ_case_14`,
//! `fixed_occ_case_18`, the circle part of a point, the symmetry part of a line, and the TANGENT part of a circle up
//! to its compare of the bond data (a stop by name). `fixed_occ_case_5_patt` has its gate and a stop at two patterned
//! splines. The relative transform parts, `fixed_occ_case_6`, and the set nodes stop by name. TODO(task K.3):
//! `fixed_occ_case_4`, `fixed_occ_case_7`, `fixed_occ_case_11`, `fixed_occ_case_13`, `fixed_occ_case_15`,
//! `fixed_occ_case_16`, `fixed_occ_case_17`, `fixed_occ_case_21`, the part of an ellipse, and the parameter part have
//! no port. No measured model prunes in them, but their reads of a part child are not measured.

use std::collections::HashSet;

use super::not_ported;
use crate::branch::jbe;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::{Partition, System};
use d3u::geom::Vec2;
use dcm_frustum::app::Application;

/// The scratch line of `solve_to_fixed`: a `DCM2_line` made from the point (0, 0) and the direction (0, 0), with
/// identity transforms and no application. Its reads send no callback.
fn scratch_line() -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::ZERO,
            direction: Vec2::ZERO,
        },
    )
}

/// `DCM2_line::set_fbase_point` (0x5bd500) of a scratch line: the point as it is.
fn set_base_point(line: &mut BondGeometry<'_>, p: Vec2) {
    if let GeometryValue::Line { point, .. } = &mut line.value {
        *point = p;
    }
}

/// `DCM2_line::set_fdirection` (0x5bd860) of a scratch line: the direction as it is, with no normalisation.
fn set_direction(line: &mut BondGeometry<'_>, d: Vec2) {
    if let GeometryValue::Line { direction, .. } = &mut line.value {
        *direction = d;
    }
}

/// `DCM2_geometries_symmetric(a, b, axis, L, A)` (0x5c9eb0) of the walk:
/// [`crate::system::symmetric::geometries_symmetric`]. O(1).
///
/// # Panics
///
/// For the types that the port does not have (the parametric curves and the types 5 and 6, task K.3).
fn geometries_symmetric(
    a: &BondGeometry<'_>,
    b: &BondGeometry<'_>,
    axis: &BondGeometry<'_>,
    linear: f64,
    angular: f64,
    view: &ViewContext,
) -> bool {
    crate::system::symmetric::geometries_symmetric(a, b, axis, linear, angular, view)
        .unwrap_or_else(|| not_ported("DCM2_geometries_symmetric of the fixed occ walk for a curve", 0x5c_9eb0))
}

impl<F: Application> System<F> {
    /// The part of `DCM2_prune_constrained_to_fixed` (0x4fc030) after the destructor: the walk of the unknown list
    /// of `p` (decompiled lines 376 thru 1991, refer to the module doc). O(n · c) for n nodes and the cost c of the
    /// cases.
    ///
    /// The original runs this part also with no fixed g node (the global data +0 is 0).
    ///
    /// # Panics
    ///
    /// With a set node in the partition (the global data +104 thru +116, or a node with the type bits 0x4000380): the
    /// analysis of the sets (decompiled lines 385 thru 882 and 1838 thru 1987) comes with task K.3. Also for the
    /// panics of the cases.
    pub(super) fn ctf_fixed_occ_walk(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        let data = partition.global_data;
        let unknown = partition.unknown;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        if nodes.is_empty() {
            return;
        }
        let sets = data.sets != 0 || data.scalable_sets + data.uni_scalable_sets + data.bi_scalable_sets != 0;
        if sets {
            self.fo_set_pre_resolve(&nodes);
        }
        let mut walked = HashSet::new();
        for &g in &nodes {
            if walked.contains(&g) {
                continue;
            }
            self.ctf_set_flag_on_identicals(g, None, false, &mut walked);
            match self.geometry(g).kind {
                GeometryKind::POINT => {
                    self.fo_case_3(p, g);
                    self.fo_case_18(p, g);
                    self.fo_point_circles(g);
                }
                GeometryKind::LINE => {
                    self.fo_line_symmetries(p, g);
                    self.fo_case_2(p, g);
                    if data.patterned != 0 {
                        self.fo_line_patterns(g);
                    }
                    self.fo_case_8(p, g);
                    self.fo_case_17(g);
                    self.fo_line_relative_transforms(p, g);
                }
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => self.fo_circle(g),
                _ => self.fo_alias_parametric(g),
            }
        }
        if data.splines > 1 && data.symmetric > 0 {
            for &g in &nodes {
                if self.geometry(g).kind == GeometryKind::SPLINE && self.g_nodes[g].fixed == FixedState::FIXED {
                    not_ported("fixed_occ_case_6 of a fixed spline", 0x4c_c890);
                }
            }
        }
        self.fo_case_7(&nodes);
    }

    /// The block of the sets of `DCM2_prune_constrained_to_fixed` (0x4fc030, decompiled lines 385 thru 882), with a set
    /// count in the global data (+104 thru +116). `nodes` is the unknown list from the head. O(n) in the nodes.
    ///
    /// Each node of the list, from the head, leaves the list: a node that is not a rigid set (the type 10), a point, or
    /// a line goes to "g_ignore". A rigid set with no member gets slot 165 (`DCM2_set_g_node::resolvable`, 0x95f4e0):
    /// with the internal status 2 the result is 0, and the set goes to "g_done". Else the s index gets the case 4, the
    /// result is 4, and the set goes to "g_pre_resolved" with the flag of the block. At the end, each node goes back to
    /// the head of the unknown list from the last node of `nodes`, thus the list has its sequence again.
    ///
    /// After the block, each set with members and with no flag gets `prune_redundant_constraints` of the set if no
    /// member is frozen (lines 853 thru 878). Then the walk of the members after the fixed occ cases (lines 1838 thru
    /// 1987), and `regenerate_parametrics` (slot 226) of each set that is not rigid (lines 1989 thru 2003), act only
    /// on members.
    ///
    /// # Panics
    ///
    /// For a point, a line, or a set with members in the list: the counts of the bonds, slot 165 of a point or a line,
    /// and the passive bonds of the block come with task C.1ev.
    fn fo_set_pre_resolve(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let kind = self.geometry(g).kind.0;
            let set_members = self.is_app_set(g) && !self.set_members(g).is_empty();
            assert!(
                !(kind <= 1 || set_members),
                "the pre-resolve of the points, the lines, and the set members of DCM2_prune_constrained_to_fixed \
                 (0x4fc33a) comes with task C.1ev"
            );
            if kind != 10 {
                continue;
            }
            let k = crate::system::edit::status_slot(self.globals.apply_state.0);
            if self.g_nodes[g].s_status[k] != 2 {
                self.set_s_index_case(g, crate::resolve::s_index::SIndexCase::LARGE);
            }
        }
    }

    /// Slot 58 of a d node with the status 14 (`DCM2_d_node::prune(14)`, 0x4145f0), refer to
    /// [`Self::prg_prune_d_node`]. O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a star d node (`DCM2_star_d_node::prune`, 0x9caf90) and for the panics of [`Self::prg_prune_d_node`].
    pub(super) fn fo_prune(&mut self, d: Id<DNode>) {
        if self.star_of_d(d).is_some() {
            not_ported("DCM2_star_d_node::prune in the fixed occ walk", 0x9c_af90);
        }
        self.prg_prune_d_node(d);
    }

    /// The active bonds of `g` of the type `kind` (`store_all_active(kind)`, 0x5ea880), from the top of the stack.
    /// O(n + b) in the identicals.
    pub(super) fn fo_stack(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        self.active_stack(g, kind)
    }

    /// The other node of each bond of `bonds`. O(b).
    pub(super) fn fo_others(&self, bonds: &[Id<Bond>]) -> Vec<Id<GNode>> {
        bonds.iter().map(|&h| self.other_node(h)).collect()
    }

    /// The star partner (`DCM2_h_node::star_partner`) and the axis (slot 2296 of the d node, `star_third_node`) of the
    /// SYMMETRY bond `h` of a star d node. O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` has no star, or the star has no partner of the node of `h`.
    pub(super) fn fo_star_partner_axis(&self, h: Id<Bond>) -> (Id<GNode>, Id<GNode>) {
        let d = self.bonds[h].d_node;
        let star = self
            .star_of_d(d)
            .expect("a SYMMETRY bond of the fixed occ walk has a star");
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("a SYMMETRY bond of the fixed occ walk has a star partner");
        (partner, self.star_third_node(star))
    }

    /// `solve_to_fixed(g, line)` (0x4ecea0): the line that the fixed nodes give to the line `g`, written into the
    /// scratch line `line`. The walk has its own flag and its own stack. At the end, each node of the stack goes back
    /// with no flag (`reset_flag_on_identicals`). O(b · L) for b bonds in L levels.
    fn fo_solve_to_fixed(&self, g: Id<GNode>, line: &mut BondGeometry<'_>) -> bool {
        let mut flag = HashSet::new();
        let mut stack = Vec::new();
        let solved = self.fo_solve_to_fixed_in(g, line, &mut flag, &mut stack);
        while let Some(n) = stack.pop() {
            self.ctf_reset_flag_on_identicals(n, None, false, &mut flag);
        }
        solved
    }

    /// The body of `solve_to_fixed` (0x4ecea0) and of its clone with a flag and a stack (0x4ec8f0). O(b · L).
    ///
    /// 1. A node with the flag gives `false`. Else `g` and its identicals get the flag, and `g` goes on the stack.
    /// 2. A fixed `g` (+140 is 0): the base point (slot 51, `true`) and the direction (slot 52, `(true, true)`) of its
    ///    geometry go into `line`, and the result is `true`. For a part child, each of the two reads sends a callback.
    /// 3. Else the active bonds of `g` (`store_all_active(stack, null)`), from the top. With one bond or none, the
    ///    result is `false`. A COINCIDENT to a point with a fixed set F: the first gives the base point (the value of
    ///    F, slot 50). A later one gives the direction `F − base` if its length is more than the linear resolution
    ///    (`comisd` with `jbe`, thus a NaN gives no direction). A PARALLEL or a PERPENDICULAR to a line, while the
    ///    direction is open, solves that line with the same flag and stack: its direction (slot 52, `(true, true)`),
    ///    turned to (y, −x) for a PERPENDICULAR, is the direction. The result is `true` when the two are known.
    fn fo_solve_to_fixed_in(
        &self,
        g: Id<GNode>,
        line: &mut BondGeometry<'_>,
        flag: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<GNode>>,
    ) -> bool {
        if flag.contains(&g) {
            return false;
        }
        self.ctf_set_flag_on_identicals(g, None, false, flag);
        stack.push(g);
        let view = self.bond_globals().view;
        if self.g_nodes[g].fixed == FixedState::FIXED {
            let own = self.bond_geometry(g);
            set_base_point(line, own.line_base_point(&view));
            set_direction(line, own.line_direction(&view, true, true));
            return true;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds(g, None, &mut bonds);
        if bonds.len() <= 1 {
            return false;
        }
        let (mut base, mut direction) = (false, false);
        for &h in bonds.iter().rev() {
            let other = self.other_node(h);
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if kind == ConstraintKind::COINCIDENT {
                if self.geometry(other).kind != GeometryKind::POINT {
                    continue;
                }
                let Some(f) = self.fixed_set_node(other, None) else {
                    continue;
                };
                let p = self.bond_geometry(f).value(&view);
                if !base {
                    set_base_point(line, p);
                    base = true;
                    if direction {
                        return true;
                    }
                } else {
                    let v = p - line.line_base_point(&view);
                    if !jbe(v.length(), self.globals.resolutions.linear) {
                        set_direction(line, v);
                        return true;
                    }
                }
                continue;
            }
            let angled = matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR);
            if direction || !angled || self.geometry(other).kind != GeometryKind::LINE {
                continue;
            }
            let mut solved = scratch_line();
            if !self.fo_solve_to_fixed_in(other, &mut solved, flag, stack) {
                continue;
            }
            let mut d = solved.line_direction(&view, true, true);
            if kind == ConstraintKind::PERPENDICULAR {
                d = Vec2::new(d.y, -d.x);
            }
            set_direction(line, d);
            direction = true;
            if base {
                return true;
            }
        }
        false
    }

    /// `fixed_occ_case_3(P)` (0x4cbf40) for a point P with a SYMMETRIC count (the global data +52) and no fixed set.
    /// O(b⁵) in the bonds of the walk.
    ///
    /// For each CONCENTRIC of P (from the top of each stack) to a circle C with no fixed set, and each SYMMETRY of P
    /// with a fixed partner Q (`DCM2_h_node::star_partner`) and a fixed axis X (slot 2296): each CONCENTRIC of Q to a
    /// node R with a fixed set and an equal radius to C (`equal_radius(R, C, false)`), and each COINCIDENT of C to a
    /// node with a fixed set E. If `|length(E − reflect(Q)) − radius(R)|` is less than the linear resolution, the
    /// COINCIDENT is pruned. The values are slot 169 (`value(true)`), the radius is slot 54 (`true`).
    fn fo_case_3(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.partitions[p].global_data.symmetric == 0 || self.fixed_set_node(g, None).is_some() {
            return;
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for c in self.fo_others(&self.fo_stack(g, ConstraintKind::CONCENTRIC)) {
            if self.fixed_set_node(c, None).is_some() {
                continue;
            }
            for hs in self.fo_stack(g, ConstraintKind::SYMMETRY) {
                let (partner, axis) = self.fo_star_partner_axis(hs);
                let Some(q) = self.fixed_set_node(partner, None) else {
                    continue;
                };
                let Some(x) = self.fixed_set_node(axis, None) else {
                    continue;
                };
                for r in self.fo_others(&self.fo_stack(partner, ConstraintKind::CONCENTRIC)) {
                    let Some(fr) = self.fixed_set_node(r, None) else {
                        continue;
                    };
                    if !self.equal_radius_classes(r, c) {
                        continue;
                    }
                    for h in self.fo_stack(c, ConstraintKind::COINCIDENT) {
                        let Some(e) = self.fixed_set_node(self.other_node(h), None) else {
                            continue;
                        };
                        let qv = self.bond_geometry(q).value(&view);
                        let reflected = crate::system::rigid_star::gm_reflect(qv, &self.bond_geometry(x), &view);
                        let ev = self.bond_geometry(e).value(&view);
                        let radius = self.bond_geometry(fr).radius(&view);
                        if linear > ((ev - reflected).length() - radius).abs() {
                            self.fo_prune(self.bonds[h].d_node);
                        }
                    }
                }
            }
        }
    }

    /// `fixed_occ_case_18(P)` (0x4ed4f0) for a free point P (+140 is not 0) with an EQUAL_DISTANCE count (the
    /// global data +60). O(e² · l + l · s) for e equal distance bonds, l lines, and the cost s of `solve_to_fixed`.
    ///
    /// 1. The active internal equal distance bonds of P (`store_all_active_equal_dist`). With one or none, the case
    ///    returns.
    /// 2. The COINCIDENT bonds of P from the top: each line L gets `solve_to_fixed(L)`. Each solved line goes on the
    ///    stack S.
    /// 3. For each pair of equal distance bonds (the first k from the top, the second after it), both active (+52 is
    ///    not 1) to points with fixed sets F1 and F2: for each line of S from the top, if `DCM2_geometries_symmetric(F1,
    ///    F2, line)`, the d node of the second bond is pruned.
    fn fo_case_18(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.partitions[p].global_data.equal_distances == 0 || self.g_nodes[g].fixed == FixedState::FIXED {
            return;
        }
        let mut equal = Vec::new();
        self.store_all_active_equal_dist(g, None, &mut equal);
        equal.reverse();
        if equal.len() <= 1 {
            return;
        }
        let mut lines = Vec::new();
        for l in self.fo_others(&self.fo_stack(g, ConstraintKind::COINCIDENT)) {
            if self.geometry(l).kind != GeometryKind::LINE {
                continue;
            }
            let mut line = scratch_line();
            if self.fo_solve_to_fixed(l, &mut line) {
                lines.push(line);
            }
        }
        if lines.is_empty() {
            return;
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let fixed_point = |s: &Self, h: Id<Bond>| {
            let other = s.other_node(h);
            if s.bonds[h].passive || s.geometry(other).kind != GeometryKind::POINT {
                return None;
            }
            s.fixed_set_node(other, None)
        };
        for k in 0..equal.len() - 1 {
            let Some(f1) = fixed_point(self, equal[k]) else {
                continue;
            };
            for &hj in &equal[k + 1..] {
                let Some(f2) = fixed_point(self, hj) else {
                    continue;
                };
                for line in lines.iter().rev() {
                    let (a, b) = (self.bond_geometry(f1), self.bond_geometry(f2));
                    if geometries_symmetric(&a, &b, line, r.linear, r.angular, &view) {
                        self.fo_prune(self.bonds[hj].d_node);
                    }
                }
            }
        }
    }

    /// `fixed_occ_case_2(L)` (0x4edaf0) for a line L with a SYMMETRIC count (the global data +52) and more than two
    /// active COINCIDENT bonds. O(b³ · s) with the cost s of `solve_to_fixed`.
    ///
    /// L gets `solve_to_fixed`. Then for each COINCIDENT of L (from the top) to a point P with no fixed set, and each
    /// SYMMETRY of P whose partner Q has no fixed set and whose axis X (slot 2296) gets `solve_to_fixed`: each
    /// COINCIDENT of Q to a line M that gets `solve_to_fixed`, with `DCM2_geometries_symmetric(L, M, X)` on the solved
    /// lines, is pruned.
    fn fo_case_2(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.partitions[p].global_data.symmetric == 0 {
            return;
        }
        let coincidents = self.fo_stack(g, ConstraintKind::COINCIDENT);
        if coincidents.len() <= 2 {
            return;
        }
        let mut own = scratch_line();
        if !self.fo_solve_to_fixed(g, &mut own) {
            return;
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        for point in self.fo_others(&coincidents) {
            if self.geometry(point).kind != GeometryKind::POINT || self.fixed_set_node(point, None).is_some() {
                continue;
            }
            for hs in self.fo_stack(point, ConstraintKind::SYMMETRY) {
                let (partner, axis) = self.fo_star_partner_axis(hs);
                if self.fixed_set_node(partner, None).is_some() {
                    continue;
                }
                let mut x = scratch_line();
                if !self.fo_solve_to_fixed(axis, &mut x) {
                    continue;
                }
                for h in self.fo_stack(partner, ConstraintKind::COINCIDENT) {
                    let m = self.other_node(h);
                    if self.geometry(m).kind != GeometryKind::LINE {
                        continue;
                    }
                    let mut solved = scratch_line();
                    if self.fo_solve_to_fixed(m, &mut solved)
                        && geometries_symmetric(&own, &solved, &x, r.linear, r.angular, &view)
                    {
                        self.fo_prune(self.bonds[h].d_node);
                    }
                }
            }
        }
    }

    /// `fixed_occ_case_17(L)` (0x4e7cb0) for a line L. TODO(task K.3): port the AXIS_SYMMETRY walk of this case. It
    /// reads geometries only with an active AXIS_SYMMETRY bond of L (the type 41). O(1).
    fn fo_case_17(&mut self, _l: Id<GNode>) {}

    /// The part of a node of another type (decompiled lines 1600 thru 1817): with an alias parametric, the part of an
    /// ellipse, `fixed_occ_case_21`, and the parameter part. TODO(task K.3): port these parts. O(1).
    fn fo_alias_parametric(&mut self, _g: Id<GNode>) {}

    /// `fixed_occ_case_7(list, data)` (0x4cdbf0). TODO(task K.3): port the TANGENT walk of the curves of this case.
    /// O(1).
    fn fo_case_7(&mut self, _nodes: &[Id<GNode>]) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The free line 1 through (0, 0) with the direction (1, 0), the fixed points 2 at (1, 1) and 3 at (4, 5), and
    /// their COINCIDENT bonds 10 and 11 with the line, after `partition()`. The apply state is 1.
    fn line_on_two_points() -> (System<TestApp>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 1.0]));
        app.shapes.insert(3, Shape::Point([4.0, 5.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let l = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let a = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let b = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.add_d(AppPtr::from_addr(10), l, a).expect("a coincident");
        s.add_d(AppPtr::from_addr(11), l, b).expect("a coincident");
        s.fix(a);
        s.fix(b);
        s.partition();
        s.globals.apply_state = crate::model::view::ApplyState(1);
        (s, l)
    }

    #[test]
    fn a_free_line_on_two_fixed_points_gets_the_line_through_them() {
        let (s, l) = line_on_two_points();
        let mut line = scratch_line();
        assert!(s.fo_solve_to_fixed(l, &mut line));
        let GeometryValue::Line { point, direction } = line.value else {
            panic!("a scratch line");
        };
        // A new bond goes to the head of the list, thus the top of the stack is the bond of the point 2: it gives the
        // base point, and the point 3 the direction 3 − 2, with no normalisation.
        let (first, second) = (Vec2::new(1.0, 1.0), Vec2::new(4.0, 5.0));
        assert_eq!((point, direction), (first, second - first));
    }

    #[test]
    fn a_fixed_line_gives_its_own_point_and_direction() {
        let (mut s, l) = line_on_two_points();
        s.fix(l);
        let mut line = scratch_line();
        assert!(s.fo_solve_to_fixed(l, &mut line));
        let GeometryValue::Line { point, direction } = line.value else {
            panic!("a scratch line");
        };
        assert_eq!((point, direction), (Vec2::ZERO, Vec2::new(1.0, 0.0)));
    }

    #[test]
    fn a_line_with_one_bond_is_not_solved() {
        let (mut s, l) = line_on_two_points();
        let h = s.active_bonds(l)[0];
        let d = s.bonds[h].d_node;
        let _ = s.prune_without_t_nodes(d, crate::model::status::NodeStatus::Pruned);
        let mut line = scratch_line();
        assert!(!s.fo_solve_to_fixed(l, &mut line));
    }

    #[test]
    fn two_points_symmetric_about_a_line() {
        let view = ViewContext {
            state: crate::model::view::ApplyState(0),
            angular: 1.0e-11,
            epsilon: 1.0e-14,
            renorm: false,
        };
        let point = |x: f64, y: f64| {
            BondGeometry::new(
                GeometryKind::POINT,
                GeometryValue::Point {
                    position: Vec2::new(x, y),
                },
            )
        };
        let mut axis = scratch_line();
        set_direction(&mut axis, Vec2::new(0.0, 1.0));
        assert!(geometries_symmetric(
            &point(1.0, 2.0),
            &point(-1.0, 2.0),
            &axis,
            1.0e-8,
            1.0e-8,
            &view
        ));
        assert!(!geometries_symmetric(
            &point(1.0, 2.0),
            &point(1.0, 2.0),
            &axis,
            1.0e-8,
            1.0e-8,
            &view
        ));
    }
}
