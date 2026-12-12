//! The guards of the last rules of `DCM2_constraints_implied_by_symmetry(system, list, true)` (0xa7ca30, the
//! decompiled lines 1172 to 1782), after the ladders. Refer to the module `implied_by_symmetry` for the sequence.
//!
//! A guard reads the tests of the decompiled code of its rule up to the make of a constraint, or up to a test that
//! the port does not have. There it stops with a named panic. A guard of the second type can stop where the original
//! does not act. Each guard names the test where it stops.

use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{FcState, GComp, TypeClass};
use crate::system::{Partition, System};

/// The internal type 40: a star d node of a symmetry star
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);
/// The bit 0 of the d node flag word (+296), which `midpoint_occs` (0xa6f8c0) tests for a COINCIDENT
const D_FLAG_1: u32 = 1;

/// `true` for a circle (the type 2) or the type 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// `true` if the identity class (+144) of `g` is more than 0 and is the class of a node of `others`. O(k).
    fn late_class_in(&self, g: Id<GNode>, others: &[Id<GNode>]) -> bool {
        let c = self.g_nodes[g].identity_class;
        c > 0 && others.iter().any(|&o| self.g_nodes[o].identity_class == c)
    }

    /// The other nodes of the active bonds of the type `kind` of `g`, from the top of the stack
    /// (`store_all_active`, 0x5ea880). O(n + b) in the identicals.
    fn late_partners(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<GNode>> {
        self.active_stack(g, kind)
            .into_iter()
            .map(|h| self.other_node(h))
            .collect()
    }

    /// The guards of `imply_extra_symmetries_case_2` and `_case_3` (0xa48fe0, 0xa49d90) for the type 41 d node `d`
    /// with the point A, the other end O, and the axis X (the node of the first bond). The caller
    /// (`imply_extra_symmetries`, 0xa79110) calls the case 1 first, and the case 4
    /// ([`Self::imply_extra_symmetries_case_4`]) after them. O(b⁴) in the COINCIDENT bonds.
    ///
    /// # Panics
    ///
    /// As [`Self::guard_extra_symmetries_case_2`] and [`Self::guard_extra_symmetries_case_3`].
    pub(super) fn guard_extra_symmetries_cases(&self, d: Id<DNode>, a: Id<GNode>, o: Id<GNode>, axis: Id<GNode>) {
        self.guard_extra_symmetries_case_2(a, o, axis);
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
        self.guard_extra_symmetries_case_3(star);
    }

    /// The guard of `imply_extra_symmetries_case_2(A, O, X, list)` (0xa48fe0). O(b⁴).
    ///
    /// For a line X: each active COINCIDENT of A to a line L, each active TANGENT of L to a circle C (the type 2 or
    /// 12), and two active COINCIDENT bonds of C to the points P and Q (the stack of C, each from the top). P is not
    /// in the class of A or O and is coincident to L (`coincident_to`). Q is not in the class of A, O, or P. If P and
    /// Q are not symmetric about X (`symmetric_with`), `equal_distance_with(A, P, O, Q)` is true, the line M of O and
    /// Q (`line_through_points`) is not in the class of L, not parallel and not perpendicular to L, and tangent to C,
    /// the rule makes the SYMMETRIC of P and Q about X.
    ///
    /// # Panics
    ///
    /// At the make: the SYMMETRIC of `imply_extra_symmetries_case_2` comes with task B.4.
    fn guard_extra_symmetries_case_2(&self, a: Id<GNode>, o: Id<GNode>, axis: Id<GNode>) {
        if self.geometry(axis).kind != GeometryKind::LINE {
            return;
        }
        for l in self.late_partners(a, ConstraintKind::COINCIDENT) {
            if self.geometry(l).kind != GeometryKind::LINE {
                continue;
            }
            for c in self.late_partners(l, ConstraintKind::TANGENT) {
                if !is_circle(self.geometry(c).kind) {
                    continue;
                }
                let points = self.late_partners(c, ConstraintKind::COINCIDENT);
                for &p in &points {
                    if self.geometry(p).kind != GeometryKind::POINT
                        || self.late_class_in(p, &[a, o])
                        || !self.coincident_to(p, l)
                    {
                        continue;
                    }
                    for &q in &points {
                        if self.geometry(q).kind != GeometryKind::POINT
                            || self.late_class_in(q, &[a, o, p])
                            || self.symmetric_with(p, q, axis)
                            || !self.equal_distance_with(a, p, o, q)
                        {
                            continue;
                        }
                        let Some(m) = self.line_through_points(o, q) else {
                            continue;
                        };
                        let acts = !self.late_class_in(m, &[l])
                            && !self.g_parallel(m, l)
                            && !self.perpendicular(m, l)
                            && self.tangent_to(m, c);
                        assert!(
                            !acts,
                            "the SYMMETRIC of imply_extra_symmetries_case_2 (0xa48fe0) comes with task B.4"
                        );
                    }
                }
            }
        }
    }

    /// The guard of `imply_extra_symmetries_case_3(star, list)` (0xa49d90). O(b⁴).
    ///
    /// With gact G and goth H of the star and its axis X (the third star d node): the line M of G and H
    /// (`line_through_points`) must be perpendicular to X. Then each active COINCIDENT of G to a circle C1 whose
    /// concentric point P1 (`concentric_point(0)`) is coincident to M, and each active COINCIDENT of H to a circle C2
    /// (not in the class of C1) whose concentric point P2 (not in the class of P1) is coincident to M. A free circle
    /// (+140 is 0) with a zero radius (`zero_radius_circle`) does not take part. Then each active TANGENT of C1 to a
    /// line T1 that is not parallel to X goes to `tangent_point(T1, C1)`.
    ///
    /// # Panics
    ///
    /// At `DCM2_g_node::tangent_point` (0x5f2f50), which the port does not have: task B.4. The guard reads no
    /// radius, thus it does not skip a free circle with a zero radius.
    fn guard_extra_symmetries_case_3(&self, star: Id<GNode>) {
        let (g, h) = (self.gact_node(star), self.goth_node(star));
        let axis = self.star_third_node(star);
        let Some(m) = self.line_through_points(g, h) else {
            return;
        };
        if !self.perpendicular(m, axis) {
            return;
        }
        let on_m = |c: Id<GNode>| -> Option<Id<GNode>> {
            if !is_circle(self.geometry(c).kind) {
                return None;
            }
            self.concentric_point(c, false).filter(|&q| self.coincident_to(q, m))
        };
        for c1 in self.late_partners(g, ConstraintKind::COINCIDENT) {
            let Some(p1) = on_m(c1) else {
                continue;
            };
            for c2 in self.late_partners(h, ConstraintKind::COINCIDENT) {
                if self.late_class_in(c2, &[c1]) || !is_circle(self.geometry(c2).kind) {
                    continue;
                }
                let Some(p2) = on_m(c2) else {
                    continue;
                };
                if self.late_class_in(p2, &[p1]) {
                    continue;
                }
                let tangent = self
                    .late_partners(c1, ConstraintKind::TANGENT)
                    .into_iter()
                    .any(|t1| self.geometry(t1).kind == GeometryKind::LINE && !self.g_parallel(t1, axis));
                assert!(
                    !tangent,
                    "DCM2_g_node::tangent_point (0x5f2f50) in imply_extra_symmetries_case_3 (0xa49d90) comes with task \
                     B.4"
                );
            }
        }
    }

    /// The static `imply_extra_symmetries_case_4(A, O, X, list)` (0xa78ba0). The result is `true` if the rule made a
    /// SYMMETRIC. O(b³) plus the walks of [`Self::fixed_or_pseudo_fixed_line`].
    ///
    /// 1. M is the line of A and O (`line_through_points(A, O, null, null, true)`). With no M, the result is `false`.
    /// 2. SA and SO are [`Self::stack_lines_through`] of A and of O. If one of them is empty, the result is `false`.
    /// 3. M must have more than two COINCIDENT bonds (`store_all_bonds(6)`, also the passive ones). For each bond, from
    ///    the top, with a point R not in the class of A or O and `any_coincident_to(R, X)`: each active COINCIDENT of
    ///    R (`store_all_active(6)`, from the top) to a line N that is not in the class of X or M, not parallel to X or
    ///    M (`DCM2_g_node::parallel`), and a fixed or pseudo fixed line.
    /// 4. LA is the first line of SA (from the top) that is parallel to N and not in the class of N (+144, more than
    ///    0), and LO the first such line of SO. With no LA or no LO, or with LA and LO in one class or symmetric about
    ///    N (`symmetric_with`), the walk goes to the next bond of R.
    /// 5. `make_constraint(LA, LO, SYMMETRIC, list, N, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0,
    ///    [`Self::make_symmetric_constraint`]), and the walk goes to the next bond of R.
    ///
    /// The stacks SA, SO, and the bonds of M and R are from the start of their walks.
    ///
    /// # Panics
    ///
    /// As [`Self::make_symmetric_constraint`].
    pub(super) fn imply_extra_symmetries_case_4(
        &mut self,
        [a, o, axis]: [Id<GNode>; 3],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let Some(m) = self.line_through_points(a, o) else {
            return false;
        };
        let through_a = self.stack_lines_through(a);
        if through_a.is_empty() {
            return false;
        }
        let through_o = self.stack_lines_through(o);
        if through_o.is_empty() {
            return false;
        }
        let bonds = self.all_bonds_stack(m, ConstraintKind::COINCIDENT);
        if bonds.len() <= 2 {
            return false;
        }
        let mut made = false;
        for h in bonds {
            let r = self.other_node(h);
            if self.geometry(r).kind != GeometryKind::POINT
                || self.late_class_in(r, &[a, o])
                || !self.any_coincident_to(r, axis)
            {
                continue;
            }
            for n in self.late_partners(r, ConstraintKind::COINCIDENT) {
                if self.geometry(n).kind != GeometryKind::LINE
                    || self.late_class_in(n, &[axis, m])
                    || self.g_parallel(n, axis)
                    || self.g_parallel(n, m)
                    || !self.fixed_or_pseudo_fixed_line(n)
                {
                    continue;
                }
                let first_parallel = |s: &Self, lines: &[Id<GNode>]| {
                    lines
                        .iter()
                        .copied()
                        .find(|&l| !s.late_class_in(l, &[n]) && s.g_parallel(l, n))
                };
                let (Some(la), Some(lo)) = (first_parallel(self, &through_a), first_parallel(self, &through_o)) else {
                    continue;
                };
                if self.late_class_in(lo, &[la]) || self.symmetric_with(la, lo, n) {
                    continue;
                }
                self.make_symmetric_constraint(la, lo, n, list);
                made = true;
            }
        }
        made
    }

    /// The static `stack_lines_through(g, stack)` (0xa78930, a `.constprop.0` clone): the lines of the COINCIDENT
    /// bonds of `g` (`store_all_bonds(6)`, also the passive ones, from the top) that have no flag of a
    /// `DCM2_auto_reset_flag` and are fixed or pseudo fixed ([`Self::fixed_or_pseudo_fixed_line`]). Each such line
    /// gets the flag on its identicals (`set_flag_on_identicals`) and goes onto the stack. The result is in the read
    /// order of the stack: the last push first. O(b) plus the walks.
    fn stack_lines_through(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flagged = Vec::new();
        let mut stack = Vec::new();
        for h in self.all_bonds_stack(g, ConstraintKind::COINCIDENT) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE
                || flagged.contains(&line)
                || !self.fixed_or_pseudo_fixed_line(line)
            {
                continue;
            }
            self.flag_identicals_in_order(line, &mut flagged);
            stack.push(line);
        }
        stack.reverse();
        stack
    }

    /// The static `fixed_or_pseudo_fixed_line(l)` (0xa59d90). O(b) plus the walks of
    /// `identical_or_line_positioned_to_fixed`.
    ///
    /// 1. `true` if `identical_or_line_positioned_to_fixed(l)` ([`Self::identical_or_line_positioned_to_fixed`]).
    /// 2. Else the points P of the COINCIDENT bonds of `l` (`store_all_bonds(6)`, also the passive ones, from the top)
    ///    with `identical_or_line_positioned_to_fixed(P)` go onto a stack S.
    /// 3. With two or more points on S: p0 is the position (slot 50 with `true`) of the point at the top of S. The
    ///    result is `true` if the position p of a point below it has `|p0 − p|` more than the linear resolution
    ///    (`comisd` with `ja`, manager globals +88): two different fixed points position the line. Else `false`.
    fn fixed_or_pseudo_fixed_line(&self, l: Id<GNode>) -> bool {
        if self.identical_or_line_positioned_to_fixed(l) {
            return true;
        }
        let mut fixed: Vec<Id<GNode>> = self
            .all_bonds_stack(l, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .filter(|&q| self.geometry(q).kind == GeometryKind::POINT && self.identical_or_line_positioned_to_fixed(q))
            .collect();
        if fixed.len() <= 1 {
            return false;
        }
        fixed.reverse();
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let p0 = self.bond_geometry(fixed[0]).value(&view);
        fixed[1..]
            .iter()
            .any(|&q| (p0 - self.bond_geometry(q).value(&view)).length() > linear)
    }

    /// `DCM2_directions_across_axes(system, system)` (0xa99d60) in the imply mode (line 1200 of 0xa7ca30). The result
    /// is `true` if a call of `dir_across_axes` made a d node. O(d·b), plus the makes.
    ///
    /// For each type 41 d node of `list` with an active first bond, slot 303 (`active_angle_component`), and an
    /// angular end A (slot 282, `an_angular_geometry(true)`): `dir_across_axes(star, false, list)` and then `(star,
    /// true, list)` (0xa8f240). With the end E (gact, or goth with `true`), the other end O, and the axis X of the
    /// star: each active SYMMETRY bond of E with an active angle component, from the top, with the axis Y and the star
    /// partner P. If Y is perpendicular to X, or parallel to X and not in its class, and P is not parallel and not
    /// perpendicular to O, `allowed_implication(P, O)` is true, and P is not a spline:
    /// `make_constraint(PARALLEL, O, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on P
    /// ([`Self::make_dir_across_parallel`]). The walk continues after the make.
    ///
    /// Measured with `gdb` in the CAD seed 39645 (size 30): the original makes this PARALLEL.
    ///
    /// # Panics
    ///
    /// As [`Self::make_dir_across_parallel`].
    pub(super) fn imply_directions_across_axes(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) -> bool {
        let mut made = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY
                || self.bonds[self.d_nodes[d].bonds[0]].passive
                || !self.active_angle_component(d)
                || !self.an_angular_geometry_strict(self.symmetry_star_nodes(d).0)
            {
                continue;
            }
            let star = self
                .symmetry_star_of_d(d)
                .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
            let axis = self.star_third_node(star);
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            for (end, other) in [(gact, goth), (goth, gact)] {
                for h in self.active_stack(end, ConstraintKind::SYMMETRY) {
                    let e = self.bonds[h].d_node;
                    if !self.active_angle_component(e) {
                        continue;
                    }
                    let y = self.star_axis(e);
                    if !self.perpendicular(y, axis) && (!self.g_parallel(y, axis) || self.late_class_in(y, &[axis])) {
                        continue;
                    }
                    let partner = self.star_partner(h);
                    let acts = !self.g_parallel(partner, other)
                        && !self.perpendicular(partner, other)
                        && self.allowed_implication(partner, other)
                        && self.geometry(partner).kind != GeometryKind::SPLINE;
                    if acts {
                        self.make_dir_across_parallel(p, partner, other, list);
                        made = true;
                    }
                }
            }
        }
        made
    }

    /// The make of `dir_across_axes` (0xa8f240): `make_constraint(PARALLEL, O, list, null, null, NOT_SPECIFIED,
    /// false, true)` (0x5f12d0) on P. The d node goes to the head of `list` with its alignment (slot 258) and its type
    /// classes (slot 210), then `update_parallel_class(O, class of P)`, as in the PARALLEL of `imply_identical_axes`.
    /// O(n) in the nodes of the class walk.
    ///
    /// # Panics
    ///
    /// For a new d node that counts as alignment specified, and for a constraint loop of the kind 1: task B.4.
    fn make_dir_across_parallel(
        &mut self,
        p: Id<Partition>,
        partner: Id<GNode>,
        other: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) {
        assert!(
            !self.collect_constraint_loops(p, 1),
            "the DCM2_constraint_loop of dir_across_axes (0xa8f240) comes with task B.4"
        );
        let new = self.make_unpruned_constraint(partner, other, ConstraintKind::PARALLEL, list);
        self.set_alignment(new);
        assert!(
            !self.count_as_alignment_specified(new),
            "process_new_constraint (0x85d640) of the PARALLEL of dir_across_axes comes with task B.4"
        );
        self.update_type_classes_of_new_d(p, new);
        let class = self.g_nodes[partner].classes[0];
        self.update_parallel_class(p, other, class);
    }

    /// The inline rule "imply_ellipse_self_symmetries" (lines 1229 to 1528 of 0xa7ca30) up to its make. O(d·i) for d
    /// d nodes and i bond items of a class.
    ///
    /// For each d node of the type 40 of `list` (from the head) whose first bond has a point G, and that is active for
    /// the rules ([`Self::active_for_rules`]):
    ///
    /// 1. The class of G (slot 334 with the component of G) must exist: a point with no class stops the walk of the
    ///    rule (`goto LABEL_291`). The star (slot 280) must have a component (+552), and G must be gact of the star.
    ///    B is the class of goth, and X the class of the axis (the node of the first bond of the star +544).
    /// 2. For each bond item of the class of G (from the head) whose d node is a COINCIDENT that is active for the
    ///    rules, E is the class at the other end of the item. E must have the component 519 (an ellipse).
    /// 3. If slot 38 of E (`DCM2_pos_type_class::internal_fc_state`, 0xb31050) gives the state 3 for the dimension type
    ///    10 and also for 11, with |v10 − v11| less than L, the item is skipped (the two radii are equal).
    /// 4. The internal freedoms of E for 10 and 11 (`DCM2_type_class::internal_freedom`, 0xb35230: the internal
    ///    freedom of the first member) must not be one internal freedom.
    /// 5. E must not be self symmetric about X ([`Self::class_self_symmetric`]).
    /// 6. Slot 32 of E (`DCM2_pos_type_class::coincident(B, false, null, &h)`, 0xb30240) must give a COINCIDENT item to
    ///    B.
    ///
    /// Measured with `gdb` (breakpoints in 0xa7ca30): in the CAD seed 31749 the original reaches the test of the
    /// component 519 28 times, 4 of them with an ellipse class, and in the seed 37833 33 times, 17 of them with an
    /// ellipse class. Each of these items passes the steps 3 to 5, and step 6 gives no item.
    ///
    /// # Panics
    ///
    /// After step 6: slot 32 of the point class of E to X with the active items, slot 47 (0xa7f366), the make of a
    /// PARALLEL or a PERPENDICULAR, and its constraint loop come with task B.4. Also if the class of goth or of the
    /// axis does not exist, and for the panics of [`Self::class_self_symmetric`].
    pub(super) fn guard_ellipse_self_symmetries(&self, p: Id<Partition>, list: Id<NodeList<DNode>>) {
        let tt = self.active_tt(p);
        let classes = &self.type_classes;
        let class_of = |g: Id<GNode>| classes.type_class(g, GComp::of_kind(self.geometry(g).kind), tt);
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != SYMMETRY_STAR_D {
                continue;
            }
            let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if self.geometry(g).kind != GeometryKind::POINT || !self.active_for_rules(d) {
                continue;
            }
            let Some(t) = class_of(g) else {
                return;
            };
            let Some(star) = self.symmetry_star_of_d(d) else {
                continue;
            };
            let component = self.g_nodes[star].rigid_star.map_or(0, |r| r.component);
            if component == 0 || self.gact_node(star) != g {
                continue;
            }
            let b = class_of(self.goth_node(star)).expect("goth of a symmetry star has a type class");
            let x = class_of(self.star_third_node(star)).expect("the axis of a symmetry star has a type class");
            for &i in &classes.classes[t].items {
                let Some(item) = classes.item(i) else {
                    continue;
                };
                let d2 = self.bonds[item.bond].d_node;
                if self.d_nodes[d2].kind != ConstraintKind::COINCIDENT || !self.active_for_rules(d2) {
                    continue;
                }
                let Some(e) = item.partner.and_then(|x| classes.item(x)).map(|x| x.class) else {
                    continue;
                };
                if classes.classes[e].kind() != GComp::ELLIPSE {
                    continue;
                }
                let first = classes.classes[e].members.first().copied();
                let freedom = |dim: i32| first.and_then(|m| self.internal_freedom_of(m, dim, tt));
                let fixed_value = |dim: i32| {
                    freedom(dim)
                        .map(|f| classes.freedoms[f].value)
                        .filter(|v| v.state == FcState::Fixed)
                        .map(|v| v.values[0])
                };
                if let (Some(v10), Some(v11)) = (fixed_value(10), fixed_value(11))
                    && self.globals.resolutions.linear > (v10 - v11).abs()
                {
                    continue;
                }
                if freedom(10).is_some_and(|f| freedom(11) == Some(f)) {
                    continue;
                }
                if self.class_self_symmetric(e, x) || self.coincident_bond(e, b, false).is_none() {
                    continue;
                }
                panic!(
                    "the slot 47 test and the make of imply_ellipse_self_symmetries in \
                     DCM2_constraints_implied_by_symmetry (0xa7ca30, line 1229) come with task B.4"
                );
            }
        }
    }

    /// `true` if the d node `d` is active for the rules of `DCM2_constraints_implied_by_symmetry`: its two bonds are
    /// active (+52 is 0), or slot 263 (`within_set`), bit 1 of +296, or `in_parallel_with_dependence(false)` is
    /// `true`. O(1), plus slot 263. The rules of the equal t values (refer to the module `t_nodes`) use the same test.
    pub(crate) fn active_for_rules(&self, d: Id<DNode>) -> bool {
        let [b0, b1] = self.d_nodes[d].bonds;
        (!self.bonds[b0].passive && !self.bonds[b1].passive)
            || self.lc_within_set(d)
            || self.d_nodes[d].flags & 2 != 0
            || self.in_parallel_with_dependence(d)
    }

    /// `DCM2_type_class::self_symmetric(a1, null)` (0xb344e0) of an ellipse class `e` (the component 519) and the
    /// class `a1` of an axis. O(b) in the items of the classes.
    ///
    /// D1 and D2 are the direction classes (`type_class(1)`) of `a1` and `e`. If D1 is D2, or D2 has an item of a
    /// PERPENDICULAR to D1 (`constrained(D1, 5, false, false, true)`, 0xb34370), the result is slot 32 of the
    /// position class of `e` (`type_class(512)`) to `a1` (`coincident(a1, false, null, null)`). Else `false`.
    ///
    /// # Panics
    ///
    /// If a class has no direction or position class, and for a COINCIDENT item of the direction class
    /// (`offset_constrained`, 0xb34830).
    fn class_self_symmetric(&self, e: Id<TypeClass>, a1: Id<TypeClass>) -> bool {
        let direction = |c: Id<TypeClass>| {
            self.sub_class_of(c, GComp::DIRECTION)
                .expect("an ellipse class and a line class have a direction class")
        };
        let (d1, d2) = (direction(a1), direction(e));
        let perpendicular = d1 == d2
            || self
                .constrained_by(d2, d1, ConstraintKind::PERPENDICULAR.0)
                .unwrap_or_else(|text| panic!("DCM2_type_class::self_symmetric (0xb344e0): {text}"))
                .is_some();
        if !perpendicular {
            return false;
        }
        let position = self
            .sub_class_of(e, GComp::POSITION)
            .expect("an ellipse class has a position class");
        self.coincident_bond(position, a1, false).is_some()
    }

    /// The guard of `midpoints_imply_parallel(d, list)` (0xa4a4b0), which `midpoint_occs` (0xa6f8c0) calls for each
    /// COINCIDENT d node of its list with an active first bond and no bit 0 of +296. O(b⁵).
    ///
    /// With a point P and a line L at the two ends: P must have more than three active COINCIDENT bonds, and L more
    /// than one. For each active COINCIDENT of L to Q, each active star bond of Q (the type 40) whose axis Y is
    /// perpendicular to L with P coincident to Y, and the star partner Q' not in the class of Q: each active
    /// COINCIDENT of P to a line L2 (not in the class of L or Y), each active COINCIDENT of L2 to R (not in the class
    /// of Q or Q'), and each active star bond of R whose axis Y2 is perpendicular to L2 with P coincident to Y2, and
    /// the partner R' not in the class of Q, Q', or R: the 5-argument `midpoints_imply_parallel(Q, R, Q', R', list)`.
    ///
    /// # Panics
    ///
    /// At that call: the 5-argument `midpoints_imply_parallel` (0xa49190) comes with task B.4.
    fn guard_midpoints_imply_parallel(&self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (point, line) = match (self.geometry(g1).kind, self.geometry(g2).kind) {
            (GeometryKind::POINT, GeometryKind::LINE) => (g1, g2),
            (GeometryKind::LINE, GeometryKind::POINT) => (g2, g1),
            _ => return,
        };
        let point_lines = self.late_partners(point, ConstraintKind::COINCIDENT);
        let line_nodes = self.late_partners(line, ConstraintKind::COINCIDENT);
        if point_lines.len() <= 3 || line_nodes.len() <= 1 {
            return;
        }
        let stars = |g: Id<GNode>, side: Id<GNode>| -> Vec<Id<GNode>> {
            self.active_stack(g, SYMMETRY_STAR_D)
                .into_iter()
                .filter(|&h| {
                    let y = self.star_axis(self.bonds[h].d_node);
                    self.perpendicular(side, y) && self.coincident_to(point, y)
                })
                .map(|h| self.star_partner(h))
                .collect()
        };
        for q in line_nodes {
            for q2 in stars(q, line) {
                if self.late_class_in(q2, &[q]) {
                    continue;
                }
                for &l2 in &point_lines {
                    if self.geometry(l2).kind != GeometryKind::LINE || self.late_class_in(l2, &[line]) {
                        continue;
                    }
                    for r in self.late_partners(l2, ConstraintKind::COINCIDENT) {
                        if self.late_class_in(r, &[q, q2]) {
                            continue;
                        }
                        let call = stars(r, l2).into_iter().any(|r2| !self.late_class_in(r2, &[q, q2, r]));
                        assert!(
                            !call,
                            "midpoints_imply_parallel (0xa49190) of midpoint_occs (0xa6f8c0) comes with task B.4"
                        );
                    }
                }
            }
        }
    }

    /// `imply_equal_distance_symmetries(list)` (0xa6b2d0). The result is `true` if the rule makes a SYMMETRIC.
    /// O(d·e²) for d d nodes and e equal distance bonds of a line.
    ///
    /// For each type 41 d node D of `list` (the nodes of the list at the start: a new d node goes to the head) whose
    /// star has two lines G (gact) and H (goth), with the axis X (slot 287):
    ///
    /// 1. Each active equal distance bond of G (`store_all_active_equal_dist`, from the top) with the d node E1, to a
    ///    line L1 not in the identity class of H.
    /// 2. Each such bond of H (a new stack, from the top) with the d node E2, where the equal sizes of E1 and E2
    ///    (slot 274) have one identity class (more than 0), to a line L2 not in the class of G, H, or L1.
    /// 3. L1 and L2 must not be symmetric about X (`DCM2_g_node::symmetric`, [`Self::g_symmetric`]), and
    ///    `allowed_implication(L1, L2, X, SYMMETRIC)` ([`Self::allowed_implication_about`]) must be `true`.
    /// 4. The test of the sides: refer to [`Self::equal_distance_symmetry_sides`].
    /// 5. The SYMMETRIC of L1 and L2 about X ([`Self::make_symmetric_constraint`]). With
    ///    `collect_constraint_loops(0)`, a `DCM2_constraint_loop` ("imply_equal_distance_symmetries") gets D, E1, E2,
    ///    and the new d node (`add_implied`).
    ///
    /// # Panics
    ///
    /// As [`Self::allowed_implication_about`] and [`Self::make_symmetric_constraint`].
    pub(super) fn imply_equal_distance_symmetries(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) -> bool {
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let mut made = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY {
                continue;
            }
            let star = self
                .symmetry_star_of_d(d)
                .expect("a type 41 d node is a star d node of a symmetry star (slot 279)");
            let (g, h) = (self.gact_node(star), self.goth_node(star));
            if !line(self, g) || !line(self, h) {
                continue;
            }
            let axis = self.star_third_node(star);
            let mut first = Vec::new();
            self.store_all_active_equal_dist(g, None, &mut first);
            for k1 in first.into_iter().rev() {
                let (e1, l1) = (self.bonds[k1].d_node, self.other_node(k1));
                if !line(self, l1) || self.late_class_in(l1, &[h]) {
                    continue;
                }
                let mut second = Vec::new();
                self.store_all_active_equal_dist(h, None, &mut second);
                for k2 in second.into_iter().rev() {
                    let e2 = self.bonds[k2].d_node;
                    let size = |s: &Self, e: Id<DNode>| {
                        let size = s
                            .equal_size_of_d(e)
                            .expect("an internal equal distance has its equal size (slot 274)");
                        s.g_nodes[size].identity_class
                    };
                    let c = size(self, e1);
                    if c <= 0 || c != size(self, e2) {
                        continue;
                    }
                    let l2 = self.other_node(k2);
                    if !line(self, l2)
                        || self.late_class_in(l2, &[g, h, l1])
                        || self.g_symmetric(l1, l2, axis)
                        || !self.allowed_implication_about(l1, l2, axis, ConstraintKind::SYMMETRIC)
                        || !self.equal_distance_symmetry_sides([g, h, l1, l2], axis)
                    {
                        continue;
                    }
                    let new = self.make_symmetric_constraint(l1, l2, axis, list);
                    if self.collect_constraint_loops(p, 0) {
                        self.partitions[p].plan.symmetry_star_loops.push(vec![d, e1, e2, new]);
                    }
                    made = true;
                }
            }
        }
        made
    }

    /// The test of the sides of `imply_equal_distance_symmetries` (0xa6b2d0, decompiled lines 125 thru 162) for the
    /// lines G, H, L1, and L2 and the axis X. O(1).
    ///
    /// With the directions (slot 52 with `(true, true)`) and the base points (slot 51) of the lines, in the sequence
    /// of the reads of the original:
    ///
    /// 1. The line R through the base point of H with the direction of H (`DCM2_line`), reflected in X
    ///    (`DCM2_gm_reflect`, 0x5c88a0). c = r % g with the direction r of R and the direction g of G.
    /// 2. s = ((b(L1) − b(G)) × g) · ((b(L2) − b(H)) × h), with the direction h of H.
    /// 3. With A the angular resolution and L the linear resolution (the manager globals +96 and +88): if c ≤ (−A)·A
    ///    (`comisd` with `jbe`, thus also for a NaN), the result is L·L ≤ s (`jbe`). Else the result is that
    ///    s > L·(−L) is false (`ja`).
    fn equal_distance_symmetry_sides(&self, [g, h, l1, l2]: [Id<GNode>; 4], axis: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let geometry = |x: Id<GNode>| self.bond_geometry(x);
        let (gg, gh) = (geometry(g), geometry(h));
        let hd = gh.line_direction(&view, true, true);
        let hb = gh.line_base_point(&view);
        let mut reflected = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: hb,
                direction: hd,
            },
        );
        self.gm_reflect_geometry(&mut reflected, &geometry(axis));
        let gd = gg.line_direction(&view, true, true);
        let c = reflected.line_direction(&view, true, true).dot(gd);
        let (a, l) = (self.globals.resolutions.angular, self.globals.resolutions.linear);
        let limit = -a * a;
        let gd = gg.line_direction(&view, true, true);
        let gb = gg.line_base_point(&view);
        let s1 = (geometry(l1).line_base_point(&view) - gb).cross(gd);
        let hd = gh.line_direction(&view, true, true);
        let hb = gh.line_base_point(&view);
        let s = s1 * (geometry(l2).line_base_point(&view) - hb).cross(hd);
        if jbe(c, limit) { jbe(l * l, s) } else { jbe(s, l * -l) }
    }

    /// The guard of `imply_sym_equal_radii_case_1(C, list)` (0xa5f110) for each circle C of `unknown_list` (the
    /// decompiled lines 1706 to 1755 of 0xa7ca30). O(n·b³).
    ///
    /// C must have a concentric point P (`concentric_point(0)`). For each active star bond of C (the type 40) whose
    /// partner C' is not concentric to C and has a concentric point P', the line M of P and P' (`line_through_points`)
    /// must be perpendicular to the axis Y of the bond. Then each active TANGENT of C to a line T parallel to M (not in
    /// the class of M), and each active TANGENT of T to a circle D: D goes to `equal_radius(D, C')`.
    ///
    /// # Panics
    ///
    /// At `DCM2_g_node::equal_radius`, which the port does not have: the EQUAL_RADIUS of D and C' comes with task
    /// B.4.
    pub(super) fn guard_sym_equal_radii(&self, p: Id<Partition>) {
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !is_circle(self.geometry(c).kind) {
                continue;
            }
            let Some(centre) = self.concentric_point(c, false) else {
                continue;
            };
            for h in self.active_stack(c, SYMMETRY_STAR_D) {
                let partner = self.star_partner(h);
                if self.concentric(c, partner) {
                    continue;
                }
                let y = self.star_axis(self.bonds[h].d_node);
                let Some(centre2) = self.concentric_point(partner, false) else {
                    continue;
                };
                let Some(m) = self.line_through_points(centre, centre2) else {
                    continue;
                };
                if !self.perpendicular(m, y) {
                    continue;
                }
                for t in self.late_partners(c, ConstraintKind::TANGENT) {
                    if self.geometry(t).kind != GeometryKind::LINE
                        || !self.g_parallel(t, m)
                        || self.late_class_in(t, &[m])
                    {
                        continue;
                    }
                    let circle = self
                        .late_partners(t, ConstraintKind::TANGENT)
                        .into_iter()
                        .any(|x| is_circle(self.geometry(x).kind));
                    assert!(
                        !circle,
                        "the EQUAL_RADIUS of imply_sym_equal_radii_case_1 (0xa5f110) comes with task B.4"
                    );
                }
            }
        }
    }

    /// The guard of `equal_distance_coincident_points_(list, system)` (0xa59750) in the imply mode. O(d·b²).
    ///
    /// For each type 41 d node of `list` that is not ignored, with an active first bond, a point A (slot 282), and the
    /// other end O not in the class of A: A and O must not be coincident to the axis X (the node of the first bond),
    /// and the line M of A and O (`line_through_points`) must exist. Then each active bond of A with an internal
    /// equal distance d node E (`an_internal_equal_distance`) to a point P that is coincident to M and not to X, and
    /// each active bond of O with an internal equal distance d node of the class number of E to a point in the class
    /// of P: if `allowed_implication(X, P)` is true, the rule makes the COINCIDENT of X and P.
    ///
    /// # Panics
    ///
    /// At the make: the COINCIDENT of `equal_distance_coincident_points_` comes with task B.4.
    pub(super) fn guard_equal_distance_coincident_points(&self, list: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY
                || self.d_ignore(d)
                || self.bonds[self.d_nodes[d].bonds[0]].passive
            {
                continue;
            }
            let (a, o, _) = self.symmetry_star_nodes(d);
            let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if self.geometry(a).kind != GeometryKind::POINT
                || self.late_class_in(a, &[o])
                || self.coincident_to(a, axis)
                || self.coincident_to(o, axis)
            {
                continue;
            }
            let Some(m) = self.line_through_points(a, o) else {
                continue;
            };
            let internal = |g: Id<GNode>| -> Vec<Id<Bond>> {
                self.active_bonds(g)
                    .into_iter()
                    .filter(|&h| self.an_internal_equal_distance(self.bonds[h].d_node))
                    .collect()
            };
            let from_o = internal(o);
            for h in internal(a) {
                let p = self.other_node(h);
                if self.geometry(p).kind != GeometryKind::POINT
                    || !self.coincident_to(p, m)
                    || self.coincident_to(p, axis)
                {
                    continue;
                }
                let number = self.class_number(self.bonds[h].d_node);
                let acts = from_o.iter().any(|&k| {
                    let q = self.other_node(k);
                    self.class_number(self.bonds[k].d_node) == number
                        && self.geometry(q).kind == GeometryKind::POINT
                        && self.late_class_in(q, &[p])
                        && self.allowed_implication(axis, p)
                });
                assert!(
                    !acts,
                    "the COINCIDENT of equal_distance_coincident_points_ (0xa59750) comes with task B.4"
                );
            }
        }
    }

    /// The guard of `tan_due_to_sym(list, system)` (0xa4cf10): `tan_sym_case_1(O, A, X)` and `(A, O, X)` (0xa4c760)
    /// for each type 41 d node of `list` with an active first bond and a point A (slot 282), with the other end O and
    /// the axis X (slot 287). O(b⁷) in the worst case.
    ///
    /// `tan_sym_case_1(E, F, X)`: each active COINCIDENT of E to a circle C1, each active CONCENTRIC of C1 to a circle
    /// C2, each active COINCIDENT of C2 to a point S, each active COINCIDENT of S to a line T tangent to C2 and
    /// perpendicular to X, each active COINCIDENT of T to a point U not in the class of S, and each active
    /// CONCENTRIC of U to a circle C3 that is coincident to F.
    ///
    /// # Panics
    ///
    /// At such a circle C3: `DCM2_g_node::equal_distance_class` and the TANGENT of `tan_sym_case_1` come with task
    /// B.4.
    pub(super) fn guard_tan_due_to_sym(&self, list: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let (a, o, _) = self.symmetry_star_nodes(d);
            if self.geometry(a).kind != GeometryKind::POINT {
                continue;
            }
            let axis = self.star_axis(d);
            self.guard_tan_sym_case_1(o, a, axis);
            self.guard_tan_sym_case_1(a, o, axis);
        }
    }

    /// One `tan_sym_case_1(e, f, axis)` of [`Self::guard_tan_due_to_sym`]. O(b⁶).
    fn guard_tan_sym_case_1(&self, e: Id<GNode>, f: Id<GNode>, axis: Id<GNode>) {
        let circles = |g: Id<GNode>, kind: ConstraintKind| -> Vec<Id<GNode>> {
            self.late_partners(g, kind)
                .into_iter()
                .filter(|&x| is_circle(self.geometry(x).kind))
                .collect()
        };
        for c1 in circles(e, ConstraintKind::COINCIDENT) {
            for c2 in circles(c1, ConstraintKind::CONCENTRIC) {
                for s in self.late_partners(c2, ConstraintKind::COINCIDENT) {
                    if self.geometry(s).kind != GeometryKind::POINT {
                        continue;
                    }
                    for t in self.late_partners(s, ConstraintKind::COINCIDENT) {
                        if self.geometry(t).kind != GeometryKind::LINE
                            || !self.tangent_to(t, c2)
                            || !self.perpendicular(t, axis)
                        {
                            continue;
                        }
                        for u in self.late_partners(t, ConstraintKind::COINCIDENT) {
                            if self.geometry(u).kind != GeometryKind::POINT || self.late_class_in(u, &[s]) {
                                continue;
                            }
                            let acts = circles(u, ConstraintKind::CONCENTRIC)
                                .into_iter()
                                .any(|c3| self.coincident_to(c3, f));
                            assert!(
                                !acts,
                                "equal_distance_class and the TANGENT of tan_sym_case_1 (0xa4c760) come with task B.4"
                            );
                        }
                    }
                }
            }
        }
    }

    /// `midpoints_imply_parallel_case_2(d, list)` (0xa47540) for the COINCIDENT d node of the point P and the line L
    /// (`point`, `line`), with the system dimension list `list`. The result is `true` if the rule made a
    /// PERPENDICULAR. O(b⁶) in the COINCIDENT and the SYMMETRY bonds of the walk.
    ///
    /// Each walk reads its stack from the top (`store_all_active`), and "not in the class of" compares the identity
    /// classes (+144) of the nodes for a class more than 0:
    ///
    /// 1. Each SYMMETRY bond of P with the axis Y and the partner P' (not in the class of P) that is coincident to L:
    ///    the intersection point I of L and Y (not in the class of P or P') with more than one COINCIDENT bond.
    /// 2. Each COINCIDENT bond of I to a line L3 (not in the class of L) with more than two COINCIDENT bonds, and each
    ///    of these bonds to a point S (not in the class of I, P, or P').
    /// 3. Each SYMMETRY bond of S with an axis Y2 that P is coincident to, and a point partner S1 (not in the class of
    ///    I, P, P', or S): the line N1 through S and S1 (`line_through_points(true)`) that P is coincident to, not in
    ///    the class of L or L3.
    /// 4. Each SYMMETRY bond of S (from the top again) with an axis Y3 (not in the class of Y2) that P' is coincident
    ///    to, and a point partner S2 (not in the class of I, P, P', S, or S1): the line N2 through S and S2 that P' is
    ///    coincident to, not in the class of L, L3, or N1.
    /// 5. Each point T of the bonds of step 2 (not in the class of I, S, P, P', S1, or S2): the lines M1 through S1 and
    ///    T, and M2 through S2 and T. If N1 and N2 are perpendicular, M1 and M2 are perpendicular, M1 is not in the
    ///    class of L, L3, N1, or N2, and M2 is not in the class of L, L3, N1, N2, or M1, the rule acts. With no such
    ///    T, step 4 goes on with the next bond.
    /// 6. The act: if N1 and M1 are perpendicular, the result is `false`. Else `make_constraint(N1, PERPENDICULAR, M1,
    ///    list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) and the result is `true`. The rule stops at the
    ///    first act.
    ///
    /// Measured with `gdb` in the CAD model of the seed 37277: 745 calls and no act.
    fn midpoints_imply_parallel_case_2(
        &mut self,
        point: Id<GNode>,
        line: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let Some((n1, m1)) = self.case_2_lines(point, line) else {
            return false;
        };
        if self.perpendicular(n1, m1) {
            return false;
        }
        let _ = self.make_triangle_constraint(n1, m1, ConstraintKind::PERPENDICULAR, list);
        true
    }

    /// The walk of [`Self::midpoints_imply_parallel_case_2`] (steps 1 thru 5): the lines N1 and M1 of the first act,
    /// or `None`. O(b⁶).
    fn case_2_lines(&self, point: Id<GNode>, line: Id<GNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        for h in self.active_stack(point, SYMMETRY_STAR_D) {
            let y = self.star_axis(self.bonds[h].d_node);
            let partner = self.star_partner(h);
            if self.late_class_in(partner, &[point]) || !self.coincident_to(partner, line) {
                continue;
            }
            let Some((i, _, _)) = self.intersection_point(line, y) else {
                continue;
            };
            let lines = self.late_partners(i, ConstraintKind::COINCIDENT);
            if self.late_class_in(i, &[point, partner]) || lines.len() <= 1 {
                continue;
            }
            for l3 in lines {
                if kind(l3) != GeometryKind::LINE || self.late_class_in(l3, &[line]) {
                    continue;
                }
                let points = self.late_partners(l3, ConstraintKind::COINCIDENT);
                if points.len() <= 2 {
                    continue;
                }
                for &s in &points {
                    if kind(s) != GeometryKind::POINT || self.late_class_in(s, &[i, point, partner]) {
                        continue;
                    }
                    if let Some(found) = self.case_2_from_vertex(s, [point, partner, line, l3, i], &points) {
                        return Some(found);
                    }
                }
            }
        }
        None
    }

    /// Steps 3 thru 5 of [`Self::midpoints_imply_parallel_case_2`] for the point S, with the nodes P, P', L, L3, and
    /// I, and the points of L3 (`points`, from the top). O(b³).
    fn case_2_from_vertex(
        &self,
        s: Id<GNode>,
        [p, q, l, l3, i]: [Id<GNode>; 5],
        points: &[Id<GNode>],
    ) -> Option<(Id<GNode>, Id<GNode>)> {
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let symmetries = self.active_stack(s, SYMMETRY_STAR_D);
        for &h in &symmetries {
            let y2 = self.star_axis(self.bonds[h].d_node);
            if !self.coincident_to(p, y2) {
                continue;
            }
            let s1 = self.star_partner(h);
            if kind(s1) != GeometryKind::POINT || self.late_class_in(s1, &[i, p, q, s]) {
                continue;
            }
            let Some(n1) = self.line_through_points(s, s1) else {
                continue;
            };
            if !self.coincident_to(p, n1) || self.late_class_in(n1, &[l, l3]) {
                continue;
            }
            for &k in &symmetries {
                let y3 = self.star_axis(self.bonds[k].d_node);
                if self.late_class_in(y3, &[y2]) || !self.coincident_to(q, y3) {
                    continue;
                }
                let s2 = self.star_partner(k);
                if kind(s2) != GeometryKind::POINT || self.late_class_in(s2, &[i, p, q, s, s1]) {
                    continue;
                }
                let Some(n2) = self.line_through_points(s, s2) else {
                    continue;
                };
                if !self.coincident_to(q, n2) || self.late_class_in(n2, &[l, l3, n1]) {
                    continue;
                }
                for &t in points {
                    if kind(t) != GeometryKind::POINT || self.late_class_in(t, &[i, s, p, q, s1, s2]) {
                        continue;
                    }
                    let Some(m1) = self.line_through_points(s1, t) else {
                        continue;
                    };
                    let Some(m2) = self.line_through_points(s2, t) else {
                        continue;
                    };
                    if self.perpendicular(n1, n2)
                        && self.perpendicular(m1, m2)
                        && !self.late_class_in(m1, &[l, l3, n1, n2])
                        && !self.late_class_in(m2, &[l, l3, n1, n2, m1])
                    {
                        return Some((n1, m1));
                    }
                }
            }
        }
        None
    }

    /// `DCM2_g_node::any_equal_distances(b)` (0x4649b0) of `a`: the d node of the first active equal distance bond of
    /// `a` (`store_all_active_equal_dist`, from the top of the stack) to a node with the identity class of `b` (+144,
    /// more than 0), or `None`. O(b).
    fn any_equal_distances_d(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<DNode>> {
        let class = self.g_nodes[b].identity_class;
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut stack);
        stack.iter().rev().find_map(|&h| {
            let c = self.g_nodes[self.other_node(h)].identity_class;
            (c > 0 && c == class).then_some(self.bonds[h].d_node)
        })
    }

    /// `midpoints_imply_parallel_case_3(d, list)` (0xa4ab20) of the type 41 d node `d` (not ignored) in
    /// `midpoint_occs` (0xa6f8c0) with the list `list`. The result is `true` if the case makes a PARALLEL. O(b⁴) in the
    /// bonds of the walks.
    ///
    /// A is the end of slot 282 (a point), O the end of slot 283, and X the axis (slot 287, a line). E0 is
    /// [`Self::any_equal_distances_d`] of A and O, which must not be null. Then, with each stack read from its top:
    ///
    /// 1. Each active COINCIDENT of X to a point Q, and each active COINCIDENT of Q to a line Z that is not in the
    ///    identity class of X, with `allowed_implication(X, Z)`.
    /// 2. Each active AXIS_SYMMETRY bond of Z, with the ends P1 (slot 282, a point) and P2 (slot 283) of its d node:
    ///    E = `any_equal_distances(P1, P2)` must have the class number of E0 (`DCM2_d_node::class_number`). With the
    ///    positions (slot 50) of A, O, P1, and P2, if −A > `normalised(O − A) % normalised(P2 − P1)` (the angular
    ///    resolution A, `comisd` with `ja`), P1 and P2 change places. The lines L1 of A and P1 and L2 of O and P2
    ///    (`line_through_points(.., true)`) must be symmetric about X (`DCM2_g_node::symmetric`), and the line of P1 and
    ///    P2 must be coincident to Q (`coincident_to`). Then the walk of the bonds of Z ends.
    /// 3. After such a bond, the PARALLEL of X and Z (`make_constraint(X, PARALLEL, Z, list, ...)`, 0x5f12d0,
    ///    [`Self::make_triangle_constraint`]), and the result is `true`. The walk goes on with the next Z.
    ///
    /// # Panics
    ///
    /// As [`Self::make_triangle_constraint`].
    fn midpoints_imply_parallel_case_3(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>) -> bool {
        let (a, o, _) = self.symmetry_star_nodes(d);
        if self.geometry(a).kind != GeometryKind::POINT {
            return false;
        }
        let axis = self.star_axis(d);
        if self.geometry(axis).kind != GeometryKind::LINE {
            return false;
        }
        let Some(e0) = self.any_equal_distances_d(a, o) else {
            return false;
        };
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let mut made = false;
        for h in self.active_stack(axis, ConstraintKind::COINCIDENT) {
            let q = self.other_node(h);
            if self.geometry(q).kind != GeometryKind::POINT {
                continue;
            }
            for k in self.active_stack(q, ConstraintKind::COINCIDENT) {
                let z = self.other_node(k);
                if self.geometry(z).kind != GeometryKind::LINE
                    || self.late_class_in(z, &[axis])
                    || !self.allowed_implication(axis, z)
                {
                    continue;
                }
                let found = self
                    .active_stack(z, ConstraintKind::AXIS_SYMMETRY)
                    .into_iter()
                    .any(|s| {
                        let (p1, p2, _) = self.symmetry_star_nodes(self.bonds[s].d_node);
                        if self.geometry(p1).kind != GeometryKind::POINT {
                            return false;
                        }
                        let Some(e) = self.any_equal_distances_d(p1, p2) else {
                            return false;
                        };
                        if self.class_number(e) != self.class_number(e0) {
                            return false;
                        }
                        let [va, vo, v1, v2] = [a, o, p1, p2].map(|g| self.bond_geometry(g).value(&view));
                        let dot = (vo - va).normalised().dot((v2 - v1).normalised());
                        let (p1, p2) = if -angular > dot { (p2, p1) } else { (p1, p2) };
                        let (Some(l1), Some(l2)) = (self.line_through_points(a, p1), self.line_through_points(o, p2))
                        else {
                            return false;
                        };
                        self.g_symmetric(l1, l2, axis)
                            && self
                                .line_through_points(p1, p2)
                                .is_some_and(|l3| self.coincident_to(l3, q))
                    });
                if found {
                    let _ = self.make_triangle_constraint(axis, z, ConstraintKind::PARALLEL, list);
                    made = true;
                }
            }
        }
        made
    }

    /// The case 4 of the type 41 d node `d` (not ignored) in `midpoint_occs` (0xa6f8c0, decompiled lines 70 to 98)
    /// with the list `list`. The result is `true` if a call makes a PARALLEL. O(b⁴) in the bonds of the walks.
    ///
    /// With a point A (slot 282) not in the identity class of the other end O, the line M of gact and goth of the
    /// star (`line_through_points(gact, goth, null, null, true)`) and its intersection point I with the axis
    /// (`intersection_point`): `midpoints_imply_parallel_case_4_from_vertex(A, O, I, list)`, and with the result
    /// `false`, the same call of (O, A, I, list) ([`Self::midpoints_imply_parallel_case_4_from_vertex`]).
    pub(super) fn midpoints_imply_parallel_case_4(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>) -> bool {
        let (a, o, _) = self.symmetry_star_nodes(d);
        if self.geometry(a).kind != GeometryKind::POINT || self.late_class_in(a, &[o]) {
            return false;
        }
        let axis = self.star_axis(d);
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
        let Some(m) = self.line_through_points(self.gact_node(star), self.goth_node(star)) else {
            return false;
        };
        let Some((i, _, _)) = self.intersection_point(m, axis) else {
            return false;
        };
        self.midpoints_imply_parallel_case_4_from_vertex(a, o, i, list)
            || self.midpoints_imply_parallel_case_4_from_vertex(o, a, i, list)
    }

    /// `midpoints_imply_parallel_case_4_from_vertex(V, W, I, list)` (0xa52a80, static). The result is `true` if the
    /// function makes a PARALLEL. O(b⁴) in the bonds of the walks.
    ///
    /// For each active SYMMETRY bond h of V (`store_all_active_symm`) whose star partner P is not in the identity class
    /// (+144, more than 0) of W, with the star S of the d node of h (slot 288):
    ///
    /// 1. gact and goth of S are not in one class, the line L of gact and goth (`line_through_points(…, true)`) and
    ///    its intersection point J with the axis of S (the node of the first bond of the third star d node) exist,
    ///    and J is not in the class of I.
    /// 2. The line N through I and J and the line K through W and P (`line_through_points`) exist, and K and N are
    ///    not parallel and not perpendicular (the classes +148).
    /// 3. K or N is not fixed (+140 is not 0). `my_set` of K is null in the port. K and N do not both have a fixed
    ///    set along the bonds of the type 3 (`fixed_set(3, false)`, 0x5fffe0, [`Self::fixed_set_along`]).
    /// 4. With `allowed_implication(K, N)`: `make_constraint(K, PARALLEL, N, list, null, null, NOT_SPECIFIED, false,
    ///    true)` (0x5f12d0, [`Self::make_triangle_constraint`]), and the result becomes `true`. The walk continues
    ///    with the next bond.
    pub(super) fn midpoints_imply_parallel_case_4_from_vertex(
        &mut self,
        v: Id<GNode>,
        w: Id<GNode>,
        i: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let mut made = false;
        for h in self.active_stack(v, SYMMETRY_STAR_D) {
            let partner = self.star_partner(h);
            if self.late_class_in(partner, &[w]) {
                continue;
            }
            let star = self
                .symmetry_star_of_d(self.bonds[h].d_node)
                .expect("a SYMMETRY bond is a bond of a star d node of a symmetry star (slot 288)");
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            if self.late_class_in(gact, &[goth]) {
                continue;
            }
            let Some(l) = self.line_through_points(gact, goth) else {
                continue;
            };
            let Some((j, _, _)) = self.intersection_point(l, self.star_third_node(star)) else {
                continue;
            };
            if self.late_class_in(j, &[i]) {
                continue;
            }
            let (Some(n), Some(k)) = (self.line_through_points(i, j), self.line_through_points(w, partner)) else {
                continue;
            };
            let not_fixed = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 != 0;
            if self.g_parallel(n, k) || self.perpendicular(n, k) || !(not_fixed(self, k) || not_fixed(self, n)) {
                continue;
            }
            if self.fixed_set_along(k, 3).is_some() && self.fixed_set_along(n, 3).is_some() {
                continue;
            }
            if self.allowed_implication(k, n) {
                self.make_triangle_constraint(k, n, ConstraintKind::PARALLEL, list);
                made = true;
            }
        }
        made
    }

    /// The guard of `midpoint_occ_misc(unknown_list, system, global data)` (0xa53860). O(n·b³).
    ///
    /// For each node of `unknown_list` with no flag (the identicals get the flag):
    ///
    /// 1. A point with an active star bond and more than one active COINCIDENT: two of these bonds to circles that are
    ///    not concentric go to `DCM2_g_node::equal_radius` (decompiled line 238).
    /// 2. A line with a fixed set (`DCM2_g_node::fixed_set`, line 420): the guard does not read this part, because
    ///    the port has no fixed set of a g node. The make of this part (a SYMMETRIC, line 552) also needs three fixed
    ///    sets and `DCM2_geometries_symmetric`.
    /// 3. A circle C with more than two active COINCIDENT bonds: each point S of these bonds goes to
    ///    [`Self::guard_midpoint_occ_misc_vertex`].
    ///
    /// # Panics
    ///
    /// For the parts 1 and 3 where they read the tests that the port does not have: task B.4.
    pub(super) fn guard_midpoint_occ_misc(&self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let kind = self.geometry(g).kind;
            if kind == GeometryKind::POINT && !self.active_stack(g, SYMMETRY_STAR_D).is_empty() {
                let circles: Vec<_> = self
                    .late_partners(g, ConstraintKind::COINCIDENT)
                    .into_iter()
                    .filter(|&c| is_circle(self.geometry(c).kind))
                    .collect();
                let pair = circles
                    .iter()
                    .enumerate()
                    .any(|(i, &c)| circles[i + 1..].iter().any(|&e| !self.concentric(c, e)));
                assert!(
                    !pair,
                    "DCM2_g_node::equal_radius in midpoint_occ_misc (0xa53860) comes with task B.4"
                );
            }
            if !is_circle(kind) {
                continue;
            }
            let stack = self.active_stack(g, ConstraintKind::COINCIDENT);
            if stack.len() <= 2 {
                continue;
            }
            for &hs in &stack {
                let s = self.other_node(hs);
                if self.geometry(s).kind == GeometryKind::POINT {
                    self.guard_midpoint_occ_misc_vertex(g, s, &stack);
                }
            }
        }
    }

    /// The part 3 of [`Self::guard_midpoint_occ_misc`] (decompiled lines 471 thru 573) for the circle C and its point S,
    /// with the active COINCIDENT bonds of C (`stack`, from the top). O(b²).
    ///
    /// Each active SYMMETRY bond of S with the partner S' and the axis Y, from the top: S' is coincident to C (a bond
    /// of `stack` to its identity class, `coincident_to(C, S', stack)`), S and S' are not coincident to Y, and S' has
    /// more than one active SYMMETRY bond. Each of these bonds with the partner S'' (not in the class of S) that is
    /// coincident to C, and the axis Y2 (not in the class of Y, not parallel to Y, and with S' and S'' not coincident
    /// to it): the intersection point X of Y and Y2 that is not concentric to C and not coincident to C.
    ///
    /// # Panics
    ///
    /// At such a point X: the angle test of the directions of Y and Y2 (slot 416 of the geometry), the two
    /// `points_same_side_of_line` tests, and the CONCENTRIC of C and X come with task B.4.
    fn guard_midpoint_occ_misc_vertex(&self, c: Id<GNode>, s: Id<GNode>, stack: &[Id<Bond>]) {
        for h in self.active_stack(s, SYMMETRY_STAR_D) {
            let partner = self.star_partner(h);
            if self.coincident_bond_in(stack, partner).is_none() {
                continue;
            }
            let y = self.star_axis(self.bonds[h].d_node);
            if self.coincident_to(s, y) || self.coincident_to(partner, y) {
                continue;
            }
            let others = self.active_stack(partner, SYMMETRY_STAR_D);
            if others.len() <= 1 {
                continue;
            }
            for k in others {
                let third = self.star_partner(k);
                if self.late_class_in(third, &[s]) || self.coincident_bond_in(stack, third).is_none() {
                    continue;
                }
                let y2 = self.star_axis(self.bonds[k].d_node);
                if self.late_class_in(y2, &[y])
                    || self.g_parallel(y2, y)
                    || self.coincident_to(partner, y2)
                    || self.coincident_to(third, y2)
                {
                    continue;
                }
                let Some((x, _, _)) = self.intersection_point(y, y2) else {
                    continue;
                };
                let acts = !self.concentric(x, c) && self.coincident_bond_in(stack, x).is_none();
                assert!(
                    !acts,
                    "the angle test, points_same_side_of_line, and the CONCENTRIC of the circles of midpoint_occ_misc \
                     (0xa53860) come with task B.4"
                );
            }
        }
    }

    /// `midpoint_occs(unknown_list, list, system)` (0xa6f8c0) for one list, with the system dimension list `system`.
    /// The result is `true` if the case 3 or the case 4 makes a PARALLEL or the case 2 makes a PERPENDICULAR. O(d·b⁶).
    ///
    /// For each d node with an active first bond, at the time of the walk: a type 41 d node that is not ignored goes
    /// to [`Self::midpoints_imply_parallel_case_3`] and [`Self::midpoints_imply_parallel_case_4`] with `system`. A COINCIDENT d
    /// node of a point and a line with no bit 0 of +296 goes to [`Self::guard_midpoints_imply_parallel`] and
    /// [`Self::midpoints_imply_parallel_case_2`] with `system`. A new d node goes to the head of `system`, thus the walk
    /// does not get to it.
    ///
    /// `prune_multiple_midpoint_bowties(unknown_list, list)` (0xa6f6f0) at the end has no guard: its first tests (a
    /// point on two lines, with its image about an axis on the second line) are true in each symmetric rectangle, and
    /// the guard needs the port of `prune_midpoint_bowtie_recursive` (0xa4b1b0).
    ///
    /// # Panics
    ///
    /// As the guards and the case 4.
    pub(super) fn midpoint_occs(&mut self, list: Id<NodeList<DNode>>, system: Id<NodeList<DNode>>) -> bool {
        let mut made = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let kind = self.d_nodes[d].kind;
            if kind == ConstraintKind::AXIS_SYMMETRY && !self.d_ignore(d) {
                made |= self.midpoints_imply_parallel_case_3(d, system);
                made |= self.midpoints_imply_parallel_case_4(d, system);
            }
            if kind != ConstraintKind::COINCIDENT || self.d_nodes[d].flags & D_FLAG_1 != 0 {
                continue;
            }
            self.guard_midpoints_imply_parallel(d);
            let [h1, h2] = self.d_nodes[d].bonds;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            made |= match (self.geometry(g1).kind, self.geometry(g2).kind) {
                (GeometryKind::POINT, GeometryKind::LINE) => self.midpoints_imply_parallel_case_2(g1, g2, system),
                (GeometryKind::LINE, GeometryKind::POINT) => self.midpoints_imply_parallel_case_2(g2, g1, system),
                _ => false,
            };
        }
        made
    }
}
