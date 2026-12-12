//! `DCM2_symmetry_implies_identical(unknown_list, system_dimension_list, global)` (0xa6bbd0, decompiled line 858 of
//! `prune_overconstrained`).
//!
//! The rule returns `false` at once if the SYMMETRIC count (global data +52) is 0. Else it has two parts:
//!
//! 1. The walk of `unknown_list` from the head with a new flag (decompiled lines 290 to 836): a node with a type bit in
//!    0xA703800 or with the flag is skipped. Else the node G and its identicals get the flag
//!    (`set_flag_on_identicals`). A spline or a conic (the types 5 and 6) gets no rule. Else the rules of
//!    [`System::symmetry_implies_identical_of`] follow.
//! 2. `imply_identical_axes` (decompiled lines 838 to 1586): the lines with an active bond of the type 41 (the axis of
//!    a symmetry star) and no fixed set, and the stars of these lines whose two ends have a fixed set. The part
//!    computes the axis of each such star from the fixed sets, and makes a PARALLEL or a PERPENDICULAR of an axis
//!    and a fixed line, or an IDENTICAL of two axes. The port has the PARALLEL, and guards of the other acts
//!    ([`System::imply_identical_axes`]).
//!
//! The result is `true` if a rule acts, and then the caller starts the rules again. The new d nodes go to the head of
//! `system_dimension_list`.
//!
//! Measured with `gdb` (the effect files of task C.1gk, and a breakpoint on each make and prune of the rule, task
//! C.1gs): the rule acts in 22 CAD models (size 30). In 21 models the act is the case 1 (the make at 0xa6e364 and the
//! prune at 0xa6e387), for example 3, 23, and 36 times in the seeds 18314, 3747, and 27579. In the seed 36905 the act
//! is the PARALLEL of an axis and a fixed line in `imply_identical_axes` (0xa6dfc1, after two `DCM2_t_make_identical`
//! at 0xa6dc79 and 0xa6dcad), 9 times. The same PARALLEL occurs 2 times in the `wide` seed 10243, which agrees on
//! main. The circle part and the point part do not act in the measure.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::construct::geometry::BondGeometry;
use crate::construct::three_ended::{t_l_ll_symmetry, t_l_pp_symmetry};
use crate::model::arena::Id;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::model::transform::Transform2d;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The type bits of the nodes that the walk skips (`*(geometry + 28) & 0xA703800`).
const SKIPPED_TYPE_BITS: u32 = 0xA70_3800;
/// The internal type 41: the star d node of the axis of a symmetry star.
const AXIS_SYMMETRY: ConstraintKind = ConstraintKind(41);

impl<F: Application> System<F> {
    /// `DCM2_symmetry_implies_identical` (0xa6bbd0) of the partition `p`: refer to the module doc. O(n·b²) for n
    /// nodes with b star bonds each, plus the makes.
    ///
    /// # Panics
    ///
    /// As [`Self::symmetry_implies_identical_of`] and [`Self::imply_identical_axes`].
    pub(crate) fn symmetry_implies_identical(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.symmetric == 0 {
            return false;
        }
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let mut flag = HashSet::new();
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.geometry(g).kind.type_bit() & SKIPPED_TYPE_BITS != 0 || flag.contains(&g) {
                continue;
            }
            self.ctf_set_flag_on_identicals(g, None, false, &mut flag);
            if matches!(self.geometry(g).kind.0, 5 | 6) {
                continue;
            }
            result |= self.symmetry_implies_identical_of(p, g, system);
        }
        self.imply_identical_axes(p, unknown, system);
        result
    }

    /// The rules of the first part for the node `g` (decompiled lines 302 to 832). The result is `true` if a rule
    /// acts. O(b²) in the star bonds of `g`, plus the rules.
    ///
    /// 1. The case 1: [`Self::symmetry_implies_identical_case_1`].
    /// 2. A circle (the types 2 and 12): the guard of `process_symmetric_circles_case_1`
    ///    ([`Self::guard_process_symmetric_circles`]), then [`Self::tangent_lines_through_symmetric_points`].
    /// 3. A point (the type 0): [`Self::symmetric_points_on_parallel_line`].
    ///
    /// # Panics
    ///
    /// As the rules.
    fn symmetry_implies_identical_of(&mut self, p: Id<Partition>, g: Id<GNode>, system: Id<NodeList<DNode>>) -> bool {
        let mut result = self.symmetry_implies_identical_case_1(p, g, system);
        match self.geometry(g).kind.0 {
            2 | 12 => {
                self.guard_process_symmetric_circles(g);
                result |= self.tangent_lines_through_symmetric_points(p, g, system);
            }
            0 => result |= self.symmetric_points_on_parallel_line(p, g, system),
            _ => {}
        }
        result
    }

    /// The case 1 of the rule (decompiled lines 302 to 419) for the node `g`. The result is `true` if it makes an
    /// IDENTICAL. O(b²) in the star bonds of `g`.
    ///
    /// The stack is `store_all_active(40)` of `g` (the bonds of the symmetry stars), read from the top, and it must
    /// have more than 1 bond. For each active bond i (+52 is not 1) with the partner Pi (`star_partner`) and the axis
    /// Ai (slot 287 of its d node), and each active bond j after i with the partner Pj and an axis in the identity
    /// class of Ai (+144, more than 0): if Pi and Pj do not have one identity class, `allowed_implication(Pi, Pj)` is
    /// `true`, and `DCM2_g_node_util::non_coi_fixed_points(Pi, Pj)` (0x60a7f0) is `false`, then:
    ///
    /// 1. With `collect_constraint_loops(0)`: the loop "symmetry_implies_identical_case_1" with the stars of j and i
    ///    and the path from the node of i to the node of j with the component of the node of i (`g_comp`).
    /// 2. The IDENTICAL of Pi and Pj (`make_constraint`, 0x5f12d0) into `system`.
    /// 3. Slot 58 of the d node of j with the status 15: the prune of the whole star of j.
    ///
    /// A pruned star makes its bonds passive, thus the walk skips them. `non_coi_fixed_points` is `true` only for two
    /// fixed points, and `allowed_implication` is `false` for two fixed nodes. Thus the port does not do that test.
    fn symmetry_implies_identical_case_1(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let stack = self.active_stack(g, ConstraintKind::SYMMETRY);
        if stack.len() <= 1 {
            return false;
        }
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let mut result = false;
        for (i, &hi) in stack.iter().enumerate() {
            if self.bonds[hi].passive {
                continue;
            }
            let partner_i = self.star_partner(hi);
            let axis_i = self.star_bond_axis(hi);
            for &hj in &stack[i + 1..] {
                if self.bonds[hj].passive {
                    continue;
                }
                let c = class(self, self.star_bond_axis(hj));
                if c <= 0 || c != class(self, axis_i) {
                    continue;
                }
                let partner_j = self.star_partner(hj);
                let cj = class(self, partner_j);
                if (cj > 0 && cj == class(self, partner_i)) || !self.allowed_implication(partner_i, partner_j) {
                    continue;
                }
                let (dj, di) = (self.bonds[hj].d_node, self.bonds[hi].d_node);
                let loop_path = self.collect_constraint_loops(p, 0).then(|| {
                    let (gi, gj) = (self.bonds[hi].g_node, self.bonds[hj].g_node);
                    self.equivalence_path(gi, gj, GComp::of_kind(self.geometry(gi).kind))
                });
                let new = self.make_identical(p, partner_i, partner_j, system);
                self.prune_symmetry_star_d(dj);
                if let Some(path) = loop_path {
                    let mut members = vec![dj, di];
                    members.extend(path);
                    members.push(new);
                    self.partitions[p].plan.symmetry_identical_loops.push(members);
                }
                result = true;
            }
        }
        result
    }

    /// The axis of the star of the bond `h`: slot 287 of its d node. O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node.
    fn star_bond_axis(&self, h: Id<Bond>) -> Id<GNode> {
        self.symmetry_axis(self.bonds[h].d_node)
            .expect("a star d node of a symmetry star has an axis (slot 287)")
    }

    /// The guard of `process_symmetric_circles_case_1(C, P, A, list)` (0xa469d0, decompiled line 471) for each active
    /// star bond of the circle C (`store_all_active(40)`, from the top), with the partner P and the axis A (slot 287).
    /// O(b²) in the TANGENT bonds of C and P.
    ///
    /// The function reads the TANGENT bonds of C (`store_all_active(7)`, from the top). With no bond to a node in the
    /// identity class of P (+144, more than 0), or with a TANGENT of C or of P to a node in the class of A, the result
    /// is 0 with no change. Else the list is not null, thus the function makes the IDENTICAL of C and P if
    /// `DCM2_sym_top_tangent_circles` (0xaea4d0) is `true`, or else the TANGENT of C and A, and the result is 1.
    ///
    /// # Panics
    ///
    /// Where the result is 1: `DCM2_sym_top_tangent_circles` and the make come with task B.4.
    fn guard_process_symmetric_circles(&self, c: Id<GNode>) {
        let in_class = |s: &Self, g: Id<GNode>, x: Id<GNode>| {
            let class = s.g_nodes[x].identity_class;
            class > 0
                && s.active_stack(g, ConstraintKind::TANGENT)
                    .iter()
                    .any(|&h| s.g_nodes[s.other_node(h)].identity_class == class)
        };
        for h in self.active_stack(c, ConstraintKind::SYMMETRY) {
            let partner = self.star_partner(h);
            let axis = self.star_bond_axis(h);
            let acts = in_class(self, c, partner) && !in_class(self, c, axis) && !in_class(self, partner, axis);
            assert!(
                !acts,
                "process_symmetric_circles_case_1 (0xa469d0) of two tangent symmetric circles in \
                 DCM2_symmetry_implies_identical (0xa6bbd0) comes with task B.4"
            );
        }
    }

    /// `DCM2_prune_symmetric_circles(unknown_list, global)` (0xa6e820, decompiled line 1656 of
    /// `prune_overconstrained`). O(n·b⁴) for n circles with b star bonds each.
    ///
    /// The rule needs a SYMMETRIC (global data +52) and a circle (+12). It walks `unknown_list` from the head with a
    /// new flag. A circle C (the types 2 and 12) with no flag gives the flag to itself and its identicals
    /// (`set_flag_on_identicals`). Then, for each active star bond of C (`store_all_active(40)`, from the top) with
    /// the partner P (`star_partner`) and the axis A (slot 287): the prune form of
    /// `process_symmetric_circles_case_1(C, P, A, null)` (0xa469d0, [`Self::prune_symmetric_circles_case_1`]). With
    /// more than one star bond and more than 3 circles, the second part follows
    /// ([`Self::guard_symmetric_circle_centres`]).
    ///
    /// Measured with `gdb` in the `matrix` session of the seed 2865: the case 1 prunes a TANGENT of the dimension list
    /// (a breakpoint on `DCM2_h_node::passify` with a backtrace through `process_symmetric_circles_case_1`). Thus
    /// `count_constraints` (0x64ce10) of the main partition counts 39 constraints and 36 rows.
    ///
    /// # Panics
    ///
    /// As [`Self::guard_symmetric_circle_centres`] and the prune of slot 58.
    pub(crate) fn prune_symmetric_circles(&mut self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.symmetric == 0 || data.circles == 0 {
            return;
        }
        let unknown = self.partitions[p].unknown;
        let mut flag = HashSet::new();
        for c in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !matches!(self.geometry(c).kind.0, 2 | 12) || flag.contains(&c) {
                continue;
            }
            self.ctf_set_flag_on_identicals(c, None, false, &mut flag);
            let stack = self.active_stack(c, ConstraintKind::SYMMETRY);
            for &h in &stack {
                let partner = self.star_partner(h);
                let axis = self.star_bond_axis(h);
                self.prune_symmetric_circles_case_1(c, partner, axis);
            }
            if stack.len() > 1 && self.partitions[p].global_data.circles > 3 {
                self.guard_symmetric_circle_centres(c, &stack);
            }
        }
    }

    /// The prune form of `process_symmetric_circles_case_1(C, P, A, null)` (0xa469d0): the circle C, its symmetric
    /// partner P, and the axis A. O(b) in the TANGENT bonds of C and P.
    ///
    /// The first active TANGENT bond of C (`store_all_active(7)`, from the top) to a node in the identity class of P
    /// (+144, more than 0) gives the d node T. With no such bond, nothing changes. If C or P has an active TANGENT to a
    /// node in the class of A, T gets slot 58 (`prune`) with the status 14 (`PRUNED`). The make form of the same
    /// function (a list that is not null) is in [`Self::guard_process_symmetric_circles`].
    fn prune_symmetric_circles_case_1(&mut self, c: Id<GNode>, partner: Id<GNode>, axis: Id<GNode>) {
        let in_class = |s: &Self, h: Id<Bond>, x: Id<GNode>| {
            let class = s.g_nodes[s.other_node(h)].identity_class;
            class > 0 && class == s.g_nodes[x].identity_class
        };
        let Some(first) = self
            .active_stack(c, ConstraintKind::TANGENT)
            .into_iter()
            .find(|&h| in_class(self, h, partner))
        else {
            return;
        };
        let to_axis = |s: &Self, g: Id<GNode>| {
            s.active_stack(g, ConstraintKind::TANGENT)
                .into_iter()
                .any(|h| in_class(s, h, axis))
        };
        if to_axis(self, c) || to_axis(self, partner) {
            let d = self.bonds[first].d_node;
            let _ = self.prune_d_node(d, NodeStatus::Pruned);
        }
    }

    /// The guard of the second part of `DCM2_prune_symmetric_circles` (0xa6e820, decompiled lines 67 thru 150) for
    /// the circle C with the star bonds `stack` (from the top). O(b⁴) in the star bonds.
    ///
    /// For each bond i with the partner Pi whose concentric point Ki (`concentric_point(Pi, false)`) exists, and
    /// each bond j with the partner Pj not in the identity class of Pi: the active star bonds of Pj
    /// (`store_all_active(40)`) must be more than 1. For each such bond k with the partner Q that is not in the class
    /// of C or of Pi: the concentric point Kq of Q, not in the class of Ki, and the line M through Ki and Kq
    /// (`line_through_points(Ki, Kq, &h1, &h2, true)`) in the class of the axis of j. Then the first active axis bond
    /// of M (`store_all_active(41)`) whose star has two perpendicular ends A and B (slots 282 and 283), with A
    /// parallel or perpendicular to the axis of i, gives the act: slot 58 of the COINCIDENT of h1 with the status 14,
    /// and `DCM2_prune_repeated_constraint` of the COINCIDENTs of h1 and h2.
    ///
    /// # Panics
    ///
    /// Where the part acts: the prune of the two COINCIDENTs of `line_through_points` comes with task B.4.
    fn guard_symmetric_circle_centres(&self, c: Id<GNode>, stack: &[Id<Bond>]) {
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let same = |a: i32, b: i32| a > 0 && a == b;
        for &hi in stack {
            let pi = self.star_partner(hi);
            let Some(ki) = self.concentric_point(pi, false) else {
                continue;
            };
            for &hj in stack {
                let pj = self.star_partner(hj);
                if same(class(self, pj), class(self, pi)) {
                    continue;
                }
                let others = self.active_stack(pj, ConstraintKind::SYMMETRY);
                if others.len() <= 1 {
                    continue;
                }
                for hk in others {
                    let q = self.star_partner(hk);
                    let cq = class(self, q);
                    if same(cq, class(self, c)) || same(cq, class(self, pi)) {
                        continue;
                    }
                    let Some(kq) = self.concentric_point(q, false) else {
                        continue;
                    };
                    if same(class(self, kq), class(self, ki)) {
                        continue;
                    }
                    let Some(m) = self.line_through_points(ki, kq) else {
                        continue;
                    };
                    if !same(class(self, self.star_bond_axis(hj)), class(self, m)) {
                        continue;
                    }
                    let axis_i = self.star_bond_axis(hi);
                    let acts = self.active_stack(m, AXIS_SYMMETRY).into_iter().any(|h| {
                        let star = self
                            .symmetry_star_of_d(self.bonds[h].d_node)
                            .expect("a d node of the type 41 is a star d node of a symmetry star");
                        let (a, b) = (self.gact_node(star), self.goth_node(star));
                        self.perpendicular(a, b) && (self.g_parallel(a, axis_i) || self.perpendicular(a, axis_i))
                    });
                    assert!(
                        !acts,
                        "the prune of the centre COINCIDENTs in DCM2_prune_symmetric_circles (0xa6e820) comes with task \
                         B.4"
                    );
                }
            }
        }
    }

    /// The rule of a circle C in the decompiled lines 480 to 646: a TANGENT line L of C that is perpendicular to the
    /// axis, and the line through two symmetric points. The result is `true` if it makes an IDENTICAL. O(b⁴) in the
    /// bonds of the walk.
    ///
    /// C must have an active TANGENT (`store_all_active(7)`). For each star bond of C (`store_all_active(40)`) with
    /// the axis A (slot 287), and each TANGENT of C to a line L perpendicular to A (`DCM2_g_node::perpendicular`):
    /// with the intersection point I of L and A (`intersection_point`, 0x5f3020), each COINCIDENT of L (from the
    /// top) to a point Q that is not coincident to A (`coincident_to`), and each star bond of Q whose axis is in the
    /// identity class of A (more than 0): if the partner R of that bond is not in the class of I and is not coincident
    /// to A, and the line M through I and R (`line_through_points(R, null, null, true)`) exists and is not in the
    /// class of L, the IDENTICAL of L and M (`make_constraint`, 0x5f12d0) goes into `system`. Each stack is read from
    /// its top.
    fn tangent_lines_through_symmetric_points(
        &mut self,
        p: Id<Partition>,
        c: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let tangents = self.active_stack(c, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            return false;
        }
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let mut result = false;
        for h in self.active_stack(c, ConstraintKind::SYMMETRY) {
            let axis = self.star_bond_axis(h);
            for &t in &tangents {
                let line = self.other_node(t);
                if self.geometry(line).kind != GeometryKind::LINE || !self.perpendicular(line, axis) {
                    continue;
                }
                let Some((cross, _, _)) = self.intersection_point(line, axis) else {
                    continue;
                };
                for k in self.active_stack(line, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(k);
                    if self.geometry(q).kind != GeometryKind::POINT || self.coincident_to(q, axis) {
                        continue;
                    }
                    for s in self.active_stack(q, ConstraintKind::SYMMETRY) {
                        let ca = class(self, self.star_bond_axis(s));
                        if ca <= 0 || ca != class(self, axis) {
                            continue;
                        }
                        let r = self.star_partner(s);
                        let cr = class(self, r);
                        if (cr > 0 && cr == class(self, cross)) || self.coincident_to(r, axis) {
                            continue;
                        }
                        let Some(m) = self.line_through_points(cross, r) else {
                            continue;
                        };
                        let cm = class(self, m);
                        if cm <= 0 || cm != class(self, line) {
                            let _ = self.make_identical(p, line, m, system);
                            result = true;
                        }
                    }
                }
            }
        }
        result
    }

    /// The rule of a point G in the decompiled lines 648 to 818: a line L through G parallel to the axis, and the
    /// symmetric partners of two points of L. The result is `true` if it makes an IDENTICAL. O(b⁴) in the bonds of
    /// the walk.
    ///
    /// G must have an active COINCIDENT (`store_all_active(6)`). For each star bond of G (`store_all_active(40)`)
    /// with the partner P and the axis A (slot 287), and each COINCIDENT of G to a line L parallel to A: L must have an
    /// active ANGLE (`store_all_active(1)`) and more than one active COINCIDENT. For each COINCIDENT of L to a point Q
    /// that is not in the identity class of G or of P: S is the node symmetric to Q about A (`symmetric_to(A, false,
    /// null, false, false)`, 0xae0730). If S exists, P and S do not have one identity class,
    /// `allowed_implication(P, S)` is `true`, and the line M through P and S (`line_through_points(S, null, null,
    /// true)`) exists, then the first ANGLE of L (from the top) to a node in the identity class of M (more than 0)
    /// whose d node is not a system d node (slot 129 is `false` for each d node of the port), has no variable (+128),
    /// and is not rigid (+232 bit 0) or has |value| (slot 95) not less than the angular resolution (manager globals
    /// +96), gives the IDENTICAL of P and S (`make_constraint`, 0x5f12d0) into `system`. Each stack is read from its
    /// top.
    fn symmetric_points_on_parallel_line(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let coincidents = self.active_stack(g, ConstraintKind::COINCIDENT);
        if coincidents.is_empty() {
            return false;
        }
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let angular = self.globals.resolutions.angular;
        let mut result = false;
        for h in self.active_stack(g, ConstraintKind::SYMMETRY) {
            let partner = self.star_partner(h);
            let axis = self.star_bond_axis(h);
            for &k in &coincidents {
                let line = self.other_node(k);
                if self.geometry(line).kind != GeometryKind::LINE || !self.g_parallel(line, axis) {
                    continue;
                }
                let angles = self.active_stack(line, ConstraintKind::ANGLE);
                let points = self.active_stack(line, ConstraintKind::COINCIDENT);
                if angles.is_empty() || points.len() <= 1 {
                    continue;
                }
                for t in points {
                    let q = self.other_node(t);
                    let cq = class(self, q);
                    if self.geometry(q).kind != GeometryKind::POINT
                        || (cq > 0 && (cq == class(self, g) || cq == class(self, partner)))
                    {
                        continue;
                    }
                    let Some((mirror, _)) = self.symmetric_to(q, axis) else {
                        continue;
                    };
                    let cs = class(self, mirror);
                    if (cs > 0 && cs == class(self, partner)) || !self.allowed_implication(partner, mirror) {
                        continue;
                    }
                    let Some(m) = self.line_through_points(partner, mirror) else {
                        continue;
                    };
                    let found = angles.iter().any(|&a| {
                        let d = self.bonds[a].d_node;
                        let cm = class(self, m);
                        cm > 0
                            && class(self, self.other_node(a)) == cm
                            && !self.dimension_has_variable(d)
                            && (!self.d_nodes[d].rigid || angular <= self.solved_value(d).abs())
                    });
                    if found {
                        let _ = self.make_identical(p, partner, mirror, system);
                        result = true;
                    }
                }
            }
        }
        result
    }

    /// `imply_identical_axes` (decompiled lines 838 to 1586) on `unknown`: the PARALLEL of an axis line and a fixed
    /// line, with guards of its other acts. O(n·(b + m)) for n nodes with b star bonds, and m fixed nodes.
    ///
    /// 1. The part collects each line of `unknown` (from the head, with a new flag on the identicals) that has an
    ///    active bond of the type 41 (`store_all_active(41)`) and no fixed set (`DCM2_g_node::fixed_set`).
    /// 2. For each collected line X, it reads the position and the direction of X (slots 51 and 52), and then the
    ///    stars of its type 41 bonds. A star whose two ends (slots 282 and 283) have a fixed set gives an axis line
    ///    ([`Self::fixed_axis_line`]). If the axes of all such stars of X are one line (`DCM2_geometry::identical`),
    ///    X gets that axis, the star of the first such bond, and the two fixed sets.
    /// 3. For each line X with an axis, from the first: N is the third node of the star (slot 544, the axis node).
    ///    The walk of the fixed nodes ([`Self::fixed_line_of_axis`]) gives a node G parallel to the axis. If
    ///    `alignment_unaffected_by_move(F1, F2, G, false)` (0x608aa0) is `true`, `make_constraint(PARALLEL, G,
    ///    system_dimension_list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on N. Else, with a node G
    ///    perpendicular to the axis and `alignment_unaffected_by_move(F1, F2, G, true)`, the same make of a
    ///    PERPENDICULAR ([`Self::make_axis_angle`]). The make does not change the result of the rule.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 10243 (size 30): two calls of the rule each make the
    /// PARALLEL (0xa6dfc1), after `DCM2_t_make_identical` at 0xa6dc79 and 0xa6dcad.
    ///
    /// # Panics
    ///
    /// For a SYMMETRIC with a specified alignment, for a test of
    /// `alignment_unaffected_by_move` with a moved node, for the IDENTICAL of two axes (the second loop, decompiled
    /// lines 1390 to 1572), and for a constraint loop of the kind 2: task B.4.
    fn imply_identical_axes(&mut self, p: Id<Partition>, unknown: Id<NodeList<GNode>>, system: Id<NodeList<DNode>>) {
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let mut flag = HashSet::new();
        let mut axes = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if flag.contains(&g) || self.geometry(g).kind != GeometryKind::LINE {
                continue;
            }
            let stars = self.active_stack(g, AXIS_SYMMETRY);
            if stars.is_empty() || self.fixed_set_node(g, None).is_some() {
                continue;
            }
            self.ctf_set_flag_on_identicals(g, None, false, &mut flag);
            // The original reads the position and the direction of X here (a read of a geometry with no cache sends
            // its callbacks). The axis of each star starts from a new line with these two values.
            let line = self.bond_geometry(g);
            let position = line.value(&view);
            let current = line.line_direction(&view, true, true);
            let mut found: Option<AxisEntry> = None;
            let mut one_line = true;
            for &h in &stars {
                let Some((axis, star, f1, f2)) = self.fixed_axis_line(h, position, current) else {
                    continue;
                };
                match found {
                    None => found = Some((axis, star, f1, f2)),
                    Some((first, ..)) if !first.identical(axis, linear, angular) => {
                        one_line = false;
                        break;
                    }
                    Some(_) => {}
                }
            }
            if let Some(entry) = found.filter(|_| one_line) {
                axes.push(entry);
            }
        }
        assert!(
            axes.len() <= 1,
            "the IDENTICAL of two axes of imply_identical_axes in DCM2_symmetry_implies_identical (0xa6bbd0) comes with \
             task B.4"
        );
        for (axis, star, f1, f2) in axes {
            let n = self.star_third_node(star);
            let Some((parallel, perpendicular)) = self.fixed_line_of_axis(p, n, axis.direction, angular) else {
                continue;
            };
            if let Some(g) = parallel.filter(|&g| self.alignment_unaffected_by_move(f1, f2, g, false)) {
                self.make_axis_angle(p, [n, g], ConstraintKind::PARALLEL, system);
            } else if let Some(g) = perpendicular.filter(|&g| self.alignment_unaffected_by_move(f1, f2, g, true)) {
                self.make_axis_angle(p, [n, g], ConstraintKind::PERPENDICULAR, system);
            }
        }
    }

    /// The axis line of the star of the type 41 bond `h` if the two ends A and B of the star (slots 282 and 283)
    /// have the fixed sets F1 and F2, else `None`. The result also has the star and the fixed sets. `position` and
    /// `direction` are the values of the collected line X (slots 51 and 52). O(n + b) in the identicals of the ends.
    ///
    /// The decompiled lines 1076 thru 1216 (the SYMMETRIC with no specified alignment):
    ///
    /// 1. L is a new line with the position and the direction of X.
    /// 2. T1 = `DCM2_t_make_identical(A, F1, false)` and T2 = `DCM2_t_make_identical(B, F2, false)` from the identity.
    ///    Then A moves by T1 and B by T2 (`DCM2_gm_transform`).
    /// 3. The bond data of the star d node of the axis (slot 326 of the d node of `h`, with the first bond of the
    ///    star +544 and no value) gets L as the geometry that moves (`load_geom(L, false)`). With F1 a line,
    ///    `DCM2_t_l_ll_symmetry` gives T3, and with F1 of the types 0, 2, and 3, `DCM2_t_l_pp_symmetry`. T3 starts
    ///    from the identity.
    /// 4. A moves by the inverse of T1 and B by the inverse of T2 (`set_inverse` with E of the manager globals). Then
    ///    L moves by T3, and L is the axis.
    ///
    /// Measured with `gdb` in the CAD seed 36905 (size 30), at the `DCM_re_evaluate` after the COINCIDENT of the
    /// points 1 and 27: the two ends of the star are the same horizontal line, thus each line that is perpendicular to
    /// them is an axis. The original makes the PARALLEL of the vertical axis and the fixed vertical line (the creation
    /// numbers 19 and 3). A middle line of the two ends gives a horizontal axis and a PARALLEL to the fixed horizontal
    /// line, and then the solve finds a different solution.
    ///
    /// # Panics
    ///
    /// For a SYMMETRIC of the star with a specified alignment (the dimension flag 0x40, the path of slot 184): task
    /// B.4. Also as [`super::super::System::gm_transform`].
    fn fixed_axis_line(&mut self, h: Id<Bond>, position: Vec2, direction: Vec2) -> Option<AxisEntry> {
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a d node of the type 41 is a star d node of a symmetry star");
        let f1 = self.fixed_set_node(self.gact_node(star), None)?;
        let f2 = self.fixed_set_node(self.goth_node(star), None)?;
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        assert!(
            self.d_nodes[origin].data.flags & ALIGNMENT_SPECIFIED == 0,
            "imply_identical_axes of DCM2_symmetry_implies_identical (0xa6bbd0) for a SYMMETRIC with a specified \
             alignment comes with task B.4"
        );
        let globals = self.bond_globals();
        let view = globals.view;
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        let t1 = self.t_make_identical_to(a, &self.bond_geometry(f1));
        let t2 = self.t_make_identical_to(b, &self.bond_geometry(f2));
        self.gm_transform(a, &t1);
        self.gm_transform(b, &t2);
        let mut line = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: position,
                direction,
            },
        );
        let mut t3 = Transform2d::IDENTITY;
        {
            let axis_bond = self.d_nodes[self.bonds[h].d_node].bonds[0];
            debug_assert_eq!(self.bonds[axis_bond].g_node, self.star_third_node(star));
            let (mut data, _) = self.load_into_bond(axis_bond, false);
            data.load_geom(line, false);
            match self.geometry(f1).kind.0 {
                1 => {
                    let _ = t_l_ll_symmetry(&data, &mut t3);
                }
                ..=0 | 2 | 3 => {
                    let _ = t_l_pp_symmetry(&data, &mut t3);
                }
                _ => {}
            }
        }
        let (mut i1, mut i2) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
        i1.set_inverse(&t1, globals.epsilon);
        i2.set_inverse(&t2, globals.epsilon);
        self.gm_transform(a, &i1);
        self.gm_transform(b, &i2);
        line.apply_transform(&t3, &view);
        let axis = AxisLine {
            base: line.value(&view),
            direction: line.line_direction(&view, true, true),
        };
        Some((axis, star, f1, f2))
    }

    /// The walk of the fixed nodes for the axis node `n` with the axis direction `axis` (decompiled lines 1263 to
    /// 1309). The result is the last node parallel to the axis and the last node perpendicular to it, or `None` if
    /// the walk stops. O(m) in the nodes of the partition.
    ///
    /// The original walks the g node list of the system (refer to [`Self::update_parallel_class`] for the lists of
    /// the port). A node with the fixed state 0 (+140) that is not dragged directly (`being_dragged_directly(false)`)
    /// and is angular (`an_angular_geometry(true)`) stops the walk if it is parallel or perpendicular to `n` (the
    /// class +148). Else, with d its direction (slot 172), |d × axis| less than the angular resolution gives the
    /// parallel node, and else |d · axis| less than the angular resolution gives the perpendicular node.
    fn fixed_line_of_axis(&self, p: Id<Partition>, n: Id<GNode>, axis: Vec2, angular: f64) -> Option<FixedLines> {
        let view = self.bond_globals().view;
        let q = &self.partitions[p];
        let nodes: Vec<Id<GNode>> = [q.unknown, q.resolved, q.unresolved]
            .into_iter()
            .flat_map(|list| nodes_of(&self.g_nodes, &self.g_lists, list))
            .collect();
        let (mut parallel, mut perpendicular) = (None, None);
        for g in nodes {
            if self.g_nodes[g].fixed.0 != 0
                || self.being_dragged_directly(g, false)
                || !self.an_angular_geometry_strict(g)
            {
                continue;
            }
            if self.g_parallel(g, n) || self.perpendicular(g, n) {
                return None;
            }
            let d = self.bond_geometry(g).direction(&view);
            if angular > d.cross(axis).abs() {
                parallel = Some(g);
            } else if angular > d.dot(axis).abs() {
                perpendicular = Some(g);
            }
        }
        Some((parallel, perpendicular))
    }

    /// The PARALLEL (0xa6dfc1) or the PERPENDICULAR (the type 5) of the axis node `n` and the fixed node `g`:
    /// `make_constraint(kind, g, system, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on `n`. The d node goes
    /// to the head of `system` with its alignment (slot 258) and its type classes (slot 210), then
    /// `update_parallel_class(g, c)` with the class c of `n` for a PARALLEL and −c for a PERPENDICULAR, as in the
    /// PARALLEL of `DCM2_imply_symmetry_identicals`. O(n) in the nodes of the class walk.
    ///
    /// # Panics
    ///
    /// For a new d node that counts as alignment specified, and for a constraint loop of the kind 2
    /// ("add_angle_constraint_to_fixed"): task B.4.
    fn make_axis_angle(
        &mut self,
        p: Id<Partition>,
        [n, g]: [Id<GNode>; 2],
        kind: ConstraintKind,
        system: Id<NodeList<DNode>>,
    ) {
        let new = self.make_unpruned_constraint(n, g, kind, system);
        self.set_alignment(new);
        assert!(
            !self.count_as_alignment_specified(new),
            "process_new_constraint (0x85d640) of the PARALLEL or PERPENDICULAR of imply_identical_axes comes with \
             task B.4"
        );
        self.update_type_classes_of_new_d(p, new);
        let class = self.g_nodes[n].classes[0];
        let class = if kind == ConstraintKind::PERPENDICULAR {
            class.wrapping_neg()
        } else {
            class
        };
        self.update_parallel_class(p, g, class);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the DCM2_constraint_loop of imply_identical_axes comes with task B.4"
        );
    }
}

/// The axis of a collected line of `imply_identical_axes`: the axis line, the star g node, and the fixed sets of the
/// two ends of the star.
type AxisEntry = (AxisLine, Id<GNode>, Id<GNode>, Id<GNode>);

/// The last fixed node parallel to an axis and the last fixed node perpendicular to it.
type FixedLines = (Option<Id<GNode>>, Option<Id<GNode>>);

/// An axis line of `imply_identical_axes`: a point on the line and its unit direction.
#[derive(Clone, Copy, Debug)]
struct AxisLine {
    /// A point on the line
    base: Vec2,
    /// The unit direction
    direction: Vec2,
}

impl AxisLine {
    /// `DCM2_geometry::identical(a, b, linear, angular, false)` (0x5c49f0) of two lines: the directions are parallel
    /// (|cross| less than the angular resolution) and the base of `other` is on `self` (distance less than the
    /// linear resolution). O(1).
    fn identical(self, other: Self, linear: f64, angular: f64) -> bool {
        angular > self.direction.cross(other.direction).abs()
            && linear > (other.base - self.base).cross(self.direction).abs()
    }
}

#[cfg(test)]
mod tests {
    use crate::system::System;
    use crate::system::test_app::TestApp;

    /// With no SYMMETRIC d node the count +52 is 0, and the rule gives `false`.
    #[test]
    fn no_symmetric_constraint_gives_false() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        assert!(!s.symmetry_implies_identical(main));
    }
}
