//! `DCM2_constraints_implied_by_symmetry(system, list, true)` (0xa7ca30, the decompiled line 1026 of
//! `prune_overconstrained`): the rules of the symmetry stars, in the sequence of the original.
//!
//! The function calls these rules (the decompiled lines of 0xa7ca30). A rule that gives `true` before the step 6 stops
//! the function with `true`. From the step 6, each rule runs, and the result is the OR of the results:
//!
//! 1. "circle_coincident_due_to_symmetry" (lines 291 to 605, inline): a port (task C.1iz).
//! 2. `impose_symmetry_zero_diamond` (0xa57cd0, lines 609 to 713): a guard.
//! 3. `self_symmetry_triangles(list, list, true)` (0xa7c860, line 718): a port (refer to `System::self_symmetry_triangles`
//!    in the module `prune`).
//! 4. For each type 41 d node: `imply_sym_from_self_sym` (0xa520d0) two times (a port), then
//!    `check_and_make_case_1` (0xa48ca0), `imply_symmetries_on_dependencies_from_splines` (0xa5aff0), and the conic
//!    rule (lines 879 to 993): guards.
//!    Then `DCM2_sym_sym_ladder` (0xa99c50, lines 738 to 1041): a port (the module `symmetry_sym_sym`).
//! 5. `imply_symmetric_splines_from_deps` (0xa5a100, line 1043): a guard.
//! 6. `imply_symmetries_from_self_syms` (0xa603b0, lines 1052 to 1101): a port.
//! 7. If the count of the SYMMETRIC constraints (global data +52) is 0, the function returns.
//! 8. `imply_concentric_symmetries` (0xa5e650, line 1119): a guard.
//! 9. `sym_lad_imply_simple_constraints` (0xa507a0, lines 1152 to 1165): a port (the module `symmetry_ladder`).
//! 10. `imply_extra_symmetries` (0xa79110) two times, `imply_equivalences` (0xa6ed80) two times,
//!     `DCM2_directions_across_axes` (0xa99d60), "imply_ellipse_self_symmetries" (lines 1229 to 1528, inline),
//!     `midpoint_occs` (0xa6f8c0) two times, `midpoint_circle_lines` (0xa6fbb0), the rectangles
//!     (`create_coi_to_side_midpoint`, 0xa4bdf0), `imply_equal_distance_symmetries` (0xa6b2d0),
//!     `imply_sym_equal_radii_case_1` (0xa5f110), `equal_distance_coincident_points_` (0xa59750) two times,
//!     `tan_due_to_sym` (0xa4cf10) two times, and `midpoint_occ_misc` (0xa53860). The case 1 of
//!     `imply_extra_symmetries`, the cases 2 and 4 of `midpoint_occs` (`midpoints_imply_parallel_case_2`, 0xa47540,
//!     and `midpoints_imply_parallel_case_4_from_vertex`, 0xa52a80), `imply_equivalences` up to the CONCENTRIC of a
//!     concentric leader, and the rectangles (the module `symmetric_rectangles`) are ports, and the others are guards.
//!     `imply_equivalences` is in this module, and the other guards (also the cases 2 to 4 of
//!     `imply_extra_symmetries`) are in the module `symmetry_late_guards`. Two rules have no guard:
//!     `prune_multiple_midpoint_bowties` of `midpoint_occs` (refer to `midpoint_occs`), and
//!     `midpoint_circle_lines`. A guard of `midpoint_circle_lines` up to the decompiled line 271 (a point P and its
//!     image on a line M with a TANGENT that meets the axis, a line through P, and a point on it whose star line
//!     meets its axis) stops in the agreeing COMSOL model 11115. A guard needs the tests of the lines 240 to 450.
//!
//! A guard reads the conditions of the decompiled code up to a test that the port does not have. Then it stops with
//! a named panic. A guard can stop where the original does not act, because it does not do the last tests.
//!
//! Measured with `gdb` (a breakpoint on the entry and the return of each rule) in the generated models of the class
//! "difference" of the baseline at 0ffcf4b6: in the COMSOL profile, `imply_symmetries_from_self_syms` gives 1 in 28
//! of the 167 models, `imply_equivalences` in one (4905), and `self_symmetry_triangles` in five. No other rule gives
//! 1.
//!
//! The makes of `imply_symmetries_from_self_syms` (`gdb`, breakpoints on the two `make_constraint` functions while the
//! rule runs): COMSOL 18760 makes two SYMMETRIC constraints (one in each of two prunes, at the abort tests 2976 and
//! 3822), 695 makes four, and 3161 makes one. Each act gives 1 and starts the rules of `prune_overconstrained` again.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::measure::geometries::gm_distance_to_point;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::effectively_fixed::a_concentric_geometry;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The type 42: the d node of a pattern star
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// The geometry type 17: a circular pattern node
const CIRCULAR_PATTERN: i32 = 17;
/// The type bits (geometry +28) of the nodes that the zero diamond loop of 0xa7ca30 (line 625) skips
const ZERO_DIAMOND_SKIP_BITS: u32 = 0x0A70_3800;
/// The bond type 1 of `store_active_along` (0xa604df): the bit 1 of the d node properties (+284)
const ALONG_CONCENTRIC: u32 = 1;
/// The component 512 (a position) of `stack_equivalence_path`
const POSITION: GComp = GComp(512);
/// The component 514 (a circle) of `stack_equivalence_path`
const CIRCLE_COMP: GComp = GComp(514);
/// The component 1025 (a ray) of `stack_equivalence_path`
const RAY: GComp = GComp(1025);

/// `true` for a circle (the type 2) or the type 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// The class (+144) of `g`. O(1).
    fn ibs_class(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].identity_class
    }

    /// `true` if `a` and `b` have one identity class (+144, more than 0). O(1).
    fn ibs_one_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.ibs_class(a);
        c > 0 && c == self.ibs_class(b)
    }

    /// The type 41 d nodes of `list` with an active first bond (`+52 != 1` of the first h node), in the sequence of
    /// the list. O(d).
    fn ibs_axis_stars(&self, list: Id<NodeList<DNode>>) -> Vec<Id<DNode>> {
        nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .filter(|&d| {
                self.d_nodes[d].kind == ConstraintKind::AXIS_SYMMETRY && !self.bonds[self.d_nodes[d].bonds[0]].passive
            })
            .collect()
    }

    /// The rules of `DCM2_constraints_implied_by_symmetry(system, list, true)` (0xa7ca30) before
    /// `self_symmetry_triangles`: the steps 1 and 2 of the module doc. The result is `true` if a step made a d node:
    /// then the original returns `true` at once. O(d·b²) plus the walks.
    ///
    /// # Panics
    ///
    /// As [`Self::circle_coincident_due_to_symmetry`] and [`Self::impose_symmetry_zero_diamonds`].
    pub(in crate::system) fn implied_by_symmetry_before_triangles(&mut self, p: Id<Partition>) -> bool {
        if self.circle_coincident_due_to_symmetry(p) {
            return true;
        }
        self.impose_symmetry_zero_diamonds(p)
    }

    /// The rules of `DCM2_constraints_implied_by_symmetry(system, list, true)` (0xa7ca30) after
    /// `self_symmetry_triangles`: the steps 4 to 10 of the module doc. The result is `true` if a rule made a d node.
    /// O(d·b²) plus the rules.
    ///
    /// # Panics
    ///
    /// As the guards and the ported rules.
    pub(in crate::system) fn implied_by_symmetry_after_triangles(&mut self, p: Id<Partition>) -> bool {
        let ladders = self.symmetry_star_rules(p);
        self.guard_symmetric_splines_from_deps(p);
        let mut made = self.imply_symmetries_from_self_syms_all(p) | ladders;
        if self.partitions[p].global_data.symmetric == 0 {
            return made;
        }
        self.guard_concentric_symmetries(p);
        made |= self.symmetry_ladder_implies(p);
        made |= self.rules_after_ladders(p);
        made
    }

    /// The rule "circle_coincident_due_to_symmetry" (lines 291 to 605 of 0xa7ca30). The result is `true` if the rule
    /// made a COINCIDENT. O(d·b²) plus the walks.
    ///
    /// For each type 41 d node of the system dimension list with an active first bond, with the ends A (slot 282) and
    /// O (slot 283) and the axis X: if A is a point and A and O are not in one identity class, each COINCIDENT of A to
    /// a circle C (the type 2 or 12, `store_all_active(A, 6)` from the top) and each COINCIDENT of O to a node with
    /// the class of C (more than 0) make a pair. With the class of C 0 or less, the walk goes to the next bond of A.
    ///
    /// 1. CP is `concentric_point(C, false)`. If CP is `coincident_to` X, the walk goes to the next bond of A.
    /// 2. If X is fixed ([`Self::ccs_axis_fixed`]), the reference F is CP if CP is fixed
    ///    (`identical_or_line_positioned_to_fixed`), else [`Self::ccs_symmetric_fixed_centre`] of C. With an F whose
    ///    position (slot 169) has a distance to X (`DCM2_gm_distance_to_point`) more than the linear resolution L
    ///    (`comisd` with `ja`), the walk goes to the next bond of A.
    /// 3. With the base point b (slot 51) and the direction u (slot 52) of X, and the centre c of C (slot 53): if
    ///    |(c − b) × u| is not more than L (`jbe`), the act follows. Else t1 = (A − b) × u and t2 = (O − b) × u with
    ///    the positions of A and O (slot 50): if L is not more than t1 (`jbe`), the act needs `L > t2` (`ja`), else
    ///    it needs that `L > t2` is false. With no act, the walk goes to the next bond of O.
    /// 4. The act: with no CP, `make_concentric_point(C, list)` (0x5f16b0). Then `make_constraint(X, CP, COINCIDENT,
    ///    list, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0). With `collect_constraint_loops(0)`, a
    ///    loop "circle_coincident_due_to_symmetry" gets the star d node, the d nodes of the two COINCIDENT bonds, the
    ///    path of CP and C (512) with `collect_constraint_loops(2)`, and the new d node. The walk goes to the next
    ///    bond of A.
    ///
    /// # Panics
    ///
    /// For the panics of the make and of the walks.
    fn circle_coincident_due_to_symmetry(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let mut made = false;
        for d in self.ibs_axis_stars(list) {
            if self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let (a, o, axis) = self.symmetry_star_nodes(d);
            if self.geometry(a).kind != GeometryKind::POINT || self.ibs_one_class(a, o) {
                continue;
            }
            let o_bonds = self.active_stack(o, ConstraintKind::COINCIDENT);
            for h in self.active_stack(a, ConstraintKind::COINCIDENT) {
                let c = self.other_node(h);
                if !is_circle(self.geometry(c).kind) {
                    continue;
                }
                for &k in &o_bonds {
                    let class = self.ibs_class(c);
                    if class <= 0 {
                        break;
                    }
                    if self.ibs_class(self.other_node(k)) != class {
                        continue;
                    }
                    let centre = self.concentric_point(c, false);
                    if centre.is_some_and(|q| self.coincident_to(q, axis)) {
                        break;
                    }
                    if self.ccs_axis_fixed(axis) && self.ccs_reference_off_axis(c, centre, axis) {
                        break;
                    }
                    if !self.ccs_centre_side_act(a, o, c, axis) {
                        continue;
                    }
                    let centre = match centre {
                        Some(q) => q,
                        None => self.make_concentric_point(c, list),
                    };
                    let new = self.make_constraint(axis, centre, ConstraintKind::COINCIDENT, list);
                    self.update_type_classes_of_new_d(p, new);
                    if self.collect_constraint_loops(p, 0) {
                        let mut members = vec![d, self.bonds[h].d_node, self.bonds[k].d_node];
                        if self.collect_constraint_loops(p, 2) {
                            members.extend(self.equivalence_path(centre, c, GComp::POSITION));
                        }
                        members.push(new);
                        self.partitions[p].plan.circle_symmetry_loops.push(members);
                    }
                    made = true;
                    break;
                }
            }
        }
        made
    }

    /// The test of X of step 2 of [`Self::circle_coincident_due_to_symmetry`] (`LABEL_56`): `true` if X is fixed (+140
    /// is 0), if `identical_or_line_positioned_to_fixed(X)`, or if two fixed points of `store_all_active(X, 6)` (from
    /// the top) are not `coincident_to` each other (the first fixed point and a later one). O(n + b).
    fn ccs_axis_fixed(&self, axis: Id<GNode>) -> bool {
        if self.g_nodes[axis].fixed.0 == 0 || self.identical_or_line_positioned_to_fixed(axis) {
            return true;
        }
        let mut first: Option<Id<GNode>> = None;
        for h in self.active_stack(axis, ConstraintKind::COINCIDENT) {
            let q = self.other_node(h);
            if self.geometry(q).kind != GeometryKind::POINT || self.g_nodes[q].fixed.0 != 0 {
                continue;
            }
            match first {
                None => first = Some(q),
                Some(f) if !self.coincident_to(q, f) => return true,
                Some(_) => {}
            }
        }
        false
    }

    /// The reference F of step 2 of [`Self::circle_coincident_due_to_symmetry`] and its distance test: `true` if F is
    /// more than the linear resolution away from X (`ja`). O(n·b) for the walks.
    fn ccs_reference_off_axis(&self, c: Id<GNode>, centre: Option<Id<GNode>>, axis: Id<GNode>) -> bool {
        let reference = match centre {
            Some(q) if self.identical_or_line_positioned_to_fixed(q) => Some(q),
            _ => self.ccs_symmetric_fixed_centre(c, axis),
        };
        let Some(f) = reference else {
            return false;
        };
        let view = self.bond_globals().view;
        let position = self.bond_geometry(f).value(&view);
        gm_distance_to_point(position, &self.bond_geometry(axis), &view) > self.globals.resolutions.linear
    }

    /// The fixed centre of step 2 of [`Self::circle_coincident_due_to_symmetry`]: the static `fixed_centre(C)`
    /// (0xa48aa0) if it is not null. Else each node N of `stack_concentric(C, true)` (0x60b630, from the top) gives
    /// `symmetric_to(N, X, true, null, false, false)` (0xae0730); the nodes that are not null go onto a stack U. The
    /// result is the first `fixed_centre` of a node of U (from the top) that is not null. O(n·b).
    fn ccs_symmetric_fixed_centre(&self, c: Id<GNode>, axis: Id<GNode>) -> Option<Id<GNode>> {
        if let Some(f) = self.ccs_fixed_centre(c) {
            return Some(f);
        }
        let symmetric: Vec<Id<GNode>> = self
            .stack_concentric_active(c)
            .into_iter()
            .rev()
            .filter_map(|n| self.symmetric_to_through_all_with_d(n, axis).0)
            .collect();
        symmetric.into_iter().rev().find_map(|n| self.ccs_fixed_centre(n))
    }

    /// The static `fixed_centre(g)` (0xa48aa0): the first fixed node (+140 is 0) of `stack_concentric(g, true)`
    /// (0x60b630), from the top of the stack. O(n·b).
    fn ccs_fixed_centre(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.stack_concentric_active(g)
            .into_iter()
            .rev()
            .find(|&n| self.g_nodes[n].fixed.0 == 0)
    }

    /// The side test of step 3 of [`Self::circle_coincident_due_to_symmetry`]. O(1).
    fn ccs_centre_side_act(&self, a: Id<GNode>, o: Id<GNode>, c: Id<GNode>, axis: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let line = self.bond_geometry(axis);
        let base = line.line_base_point(&view);
        let u = line.line_direction(&view, true, true);
        let centre = self.bond_geometry(c).value(&view);
        if jbe((centre - base).cross(u).abs(), linear) {
            return true;
        }
        let t1 = (self.bond_geometry(a).value(&view) - base).cross(u);
        let t2 = (self.bond_geometry(o).value(&view) - base).cross(u);
        // The two branches of `comisd L, t2`: `ja` after a `jbe` of t1, else its fall-through.
        if jbe(linear, t1) { linear > t2 } else { jbe(linear, t2) }
    }

    /// The walk of `impose_symmetry_zero_diamond` (lines 609 to 713 of 0xa7ca30). The result is `true` if a call made
    /// a d node. O(n·s²) plus the calls.
    ///
    /// With SYMMETRIC constraints (global data +52 not 0), a new flag F, and each g node G of `unknown_list` with no
    /// F and with no type bit of 0xA703800 (+28): the active SYMMETRY bonds of G (`store_all_active(40)`). With two
    /// or more bonds, the identicals of G get F (`set_flag_on_identicals`). For each bond i whose star partner P has
    /// no F, with the axis Xi of i (slot 287) and G not symmetric to itself about Xi (slot 261 with `false`), each
    /// bond j after i whose partner has the identity class of P (more than 0), with an axis Xj not in the class of
    /// Xi and `allowed_implication(Xi, Xj)`, gives [`Self::impose_symmetry_zero_diamond`] of (G, P, Xi, Xj, i, j).
    /// The flags stay until the end of the walk.
    ///
    /// # Panics
    ///
    /// As [`Self::impose_symmetry_zero_diamond`].
    fn impose_symmetry_zero_diamonds(&mut self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        if partition.global_data.symmetric == 0 {
            return false;
        }
        let list = partition.system_dimensions;
        let mut flagged = Vec::new();
        let mut made = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, partition.unknown) {
            // The type bits of the geometry (+28): the original skips the nodes with a bit of 0xA703800 (line 625).
            if flagged.contains(&g) || self.geometry(g).type_bit & ZERO_DIAMOND_SKIP_BITS != 0 {
                continue;
            }
            let bonds = self.active_stack(g, ConstraintKind::SYMMETRY);
            if bonds.len() <= 1 {
                continue;
            }
            self.flag_identicals_in_order(g, &mut flagged);
            for (i, &hi) in bonds.iter().enumerate() {
                let partner = self.star_partner(hi);
                if flagged.contains(&partner) {
                    continue;
                }
                let axis_i = self.star_axis(self.bonds[hi].d_node);
                if self.self_symmetric_with(g, axis_i, false) {
                    continue;
                }
                for &hj in &bonds[i + 1..] {
                    if !self.ibs_one_class(self.star_partner(hj), partner) {
                        continue;
                    }
                    let axis_j = self.star_axis(self.bonds[hj].d_node);
                    if self.ibs_one_class(axis_j, axis_i) || !self.allowed_implication(axis_i, axis_j) {
                        continue;
                    }
                    made |= self.impose_symmetry_zero_diamond([g, partner, axis_i, axis_j], [hi, hj], list);
                }
            }
        }
        made
    }

    /// The test of `impose_symmetry_zero_diamond` (0xa57cd0, decompiled lines 216 thru 231) after a walk with no path
    /// from the axis Xi to the axis Xj: `true` for the IDENTICAL of the two axes. O(1).
    ///
    /// I is `DCM2_geometry::identical(Xi, Xj, L, A, false)` ([`crate::construct::identical::identical`]) with the
    /// linear and the angular resolutions (the manager globals +88 and +96). With the positions p(G) and p(P) (slot
    /// 169, P read first), the result is `(L > |p(G) − p(P)|) == I || I`: thus `true` for I, and for two positions
    /// that are not within L (also for a NaN).
    fn zero_diamond_axes_identical(&self, g: Id<GNode>, partner: Id<GNode>, xi: Id<GNode>, xj: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let identical = crate::construct::identical::identical(
            &self.bond_geometry(xi),
            &self.bond_geometry(xj),
            r.linear,
            r.angular,
            false,
            &view,
        );
        let pp = self.bond_geometry(partner).value(&view);
        let pg = self.bond_geometry(g).value(&view);
        // `(L > d) == I || I` is `I || !(L > d)`: `comisd` with `seta`, thus a NaN distance gives `true`.
        let far = jbe(r.linear, (pg - pp).length());
        identical || far
    }

    /// The static `impose_symmetry_zero_diamond(G, P, Xi, Xj, hi, hj, list)` (0xa57cd0). The result is `true` if the
    /// function makes a d node. O(n) in the g nodes of the partition for the makes.
    ///
    /// The makes are `make_constraint(a, kind, b, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0): the
    /// IDENTICAL of [`Self::make_identical`], and the PERPENDICULAR of [`Self::make_triangle_constraint`].
    ///
    /// - A line G: if Xi and Xj are parallel (the class +148), the IDENTICAL of Xi and Xj with the path of the
    ///   component 1 from Xi to Xj in the loop. Else if they are not perpendicular: with their directions (slot 52 with
    ///   `(true, true)`), the IDENTICAL if |dXi · dXj| is 0.707 or more (`comisd` with `jb`, thus a NaN gives the
    ///   PERPENDICULAR), else the PERPENDICULAR of Xi and Xj. Else no make.
    /// - Each other G: no make if G or P is symmetric to itself about Xi or Xj (slot 261 with `false`). If Xi and Xj
    ///   are parallel, the IDENTICAL of Xi and Xj, with the path in the loop. If they are not perpendicular and one of
    ///   them has no fixed set, the walk of `DCM2_find_path` and `all_connected` from Xi to a node parallel or
    ///   perpendicular to Xj ([`Self::implied_angle_path`]). With no path, the test of
    ///   [`Self::zero_diamond_axes_identical`] can give the IDENTICAL of Xi and Xj, with no path in the loop. Else, if G
    ///   and P are not in one identity class, the IDENTICAL of G and P, with the path only if Xi and Xj are
    ///   perpendicular.
    ///
    /// With `collect_constraint_loops(0)`, the loop "symmetry_zero_diamonds" (`symmetry_zero_diamond_cl`, 0xa48780):
    /// the third star d nodes of the stars of hi and hj, the path of the component of the node of hi to the node of
    /// hj, the path of the component of the partner of hi to the partner of hj, the optional path, and the new d node.
    ///
    /// # Panics
    ///
    /// As the makes and [`Self::implied_angle_path`].
    fn impose_symmetry_zero_diamond(
        &mut self,
        nodes: [Id<GNode>; 4],
        bonds: [Id<Bond>; 2],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let [g, partner, xi, xj] = nodes;
        let p = self.partition_of(xi);
        let (made, path) = if self.geometry(g).kind == GeometryKind::LINE {
            if self.g_parallel(xi, xj) {
                (self.make_identical(p, xi, xj, list), true)
            } else if !self.perpendicular(xi, xj) {
                let view = self.bond_globals().view;
                let dj = self.bond_geometry(xj).line_direction(&view, true, true);
                let di = self.bond_geometry(xi).line_direction(&view, true, true);
                let made = if di.dot(dj).abs() >= 0.707 {
                    self.make_identical(p, xi, xj, list)
                } else {
                    self.make_triangle_constraint(xi, xj, ConstraintKind::PERPENDICULAR, list)
                };
                (made, false)
            } else {
                return false;
            }
        } else {
            let self_symmetric = [(g, xi), (g, xj), (partner, xi), (partner, xj)]
                .into_iter()
                .any(|(a, x)| self.self_symmetric_with(a, x, false));
            if self_symmetric {
                return false;
            }
            if self.g_parallel(xi, xj) {
                (self.make_identical(p, xi, xj, list), true)
            } else {
                let perpendicular = self.perpendicular(xi, xj);
                let fixed = |s: &Self, x: Id<GNode>| s.fixed_set_node(x, None).is_some();
                let walk = !(perpendicular || (fixed(self, xi) && fixed(self, xj)));
                let path = walk && self.implied_angle_path(xi, xj);
                if walk && !path && self.zero_diamond_axes_identical(g, partner, xi, xj) {
                    (self.make_identical(p, xi, xj, list), false)
                } else {
                    if self.ibs_one_class(g, partner) {
                        return false;
                    }
                    (self.make_identical(p, g, partner, list), perpendicular)
                }
            }
        };
        if self.collect_constraint_loops(p, 0) {
            let [hi, hj] = bonds;
            let star_of = |s: &Self, h: Id<Bond>| {
                s.symmetry_star_of_d(s.bonds[h].d_node)
                    .expect("a SYMMETRY bond is a bond of a star d node of a symmetry star (slot 288)")
            };
            let (si, sj) = (star_of(self, hi), star_of(self, hj));
            let mut members = vec![self.star_d_nodes(si)[2], self.star_d_nodes(sj)[2]];
            let (gi, gj) = (self.bonds[hi].g_node, self.bonds[hj].g_node);
            members.extend(self.equivalence_path(gi, gj, GComp::of_kind(self.geometry(gi).kind)));
            let (pi, pj) = (self.star_partner(hi), self.star_partner(hj));
            members.extend(self.equivalence_path(pi, pj, GComp::of_kind(self.geometry(pi).kind)));
            if path {
                members.extend(self.equivalence_path(xi, xj, GComp::DIRECTION));
            }
            members.push(made);
            self.partitions[p].plan.symmetry_star_loops.push(members);
        }
        true
    }

    /// The guards of the loop of the type 41 d nodes (lines 738 to 1041 of 0xa7ca30). O(d·b²).
    ///
    /// For each type 41 d node of the system dimension list with an active first bond, with the axis X (the node of
    /// the first bond) and the ends A (slot 282) and O (slot 283):
    ///
    /// 1. `imply_sym_from_self_sym(star, false)` and `(star, true)` (0xa520d0) with the active SYMMETRY bonds of X
    ///    ([`Self::imply_sym_from_self_sym`]). The original fills the stack of these bonds again only for an X that
    ///    is not in the identity class of the X of the last fill. The results go into the result of the loop.
    /// 2. If X, A, and O are lines: `check_and_make_case_1` (0xa48ca0) after the tests of the TANGENT circles of A.
    /// 3. Two splines (the type 5): `imply_symmetries_on_dependencies_from_splines` (0xa5aff0). Two conics (the type 6):
    ///    the rule of the control points ([`Self::imply_symmetries_on_dependencies_from_conics`]).
    /// 4. `DCM2_sym_sym_ladder(X, A, O, null, flag, &stop, list, d)` (0xa99c50, [`Self::sym_sym_ladder`]) for each
    ///    star with no flag: the star gets the flag of the loop. The ladder can make SYMMETRIC constraints, and the
    ///    result is the OR of the results of the ladders. The stop byte stays 0 in the port.
    ///
    /// The original reads the type and the first bond of each d node at the time of the loop. The new d nodes of a
    /// ladder go to the head of the list, thus the loop does not get to them.
    ///
    /// # Panics
    ///
    /// Where a guarded rule can act: task B.4. Also as [`Self::sym_sym_ladder`].
    fn symmetry_star_rules(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut result = false;
        // The stack of the SYMMETRY bonds of the axis (0xa7ca30, decompiled lines 744 to 751): the original fills it
        // again only for an axis that is not in the identity class of the axis of the last fill.
        let mut cached: Option<(Id<GNode>, Vec<Id<Bond>>)> = None;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let (a, o, _) = self.symmetry_star_nodes(d);
            let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if !cached.as_ref().is_some_and(|&(last, _)| self.ibs_one_class(axis, last)) {
                cached = Some((axis, self.active_stack(axis, ConstraintKind::SYMMETRY)));
            }
            let axis_bonds = cached.as_ref().map(|(_, bonds)| bonds.clone()).unwrap_or_default();
            let star = self
                .symmetry_star_of_d(d)
                .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
            result |= self.imply_sym_from_self_sym(star, false, &axis_bonds, list);
            result |= self.imply_sym_from_self_sym(star, true, &axis_bonds, list);
            let (ka, ko) = (self.geometry(a).kind, self.geometry(o).kind);
            if self.geometry(axis).kind == GeometryKind::LINE && ka == GeometryKind::LINE && ko == GeometryKind::LINE {
                self.guard_check_and_make_case_1(a, o, axis);
            }
            assert!(
                !(ka == GeometryKind::SPLINE && ko == GeometryKind::SPLINE),
                "imply_symmetries_on_dependencies_from_splines (0xa5aff0) comes with task B.4"
            );
            if ka == GeometryKind::CONIC && ko == GeometryKind::CONIC {
                result |= self.imply_symmetries_on_dependencies_from_conics(p, (d, star), list);
            }
            if flagged.insert(star) {
                result |= self.sym_sym_ladder(axis, a, o, &mut flagged, Some(list), d);
            }
        }
        result
    }

    /// The conic rule of `DCM2_constraints_implied_by_symmetry` (0xa7ca30, decompiled lines 879 thru 991,
    /// "imply_symmetries_on_dependencies_from_conics") for the symmetry star `star` of the two conics A (gact) and O
    /// (goth). The result is `true` if the rule makes a d node. O(c·b) for c control points with b bonds each.
    ///
    /// 1. If A and O are not regenerated parametrics (`a_regenerated_parametric(false)`), the rule does nothing.
    /// 2. If the third star d node is not a valid conic symmetry (`DCM2_d_node::valid_conic_symmetry`, 0x40c1f0,
    ///    [`Self::similar_conic`]), A and O get the status 2 (slot 29), and the rule ends.
    /// 3. Else, with the axis X (the third node of the star): for each index i of the control points of A
    ///    (`n_control_points`, the geometry slot 158), with the control points Ai of A and Oi of O (slot 33), both
    ///    not null:
    ///    - Ai and Oi of one identity class (+144, more than 0): if Ai is not coincident to X (`coincident_to`) and
    ///      `allowed_implication(Ai, X)`, the COINCIDENT of Ai and X (`make_constraint(Ai, X, COINCIDENT, list,
    ///      null, true, null, true, NOT_SPECIFIED, 3, false)`).
    ///    - Else, if Ai is not symmetric with Oi about X (`symmetric_with`, 0xade860) and `allowed_implication(Ai,
    ///      Oi, X, SYMMETRIC)`, the SYMMETRIC of Ai and Oi about X ([`Self::make_symmetric_constraint`]).
    ///
    /// With `collect_constraint_loops(2)`, a `DCM2_constraint_loop` gets the star (the star d node `d`) and the new d
    /// node.
    ///
    /// # Panics
    ///
    /// As the makes.
    fn imply_symmetries_on_dependencies_from_conics(
        &mut self,
        p: Id<Partition>,
        (d, star): (Id<DNode>, Id<GNode>),
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let (a, o) = (self.gact_node(star), self.goth_node(star));
        if !self.a_regenerated_parametric(a, false) && !self.a_regenerated_parametric(o, false) {
            return false;
        }
        let third = self.star_d_nodes(star)[2];
        if !self.similar_conic(self.star_orig_gact(third), self.star_orig_goth(third)) {
            self.set_node_status(a, 2);
            self.set_node_status(o, 2);
            return false;
        }
        let axis = self.star_third_node(star);
        let mut made = false;
        for i in 0..self.conic(a).n_points() {
            let (Some(ai), Some(oi)) = (self.conic_control_point(a, i), self.conic_control_point(o, i)) else {
                continue;
            };
            let class = self.g_nodes[ai].identity_class;
            let new = if class > 0 && class == self.g_nodes[oi].identity_class {
                if self.coincident_to(ai, axis) || !self.allowed_implication(ai, axis) {
                    continue;
                }
                let new = self.make_constraint(ai, axis, ConstraintKind::COINCIDENT, list);
                self.update_type_classes_of_new_d(p, new);
                new
            } else {
                if self.symmetric_with(ai, oi, axis)
                    || !self.allowed_implication_about(ai, oi, axis, ConstraintKind::SYMMETRIC)
                {
                    continue;
                }
                self.make_symmetric_constraint(ai, oi, axis, list)
            };
            if self.collect_constraint_loops(p, 2) {
                // The loop gets `add` of the star (refer to `symmetry_star_loops`: the star d node `d` gives the
                // star), then `add_implied` of the new d node.
                self.partitions[p].plan.symmetry_star_loops.push(vec![d, new]);
            }
            made = true;
        }
        made
    }

    /// `DCM2_conic_g_node_data::similar_conic(b)` (0x30a400) of the conics `a` and `b`, with the conic types t (slot
    /// 151), the shapes (slot 153), the rho values (slot 156), the rho limits (slot 157), and the angular resolution
    /// A (the manager globals +96). O(1).
    ///
    /// - t(a) = 1: t(b) = 1 gives shape(b) = shape(a). t(b) = 0 gives shape(a) = 1. t(b) = 2 gives the limit test
    ///   with the limits of `a` and the rho of `b`. Each other t(b) gives `false`.
    /// - t(a) = 0: t(b) = 1 gives shape(b) = 1, and t(b) = 0 or 2 gives `true`. Each other t(b) gives `false`.
    /// - t(a) = 2: t(b) = 1 gives the limit test with the limits of `b` and the rho of `a`. t(b) = 2 gives
    ///   A > |rho(a) − rho(b)| (`seta`). t(b) = 0 gives `true`, and each other t(b) gives `false`.
    /// - Each other t(a) gives `false`.
    ///
    /// The limit test of a rho r with the limits (lo, hi) is `false` for r ≤ lo − A (`comisd` with `jbe`, thus also
    /// for a NaN), else A + hi > r (`seta`).
    fn similar_conic(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let angular = self.globals.resolutions.angular;
        let (ca, cb) = (self.conic(a), self.conic(b));
        let limits = |(lo, hi): (f64, f64), rho: f64| !jbe(rho, lo - angular) && angular + hi > rho;
        match (ca.kind(), cb.kind()) {
            (1, 1) => cb.shape() == ca.shape(),
            (1, 0) => ca.shape() == 1,
            (1, 2) => limits(ca.rho_limits, cb.rho()),
            (0, 1) => cb.shape() == 1,
            (0, 0 | 2) | (2, 0) => true,
            (2, 1) => limits(cb.rho_limits, ca.rho()),
            (2, 2) => angular > (ca.rho() - cb.rho()).abs(),
            _ => false,
        }
    }

    /// `imply_sym_from_self_sym(star, a2, stack, list)` (0xa520d0, static) of the symmetry star `star` with the axis X
    /// (the node of the first bond of the third star d node). E is gact and F is goth with `a2` false, and the opposite
    /// with `a2` true. `axis_bonds` is the stack of the active SYMMETRY bonds of X. The result is `true` if the
    /// function makes a SYMMETRIC. O(s·b).
    ///
    /// For each bond h of the stack, with the axis Y of its star d node (slot 287):
    ///
    /// 1. E must be symmetric to itself about Y (slot 261 with `false`, [`Self::self_symmetric_with`]).
    /// 2. The star partner P of h must not be in the identity class of X.
    /// 3. S is `symmetric_to(E, P, true, &d, false, false)` (0xae0730, [`Self::symmetric_to_by_query`]). S must not
    ///    be in the class of F or of E, F and S must not be symmetric about Y (`DCM2_g_node::symmetric_with`), and
    ///    `allowed_implication(F, S, Y, SYMMETRIC)` ([`Self::allowed_implication_about`]) must be `true`.
    /// 4. `make_constraint(F, S, SYMMETRIC, list, Y, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0,
    ///    [`Self::make_symmetric_constraint`]), and the result becomes `true`.
    ///
    /// # Panics
    ///
    /// For the loop "imply_sym_from_self_sym" with `collect_constraint_loops(2)` (`self_symmetry_bonds` and
    /// `DCM2_flagged_d_nodes`): task B.4. And as the callees.
    fn imply_sym_from_self_sym(
        &mut self,
        star: Id<GNode>,
        second: bool,
        axis_bonds: &[Id<Bond>],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let (e, f) = if second { (goth, gact) } else { (gact, goth) };
        let axis = self.star_third_node(star);
        let mut made = false;
        for &h in axis_bonds {
            let y = self.star_axis(self.bonds[h].d_node);
            if !self.self_symmetric_with(e, y, false) {
                continue;
            }
            let partner = self.star_partner(h);
            if self.ibs_one_class(partner, axis) {
                continue;
            }
            let Some(s) = self.symmetric_to_by_query(e, partner) else {
                continue;
            };
            let cs = self.ibs_class(s);
            if (cs > 0 && (cs == self.ibs_class(f) || cs == self.ibs_class(e)))
                || self.symmetric_with(f, s, y)
                || !self.allowed_implication_about(f, s, y, ConstraintKind::SYMMETRIC)
            {
                continue;
            }
            self.make_symmetric_constraint(f, s, y, list);
            let p = self.partition_of(axis);
            assert!(
                !self.collect_constraint_loops(p, 2),
                "the loop \"imply_sym_from_self_sym\" of imply_sym_from_self_sym (0xa520d0) comes with task B.4"
            );
            made = true;
        }
        made
    }

    /// The guard of the TANGENT block of the lines 759 to 866 of 0xa7ca30, with the lines `a`, `o`, and `axis`.
    /// O(b²).
    ///
    /// For each active TANGENT of `a` to a circle C (the type 2 or 12) with more than two active TANGENT bonds, if C
    /// is tangent to `o`, the concentric point Q of C is coincident to `axis`, and Q has an active COINCIDENT to a line
    /// perpendicular to `axis`: each TANGENT line T of C not in the class of `o` or `a` and parallel to `a` or `o` gives
    /// `check_and_make_case_1`.
    ///
    /// # Panics
    ///
    /// For such a line T: `check_and_make_case_1` (0xa48ca0) comes with task B.4.
    fn guard_check_and_make_case_1(&self, a: Id<GNode>, o: Id<GNode>, axis: Id<GNode>) {
        for h in self.active_stack(a, ConstraintKind::TANGENT) {
            let c = self.other_node(h);
            if !is_circle(self.geometry(c).kind) {
                continue;
            }
            let tangents = self.active_stack(c, ConstraintKind::TANGENT);
            if tangents.len() <= 2 || !self.tangent_to(c, o) {
                continue;
            }
            let Some(q) = self.concentric_point(c, false) else {
                continue;
            };
            if !self.coincident_to(q, axis) {
                continue;
            }
            let normal = self.active_stack(q, ConstraintKind::COINCIDENT).into_iter().any(|k| {
                let line = self.other_node(k);
                self.geometry(line).kind == GeometryKind::LINE && self.perpendicular(line, axis)
            });
            if !normal {
                continue;
            }
            for &t in &tangents {
                let line = self.other_node(t);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                let ct = self.ibs_class(line);
                if ct > 0 && (ct == self.ibs_class(o) || ct == self.ibs_class(a)) {
                    continue;
                }
                assert!(
                    !(self.g_parallel(line, a) || self.g_parallel(line, o)),
                    "check_and_make_case_1 (0xa48ca0) in DCM2_constraints_implied_by_symmetry (0xa7ca30) comes with \
                     task B.4"
                );
            }
        }
    }

    /// The walk of `imply_symmetric_splines_from_deps(unknown_list, list, global data)` (0xa5a100, line 1043) up to
    /// its first compare of two splines. O(s·b²) for s splines and b bonds.
    ///
    /// The rule pushes the splines (the type 5) of `unknown_list` onto a stack, and reads them from the top: thus from
    /// the tail of the list. Each spline S gets a new flag F when the walk gets to it. The dependee N of S is:
    ///
    /// - For an interpolation dependent spline (slot 52, `an_interp_dependent_spline`): the `depg` of `ic_node(0,
    ///   false)` (slot 55) if that condition has the type 1 (+64). Else S has no N.
    /// - Else the control point 0 (slot 33, `control_point(0)`).
    ///
    /// For each active SYMMETRY bond of N (`store_all_active(40)`, from the top) with the star partner P, each active
    /// DEPENDENCE bond of P (`store_all_active(15)`, from the top) gives S2, the g node of the first bond of its d node.
    /// S2 is a candidate if it is a spline with no F and not in the identity class of S (+144, more than 0). Then the
    /// original compares the two splines (`same_attributes`, 0x995e40) and can call `dependent_splines_symmetric`
    /// (0xa484b0) or `interp_dependent_splines_symmetric` (0xa56e20), which can make SYMMETRIC constraints.
    ///
    /// `gdb` measured the wide models of the seeds 12417, 13050, and 16242: the rule runs 34, 50, and 98 times and
    /// calls `same_attributes` 0 times.
    ///
    /// # Panics
    ///
    /// For a candidate S2: the compare and the two makes come with task B.4. For a split spline: the conditions of a
    /// split child (task B.3).
    fn guard_symmetric_splines_from_deps(&self, p: Id<Partition>) {
        let dependence = ConstraintKind(15);
        let splines: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&s| self.geometry(s).kind == GeometryKind::SPLINE)
            .collect();
        for (k, &s) in splines.iter().enumerate().rev() {
            let Some(n) = self.spline_symmetry_dependee(s) else {
                continue;
            };
            for h in self.active_stack(n, ConstraintKind::SYMMETRY).into_iter().rev() {
                for m in self.active_stack(self.star_partner(h), dependence).into_iter().rev() {
                    let s2 = self.bonds[self.d_nodes[self.bonds[m].d_node].bonds[0]].g_node;
                    // The flag F: S and the splines before it in the walk (the splines after it in the list).
                    let flagged = splines[k..].contains(&s2);
                    assert!(
                        self.geometry(s2).kind != GeometryKind::SPLINE || flagged || self.ibs_one_class(s, s2),
                        "same_attributes (0x995e40) and the makes of dependent_splines_symmetric (0xa484b0) in \
                         imply_symmetric_splines_from_deps (0xa5a100) come with task B.4"
                    );
                }
            }
        }
    }

    /// The dependee N of the spline `s` in `imply_symmetric_splines_from_deps` (0xa5a100): refer to
    /// [`Self::guard_symmetric_splines_from_deps`]. O(m) in the m conditions.
    ///
    /// # Panics
    ///
    /// For an interpolation dependent spline that is a split child (`DCM2_split_child_data::ic_node`, task B.3).
    fn spline_symmetry_dependee(&self, s: Id<GNode>) -> Option<Id<GNode>> {
        let data = self.spline(s);
        if data.dependence != 1 {
            return match data.control_bonds.first().copied().flatten() {
                Some(_) => self.control_point(s, 0),
                None => data.control_nodes.first().copied().flatten(),
            };
        }
        assert!(
            !self.split_nodes.parent.contains_key(&s),
            "DCM2_split_child_data::ic_node in imply_symmetric_splines_from_deps (0xa5a100) comes with task B.3"
        );
        let condition = data.conditions.iter().find(|c| c.index == 0)?;
        if condition.kind != 1 {
            return None;
        }
        condition.dependence.map(|h| self.other_node(h))
    }

    /// The two loops of `imply_symmetries_from_self_syms` (lines 1047 to 1101 of 0xa7ca30) with a
    /// `DCM2_auto_reset_flag`. The result is the OR of the results. O(n·b³) in the worst case.
    ///
    /// 1. Each type 41 d node of the system dimension list (also with a passive first bond) whose first bond has a
    ///    line L with no flag: the identicals of L get the flag (`set_flag_on_identicals`), then
    ///    [`Self::imply_symmetries_from_self_syms`] of L.
    /// 2. Each line L of `unknown_list` with no flag and the fixed state 0 (+140): the same.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_symmetries_from_self_syms`].
    fn imply_symmetries_from_self_syms_all(&mut self, p: Id<Partition>) -> bool {
        let (system, unknown) = (self.partitions[p].system_dimensions, self.partitions[p].unknown);
        let mut flagged = Vec::new();
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY {
                continue;
            }
            let line = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if self.geometry(line).kind == GeometryKind::LINE && !flagged.contains(&line) {
                self.flag_identicals_in_order(line, &mut flagged);
                result |= self.imply_symmetries_from_self_syms(line, system);
            }
        }
        for line in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.geometry(line).kind == GeometryKind::LINE
                && !flagged.contains(&line)
                && self.g_nodes[line].fixed.0 == 0
            {
                self.flag_identicals_in_order(line, &mut flagged);
                result |= self.imply_symmetries_from_self_syms(line, system);
            }
        }
        result
    }

    /// The static `imply_symmetries_from_self_syms(l, list)` (0xa603b0) of the line `l`. The result is `true` if the
    /// rule made a d node. O(b⁴) in the COINCIDENT bonds of the walk.
    ///
    /// A circle C with its centre P on `l`, and a line M perpendicular to `l` with two points X and Y on C, give X and
    /// Y symmetric about `l`, or one point if X and Y are on one side of the centre along M:
    ///
    /// 1. For each active COINCIDENT of `l` (`store_all_active(6)`, from the top) to a node P: the active COINCIDENT
    ///    bonds of P along the CONCENTRIC bonds (`store_active_along(1, 6)`, from the top). For each such bond of a
    ///    circle C (the type 2 or 12) to X:
    /// 2. For each active COINCIDENT of X to a line M perpendicular to `l` (`DCM2_g_node::perpendicular`), and each
    ///    active COINCIDENT of M to Y: if X and Y are not in one identity class, X or Y is not fixed (+140), and X and
    ///    Y are not symmetric about `l` (`symmetric_with`):
    /// 3. The first bond of the walk of the step 1 whose circle C' has the class of C and whose other node Y' has the
    ///    class of Y (each more than 0), with no circular closed pattern of X and Y
    ///    (`DCM2_g_node::circular_closed_patterned`) and no pattern test that rejects it ([`Self::self_sym_match`]),
    ///    gives the make.
    /// 4. With the values x, y', c, c' (slot 169) of X, Y', C, and C', and the base point b (slot 51) and the
    ///    direction m (slot 172) of M: with u = (x − b)·m − (c − b)·m and v = (y' − b)·m − (c' − b)·m (`%` is the dot
    ///    product), and L the linear resolution: if (L > u and L > v) or (u > −L and v > −L), the IDENTICAL of X and Y
    ///    (`make_constraint(IDENTICAL)`). Else the SYMMETRIC of X and Y about `l`, and `count_dimension(9)`.
    /// 5. With `collect_constraint_loops(0)`: the constraint loop "imply_symmetries_from_self_syms" of the d nodes of
    ///    the bonds and the paths of the walk (with the d node of the matched bond of the step 3), and the new d node.
    ///
    /// After a make, the walk goes to the next COINCIDENT of M.
    ///
    /// # Panics
    ///
    /// As the makes.
    fn imply_symmetries_from_self_syms(&mut self, l: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let mut result = false;
        for c0 in self.active_stack(l, ConstraintKind::COINCIDENT) {
            let point = self.other_node(c0);
            let mut along: Vec<Id<Bond>> = self
                .store_active_along(point, ALONG_CONCENTRIC, false)
                .into_iter()
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT)
                .collect();
            along.reverse();
            for &h4 in &along {
                let circle = self.bonds[h4].g_node;
                let x = self.other_node(h4);
                if !is_circle(self.geometry(circle).kind) {
                    continue;
                }
                for h9 in self.active_stack(x, ConstraintKind::COINCIDENT) {
                    let m = self.other_node(h9);
                    if !self.perpendicular(m, l) || self.geometry(m).kind != GeometryKind::LINE {
                        continue;
                    }
                    for h105 in self.active_stack(m, ConstraintKind::COINCIDENT) {
                        let y = self.other_node(h105);
                        let cy = self.ibs_class(y);
                        let free = self.g_nodes[x].fixed.0 != 0 || self.g_nodes[y].fixed.0 != 0;
                        if !((cy <= 0 || self.ibs_class(x) != cy) && free) || self.symmetric_with(x, y, l) {
                            continue;
                        }
                        let Some(h103) = self.self_sym_match(&along, circle, [x, y, m, l]) else {
                            continue;
                        };
                        let walk = SelfSymWalk {
                            l,
                            c0,
                            h4,
                            h9,
                            h105,
                            h103,
                        };
                        self.make_self_sym_constraint(walk, list);
                        result = true;
                    }
                }
            }
        }
        result
    }

    /// The step 3 of [`Self::imply_symmetries_from_self_syms`] (decompiled lines 233 thru 395): the first bond of
    /// `along` whose circle has the class of `circle` and whose other node has the class of `y`, with no test that
    /// rejects it. O(s·(b + p²)) for s bonds of `along`, b bonds of `x`, and p pattern star bonds.
    ///
    /// A bond is rejected if:
    ///
    /// 1. `x` and `y` are circular closed patterned (`DCM2_g_node::circular_closed_patterned`).
    /// 2. Or one of the first (active count) bonds of `x` from the head is a pattern star bond (the type 42) whose
    ///    star partner has the identity class (+144, more than 0) of `y`, with a circular pattern node (slot 290, the
    ///    type 17) whose reference (slot 369) has a fixed set (`fixed_set(null, null)`) or is coincident to `m`
    ///    (`coincident_to(m, null, null)`).
    /// 3. Or, for a circle `circle` (the type 2 or 12): an active pattern star bond k of `x` (`store_all_active(42)`,
    ///    from the top) has a circular pattern node P whose reference R is concentric to `circle`
    ///    (`DCM2_g_node::concentric`), and an active pattern star bond k′ of `y` has a circular pattern node in the
    ///    identity class of P. With Q and Q′ the star partners of k and k′: the lines through Q and R and through Q′
    ///    and R (`line_through_points(…, true)`) exist and are perpendicular, and one of the two has the identity
    ///    class of `l`.
    fn self_sym_match(&self, along: &[Id<Bond>], circle: Id<GNode>, [x, y, m, l]: [Id<GNode>; 4]) -> Option<Id<Bond>> {
        along.iter().copied().find(|&h103| {
            if !self.ibs_one_class(self.bonds[h103].g_node, circle) || !self.ibs_one_class(self.other_node(h103), y) {
                return false;
            }
            if self.circular_closed_patterned(x, y) {
                return false;
            }
            if self.self_sym_fixed_pattern(x, y, m) {
                return false;
            }
            !(is_circle(self.geometry(circle).kind) && self.self_sym_perpendicular_patterns(circle, x, y, l))
        })
    }

    /// The pattern star partner of the end `g` of the pattern star bond `h`, and the pattern node of `h` if it is a
    /// circular pattern (the type 17). O(log n).
    ///
    /// # Panics
    ///
    /// For a bond of the type 42 with no pattern star or no star partner.
    fn self_sym_pattern_ends(&self, h: Id<Bond>) -> (Id<GNode>, Option<Id<GNode>>) {
        let star = self
            .pattern_star_of_d(self.bonds[h].d_node)
            .expect("a bond of the type 42 is a bond of a pattern star");
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
        let pattern = self
            .bond_pattern_node(h)
            .filter(|&n| self.geometry(n).kind.0 == CIRCULAR_PATTERN);
        (partner, pattern)
    }

    /// The test 2 of [`Self::self_sym_match`] (decompiled lines 255 thru 289). O(b).
    fn self_sym_fixed_pattern(&self, x: Id<GNode>, y: Id<GNode>, m: Id<GNode>) -> bool {
        self.active_bonds(x).into_iter().any(|h| {
            if self.d_nodes[self.bonds[h].d_node].kind != PATTERN_STAR_D {
                return false;
            }
            let (partner, pattern) = self.self_sym_pattern_ends(h);
            if !self.ibs_one_class(partner, y) {
                return false;
            }
            pattern.is_some_and(|n| {
                let reference = self.pattern_reference(n);
                self.fixed_set_node(reference, None).is_some() || self.coincident_bond_to(reference, m).is_some()
            })
        })
    }

    /// The test 3 of [`Self::self_sym_match`] (decompiled lines 290 thru 395). O(p²·c²) for p pattern star bonds
    /// and c COINCIDENT bonds.
    fn self_sym_perpendicular_patterns(&self, circle: Id<GNode>, x: Id<GNode>, y: Id<GNode>, l: Id<GNode>) -> bool {
        let of_y = self.active_stack(y, PATTERN_STAR_D);
        self.active_stack(x, PATTERN_STAR_D).into_iter().any(|k| {
            let (q, pattern) = self.self_sym_pattern_ends(k);
            let Some(pattern) = pattern else {
                return false;
            };
            let reference = self.pattern_reference(pattern);
            if !self.concentric(reference, circle) {
                return false;
            }
            of_y.iter().any(|&k2| {
                let (q2, pattern2) = self.self_sym_pattern_ends(k2);
                if !pattern2.is_some_and(|n| self.ibs_one_class(n, pattern)) {
                    return false;
                }
                let Some(first) = self.line_through_points(q, reference) else {
                    return false;
                };
                let Some(second) = self.line_through_points(q2, reference) else {
                    return false;
                };
                self.perpendicular(first, second) && (self.ibs_one_class(first, l) || self.ibs_one_class(second, l))
            })
        })
    }

    /// The steps 4 and 5 of [`Self::imply_symmetries_from_self_syms`] for the bonds of `walk`. O(b) plus the make.
    ///
    /// # Panics
    ///
    /// As the makes.
    fn make_self_sym_constraint(&mut self, walk: SelfSymWalk, list: Id<NodeList<DNode>>) {
        let SelfSymWalk {
            l,
            c0,
            h4,
            h9,
            h105,
            h103,
        } = walk;
        let (point, circle, x) = (self.other_node(c0), self.bonds[h4].g_node, self.other_node(h4));
        let (m, y) = (self.other_node(h9), self.other_node(h105));
        let (circle2, y2) = (self.bonds[h103].g_node, self.other_node(h103));
        let mut members = vec![self.bonds[c0].d_node];
        members.extend(self.equivalence_path(point, circle, POSITION));
        members.push(self.bonds[h4].d_node);
        // The d node of the matched bond (0xa603b0, decompiled line 497): measured with `gdb` in the CAD model of the
        // seed 2964 (size 30), where the over-defined loop gives the status 3 to this COINCIDENT of a point and a
        // circle.
        members.push(self.bonds[h103].d_node);
        members.extend(self.equivalence_path(circle, circle2, CIRCLE_COMP));
        members.extend(self.equivalence_path(x, self.bonds[h9].g_node, POSITION));
        members.push(self.bonds[h9].d_node);
        members.extend(self.equivalence_path(m, self.bonds[h105].g_node, RAY));
        members.push(self.bonds[h105].d_node);
        members.extend(self.equivalence_path(y, y2, POSITION));
        members.extend(self.equivalence_path(point, circle2, POSITION));
        let view = self.bond_globals().view;
        let px = self.bond_geometry(x).value(&view);
        let py = self.bond_geometry(y2).value(&view);
        let line = self.bond_geometry(m);
        let base = line.line_base_point(&view);
        let dir = line.direction(&view);
        let pc = self.bond_geometry(circle).value(&view);
        let pc2 = self.bond_geometry(circle2).value(&view);
        let u = (px - base).dot(dir) - (pc - base).dot(dir);
        let v = (py - base).dot(dir) - (pc2 - base).dot(dir);
        let tolerance = self.globals.resolutions.linear;
        let identical = (tolerance > u && tolerance > v) || (u > -tolerance && v > -tolerance);
        let p = self.partition_of(x);
        let made = if identical {
            self.make_identical(p, x, y, list)
        } else {
            self.make_symmetric_constraint(x, y, l, list)
        };
        if self.collect_constraint_loops(p, 0) {
            members.push(made);
            self.partitions[p].plan.symmetry_identical_loops.push(members);
        }
        if !identical {
            // `DCM2_global_data::count_dimension(9)` on the global data of X (+56).
            self.partitions[p]
                .global_data
                .count_dimension(ConstraintKind::SYMMETRIC.0);
        }
    }

    /// The guard of `imply_concentric_symmetries(d, list)` (0xa5e650, line 1119 of 0xa7ca30). O(d·b²).
    ///
    /// The rule runs for each type 41 d node of the system dimension list that is not ignored
    /// (`DCM2_d_node::ignore`), with an active first bond and an end A (slot 282) of a concentric geometry (a point, a
    /// circle, the type 12, or an ellipse). With the other end O and the axis X (slot 287):
    ///
    /// 1. The active bonds along the CONCENTRIC bonds of A and of O (`store_active_along(1)`, each read from the top).
    ///    The identicals of A and O get the flag.
    /// 2. For each bond of A, the node G of the bond with no flag and not of the type 3 or 17 gets the flag on its
    ///    identicals. For each bond of O whose node H has no flag and the type of G: if G and H are not symmetric about
    ///    X (`DCM2_g_node::symmetric`), a G that is not a circle, a circle G with the radius class (+156) of H, or a
    ///    circle G with a TANGENT block can make the SYMMETRIC of G and H.
    ///
    /// # Panics
    ///
    /// For such a pair: the 4-argument `allowed_implication`, the TANGENT block, and the SYMMETRIC come with task B.4.
    fn guard_concentric_symmetries(&self, p: Id<Partition>) {
        for d in self.ibs_axis_stars(self.partitions[p].system_dimensions) {
            let (a, o, _) = self.symmetry_star_nodes(d);
            if self.d_ignore(d) || !a_concentric_geometry(self.geometry(a).kind) {
                continue;
            }
            let axis = self.star_axis(d);
            let along = |g: Id<GNode>| -> Vec<Id<GNode>> {
                let mut nodes: Vec<_> = self
                    .store_active_along(g, ALONG_CONCENTRIC, false)
                    .into_iter()
                    .map(|h| self.bonds[h].g_node)
                    .collect();
                nodes.reverse();
                nodes
            };
            let o_nodes = along(o);
            let mut flagged = Vec::new();
            self.flag_identicals_in_order(a, &mut flagged);
            self.flag_identicals_in_order(o, &mut flagged);
            for g in along(a) {
                let kind = self.geometry(g).kind;
                if flagged.contains(&g) || matches!(kind.0, 3 | 17) {
                    continue;
                }
                self.flag_identicals_in_order(g, &mut flagged);
                for &h in &o_nodes {
                    if flagged.contains(&h) || self.geometry(h).kind != kind || self.g_symmetric(g, h, axis) {
                        continue;
                    }
                    let radius = self.g_nodes[g].classes[2];
                    let acts = !is_circle(kind)
                        || (radius != 0 && radius == self.g_nodes[h].classes[2])
                        || (!self.active_stack(g, ConstraintKind::TANGENT).is_empty()
                            && !self.active_stack(h, ConstraintKind::TANGENT).is_empty());
                    assert!(!acts, "imply_concentric_symmetries (0xa5e650) comes with task B.4");
                }
            }
        }
    }

    /// The rules after the ladders (the step 10 of the module doc): `imply_extra_symmetries` of the two lists
    /// ([`Self::imply_extra_symmetries`]), then the guards of the other rules. The result is `true` if a rule made a d
    /// node. O(d·b²).
    ///
    /// # Panics
    ///
    /// Where a guarded rule can act: task B.4.
    fn rules_after_ladders(&mut self, p: Id<Partition>) -> bool {
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        let mut made = false;
        for list in [dimensions, system] {
            made |= self.imply_extra_symmetries(p, list);
        }
        made |= self.imply_equivalences(system);
        made |= self.imply_directions_across_axes(p, system);
        self.guard_ellipse_self_symmetries(p, system);
        for list in [dimensions, system] {
            made |= self.midpoint_occs(list, system);
        }
        made |= self.symmetric_rectangles(p);
        made |= self.imply_equal_distance_symmetries(p, system);
        self.guard_sym_equal_radii(p);
        for list in [dimensions, system] {
            self.guard_equal_distance_coincident_points(list);
        }
        for list in [dimensions, system] {
            self.guard_tan_due_to_sym(list);
        }
        self.guard_midpoint_occ_misc(p);
        made
    }

    /// `imply_equivalences(list, list, a3)` (0xa6ed80) with `a3` false and then true. The result is `true` if a call
    /// made a d node. O(d·s²).
    ///
    /// For each type 41 d node of `list` that is not ignored, with an active first bond and an axis X (slot 287) with
    /// no flag: the identicals of X get the flag. Each active type 41 bond of X gives two entries, (A, O) and (O, A),
    /// of its star. An end of a concentric geometry has the key 2·c (c the concentric class +152), and the
    /// concentric points (`concentric_point(0)`) replace the two nodes. An angular end (a line) has the key 2·c (c
    /// the parallel class +148), or 1 − 2·c with the bit 0x40000000 of c. A key 0 gives no entry. Two entries whose
    /// keys have one half pair the two other ends ([`Self::equivalence_groups`]). The entries are in the sequence of
    /// the heap sort `D3U_sort3` (0xb72c40) of the keys, which is not stable ([`sort_equivalence_entries`]).
    ///
    /// # Panics
    ///
    /// As [`Self::equivalence_groups`].
    fn imply_equivalences(&mut self, list: Id<NodeList<DNode>>) -> bool {
        let mut made = false;
        for ellipses in [false, true] {
            let mut flagged = Vec::new();
            for d in self.ibs_axis_stars(list) {
                let axis = self.star_axis(d);
                if self.d_ignore(d) || flagged.contains(&axis) {
                    continue;
                }
                self.flag_identicals_in_order(axis, &mut flagged);
                let entries = sort_equivalence_entries(self.equivalence_entries(axis, ellipses));
                made |= self.equivalence_groups(d, &entries, ellipses, list);
            }
        }
        made
    }

    /// The entries of `imply_equivalences` (0xa6ed80, decompiled lines 133 to 203) of the axis `axis`: two entries for
    /// each active type 41 bond of the axis, (A, O) and (O, A) of its star. With `ellipses` (the argument `a3`), only
    /// the ellipse ends (the type 3) give an entry, and they use the angular key. O(s).
    fn equivalence_entries(&self, axis: Id<GNode>, ellipses: bool) -> Vec<EquivalenceEntry> {
        let mut entries = Vec::new();
        for h in self.active_stack(axis, ConstraintKind::AXIS_SYMMETRY) {
            let d = self.bonds[h].d_node;
            let (ga, go, _) = self.symmetry_star_nodes(d);
            for (e, f) in [(ga, go), (go, ga)] {
                if ellipses && self.geometry(e).kind != GeometryKind::ELLIPSE {
                    continue;
                }
                let (mut end, mut partner) = (e, f);
                let key = if a_concentric_geometry(self.geometry(e).kind) && !ellipses {
                    end = self.concentric_point(e, false).unwrap_or(e);
                    partner = self.concentric_point(f, false).unwrap_or(f);
                    2 * self.g_nodes[e].classes[1]
                } else if self.an_angular_geometry_strict(e) {
                    let c = self.g_nodes[e].classes[0];
                    if c & 0x4000_0000 != 0 { 1 - 2 * c } else { 2 * c }
                } else {
                    continue;
                };
                if key != 0 {
                    let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                    entries.push(EquivalenceEntry {
                        key,
                        end,
                        partner,
                        axis,
                        d,
                    });
                }
            }
        }
        entries
    }

    /// The pairs of `imply_equivalences` (0xa6ed80, decompiled lines 207 to 339) of the sorted `entries`: the first
    /// entry of each group of keys with one half pairs with each other entry of the group. O(s).
    ///
    /// For the leader i and the entry j, with the axes of their stars: `my_set` (null in the port) passes, and
    /// `relative_alignment` of the two axes must not be 0. With Fi and Fj the partners and Ei and Ej the ends:
    ///
    /// - A concentric leader (not with `ellipses`) makes the IDENTICAL (two points) or the CONCENTRIC of Fj and Fi if
    ///   they are not in one class, not concentric, `allowed_implication` passes, `causes_tc_contradiction` gives
    ///   `false` ([`Self::causes_identical_contradiction`] for two points), and `non_coi_fixed_points` gives `false`.
    ///   The IDENTICAL is `make_constraint(Fj, IDENTICAL, Fi, list, ...)` (0x5f12d0, [`Self::make_identical`]).
    ///   Measured with `gdb` in the COMSOL model of the seed 12670: the make of the IDENTICAL of the points cn 53 and
    ///   cn 6, with the loop "imply_extra_symmetries_case_1" of the type 41 d nodes of two different stars and the
    ///   new d node. The over-defined statuses of the 47 loops of the partition then agree.
    /// - An angular leader makes the PARALLEL of Fj and Fi if Ej and Ei are parallel (the class +148), else the
    ///   PERPENDICULAR (`5 − parallel(Ej, Ei)`), if Fj and Fi are not parallel and not perpendicular:
    ///   `make_constraint(Fj, kind, Fi, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0,
    ///   [`Self::make_triangle_constraint`]).
    ///
    /// After a make, with `collect_constraint_loops(0)`, the loop (named "imply_extra_symmetries_case_1" in the
    /// original) has the path of the component 1 from Ej to Ei if the two are directed (`stack_equivalence_path`), the
    /// type 41 d node `d` of the walk, the star of the entry j, and the new d node. O(s) plus the makes.
    ///
    /// # Panics
    ///
    /// For the CONCENTRIC of a concentric leader (an end that is not a point): `causes_tc_contradiction` and the make
    /// come with task B.4. Also for an alignment table that the port does not have, and for the panics of
    /// [`Self::causes_identical_contradiction`] and [`Self::make_identical`].
    fn equivalence_groups(
        &mut self,
        d: Id<DNode>,
        entries: &[EquivalenceEntry],
        ellipses: bool,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let mut made = false;
        let mut i = 0;
        while i < entries.len() {
            let leader = entries[i];
            let concentric = !ellipses && a_concentric_geometry(self.geometry(leader.end).kind);
            let mut j = i + 1;
            while j < entries.len() && entries[j].key / 2 == leader.key / 2 {
                let other = entries[j];
                j += 1;
                let p = self.partition_of(leader.axis);
                let aligned = self
                    .relative_alignment(p, self.active_tt(p), leader.axis, other.axis)
                    .unwrap_or_else(|e| panic!("relative_alignment in imply_equivalences (0xa6ed80): {e}"));
                if aligned == 0 {
                    continue;
                }
                let (fi, fj) = (leader.partner, other.partner);
                if concentric {
                    if self.ibs_one_class(fj, fi) || self.concentric(fj, fi) || !self.allowed_implication(fj, fi) {
                        continue;
                    }
                    let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
                    assert!(
                        point(self, fj) && point(self, fi),
                        "causes_tc_contradiction and the make of the CONCENTRIC of a concentric leader of \
                         imply_equivalences (0xa6ed80) come with task B.4"
                    );
                    let tt = self.active_tt(p);
                    if self.causes_identical_contradiction(fj, fi, tt) {
                        continue;
                    }
                    // `non_coi_fixed_points` (0x60a7f0) is `true` only for two fixed points, and `allowed_implication`
                    // is `false` for two fixed nodes.
                    let new = self.make_identical(p, fj, fi, list);
                    if self.collect_constraint_loops(p, 0) {
                        let mut members = Vec::new();
                        if self.directed(other.end) && self.directed(leader.end) {
                            members.extend(self.equivalence_path(other.end, leader.end, GComp::DIRECTION));
                        }
                        members.extend([d, other.d, new]);
                        self.partitions[p].plan.symmetry_star_loops.push(members);
                    }
                    made = true;
                    continue;
                }
                if self.g_parallel(fj, fi) || self.perpendicular(fj, fi) {
                    continue;
                }
                let kind = if self.g_parallel(other.end, leader.end) {
                    ConstraintKind::PARALLEL
                } else {
                    ConstraintKind::PERPENDICULAR
                };
                let new = self.make_triangle_constraint(fj, fi, kind, list);
                if self.collect_constraint_loops(p, 0) {
                    let mut members = Vec::new();
                    if self.directed(other.end) && self.directed(leader.end) {
                        members.extend(self.equivalence_path(other.end, leader.end, GComp::DIRECTION));
                    }
                    members.extend([d, other.d, new]);
                    self.partitions[p].plan.symmetry_star_loops.push(members);
                }
                made = true;
            }
            i = j;
        }
        made
    }

    /// `imply_extra_symmetries(list, system)` (0xa79110): for each type 41 d node of `list` that is not ignored, with
    /// an active first bond and a point A (slot 282), `imply_extra_symmetries_case_1` (0xa55900,
    /// [`Self::imply_extra_symmetries_case_1`]), then the cases 2 and 3 ([`Self::guard_extra_symmetries_cases`]), and
    /// the case 4 ([`Self::imply_extra_symmetries_case_4`]). The result is `true` if a case made a d node. O(d·b³).
    ///
    /// The walk reads the d nodes of the list from the head. The new d nodes go to the head of the system dimension
    /// list, thus the walk does not read them. The tests of each d node read the state of the walk.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_extra_symmetries_case_1`] and [`Self::guard_extra_symmetries_cases`].
    fn imply_extra_symmetries(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) -> bool {
        let stars: Vec<Id<DNode>> = nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .filter(|&d| self.d_nodes[d].kind == ConstraintKind::AXIS_SYMMETRY)
            .collect();
        let mut made = false;
        for d in stars {
            if self.d_ignore(d) || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let (a, o, _) = self.symmetry_star_nodes(d);
            if self.geometry(a).kind != GeometryKind::POINT {
                continue;
            }
            let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            made |= self.imply_extra_symmetries_case_1(p, d, [a, o, axis]);
            self.guard_extra_symmetries_cases(d, a, o, axis);
            let system = self.partitions[p].system_dimensions;
            made |= self.imply_extra_symmetries_case_4([a, o, axis], system);
        }
        made
    }

    /// The static `imply_extra_symmetries_case_1(d, A, O, X, system)` (0xa55900) of the type 41 d node `d` with the
    /// ends A and O and the axis X. The result is `true` if the rule made a SYMMETRIC. O(b³) in the COINCIDENT bonds.
    ///
    /// The stacks of A and of O (`store_all_bonds(6)`, passive bonds also) are read from the top, one time:
    ///
    /// 1. Each bond of A to a line L1 that is not in the identity class of X and not symmetric to itself about X
    ///    (slot 261 with the flag `true`, [`Self::self_symmetric`]).
    /// 2. Each bond of O to a line L2 that is not in the class of L1, not symmetric to itself about X, not symmetric to
    ///    L1 about X (`DCM2_g_node::symmetric`, [`Self::g_symmetric`]), with `allowed_implication(L1, L2, X,
    ///    SYMMETRIC)` ([`Self::allowed_implication_about`]).
    /// 3. Each COINCIDENT bond of L1 (a new stack, from the top) to a point Q that is not in the class of A or of O,
    ///    with a COINCIDENT d node D1 to X and D2 to L2 (`all_coincident_to`, [`Self::all_coincident_d`]):
    ///    `make_constraint(L1, L2, SYMMETRIC, system, X, ...)` ([`Self::make_symmetric_constraint`]). If
    ///    `collect_constraint_loops(0)` is `true`, a `DCM2_constraint_loop` ("imply_extra_symmetries_case_1") with
    ///    the d nodes of the three bonds, D2, D1, and `d`, and the new d node (`add_implied`). The walk goes on with
    ///    the next point.
    ///
    /// # Panics
    ///
    /// As [`Self::allowed_implication_about`] and [`Self::make_symmetric_constraint`].
    fn imply_extra_symmetries_case_1(&mut self, p: Id<Partition>, d: Id<DNode>, nodes: [Id<GNode>; 3]) -> bool {
        let [a, o, axis] = nodes;
        let list = self.partitions[p].system_dimensions;
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let a_bonds = self.all_bonds_stack(a, ConstraintKind::COINCIDENT);
        let o_bonds = self.all_bonds_stack(o, ConstraintKind::COINCIDENT);
        let mut made = false;
        for h1 in a_bonds {
            let l1 = self.other_node(h1);
            if !line(self, l1) || self.ibs_one_class(l1, axis) || self.self_symmetric(l1, axis) {
                continue;
            }
            for &h2 in &o_bonds {
                let l2 = self.other_node(h2);
                if !line(self, l2)
                    || self.ibs_one_class(l2, l1)
                    || self.self_symmetric(l2, axis)
                    || self.g_symmetric(l1, l2, axis)
                    || !self.allowed_implication_about(l1, l2, axis, ConstraintKind::SYMMETRIC)
                {
                    continue;
                }
                for h3 in self.all_bonds_stack(l1, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(h3);
                    let cq = self.ibs_class(q);
                    if self.geometry(q).kind != GeometryKind::POINT
                        || (cq > 0 && (cq == self.ibs_class(a) || cq == self.ibs_class(o)))
                    {
                        continue;
                    }
                    let Some(d1) = self.all_coincident_d(q, axis) else {
                        continue;
                    };
                    let Some(d2) = self.all_coincident_d(q, l2) else {
                        continue;
                    };
                    let new = self.make_symmetric_constraint(l1, l2, axis, list);
                    if self.collect_constraint_loops(p, 0) {
                        let members = [h1, h2, h3].map(|h| self.bonds[h].d_node);
                        let mut members = members.to_vec();
                        members.extend([d2, d1, d, new]);
                        self.partitions[p].plan.symmetry_identical_loops.push(members);
                    }
                    made = true;
                }
            }
        }
        made
    }
}

/// The entries of `imply_equivalences` (0xa6ed80) in the sequence of `D3U_sort3(n, v74, v72)` (0xb72c40): the heap
/// sort of the keys (v72) moves the indices (v74, 0 to n − 1 at the start) with them. The sort is not stable, thus two
/// entries with the same key can change places. Measured with `gdb` in the COMSOL model of the seed 12670: the loop
/// "imply_extra_symmetries_case_1" has the type 41 d nodes of two different stars. O(n log n).
fn sort_equivalence_entries(entries: Vec<EquivalenceEntry>) -> Vec<EquivalenceEntry> {
    let mut keys: Vec<i32> = entries.iter().map(|e| e.key).collect();
    let n = i32::try_from(entries.len()).expect("the entries of one axis fit an int");
    let mut indices: Vec<i32> = (0..n).collect();
    d3u::sort::sort3_i32(&mut indices, &mut keys);
    indices
        .into_iter()
        .map(|i| entries[usize::try_from(i).expect("an index of the sort is not negative")])
        .collect()
}

/// One entry of `imply_equivalences` (0xa6ed80): the arrays v72, v76, v78, and v80 of the original.
#[derive(Clone, Copy, Debug)]
struct EquivalenceEntry {
    /// The key: 2·c for a concentric class c, or the parallel key of an angular end
    key: i32,
    /// The end (or its concentric point)
    end: Id<GNode>,
    /// The other end of the star (or its concentric point)
    partner: Id<GNode>,
    /// The axis of the star (the node of the first bond of the type 41 d node)
    axis: Id<GNode>,
    /// The type 41 d node of the bond of the axis
    d: Id<DNode>,
}

/// The bonds of one make of `imply_symmetries_from_self_syms` (0xa603b0).
#[derive(Clone, Copy, Debug)]
struct SelfSymWalk {
    /// The line `l` (the axis)
    l: Id<GNode>,
    /// The COINCIDENT of `l` to the point P (v108)
    c0: Id<Bond>,
    /// The COINCIDENT of the circle C to X, along the CONCENTRIC bonds of P (v4)
    h4: Id<Bond>,
    /// The COINCIDENT of X to the line M (v9)
    h9: Id<Bond>,
    /// The COINCIDENT of M to Y (v105)
    h105: Id<Bond>,
    /// The COINCIDENT of the circle C' to Y' of the walk of P (v103)
    h103: Id<Bond>,
}
