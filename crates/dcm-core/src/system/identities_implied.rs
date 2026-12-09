//! `DCM2_identities_implied_by_equal_distances(unknown_list, system_dimension_list, global_data)` (0x8c9180,
//! decompiled line 789 of `prune_overconstrained`): IDENTICAL constraints of lines and points that internal equal
//! distances imply (task C.1nh).
//!
//! The rule returns `false` at once if the EQUAL_DISTANCE count of the global data (+60) is 0. Else:
//!
//! 1. Each internal equal distance of `system_dimension_list` (from the head) whose first bond is not passive gets
//!    `imply_ed_case_19` (0x8c16f0, [`System::imply_ed_case_19`]) on its first bond and then on the pair of it.
//! 2. `imply_ed_constraints_case_21` (0x8c8940, [`System::imply_ed_constraints_case_21`]), always.
//! 3. With a count +60 of more than 1: each such d node gets `imply_ed_case_26` (0x8bffd0,
//!    [`System::imply_ed_case_26`]) on its first bond.
//!
//! The result is the result of step 3 if it is `true`, else the result of the steps 1 and 2.
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lz): the make of the case
//! 19 runs in the seeds 260, 515, and 748, and the make of the case 26 in 427. The case 21 makes no d node.

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::measure::dimension_points::gm_projected_point;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::model::view::{ViewModelMode, view_state};
use crate::system::type_classes::GComp;

impl<F: Application> System<F> {
    /// `DCM2_identities_implied_by_equal_distances` (0x8c9180) for the partition `p` (refer to the module doc). The
    /// result `true` starts the rules of `prune_overconstrained` again. O(d·h·b) in the internal distances, the hes
    /// nodes, and the bonds of the ends.
    ///
    /// # Panics
    ///
    /// As the three cases.
    pub(crate) fn identities_implied_by_equal_distances(&mut self, p: Id<Partition>) -> bool {
        let count = self.partitions[p].global_data.equal_distances;
        if count == 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for d in self.internal_distances_with_active_first_bond(list) {
            let [first, second] = self.d_nodes[d].bonds;
            let a = self.imply_ed_case_19(p, first, list);
            let b = self.imply_ed_case_19(p, second, list);
            result |= a || b;
        }
        result |= self.imply_ed_constraints_case_21(p, list);
        if count > 1 {
            let mut late = false;
            for d in self.internal_distances_with_active_first_bond(list) {
                late |= self.imply_ed_case_26(p, self.d_nodes[d].bonds[0], list);
            }
            if late {
                return true;
            }
        }
        result
    }

    /// The internal equal distances of `list`, from the head, whose first bond is not passive (+52 is not 1). The
    /// original reads the next d node after the cases: the new d nodes go to the head of the list, thus a copy of the
    /// list gives the same walk. O(d).
    fn internal_distances_with_active_first_bond(&self, list: Id<NodeList<DNode>>) -> Vec<Id<DNode>> {
        crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .filter(|&d| self.an_internal_equal_distance(d) && !self.bonds[self.d_nodes[d].bonds[0]].passive)
            .collect()
    }

    /// `true` if the line class (`DCM2_g_node::line_class`, 0xb373e0) of `g` exists and is contradicted. O(1).
    fn line_class_contradicted(&self, g: Id<GNode>) -> bool {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes
            .type_class(g, GComp::LINE, tt)
            .is_some_and(|c| self.type_classes.class(c).includes_contradiction())
    }

    /// The static `imply_ed_case_19(h, list)` (0x8c16f0) of the bond `h` of the internal distance D: the IDENTICAL of
    /// a free line L1 and a line L3 that have the same equal distance to the fixed line L2 on the same side. The result
    /// is `true` after an IDENTICAL. O(h·b) in the hes nodes.
    ///
    /// 1. L1 is the end of `h` and L2 the other end. L1 must be a line that is not fixed (+140 is not 0), and L2 a
    ///    fixed line. A line class (`line_class`) of L1 or L2 must not be contradicted.
    /// 2. For each active hes node E of the equal size of D that is not D (`get_next_hes`): the two ends must be lines
    ///    (L3 at the first bond, L4 at the second), and the line class of L3 must not be contradicted. A contradicted
    ///    line class of L4 stops the walk with the result `false`. If L4 is in the identity class of L2, the bond B of
    ///    E is the first bond. Else, if L3 is in that class, B is the second bond, and L3 and L4 exchange. Else E is
    ///    ignored.
    /// 3. L3 must not be in the identity class of L1, `allowed_implication(L1, L3)` must be `true`, and
    ///    `causes_tc_contradiction(L1, L3, IDENTICAL)` `false`.
    /// 4. The half spaces: if one of D and E has a half space (`DCM2_d_node::half_space_set`), the half spaces s1 of D
    ///    at L2 and s2 of E at L4 (+92 for the first bond, else +96) must both be set, and they must be the same if L2
    ///    and L4 are aligned (`DCM2_geometry::aligned`), else different. Else E is ignored.
    /// 5. Slot 34 of the four geometries (`cache_changed_by_pgm(1025)`) must give `false`: with no position cache of
    ///    the PGM (+384), it gives `false`.
    /// 6. In the view model mode 0 (`DCM2_temp_view_model_mode(0, true)`), with b1, b3, and b2 the base points (slot
    ///    51) of L1, L3, and L2, and d2 the direction of L2 (slot 52 with `(true, true)`): c1 = (b1 − b2) × d2 and
    ///    c3 = (b3 − b2) × d2. If L² (L of the manager globals of L1) is more than c3·c1, E is ignored. Else
    ///    `make_constraint(L1, IDENTICAL, L3, list, null, null, NOT_SPECIFIED, false, true)`, and the result is
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For the half spaces of step 4, for a position cache of the PGM, and for a constraint loop
    /// (`collect_constraint_loops(0)`): task B.4. Also as [`Self::make_identical`].
    pub(crate) fn imply_ed_case_19(&mut self, p: Id<Partition>, h: Id<Bond>, list: Id<NodeList<DNode>>) -> bool {
        let d = self.bonds[h].d_node;
        let l1 = self.bonds[h].g_node;
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        if !line(self, l1) || self.g_nodes[l1].fixed.0 == 0 || self.line_class_contradicted(l1) {
            return false;
        }
        let l2 = self.other_node(h);
        if !line(self, l2) || self.g_nodes[l2].fixed.0 != 0 || self.line_class_contradicted(l2) {
            return false;
        }
        let mut result = false;
        for e in self.active_hes_of(d) {
            if e == d {
                continue;
            }
            let [b_first, b_second] = self.d_nodes[e].bonds;
            let (mut l3, mut l4) = (self.bonds[b_first].g_node, self.bonds[b_second].g_node);
            if !line(self, l3) || self.line_class_contradicted(l3) || !line(self, l4) {
                continue;
            }
            if self.line_class_contradicted(l4) {
                return false;
            }
            if !self.same_identity(l4, l2) {
                if !self.same_identity(l3, l2) {
                    continue;
                }
                std::mem::swap(&mut l3, &mut l4);
            }
            if self.same_identity(l1, l3) || !self.allowed_implication(l1, l3) {
                continue;
            }
            let tt = self.active_tt(p);
            if self.causes_identical_contradiction(l1, l3, tt) {
                continue;
            }
            assert!(
                !self.d_half_space_set(d) && !self.d_half_space_set(e),
                "the half spaces of imply_ed_case_19 (0x8c16f0) come with task B.4"
            );
            assert!(
                [l1, l2, l3, l4]
                    .iter()
                    .all(|&g| self.geometry(g).position_cache.is_none()),
                "cache_changed_by_pgm (slot 34) of imply_ed_case_19 (0x8c16f0) comes with task B.4"
            );
            let state = self.globals.apply_state;
            self.globals.apply_state = view_state(ViewModelMode(0), state, false, 0);
            let view = self.bond_globals().view;
            let b1 = self.bond_geometry(l1).line_base_point(&view);
            let b3 = self.bond_geometry(l3).line_base_point(&view);
            let g2 = self.bond_geometry(l2);
            let b2 = g2.line_base_point(&view);
            let d2 = g2.line_direction(&view, true, true);
            self.globals.apply_state = state;
            let c1 = (b1 - b2).cross(d2);
            let c3 = (b3 - b2).cross(d2);
            let linear = self.globals.resolutions.linear;
            if linear * linear > c3 * c1 {
                continue;
            }
            assert!(
                !self.collect_constraint_loops(p, 0),
                "the constraint loop of imply_ed_case_19 (0x8c16f0) comes with task B.4"
            );
            let _ = self.make_identical(p, l1, l3, list);
            result = true;
        }
        result
    }

    /// `DCM2_d_node::half_space_set()` (0x40e730) of an internal distance: the half space +92 or +96 of its data is
    /// set. The tests of an EQUAL_DISTANCE (the type 13) do not apply. O(1).
    fn d_half_space_set(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d].data.half_spaces != [0, 0]
    }

    /// The static `imply_ed_case_26(h, list)` (0x8bffd0) of the bond `h` of the internal distance D between a line L
    /// and a point P: the IDENTICAL of P and a point Q at the same equal distance from L, with a perpendicular line M
    /// at the same equal distance from P and Q. The result is `true` after an IDENTICAL. O(h·b) in the hes nodes and
    /// the equal distances of P.
    ///
    /// 1. The ends of D are a line L and a point P (in each sequence), else the result is `false`.
    /// 2. For each active hes node E of the equal size of D that is not D: with the first end F and the second end S
    ///    of E, Q is S if F is a line in the identity class of L and S is a point that is not in the class of P. Else Q
    ///    is F if F is a point that is not in the class of P and S is a line in the class of L. Else E is ignored.
    /// 3. If P or Q is not fixed (+140 is not 0): for each bond of `store_all_active_equal_dist(P)`, from the top,
    ///    whose d node G is not D, with M the second end of G (the g node of the pair of its first bond): M must be a
    ///    line perpendicular to L (`DCM2_g_node::perpendicular`), and the first equal distance of Q to the class of M
    ///    (`any_equal_distances(Q, M)`) must have the class number of G.
    /// 4. With p and q the positions of P and Q (slot 50) and the projections (`DCM2_gm_projected_point`) of p and q
    ///    onto L and onto M: u1 and u2 the unit vectors from p and q to their projections onto L, and v1 and v2 those
    ///    onto M. If A (the angular resolution of the manager globals of M) is not more than u1 · u2 and not more than
    ///    v1 · v2: `make_constraint(P, IDENTICAL, Q, list, null, null, NOT_SPECIFIED, false, true)`, the result is
    ///    `true`, and the walk of step 3 stops.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    pub(crate) fn imply_ed_case_26(&mut self, p: Id<Partition>, h: Id<Bond>, list: Id<NodeList<DNode>>) -> bool {
        let d = self.bonds[h].d_node;
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind;
        let (here, there) = (self.bonds[h].g_node, self.other_node(h));
        let (line, point) = match (kind(self, here), kind(self, there)) {
            (GeometryKind::LINE, GeometryKind::POINT) => (here, there),
            (GeometryKind::POINT, GeometryKind::LINE) => (there, here),
            _ => return false,
        };
        let mut result = false;
        for e in self.active_hes_of(d) {
            if e == d {
                continue;
            }
            let [b_first, b_second] = self.d_nodes[e].bonds;
            let (f, s) = (self.bonds[b_first].g_node, self.bonds[b_second].g_node);
            let q = match kind(self, f) {
                GeometryKind::LINE if self.same_identity(f, line) => {
                    if kind(self, s) != GeometryKind::POINT || self.same_identity(s, point) {
                        continue;
                    }
                    s
                }
                GeometryKind::POINT if !self.same_identity(f, point) => {
                    if kind(self, s) != GeometryKind::LINE || !self.same_identity(s, line) {
                        continue;
                    }
                    f
                }
                _ => continue,
            };
            if self.g_nodes[point].fixed.0 == 0 && self.g_nodes[q].fixed.0 == 0 {
                continue;
            }
            let mut stack = Vec::new();
            self.store_all_active_equal_dist(point, None, &mut stack);
            for b in stack.into_iter().rev() {
                let g = self.bonds[b].d_node;
                if g == d {
                    continue;
                }
                let m = self.other_node(self.d_nodes[g].bonds[0]);
                if kind(self, m) != GeometryKind::LINE || !self.perpendicular(m, line) {
                    continue;
                }
                let Some(x) = self.equal_distance_to(q, m) else {
                    continue;
                };
                if self.class_number(x) != self.class_number(g) {
                    continue;
                }
                if self.same_side_of_two_lines(point, q, line, m) {
                    let _ = self.make_identical(p, point, q, list);
                    result = true;
                    break;
                }
            }
        }
        result
    }

    /// Step 4 of [`Self::imply_ed_case_26`]: `true` if the two points `a` and `b` are at the same side of the line
    /// `l` and of the line `m`. O(1).
    fn same_side_of_two_lines(&self, a: Id<GNode>, b: Id<GNode>, l: Id<GNode>, m: Id<GNode>) -> bool {
        let globals = self.bond_globals();
        let view = &globals.view;
        let pa = self.bond_geometry(a).value(view);
        let pb = self.bond_geometry(b).value(view);
        let (gl, gm) = (self.bond_geometry(l), self.bond_geometry(m));
        let project = |v: Vec2, g: &crate::construct::geometry::BondGeometry| gm_projected_point(v, g, &globals).0;
        let (la, lb) = (project(pa, &gl), project(pb, &gl));
        let (ma, mb) = (project(pa, &gm), project(pb, &gm));
        let (u1, u2) = ((la - pa).normalised(), (lb - pb).normalised());
        let (v1, v2) = ((ma - pa).normalised(), (mb - pb).normalised());
        let angular = self.globals.resolutions.angular;
        angular <= u1.dot(u2) && angular <= v1.dot(v2)
    }

    /// The static `imply_ed_constraints_case_21(unknown_list, list, global_data)` (0x8c8940): the IDENTICAL
    /// constraints of two lines L1 and L2 at the same equal distance from a line L, with two points P1 on L1 and P2 on
    /// L2 that are midpoint stars of the same two points on L. The result is `true` after a make. O(n·e²·b²·s²) in the
    /// lines, their equal distances, the COINCIDENT bonds, and the midpoint stars.
    ///
    /// The rule returns `false` at once if the EQUAL_DISTANCE count (+60) or the MIDSTAR_CEN count (+92) of the
    /// global data is 1 or less. Else each line L of the unknown list, from the head, with no flag of
    /// `set_flag_on_identicals` gets the flag with its identicals. With E the stack of
    /// `store_all_active_equal_dist(L)` (read from the top, the last push first) and more than one bond in E:
    ///
    /// 1. For each bond h1 of E of an internal equal distance D1 whose other end L1 is a line, each later bond h2 of E
    ///    of an internal equal distance D2 with the class number of D1, whose other end L2 is a line not in the
    ///    identity class (+144) of L1.
    /// 2. For each point P1 of `store_all_active(L1, COINCIDENT)` (from the top), each star S1 of
    ///    `store_all_active(P1, MIDSTAR_CEN)`, with A = `gact_node(S1)` and O = `goth_node(S1)`: A must be a point,
    ///    A and O must not be in one identity class, and both must be `coincident_to` L. The original tests the type
    ///    of A two times and not the type of O (the disassembly at 0x8c8d8f and 0x8c8dbe), thus the port does too.
    /// 3. For each point P2 of `store_all_active(L2, COINCIDENT)` not in the identity class of P1, each star S2 of
    ///    `store_all_active(P2, MIDSTAR_CEN)` whose two ends are in the identity classes of A and O (in one of the two
    ///    sequences): `make_constraint(P1, IDENTICAL, P2, list, null, null, NOT_SPECIFIED, false, true)` if P1 and P2
    ///    are not in one identity class, then the same for L1 and L2.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    pub(crate) fn imply_ed_constraints_case_21(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.equal_distances <= 1 || data.midstar_centres <= 1 {
            return false;
        }
        let mut flagged = std::collections::HashSet::new();
        let mut result = false;
        for l in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(l).kind != GeometryKind::LINE || flagged.contains(&l) {
                continue;
            }
            self.flag_active_identicals(l, &mut flagged);
            let mut stack = Vec::new();
            self.store_all_active_equal_dist(l, None, &mut stack);
            if stack.len() <= 1 {
                continue;
            }
            // The original reads the stacks of the rule from the index 0, thus from the top (the last push).
            stack.reverse();
            for (i, &h1) in stack.iter().enumerate() {
                let d1 = self.bonds[h1].d_node;
                let l1 = self.other_node(h1);
                if !self.an_internal_equal_distance(d1) || self.geometry(l1).kind != GeometryKind::LINE {
                    continue;
                }
                for &h2 in &stack[i + 1..] {
                    let d2 = self.bonds[h2].d_node;
                    if !self.an_internal_equal_distance(d2) || self.class_number(d1) != self.class_number(d2) {
                        continue;
                    }
                    let l2 = self.other_node(h2);
                    if self.geometry(l2).kind != GeometryKind::LINE || self.same_identity(l1, l2) {
                        continue;
                    }
                    result |= self.case_21_points(p, list, l, l1, l2);
                }
            }
        }
        result
    }

    /// The steps 2 and 3 of [`Self::imply_ed_constraints_case_21`] for the line `l` and the two lines `l1` and `l2`.
    /// The result is `true` after a make. O(b²·s²) in the COINCIDENT bonds and the midpoint stars.
    fn case_21_points(
        &mut self,
        p: Id<Partition>,
        list: Id<NodeList<DNode>>,
        l: Id<GNode>,
        l1: Id<GNode>,
        l2: Id<GNode>,
    ) -> bool {
        let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
        let stack_of = |s: &Self, g: Id<GNode>, kind: ConstraintKind| {
            let mut stack = Vec::new();
            s.store_active_bonds_of_kind(g, kind, None, &mut stack);
            stack.reverse();
            stack
        };
        let mut result = false;
        for a in stack_of(self, l1, ConstraintKind::COINCIDENT) {
            let p1 = self.other_node(a);
            if !point(self, p1) {
                continue;
            }
            for m in stack_of(self, p1, ConstraintKind::MIDSTAR_CEN) {
                let s1 = self.other_node(m);
                let (act, oth) = (self.gact_node(s1), self.goth_node(s1));
                if !point(self, act)
                    || self.same_identity(act, oth)
                    || !self.coincident_to(act, l)
                    || !self.coincident_to(oth, l)
                {
                    continue;
                }
                for b in stack_of(self, l2, ConstraintKind::COINCIDENT) {
                    let p2 = self.other_node(b);
                    if !point(self, p2) || self.same_identity(p2, p1) {
                        continue;
                    }
                    for n in stack_of(self, p2, ConstraintKind::MIDSTAR_CEN) {
                        let s2 = self.other_node(n);
                        let (act2, oth2) = (self.gact_node(s2), self.goth_node(s2));
                        let same = (self.same_identity(act2, act) && self.same_identity(oth2, oth))
                            || (self.same_identity(act2, oth) && self.same_identity(oth2, act));
                        if !same {
                            continue;
                        }
                        if !self.same_identity(p1, p2) {
                            let _ = self.make_identical(p, p1, p2, list);
                            result = true;
                        }
                        if !self.same_identity(l1, l2) {
                            let _ = self.make_identical(p, l1, l2, list);
                            result = true;
                        }
                    }
                }
            }
        }
        result
    }
}
