//! `DCM2_prune_identical_equal_distances(unknown_list, global data)` (0x8c59b0, decompiled line 684 of
//! `prune_overconstrained`, 0x644410) with `DCM2_prune_equal_distance_case_2` (0x87e600): the prune of the second of
//! two internal equal distances on the same pair of positions.
//!
//! # The measured path of the `wide` seed 34
//!
//! Measured with `gdb` on the original: the rule acts in each prune from the step that adds the DISTANCE_SIZE_VALUE.
//! A point has two active internal equal distances to two points of one identity class: one of the EQUAL_DISTANCE and
//! one of the DISTANCE_SIZE_VALUE. `equal_dist_roots_match` (0x418650) and `half_spaces_match` (0x87e480) give `true`,
//! and `causes_tc_contradiction` (0x5e6ac0) gives `false`. The two equal sizes have the classes (+544) 2 and 3, thus
//! slot 368 of the second equal size (`DCM2_equal_dist::make_equal`, 0x487b40) merges them. Then
//! `DCM2_d_node::prune(14)` (0x4145f0) of the second internal distance.
//!
//! The module `equal_merge` has the port of `make_equal`.
//!
//! The path of `make_equal`, measured with `gdb` in the wide models of the seeds 19930, 14547, 1508, 18878, and 6166
//! (each call of each prune): `calculate_relative_measuring_definition` gives 1 for the first hes node and 2 for the
//! second one, thus `relative_measuring_definition` gives 0, with the sign 0 and no d node. Slot 149 of the argument
//! E_i gives null. Thus `make_equal` moves each hes node of E_i to the list +528 of E_j (and the equal size +336 of
//! its EQUAL_DISTANCE from E_i to E_j), and then erases E_i (slot 21, `DCM2_equal_dist::erase`, 0x488f50). The
//! result is null.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::equivalent::full_component;
use crate::system::{Partition, System};

/// `DCM_HALF_SPACE_NOT_SPECIFIED`: the raw half space 0 of the dimension data (+92 and +96).
const HALF_SPACE_NOT_SPECIFIED: i32 = 0;

/// The stop of a path that the port does not have.
#[track_caller]
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} (0x{address:x}) of DCM2_prune_identical_equal_distances (0x8c59b0) comes with task {task}")
}

/// The geometry types of the rule and of `DCM2_prune_equal_distance_case_2`: a point, a line, a circle (0 thru 2), or
/// a fixed radius circle (12). The compare of the original is unsigned.
fn rule_type(kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t <= 2) || kind.0 == 12
}

impl<F: Application> System<F> {
    /// `DCM2_prune_identical_equal_distances(unknown_list, global data)` (0x8c59b0) of the partition `p`. The result is
    /// `true` if `DCM2_prune_equal_distance_case_2` pruned a d node. O(n·h²) in the nodes of the unknown list and
    /// their internal equal distances.
    ///
    /// With an EQUAL_DISTANCE count (+60) of 0, the result is `false`. Else each node of the unknown list from its
    /// head with no flag: a point, a line, a circle, or a fixed radius circle gets
    /// [`Self::prune_equal_distance_case_2`]. Then each node gets the flag on its identicals
    /// (`set_flag_on_identicals(flag, null, null, false)`, 0x5efc50).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_equal_distance_case_2`].
    pub(crate) fn prune_identical_equal_distances(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_distances == 0 {
            return false;
        }
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            // `make_equal` erases an equal size of the list: the walk of the original does not get to it.
            if !self.g_nodes.contains(g) || flagged.contains(&g) {
                continue;
            }
            if rule_type(self.geometry(g).kind) {
                result |= self.prune_equal_distance_case_2(p, g) > 0;
            }
            self.flag_active_identicals(g, &mut flagged);
        }
        result
    }

    /// `DCM2_prune_equal_distance_case_2(g)` (0x87e600): the count of the pruned internal equal distances of `g`.
    /// O(h²·(n + b)) in the internal equal distances of `g` and the walks of the tests.
    ///
    /// S is the stack of `store_all_active_equal_dist(null)` (0x5ead50), read from index 0 of its top pointer: the
    /// last push comes first (each push writes below the top pointer +1032). With
    /// fewer than two bonds, the count is 0. For each bond i of S that is active (+52 is not 1), with a point, a line,
    /// or a circle A at the other end, and for each later bond j of S that is active, with B at its other end:
    ///
    /// 1. A and B must have the same identity class (+144), and the class must be more than 0.
    /// 2. `equal_dist_roots_match(d_i, d_j)` ([`Self::equal_dist_roots_match`]) and `half_spaces_match(i, j, false)`
    ///    ([`Self::half_spaces_match`]) must give `true`.
    /// 3. With E_i and E_j the equal sizes of the two d nodes (slot 77): one of the two must be movable (slot 94,
    ///    `unmovable(null)`), no type class of the two may include a contradiction, and
    ///    `causes_tc_contradiction(E_i, E_j, IDENTICAL)` must give `false`.
    /// 4. Two equal sizes of different classes (+544) get slot 368 of E_j: `DCM2_equal_dist::make_equal(E_i, d_i,
    ///    d_j)` (0x487b40, [`Self::equal_dist_make_equal`]). E_i goes into E_j.
    /// 5. `DCM2_d_node::prune(14)` (slot 58) of d_j. A d node that is not an internal equal distance then gets
    ///    `DCM2_prune_repeated_constraint(d_j, null, null, false, false)` (0x8e70d0) and
    ///    `DCM2_prune_repeated_equal_distance(d_j, null, false)` (0x8e63f0).
    /// 6. With no implied d node and `collect_constraint_loops(0)`: a `DCM2_constraint_loop`
    ///    ("prune_equal_distance_case_2") with d_i, d_j, `add_path` from the node of i to the node of j with the
    ///    component of i (`applies_to`), and `add_path` from A to B with the component of the pair of i. The count
    ///    increases by 1. An implied d node of step 4 (the IDENTICAL of a size of the application) gets the loop
    ///    "imply_(prune_)equal_distance_case_2" with the same members and the implied d node, before step 5.
    ///
    /// # Panics
    ///
    /// As [`Self::equal_dist_make_equal`], [`Self::equal_dist_roots_match`], [`Self::half_spaces_match`], and the type
    /// class readers.
    pub(crate) fn prune_equal_distance_case_2(&mut self, p: Id<Partition>, g: Id<GNode>) -> i32 {
        if !rule_type(self.geometry(g).kind) {
            return 0;
        }
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(g, None, &mut stack);
        // The stack grows down: index 0 of the read (the top pointer) is the last push.
        stack.reverse();
        if stack.len() <= 1 {
            return 0;
        }
        let mut count = 0;
        for (i, &hi) in stack.iter().enumerate() {
            if self.bonds[hi].passive {
                continue;
            }
            let a = self.other_node(hi);
            if !rule_type(self.geometry(a).kind) {
                continue;
            }
            for &hj in &stack[i + 1..] {
                if self.bonds[hj].passive {
                    continue;
                }
                let b = self.other_node(hj);
                let class = self.g_nodes[b].identity_class;
                if class <= 0 || class != self.g_nodes[a].identity_class {
                    continue;
                }
                if self.case_2_prunes(p, hi, hj) {
                    count += 1;
                }
            }
        }
        count
    }

    /// The steps 2 thru 6 of [`Self::prune_equal_distance_case_2`] for the bonds `hi` and `hj`. The result is `true` if
    /// the d node of `hj` is pruned. O(n + b) for the walks of the tests and of the loop paths.
    fn case_2_prunes(&mut self, p: Id<Partition>, hi: Id<Bond>, hj: Id<Bond>) -> bool {
        let (di, dj) = (self.bonds[hi].d_node, self.bonds[hj].d_node);
        if !self.equal_dist_roots_match(di, dj) || !self.half_spaces_match(hi, hj, false) {
            return false;
        }
        let size = |s: &Self, d: Id<DNode>| {
            s.equal_size_of_d(d)
                .expect("an internal equal distance has its equal size (slot 77)")
        };
        let (ei, ej) = (size(self, di), size(self, dj));
        if self.unmovable(ei) && self.unmovable(ej) {
            return false;
        }
        let tt = self.active_tt(p);
        if self.size_class_contradicted(ei, tt) || self.size_class_contradicted(ej, tt) {
            return false;
        }
        if self.causes_identical_contradiction(ei, ej, tt) {
            return false;
        }
        let implied = if self.equal_size(ei).class == self.equal_size(ej).class {
            None
        } else {
            self.equal_dist_make_equal(ej, ei, Some(di), Some(dj))
        };
        if let Some(x) = implied
            && self.collect_constraint_loops(p, 0)
        {
            // The loop "imply_(prune_)equal_distance_case_2" with the implied d node (`add_implied`).
            let mut members = self.case_2_loop_members(hi, hj);
            members.push(x);
            self.partitions[p].plan.zero_triangle_loops.push(members);
        }
        let _ = self.prune_d_node(dj, NodeStatus::Pruned);
        if !self.an_internal_equal_distance(dj) {
            let _ = self.prune_repeated_constraint_with(dj, None, false, false);
            self.prune_repeated_equal_distance_with_hits(dj, &[]);
        }
        if implied.is_none() && self.collect_constraint_loops(p, 0) {
            let members = self.case_2_loop_members(hi, hj);
            self.partitions[p].plan.zero_triangle_loops.push(members);
        }
        true
    }

    /// The members of the loop of `DCM2_prune_equal_distance_case_2` (0x87e600) for the bonds `hi` and `hj`: d_i,
    /// d_j, `add_path` from the node of i to the node of j with the component of i (`applies_to`), and `add_path`
    /// from A to B with the component of the pair of i. O(n + b) for the walks.
    fn case_2_loop_members(&self, hi: Id<Bond>, hj: Id<Bond>) -> Vec<Id<DNode>> {
        let (di, dj) = (self.bonds[hi].d_node, self.bonds[hj].d_node);
        let pair = self.bonds[hi].pair.expect("a bond of a d node has a pair");
        let mut members = vec![di, dj];
        members.extend(self.equivalence_path(self.bonds[hi].g_node, self.bonds[hj].g_node, self.applies_to(hi)));
        members.extend(self.equivalence_path(self.other_node(hi), self.other_node(hj), self.applies_to(pair)));
        members
    }

    /// `DCM2_g_node::type_class(this)` (0xb39120) of the equal size `e` with `includes_contradiction` (0xb32910): the
    /// class of the full component of the geometry type (`g_comp`) in the types tables `tt`. O(1).
    ///
    /// # Panics
    ///
    /// If the types tables are not complete ([`crate::system::type_classes::TypeClasses::type_class`]).
    fn size_class_contradicted(&self, e: Id<GNode>, tt: u8) -> bool {
        let comp = full_component(self.geometry(e).kind);
        self.type_classes
            .type_class(e, comp, tt)
            .is_some_and(|c| self.type_classes.class(c).includes_contradiction())
    }

    /// `DCM2_d_node_util::equal_dist_roots_match(d1, d2)` (0x418650): `true` if the two internal equal distances `d1`
    /// and `d2` measure the same pair of positions with the same circle roots. O(b) in the CONCENTRIC bonds of the
    /// concentric test.
    ///
    /// With (A1, B1) the ends of `d1` (the node of the first bond and of its pair) and (A2, B2) the ends of `d2`, two
    /// nodes are at one position if they are the same node or have the same identity class (+144) that is more than
    /// 0. If A1 is at the position of A2 and B1 at the position of B2, the roots of the two d nodes
    /// (`dm_circle_root(0)` and `dm_circle_root(1)`) must be the same. If A1 is at the position of B2 and B1 at the
    /// position of A2, the roots must be the same with the two ends exchanged. The decompiled code tests these cases
    /// in its own sequence: refer to the comments in the body.
    ///
    /// Else, if A1 and B1 are concentric (`are_concentric`, 0x416fa0), a circle and a point (in one of the two orders)
    /// give `true`. Two circles read the help points.
    ///
    /// # Panics
    ///
    /// For two concentric circles with help points (`concentric_hps`, 0x4170b0, task B.4), and as
    /// [`Self::dm_circle_root`].
    pub(crate) fn equal_dist_roots_match(&self, d1: Id<DNode>, d2: Id<DNode>) -> bool {
        let ends = |d: Id<DNode>| {
            let [h1, h2] = self.d_nodes[d].bonds;
            (self.bonds[h1].g_node, self.bonds[h2].g_node)
        };
        let ((v3, v4), (v6, v7)) = (ends(d1), ends(d2));
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |a: Id<GNode>, b: Id<GNode>| a == b || (class(a) > 0 && class(a) == class(b));
        // `straight`: A1 ~ A2 and B1 ~ B2 (LABEL_22). `crossed`: A1 ~ B2 and B1 ~ A2 (LABEL_10). The original goes to
        // LABEL_14 if A1 ~ A2. There, with v10 = B1 ~ B2: if A1 ~ B2 and B1 ~ A2 too, v10 selects the straight compare
        // (and the crossed compare after it, through LABEL_23 only for the concentric test). Else v10 must be true
        // for the straight compare. If A1 is not at the position of A2, A1 ~ B2 and B1 ~ A2 give the crossed compare.
        let roots = |d: Id<DNode>| (self.dm_circle_root(d, false), self.dm_circle_root(d, true));
        let roots_match = if same(v3, v6) {
            let straight = same(v4, v7);
            if same(v3, v7) && same(v4, v6) {
                let ((r1, r2), (r3, r4)) = (roots(d1), roots(d2));
                if straight {
                    r4 == r2 && r3 == r1
                } else {
                    r2 == r3 && r1 == r4
                }
            } else if straight {
                let ((r1, r2), (r3, r4)) = (roots(d1), roots(d2));
                r4 == r2 && r3 == r1
            } else {
                return false;
            }
        } else if same(v3, v7) && same(v4, v6) {
            let ((r1, r2), (r3, r4)) = (roots(d1), roots(d2));
            r2 == r3 && r1 == r4
        } else {
            return false;
        };
        if roots_match {
            return true;
        }
        self.concentric_roots_match(d1, d2, v3, v4)
    }

    /// LABEL_23 of `equal_dist_roots_match` (0x418650): the concentric test of the ends `a` and `b` of `d1`. O(b).
    ///
    /// # Panics
    ///
    /// For two circles with help points (`concentric_hps`, 0x4170b0, task B.4).
    fn concentric_roots_match(&self, d1: Id<DNode>, d2: Id<DNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        if !self.are_concentric(a, b) {
            return false;
        }
        let circle = |k: GeometryKind| matches!(k.0, 2 | 12);
        let (ta, tb) = (self.geometry(a).kind, self.geometry(b).kind);
        if circle(ta) && tb == GeometryKind::POINT {
            return true;
        }
        if !circle(tb) {
            return false;
        }
        if ta == GeometryKind::POINT {
            return true;
        }
        if !circle(ta) {
            return false;
        }
        // `help_point_available(true)` reads the end +32 (index 0), and `false` the end +40 (index 1).
        let [first1, second1] = self.d_nodes[d1].data.help_points;
        let [first2, second2] = self.d_nodes[d2].data.help_points;
        let both1 = first1 && second1;
        let both2 = first2 && second2;
        let none1 = !first1 && !second1;
        let none2 = !first2 && !second2;
        if (!both1 && both2 && none1) || (both1 && none2) {
            not_in_slice(
                "concentric_hps of two concentric circles in equal_dist_roots_match",
                0x41_70b0,
                "B.4",
            );
        }
        false
    }

    /// `are_concentric(a, b)` (0x416fa0): with a concentric class (+152) of `a` that is not 0, `true` if `b` has the
    /// same class. Else `true` if the other end of an active CONCENTRIC of `a` (`store_all_active(CONCENTRIC)`) is `b` or
    /// has the identity class (+144) of `b`, if that class is more than 0. O(b) in the active bonds of `a`.
    fn are_concentric(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[1];
        if class != 0 {
            return self.g_nodes[b].classes[1] == class;
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(a, crate::model::kinds::ConstraintKind::CONCENTRIC, None, &mut stack);
        let identity = self.g_nodes[b].identity_class;
        stack.iter().any(|&h| {
            let other = self.other_node(h);
            other == b || (self.g_nodes[other].identity_class > 0 && self.g_nodes[other].identity_class == identity)
        })
    }

    /// `half_spaces_match(h1, h2, ends_only)` (0x87e480): `true` if the half spaces of the d nodes of the two bonds
    /// agree. O(1) for the slice.
    ///
    /// With no half space on the two d nodes (`DCM2_d_node::half_space_set`, 0x40e730: +92 or +96 of the dimension
    /// data, or slots 319 and 320 of an EQUAL_DISTANCE), the result is `true`. Else the half space of the node of each
    /// bond and of the other end come from the dimension data, exchanged if the node of the bond is not the end of the
    /// first bond of its d node. Then `half_spaces_ends_match` (0x87e2a0) of the two nodes of the bonds, and without
    /// `ends_only`, of the two other ends.
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node (slots 319 and 320), and as [`Self::half_spaces_ends_match`].
    pub(crate) fn half_spaces_match(&self, h1: Id<Bond>, h2: Id<Bond>, ends_only: bool) -> bool {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let set = |d: Id<DNode>| {
            if self.d_nodes[d].data.half_spaces != [0, 0] {
                return true;
            }
            if self.d_nodes[d].kind.0 == 13 {
                not_in_slice(
                    "the half spaces 3 and 4 (slots 319 and 320) in half_space_set",
                    0x40_e730,
                    "B.4",
                );
            }
            false
        };
        if !set(d1) && !set(d2) {
            return true;
        }
        // The half spaces of the node of the bond and of the other end: +92 and +96, exchanged if the node of the bond
        // is not the node of the first bond of the d node.
        let sides = |h: Id<Bond>| {
            let d = self.bonds[h].d_node;
            let [first, second] = self.d_nodes[d].data.half_spaces;
            if self.bonds[self.d_nodes[d].bonds[0]].g_node == self.bonds[h].g_node {
                (first, second)
            } else {
                (second, first)
            }
        };
        let ((own1, other1), (own2, other2)) = (sides(h1), sides(h2));
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if !self.half_spaces_ends_match(g1, g2, own1, own2) {
            return false;
        }
        ends_only || self.half_spaces_ends_match(self.other_node(h1), self.other_node(h2), other1, other2)
    }

    /// `half_spaces_ends_match(a, b, s, t)` (0x87e2a0): `true` if one of the two half spaces is not specified. Then for
    /// the same node, or a node `a` that is not a line, the two half spaces must be the same. O(1).
    ///
    /// # Panics
    ///
    /// For two different lines with two specified half spaces: the path of `parallel_alignment_sign` and
    /// `stack_d_nodes_on_path` (task B.4).
    fn half_spaces_ends_match(&self, a: Id<GNode>, b: Id<GNode>, s: i32, t: i32) -> bool {
        if s == HALF_SPACE_NOT_SPECIFIED || t == HALF_SPACE_NOT_SPECIFIED {
            return true;
        }
        if a == b || self.geometry(a).kind != GeometryKind::LINE {
            return s == t;
        }
        not_in_slice(
            "the parallel alignment of two lines in half_spaces_ends_match",
            0x87_e2a0,
            "B.4",
        )
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn the_rule_types_are_the_points_lines_circles_and_fixed_radius_circles() {
        let types: Vec<i32> = (-1..=13).filter(|&t| rule_type(GeometryKind(t))).collect();
        assert_eq!(types, [0, 1, 2, 12]);
    }

    /// Two DISTANCE d nodes of the points 1 and 2, in the two orders, and a third DISTANCE of the points 1 and 3.
    fn three_distances() -> (System<TestApp>, [Id<DNode>; 3], [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 0.0])),
            (3, Shape::Point([0.0, 4.0])),
        ]);
        app.dimensions.extend([
            (4, (DType::Distance, 3.0)),
            (5, (DType::Distance, 3.0)),
            (6, (DType::Distance, 4.0)),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let d = [
            s.add_d(AppPtr::from_addr(4), g[0], g[1]).expect("a distance"),
            s.add_d(AppPtr::from_addr(5), g[1], g[0]).expect("a distance"),
            s.add_d(AppPtr::from_addr(6), g[0], g[2]).expect("a distance"),
        ];
        (s, d, g)
    }

    #[test]
    fn the_roots_of_two_points_match_on_the_same_pair_in_the_two_orders() {
        let (mut s, d, g) = three_distances();
        assert!(s.equal_dist_roots_match(d[0], d[1]));
        assert!(s.equal_dist_roots_match(d[1], d[0]));
        // The point 3 is not at the position of the point 2.
        assert!(!s.equal_dist_roots_match(d[0], d[2]));
        // The same identity class puts the two points at one position.
        s.g_nodes[g[1]].identity_class = 7;
        s.g_nodes[g[2]].identity_class = 7;
        assert!(s.equal_dist_roots_match(d[0], d[2]));
    }

    #[test]
    fn half_spaces_match_with_no_half_space_and_for_the_same_half_space_of_a_point() {
        let (mut s, d, _) = three_distances();
        let bond = |s: &System<TestApp>, d: Id<DNode>| s.d_nodes[d].bonds[0];
        let (h1, h3) = (bond(&s, d[0]), bond(&s, d[2]));
        assert!(s.half_spaces_match(h1, h3, false));
        // A half space on one end only: the other end is not specified, thus the ends match.
        s.d_nodes[d[0]].data.half_spaces = [1, 0];
        assert!(s.half_spaces_match(h1, h3, false));
        s.d_nodes[d[2]].data.half_spaces = [2, 0];
        assert!(!s.half_spaces_match(h1, h3, false));
        s.d_nodes[d[2]].data.half_spaces = [1, 0];
        assert!(s.half_spaces_match(h1, h3, false));
    }

    #[test]
    fn no_equal_distance_gives_false() {
        let (mut s, _, g) = three_distances();
        let p = s.partition_of(g[0]);
        assert_eq!(s.partitions[p].global_data.equal_distances, 0);
        assert!(!s.prune_identical_equal_distances(p));
        // A point with no internal equal distance has an empty stack.
        assert_eq!(s.prune_equal_distance_case_2(p, g[0]), 0);
    }
}
