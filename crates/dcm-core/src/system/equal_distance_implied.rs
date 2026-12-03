//! The rules of `DCM2_constraints_implied_by_equal_distances(unknown_list, system_dimension_list, count)` (0x8d03c0,
//! decompiled line 1283 of `prune_overconstrained`) that the port runs (tasks B.4 and C.1gt).
//!
//! The function runs the rules only if `system_dimension_list` is not empty. With the count 0 (the EQUAL_DISTANCE count
//! of the global data, +60), it runs only `DCM2_imply_ed_tangent_er_circles`. Else it runs each rule of the table, in
//! the sequence of the table, also after a rule that gives `true`. If a rule gives `true`, the result is `true`, else
//! the result of `DCM2_imply_ed_tangent_er_circles`. The port uses the result `false` for each rule with no port.
//!
//! Measured with `gdb` (task C.1gt): a breakpoint on each graph function, with 0x8d03c0 on the stack, in the 167 CAD
//! models of the effect file of task C.1gk (`eff-cad.tsv`, call site 0x645c0b), and the effect files of the COMSOL
//! (261 models) and `wide` (33 models of the first 10,222) profiles. A cell gives the count of the models where the
//! rule makes or prunes a node. A rule with no row acts in no measured model.
//!
//! | Rule | CAD | COMSOL | `wide` | State |
//! |---|---|---|---|---|
//! | `imply_ed_constraints_case_1` (0x8cac90): a PARALLEL | 134 | 224 | 24 | port ([`System::imply_ed_constraints_case_1`]) |
//! | `imply_midpoints_from_equal_distances` (0x8cdbd0): a MIDPOINT | 22 | 30 | 5 | port ([`System::imply_midpoints_from_equal_distances`]) |
//! | `imply_ed_constraints_from_points` (0x8ca690): a COINCIDENT | 8 | 6 | 2 | open |
//! | `imply_ed_case_18` (0x8c0990) | 6 | 4 | 5 | open |
//! | `DCM2_imply_missing_rectangle_edges` (0x8b5a10) | 5 | 2 | 3 | open |
//! | `imply_ed_constraints_case_2` (0x8ce850): a constraint and a prune | 3 | 0 | 0 | port ([`System::imply_ed_constraints_case_2`]) |
//! | `imply_ed_case_9` (0x8c2040) | 1 | 0 | 0 | open |
//! | `imply_ed_case_5` (0x8c4aa0) | 0 | 1 | 0 | open |
//! | `imply_ed_constraints_case_23` (0x8c3510): an IDENTICAL | 0 | 0 | 0 | port ([`System::imply_ed_constraints_case_23`]) |
//!
//! The rules with no act in the measure and no port: `imply_ed_case_3` (0x8c60f0), `_4` (0x8beb60), `_8` (0x8beee0),
//! `_12` (0x8be5a0), `_20` (0x8c0660), and `_25` (0x8c1390), `imply_ed_constraints_case_6` (0x8c7e70), `_14`
//! (0x8c8650), `_22` (0x8c2af0), `_24` (0x8cabc0), `_28` (0x8ca010), `_29` (0x8c9f40), `_31` (0x8c9860), `_32`
//! (0x8c9e90), `_33` (0x8c67c0), and `_34` (0x8cfb20), `DCM2_prune_imply_equal_distance_case_1` (0x8aa2e0), `_2`
//! (0x897700), and `_12` (0x8a8f60), `imply_ed_constraints_from_circles` (0x8cb3f0), `imply_ed_constraints_from_lines`
//! (0x8ca0e0), `imply_tangents_on_offset_profile` (0x8c87e0), `DCM2_imply_equal_distance_rectangle_symmetries`
//! (0x8b4260), `imply_tangents_due_to_concentric_ed_circles` (0x8cf9a0), `DCM2_prune_imply_ed_equilaterals(.., 1)`
//! (0x8b4aa0), and `DCM2_imply_ed_tangent_er_circles` (0x8a69d0). These rules have no named stop (task C.1gt, open).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::branch;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};

/// The double at 0xba0cd8: sin 45°, the cross product of two unit vectors at 45°
const SIN_45: f64 = 0.707_106_781_186_547_5;

impl<F: Application> System<F> {
    /// The part of `DCM2_constraints_implied_by_equal_distances` (0x8d03c0) that the port runs, for the partition
    /// `p`: the result `true` starts the rules of `prune_overconstrained` again. O(n·b²) in the points of the unknown
    /// list and their DISTANCE bonds.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_constraints_case_1`], [`Self::imply_ed_constraints_case_2`], and
    /// [`Self::imply_ed_constraints_case_23`].
    pub(crate) fn constraints_implied_by_equal_distances(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        if nodes_of(&self.d_nodes, &self.d_lists, list).is_empty()
            || self.partitions[p].global_data.equal_distances == 0
        {
            return false;
        }
        let case_1 = self.imply_ed_constraints_case_1(p);
        let case_2 = self.imply_ed_constraints_case_2(p);
        let case_23 = self.imply_ed_constraints_case_23(p);
        let midpoints = self.imply_midpoints_from_equal_distances(p);
        case_1 || case_2 || case_23 || midpoints
    }

    /// The static `imply_ed_constraints_case_23(unknown_list, system_dimension_list, count, global data)` (0x8c3510):
    /// an IDENTICAL of a point and the two other ends of two perpendicular equal distances whose third side has a
    /// fixed direction that is not at 45°. O(n·b²) in the points of the unknown list and their DISTANCE bonds.
    ///
    /// With a count (the EQUAL_DISTANCE count of the global data, +60) of 0 or less, the result is `false`. Else each
    /// point G of the unknown list from its head, with no flag (a flag on the identicals of each such point):
    ///
    /// 1. S is the active DISTANCE stack of G (`store_all_active(0)`). With two bonds or more, each bond i of S from
    ///    the top: its d node must be an internal equal distance, its other node Q a point, a line L1 must go through
    ///    G and Q (`line_through_points(Q, null, null, true)`), and L1 must have a fixed direction u
    ///    (`DCM2_g_node::fixed_direction`, which reads the geometry of the fixed line).
    /// 2. Then the first bond j after i in S: an internal equal distance of the class number of i, to a point R
    ///    whose identity class (+144) is 0 or less, or is not the class of Q. A line L2 through G and R must be
    ///    perpendicular to L1, a line L3 through Q and R must have a fixed direction v, and the angular resolution must
    ///    not be more than `||u * v| − sin 45°|` (`comisd` with `ja` to the next j, thus a NaN acts).
    /// 3. For such a j: if G and Q have the same identity class (more than 0), only R gets an IDENTICAL to G, and only
    ///    if R has another class. Else Q gets an IDENTICAL to G (`make_constraint` of the type 8 in
    ///    `system_dimension_list`), and then R, if R does not have the class of G after the first IDENTICAL.
    ///
    /// The result is `true` if the rule makes an IDENTICAL.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`] and [`Self::class_number`].
    pub(crate) fn imply_ed_constraints_case_23(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_distances <= 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::POINT || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, &mut stack);
            stack.reverse();
            if stack.len() > 1 && self.case_23_point(p, g, &stack, list) {
                result = true;
            }
        }
        result
    }

    /// The bonds i of step 1 of [`Self::imply_ed_constraints_case_23`] for the point `g` and its DISTANCE stack
    /// `stack` (from the top), with the acts of step 3. The result is the result of the point. O(b²) in the stack.
    fn case_23_point(&mut self, p: Id<Partition>, g: Id<GNode>, stack: &[Id<Bond>], list: Id<NodeList<DNode>>) -> bool {
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let mut acted = false;
        for (i, &hi) in stack.iter().enumerate() {
            let di = self.bonds[hi].d_node;
            if !self.an_internal_equal_distance(di) {
                continue;
            }
            let q = self.other_node(hi);
            if self.geometry(q).kind != GeometryKind::POINT {
                continue;
            }
            let Some(l1) = self.line_through_points(g, q) else {
                continue;
            };
            let Some(u) = self.fixed_direction(l1) else {
                continue;
            };
            let Some(r) = self.case_23_partner(g, q, (di, l1, u), &stack[i + 1..]) else {
                continue;
            };
            let cg = class(self, g);
            if cg > 0 && cg == class(self, q) {
                if class(self, r) != cg {
                    self.make_identical(p, g, r, list);
                    acted = true;
                }
                continue;
            }
            self.make_identical(p, g, q, list);
            let cg = class(self, g);
            if cg <= 0 || class(self, r) != cg {
                self.make_identical(p, g, r, list);
            }
            acted = true;
        }
        acted
    }

    /// Step 2 of [`Self::imply_ed_constraints_case_23`]: the point R of the first bond of `rest` that acts with the
    /// bond i (its d node `di`, the line L1 through G and Q, and the fixed direction u of L1). O(b) in `rest`.
    fn case_23_partner(
        &self,
        g: Id<GNode>,
        q: Id<GNode>,
        (di, l1, u): (Id<DNode>, Id<GNode>, Vec2),
        rest: &[Id<Bond>],
    ) -> Option<Id<GNode>> {
        let angular = self.globals.resolutions.angular;
        let number = self.class_number(di);
        rest.iter()
            .map(|&hj| (self.bonds[hj].d_node, self.other_node(hj)))
            .find_map(|(dj, r)| {
                if !self.an_internal_equal_distance(dj) || self.class_number(dj) != number {
                    return None;
                }
                let cr = self.g_nodes[r].identity_class;
                if self.geometry(r).kind != GeometryKind::POINT || (cr > 0 && cr == self.g_nodes[q].identity_class) {
                    return None;
                }
                let l2 = self.line_through_points(g, r)?;
                if !self.perpendicular(l2, l1) {
                    return None;
                }
                let l3 = self.line_through_points(q, r)?;
                let v = self.fixed_direction(l3)?;
                branch::jbe(angular, (u.cross(v).abs() - SIN_45).abs()).then_some(r)
            })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The points G = (0, 0), Q = (2, 0), and R = (0, 2), with the equal distance of (G, Q) and (G, R). The line L1
    /// (5) goes through G and Q, L2 (6) through G and R, and L3 (7) through Q and R with the direction `third`. L1 and
    /// L3 are fixed, and L2 is perpendicular to L1 (the parallel classes 3 and −3). The result has the g nodes G, Q,
    /// R, L1, L2, and L3.
    fn right_angle(third: [f64; 2]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([2.0, 0.0]),
            Shape::Point([0.0, 2.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [0.0, 1.0]),
            Shape::Line([2.0, 0.0], third),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=6).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (ad, point, line) in [(20, 0, 3), (21, 1, 3), (22, 0, 4), (23, 2, 4), (24, 1, 5), (25, 2, 5)] {
            s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
            let c = s.add_d(AppPtr::from_addr(ad), g[point], g[line]).expect("a COINCIDENT");
            s.activate(c);
        }
        s.app.dimensions.insert(30, (DType::EqualDistance, 0.0));
        s.add_d4(AppPtr::from_addr(30), g[0], g[1], g[0], g[2])
            .expect("the equal distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.partitions[main].global_data.equal_distances = 1;
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        s.g_nodes[g[3]].classes[0] = 3;
        s.g_nodes[g[4]].classes[0] = -3;
        s.g_nodes[g[5]].classes[0] = 4;
        s.fix(g[3]);
        s.fix(g[5]);
        (s, g)
    }

    /// The number of active bonds of the point `g` to a d node of the type `kind`.
    fn count(s: &System<TestApp>, g: Id<GNode>, kind: ConstraintKind) -> usize {
        let mut stack = Vec::new();
        s.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.len()
    }

    #[test]
    fn a_third_side_at_45_degrees_makes_no_identical() {
        let (mut s, g) = right_angle([-1.0, 1.0]);
        let main = s.main;
        assert_eq!(
            count(&s, g[0], ConstraintKind::DISTANCE),
            2,
            "the two internal equal distances of G"
        );
        let before = count(&s, g[0], ConstraintKind::COINCIDENT);
        assert!(!s.imply_ed_constraints_case_23(main));
        assert_eq!(count(&s, g[0], ConstraintKind::COINCIDENT), before);
    }

    #[test]
    fn a_third_side_that_is_not_at_45_degrees_makes_the_two_identicals() {
        let (mut s, g) = right_angle([-1.0, 2.0]);
        let main = s.main;
        let d_nodes = s.d_nodes.len();
        assert!(s.imply_ed_constraints_case_23(main));
        assert_eq!(
            s.d_nodes.len(),
            d_nodes + 2,
            "an IDENTICAL of G and Q, and one of G and R"
        );
        let class = |x: Id<GNode>| s.g_nodes[x].identity_class;
        assert_eq!([class(g[1]), class(g[2])], [class(g[0]); 2]);
    }

    #[test]
    fn no_equal_distance_count_gives_false() {
        let (mut s, _) = right_angle([-1.0, 2.0]);
        let main = s.main;
        s.partitions[main].global_data.equal_distances = 0;
        assert!(!s.imply_ed_constraints_case_23(main));
    }
}
