//! `DCM2_pattern_implies_angle(unknown_list, system_dimension_list, patterned)` (0x7e5ba0, decompiled line 873 of
//! `prune_overconstrained`, 0x644410): a PARALLEL of the goth of a linear pattern star and the reference of the
//! pattern, and the angle rules of the circular patterns.
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lz): the result is `true`
//! in 6 scenarios. The make of `pattern_implies_parallel` (0x7d6dfe) runs in the seed 705, and the makes of
//! `imply_angles_from_closed_circular` (0x7d7039, 0x7d719a) in the seeds 87, 124, 255, 408, and 792. The makes of
//! `pattern_imply_prune_angle_case_one` (0x7e578d, 0x7e580f) do not run.
//!
//! Measured with `gdb` in the seed 87 (task C.1mf): the count +540 is 4 from the seventh prune, and the second call
//! (without `first`) makes a PERPENDICULAR of two lines in 9 prunes, each with m = −1 (r = 3 = 3h), the sign 1, and
//! the circle roots 4 and 4 after the make.

use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::measure::roots::LineRoot;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode, RNode, VNode};
use crate::system::{Partition, System};

/// The type 42: a star d node of a pattern star.
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// `DCM_ALIGNMENT_ALIGN`
const ALIGN: i32 = 2;
/// `DCM_ALIGNMENT_ANTI_ALIGN`
const ANTI_ALIGN: i32 = 3;
/// `DCM_ALIGNMENT_CLOCKWISE`
const CLOCKWISE: i32 = 4;
/// `DCM_ALIGNMENT_ANTICLOCKWISE`
const ANTICLOCKWISE: i32 = 5;

impl<F: Application> System<F> {
    /// `DCM2_pattern_implies_angle(unknown_list, system_dimension_list, patterned)` (0x7e5ba0) of the partition `p`.
    /// The result is `true` if the rule makes a d node. O(n · b²) for n nodes with b bonds.
    ///
    /// The rule returns `false` if the PATTERNED count (global data +80) is 0. Each node of the unknown list, from the
    /// head:
    ///
    /// - A linear pattern node (slot 137) gets [`Self::pattern_implies_parallel`].
    /// - A circular pattern node (slot 138) with the count +540 at 0 gets `pattern_imply_prune_angle_case_one`
    ///   (0x7e4f00, [`Self::pattern_imply_prune_angle_case_one`]), and with a count gets
    ///   [`Self::imply_angles_from_closed_circular`] two times, first with `true`. The original calls the second time
    ///   also after a result `true`, thus the result is the OR of the two calls.
    ///
    /// # Panics
    ///
    /// As [`Self::pattern_implies_parallel`], [`Self::pattern_imply_prune_angle_case_one`], and
    /// [`Self::imply_angles_from_closed_circular`].
    pub(crate) fn pattern_implies_angle(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            match self.geometry(g).kind {
                GeometryKind::LINEAR_PATTERN => result |= self.pattern_implies_parallel(p, g, list),
                GeometryKind::CIRCULAR_PATTERN => {
                    let count = self.g_nodes[g].pattern.as_ref().map_or(0, |data| data.int_540);
                    if count == 0 {
                        result |= self.pattern_imply_prune_angle_case_one(g, Some(list));
                    } else {
                        let first = self.imply_angles_from_closed_circular(p, g, list, true);
                        let second = self.imply_angles_from_closed_circular(p, g, list, false);
                        result |= first | second;
                    }
                }
                _ => {}
            }
        }
        result
    }

    /// `imply_angles_from_closed_circular(C, D, first)` (0x7d6e40) of the closed circular pattern node `c` with the
    /// count n (+540) and the system dimension list D. The result is `true` if the function makes a d node. O(t²) for
    /// the t nodes of the tree.
    ///
    /// With `first`, n must be even and h = n / 2. Else n must be a multiple of 4 and h = n / 4. Then the tree of the
    /// angular geometries of the stars ([`Self::closed_circular_angle_tree`]). For each tree node A from the head, and
    /// for each tree node B after A while `mult(A, B, &m, &s)` gives `true` ([`Self::tree_mult_signed`]; the first
    /// `false` stops the walk of B):
    ///
    /// 1. A and B must be neither parallel nor perpendicular (the class +148), and `allowed_implication(A, B)` must be
    ///    `true`. r = m mod n, in [0, n).
    /// 2. With `first`, r must be 0 or h: `make_constraint(A, PARALLEL, B, D, null, null, NOT_SPECIFIED, false,
    ///    true)`. If s is not 0 and the direction of A (slot 172) is perpendicular to B (`DCM2_perpendicular`,
    ///    0x5bffe0), s changes sign for r = h, and the circle root of the PARALLEL (+244) gets
    ///    `DCM2_dm_change_line_line_root_alignment` with ALIGN (2) for s > 0, else ANTI_ALIGN (3).
    /// 3. Without `first`, r must be h or 3h: the PERPENDICULAR in the same way. If s is not 0 and the direction of A
    ///    is parallel to B (`DCM2_parallel`, 0x5c0030), s changes sign for r = 3h and for a pattern whose sense is
    ///    negative (slot 103, `sense_determined_negative`), and the alignment is CLOCKWISE (4), or ANTICLOCKWISE (5)
    ///    for s > 0.
    /// 4. The new root goes to `set_circle_root(root, true, 0)` (0x405b40). Then `add_dependency_to_r_node`
    ///    ([`Self::add_dependency_to_r_node`]), and the result is `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::closed_circular_angle_tree`], [`Self::tree_mult_signed`], and the make.
    fn imply_angles_from_closed_circular(
        &mut self,
        p: Id<Partition>,
        c: Id<GNode>,
        list: Id<NodeList<DNode>>,
        first: bool,
    ) -> bool {
        let n = self.g_nodes[c].pattern.as_ref().map_or(0, |data| data.int_540);
        let half = if first {
            if n & 1 != 0 {
                return false;
            }
            n / 2
        } else {
            if n & 3 != 0 {
                return false;
            }
            n / 4
        };
        let three = half.wrapping_mul(3);
        let tree = self.closed_circular_angle_tree(c);
        let mut result = false;
        for i in 0..tree.len() {
            let a = tree.nodes[i].g;
            for j in i + 1..tree.len() {
                let Some((m, mut sign)) = self.tree_mult_signed(&tree, i, j) else {
                    break;
                };
                let b = tree.nodes[j].g;
                if self.g_parallel(a, b) || self.perpendicular(a, b) || !self.allowed_implication(a, b) {
                    continue;
                }
                // The C remainder (`idiv` at 0x7d6fea), then plus n for a negative remainder.
                let mut r = m.wrapping_rem(n);
                if r < 0 {
                    r = r.wrapping_add(n);
                }
                let made = if first {
                    if r != 0 && r != half {
                        continue;
                    }
                    let made = self.make_triangle_constraint(a, b, ConstraintKind::PARALLEL, list);
                    if sign != 0 && self.direction_perpendicular_to(a, b) {
                        if r == half {
                            sign = -sign;
                        }
                        self.change_circle_root_alignment(made, if sign > 0 { ALIGN } else { ANTI_ALIGN });
                    }
                    made
                } else {
                    if r != half && r != three {
                        continue;
                    }
                    let made = self.make_triangle_constraint(a, b, ConstraintKind::PERPENDICULAR, list);
                    if sign != 0 && self.direction_parallel_to(a, b) {
                        if r == three {
                            sign = -sign;
                        }
                        if self.sense_determined_negative(c) {
                            sign = -sign;
                        }
                        self.change_circle_root_alignment(made, if sign > 0 { ANTICLOCKWISE } else { CLOCKWISE });
                    }
                    made
                };
                self.add_dependency_to_r_node(p, c, a, b, made);
                result = true;
            }
        }
        result
    }

    /// `DCM2_perpendicular(v, G)` (0x5bffe0) with the direction v of `a` (slot 172, `direction(true, true)`) and the
    /// geometry of `b`: A > |v · d| for the direction d of `b` and the angular resolution A. A NaN gives `false`.
    /// O(1).
    fn direction_perpendicular_to(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let v = self.bond_geometry(a).direction(&view);
        let d = self.bond_geometry(b).direction(&view);
        !jbe(self.globals.resolutions.angular, v.dot(d).abs())
    }

    /// `DCM2_parallel(v, G)` (0x5c0030) with the direction v of `a` and the geometry of `b`: A > |v × d|, as
    /// [`Self::direction_perpendicular_to`]. O(1).
    fn direction_parallel_to(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let v = self.bond_geometry(a).direction(&view);
        let d = self.bond_geometry(b).direction(&view);
        !jbe(self.globals.resolutions.angular, v.cross(d).abs())
    }

    /// `set_circle_root(DCM2_dm_change_line_line_root_alignment(circle_root(1), alignment), true, 0)` (0x405ba0,
    /// 0x38cae0, 0x405b40) of the d node `d`. O(1).
    fn change_circle_root_alignment(&mut self, d: Id<DNode>, alignment: i32) {
        let root = LineRoot(self.d_nodes[d].circle_roots[1]).change_alignment(alignment);
        self.set_circle_root_to(d, root.0, true, 0);
    }

    /// The static `add_dependency_to_r_node(C, A, B, d)` (0x7c16d0) of the closed circular pattern node `c`. O(n + b)
    /// for the walk of the pattern path.
    ///
    /// With the r node R of `DCM2_pattern_node::value_dimension(false)` (0x7a0550: the first r node of the radius
    /// bonds (+176) before a passive bond, with no variable (+128)) and `collect_constraint_loops(0)`: a
    /// `DCM2_constraint_loop` "imply_angles_from_closed_circular" with R, the d nodes of `stack_pattern_path(A, B, C,
    /// false)` (0x27fa00, from the top), and the implied d node `d`.
    fn add_dependency_to_r_node(&mut self, p: Id<Partition>, c: Id<GNode>, a: Id<GNode>, b: Id<GNode>, d: Id<DNode>) {
        let Some(radius) = self.pattern_value_dimension(c) else {
            return;
        };
        if !self.collect_constraint_loops(p, 0) {
            return;
        }
        let mut members = vec![VNode::R(radius)];
        members.extend(self.stack_pattern_path(p, a, b, c, false).into_iter().map(VNode::D));
        members.push(VNode::D(d));
        self.partitions[p].plan.closed_circular_angle_loops.push(members);
    }

    /// `DCM2_pattern_node::value_dimension(false)` (0x7a0550) of the pattern node `g`: the r node of the first radius
    /// bond (+176) whose r node has no variable (+128), in the walk from the head that stops at a passive bond. `None`
    /// with no radius bond list or no active radius bond. O(r) in the radius bonds.
    pub(super) fn pattern_value_dimension(&self, g: Id<GNode>) -> Option<Id<RNode>> {
        let node = &self.g_nodes[g];
        let list = node.radius_bonds?;
        if node.radius_bond_counts.0[0] == 0 {
            return None;
        }
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take_while(|&b| !self.radius_bonds[b].passive)
            .map(|b| self.radius_bonds[b].r_node)
            .find(|&r| self.r_nodes[r].variable.is_none())
    }

    /// `pattern_implies_parallel(L, D)` (0x7d6a60) of the linear pattern node `l` with the system dimension list D.
    /// The result is `true` if the function makes a PARALLEL. O(b²) in the bonds of the walks.
    ///
    /// R is the reference of L (slot 369, `pattern_reference`, +528). For each pin of the stack of
    /// `store_all_active(42)` of L, from the first push, with the d node d:
    ///
    /// 1. A is the star gact of d (slot 282) and B the star goth (slot 283). A must be a line that is not parallel to
    ///    R, and B must be neither parallel nor perpendicular to R (the parallel class +148).
    /// 2. m is slot 293 of d (`pattern_multiplier(A, B)`).
    /// 3. For each COINCIDENT of the stack of `store_all_active(COINCIDENT)` of A whose other node P is a point, each
    ///    pin k of the stack of `store_all_active(42)` of P whose pattern node (`DCM2_h_node::pattern_node`) is L
    ///    gives the star partner Q. If Q is coincident to B (`DCM2_g_node::coincident_to`) and slot 293 of the d node
    ///    of k (`pattern_multiplier(P, Q)`) is not m, the function makes `make_constraint(B, PARALLEL, R, D, null,
    ///    null, NOT_SPECIFIED, false, true)` (0x5f12d0).
    ///
    /// # Panics
    ///
    /// As [`Self::pin_multiplier`].
    fn pattern_implies_parallel(&mut self, p: Id<Partition>, l: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let reference = self.g_nodes[l]
            .pattern
            .as_ref()
            .expect("a linear pattern node has its pattern data")
            .reference;
        let mut pins = Vec::new();
        self.store_active_bonds_of_kind(l, PATTERN_STAR_D, None, &mut pins);
        let mut result = false;
        for h in pins {
            let d = self.bonds[h].d_node;
            let a = self.star_orig_gact(d);
            if self.geometry(a).kind != GeometryKind::LINE || self.g_parallel(a, reference) {
                continue;
            }
            let b = self.star_orig_goth(d);
            if self.g_parallel(b, reference) || self.perpendicular(b, reference) {
                continue;
            }
            let m = self.pin_multiplier(d, a, b);
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(a, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for c in coincidents {
                let point = self.other_node(c);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let mut point_pins = Vec::new();
                self.store_active_bonds_of_kind(point, PATTERN_STAR_D, None, &mut point_pins);
                for k in point_pins {
                    if self.bond_pattern_node(k) != Some(l) {
                        continue;
                    }
                    let Some(q) = self.pin_partner(k) else {
                        continue;
                    };
                    if !self.coincident_to(q, b) {
                        continue;
                    }
                    if self.pin_multiplier(self.bonds[k].d_node, self.bonds[k].g_node, q) == m {
                        continue;
                    }
                    let made = self.make_unpruned_constraint(b, reference, ConstraintKind::PARALLEL, list);
                    self.set_alignment(made);
                    self.update_type_classes_of_new_d(p, made);
                    self.prune_new_identity(b, reference, made);
                    let class = self.g_nodes[b].classes[0];
                    self.update_parallel_class(p, reference, class);
                    result = true;
                }
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use d3u::geom::Vec2;

    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::system::test_app::{Shape, TestApp};

    /// A circular pattern of the point 1 at the origin with the step r node 21, and the PATTERNED dimension 20 with the
    /// multiplier 1 between the nodes 2 and 3. The port has no root function for a pattern star of two lines, thus
    /// the two ends get the type and the value of a line along x after the star is made, and the identity classes 7
    /// and 8. The closed count
    /// +540 is 4. Return the system, the nodes 2 and 3, and the pattern node.
    fn closed() -> (System<TestApp>, [Id<GNode>; 2], Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 2.0]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        s.app.dimensions.insert(21, (DType::PatternValue, 0.5));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.add_r(AppPtr::from_addr(21), pattern).expect("the step");
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        for (x, class) in [(g[1], 7), (g[2], 8)] {
            s.geometry_mut(x).kind = GeometryKind::LINE;
            s.geometry_mut(x).cached = Some(GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction: Vec2::new(1.0, 0.0),
            });
            s.g_nodes[x].identity_class = class;
        }
        s.g_nodes[pattern].pattern.as_mut().expect("the pattern data").int_540 = 4;
        (s, [g[1], g[2]], pattern)
    }

    /// The d nodes of the system dimension list of the main partition.
    fn made(s: &System<TestApp>) -> Vec<Id<DNode>> {
        nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].system_dimensions)
    }

    #[test]
    fn a_quarter_turn_of_a_closed_pattern_gives_a_perpendicular() {
        let (mut s, [a, b], pattern) = closed();
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let before = made(&s);
        let tree = s.closed_circular_angle_tree(pattern);
        let (m, sign) = s.tree_mult_signed(&tree, 0, 1).expect("one tree of the two lines");
        assert_eq!((m, tree.nodes[0].g), (1, a));
        // The multiplier 1 of the count 4: not 0 or 2, thus no PARALLEL.
        assert!(!s.imply_angles_from_closed_circular(main, pattern, list, true));
        assert_eq!(made(&s), before);
        // h = 1: the PERPENDICULAR of the two lines.
        assert!(s.imply_angles_from_closed_circular(main, pattern, list, false));
        let new: Vec<Id<DNode>> = made(&s).into_iter().filter(|d| !before.contains(d)).collect();
        assert_eq!(new.len(), 1);
        let d = new[0];
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PERPENDICULAR);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert_eq!([s.bonds[h1].g_node, s.bonds[h2].g_node], [a, b]);
        // The two directions are parallel: ANTICLOCKWISE (the roots 1 and 2) for a positive sign, else CLOCKWISE (3
        // and 4).
        let root = s.d_nodes[d].circle_roots[1];
        assert!(
            if sign > 0 {
                (1..=2).contains(&root)
            } else {
                (3..=4).contains(&root)
            },
            "the root {root}"
        );
        let loops = &s.partitions[main].plan.closed_circular_angle_loops;
        if s.collect_constraint_loops(main, 0) {
            assert_eq!(loops.len(), 1);
            assert!(
                matches!(loops[0].first(), Some(VNode::R(_))),
                "the step r node is the first member"
            );
            assert_eq!(
                loops[0].last(),
                Some(&VNode::D(d)),
                "the implied d node is the last member"
            );
        } else {
            assert!(loops.is_empty());
        }
    }

    #[test]
    fn an_odd_count_gives_nothing() {
        let (mut s, _, pattern) = closed();
        s.g_nodes[pattern].pattern.as_mut().expect("the pattern data").int_540 = 3;
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        assert!(!s.imply_angles_from_closed_circular(main, pattern, list, true));
        assert!(!s.imply_angles_from_closed_circular(main, pattern, list, false));
    }

    #[test]
    fn the_value_dimension_is_the_step_with_no_variable() {
        let (s, _, pattern) = closed();
        let r = s.pattern_value_dimension(pattern).expect("the step r node");
        assert!(s.r_nodes[r].variable.is_none());
    }
}
