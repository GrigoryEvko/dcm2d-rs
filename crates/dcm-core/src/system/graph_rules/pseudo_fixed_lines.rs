//! `DCM2_imply_constraints_to_pseudo_fixed_lines` (0x9e3900, decompiled line 918 of `prune_overconstrained`): the
//! static `pseudo_fixed_lines_case_1` (0x9dcdc0) with `DCM2_g_node_util::alignment_unaffected_by_move` (0x608aa0).
//!
//! The rule finds the first fixed line V of the unknown list that is vertical. Two fixed points on a free line L give
//! the direction of L. If that direction is parallel to V, the rule makes the PARALLEL of L and V. If it is
//! perpendicular to V, the rule makes the PERPENDICULAR of L and V, unless a circle that is tangent to L has a point
//! on L with a line that is parallel to V.
//!
//! The caller writes the result into r14. A result `true` goes to 0x647faa: the start of the rules again
//! (`RuleFlags::start_again`), and the byte `[rbp−0x1AE8]` gets `true`. That byte skips
//! `DCM2_imply_in_parallel_with_dependence` (decompiled line 909) in the next pass, which the port does not call.
//!
//! A part child with no cache is a fixed line. Thus it can be V, but not L or a fixed set of a point. The rule reads
//! V two times in the first loop. In the second loop, only `alignment_unaffected_by_move` reads V, and only for a node
//! with the bit 0x20 of +488.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::graph_rules::CircleLoopStep;
use crate::system::no_cache::LineRead;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The bit 0x20 of the g node flag word +488: a node that a move or a drag moves. The writers are
/// `internal_prepare_for_move_and_evaluate` (0x65d7c0), `DCM2_move_and_evaluate_model_changes::set_from` (0x6f6020),
/// and `DCM2_set_g_node::set_drag_transform` (0x9641b0). The port has no writer.
const G_MOVED: u32 = 0x20;

/// The bit 0 of d +296: an identity.
const D_IDENTITY: u32 = 1;

/// A `DCM2_constraint_loop` (constructor 0x316480) with the name "pseudo_fixed_lines_case_1". The constructor puts
/// the loop into the loop list of the partition (+256), and `clean_up_nodes` (0x640850) empties the list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PseudoFixedLineLoop {
    /// The calls on the loop, in their sequence: `add` (0x3174e0) of the new d node and of the d nodes of the two
    /// COINCIDENT bonds, then the four paths, each resolved to its d nodes. Then `loop_complete` (0x316910).
    pub steps: Vec<CircleLoopStep>,
}

/// The first fixed point of a free line in the second loop: the bond of the COINCIDENT, the fixed set, and its
/// position.
#[derive(Clone, Copy)]
struct FirstPoint {
    /// The COINCIDENT bond of the line (`v30`)
    bond: Id<Bond>,
    /// The fixed set of the point (`v33`)
    set: Id<GNode>,
    /// The position of the fixed set (`v47`)
    position: Vec2,
}

impl<F: Application> System<F> {
    /// `DCM2_imply_constraints_to_pseudo_fixed_lines(unknown_list, system_dimension_list)` (0x9e3900):
    /// `pseudo_fixed_lines_case_1` (0x9dcdc0). The result is `true` if the rule makes a d node. O(n · b³) for n nodes
    /// and b bonds of a node.
    ///
    /// 1. The first loop walks the unknown list from the head. Each fixed line (the type 1, +140 is 0) reads
    ///    `direction(true, true)` (slot 172, 0x9dce5f). The loop stops at the first direction d that is parallel to
    ///    (0, 1) (`DCM2_vec_2d::parallel`, 0xb7fe90: `A > |d × (0, 1)|`). With no such line, the result is `false`.
    /// 2. That line V reads its direction again (0x9dcee8): the direction v of the second loop.
    /// 3. The second loop walks the unknown list from the head: [`Self::pseudo_fixed_line`] for each free line (the
    ///    type 1, +140 is not 0) that is not parallel and not perpendicular to V (`DCM2_g_node::parallel`, 0x48d0b0,
    ///    and `DCM2_g_node::perpendicular`, 0x48d0d0). A new d node changes the parallel class of V, thus the tests
    ///    of the next lines read the new class.
    ///
    /// The scenario `k3d_shared_vertical_line` measures the two reads of a vertical part child.
    ///
    /// # Panics
    ///
    /// As [`Self::pseudo_fixed_line`].
    pub(crate) fn imply_constraints_to_pseudo_fixed_lines(&mut self, p: Id<Partition>) -> bool {
        let Some((v, direction)) = self.pseudo_fixed_vertical_line(p) else {
            return false;
        };
        let system = self.partitions[p].system_dimensions;
        let mut result = false;
        for l in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(l).kind != GeometryKind::LINE || self.g_nodes[l].fixed == FixedState::FIXED {
                continue;
            }
            if self.g_parallel(l, v) || self.perpendicular(l, v) {
                continue;
            }
            result |= self.pseudo_fixed_line(p, l, v, direction, system);
        }
        result
    }

    /// The steps 1 and 2 of [`Self::imply_constraints_to_pseudo_fixed_lines`]: the first vertical fixed line V of
    /// the unknown list of `p` and its second direction read, or `None`. O(n).
    fn pseudo_fixed_vertical_line(&self, p: Id<Partition>) -> Option<(Id<GNode>, Vec2)> {
        let angular = self.globals.resolutions.angular;
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).kind == GeometryKind::LINE && self.g_nodes[g].fixed == FixedState::FIXED)
            .find(|&g| angular > self.pseudo_line_direction(g, true).cross(Vec2::new(0.0, 1.0)).abs())
            .map(|g| (g, self.pseudo_line_direction(g, true)))
    }

    /// The part of the second loop of `pseudo_fixed_lines_case_1` (0x9dcdc0, decompiled lines 93 to 285) for the free
    /// line L (`l`), the vertical fixed line V (`v`), and its direction v (`direction`). The result is `true` if the
    /// function makes a d node. O(b³) for b bonds of a node.
    ///
    /// 1. S is the stack of the active COINCIDENT bonds of L (`store_all_active(6)`), read from the top. With a count
    ///    of 1 or less (`cmp eax, 1` with `jle`), the function stops.
    /// 2. Each bond of S to a point P with a fixed set F (`fixed_set`, 0x5e6aa0) reads the position of F
    ///    (`point_value(true)`, slot 50). The first such bond gives the first point p1 with F1. For each next bond,
    ///    the position p2 of F2 must be at a distance more than the linear resolution from p1 (`comisd` with `ja`,
    ///    thus a NaN goes to the next bond).
    /// 3. u is `D3U_vec2::normalised` (0xb5f7f0) of p2 − p1. If u is parallel to v (`A > |u × v|`) and
    ///    `alignment_unaffected_by_move(F1, F2, V, true)` ([`Self::alignment_unaffected_by_move`]), the function
    ///    makes the PARALLEL of L and V ([`Self::make_pseudo_fixed_constraint`]).
    /// 4. Else, if u is not perpendicular to v (`DCM2_vec_2d::perpendicular`, 0xb7fec0: `A > |u · v|`), the
    ///    function stops.
    /// 5. Else, if [`Self::tangent_point_on_parallel`] gives `false`, the function makes the PERPENDICULAR of L and
    ///    V. The function stops after the second point in each case.
    ///
    /// # Panics
    ///
    /// For a fixed set that is not a point, and as [`Self::make_pseudo_fixed_constraint`].
    fn pseudo_fixed_line(
        &mut self,
        p: Id<Partition>,
        l: Id<GNode>,
        v: Id<GNode>,
        direction: Vec2,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let stack = self.active_stack(l, ConstraintKind::COINCIDENT);
        if stack.len() <= 1 {
            return false;
        }
        let r = &self.globals.resolutions;
        let (linear, angular) = (r.linear, r.angular);
        let mut first: Option<FirstPoint> = None;
        for &h in &stack {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let Some(set) = self.fixed_set_node(point, None) else {
                continue;
            };
            let position = self.pseudo_point_value(set, true);
            let Some(one) = first else {
                first = Some(FirstPoint { bond: h, set, position });
                continue;
            };
            if jbe((position - one.position).length(), linear) {
                continue;
            }
            let u = (position - one.position).normalised();
            if angular > u.cross(direction).abs() && self.alignment_unaffected_by_move(one.set, set, v, true) {
                self.make_pseudo_fixed_constraint(
                    p,
                    [l, v],
                    ConstraintKind::PARALLEL,
                    system,
                    [one.bond, h],
                    [one.set, set],
                );
                return true;
            }
            let perpendicular = angular > u.dot(direction).abs();
            if !perpendicular || self.tangent_point_on_parallel(l, v) {
                return false;
            }
            self.make_pseudo_fixed_constraint(
                p,
                [l, v],
                ConstraintKind::PERPENDICULAR,
                system,
                [one.bond, h],
                [one.set, set],
            );
            return true;
        }
        false
    }

    /// The walk of the PERPENDICULAR path of `pseudo_fixed_lines_case_1` (0x9dd39e thru 0x9dd6e6): `true` if a circle
    /// C (the types 2 and 12) with an active TANGENT bond of L has a COINCIDENT to a point P with
    /// `coincident_to(P, L)` (0x5f2150), and P has a COINCIDENT to a line that is parallel to V (`DCM2_g_node::parallel`).
    /// Each stack of `store_all_active` is read from the top. O(b³) for b bonds of a node.
    fn tangent_point_on_parallel(&self, l: Id<GNode>, v: Id<GNode>) -> bool {
        self.active_stack(l, ConstraintKind::TANGENT).into_iter().any(|t| {
            let circle = self.other_node(t);
            matches!(self.geometry(circle).kind.0, 2 | 12)
                && self
                    .active_stack(circle, ConstraintKind::COINCIDENT)
                    .into_iter()
                    .any(|h| {
                        let point = self.other_node(h);
                        self.geometry(point).kind == GeometryKind::POINT
                            && self.coincident_to(point, l)
                            && self
                                .active_stack(point, ConstraintKind::COINCIDENT)
                                .into_iter()
                                .any(|k| {
                                    let m = self.other_node(k);
                                    self.geometry(m).kind == GeometryKind::LINE && self.g_parallel(m, v)
                                })
                    })
        })
    }

    /// The make of `pseudo_fixed_lines_case_1` (0x9dd1c6 thru 0x9dd370 for the PARALLEL, 0x9dd47c thru 0x9dd515 for
    /// the PERPENDICULAR): `make_constraint(L, kind, V, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0, the
    /// pushes 0, 0, and 1) with D the system dimension list, then the constraint loop. `bonds` are the COINCIDENT bonds
    /// of the first and the second point, and `sets` their fixed sets. O(n) in the g nodes of the partition.
    ///
    /// 1. `make_constraint` (0x5f0ff0): the d node at the head of D, with slot 51 (`initialise`): `activate`, slot
    ///    258 ([`Self::set_alignment`]), `process_new_constraint` (0x85d640) for a d node that counts as alignment
    ///    specified, and slot 210 ([`Self::update_type_classes_of_new_d`]).
    /// 2. `update_parallel_class(V, c)` with c the parallel class of L for a PARALLEL and −c for a PERPENDICULAR
    ///    ([`Self::update_parallel_class`]). The alignment is `NOT_SPECIFIED`, thus
    ///    `DCM2_pp_alignment_handler::add_constraint` does not occur.
    /// 3. If `collect_constraint_loops(1)` ([`Self::collect_constraint_loops`]) is `true`, the loop gets `add` of the
    ///    new d node and of the d nodes of the two bonds, then `add_path(L, g of bond 1, 1024)`,
    ///    `add_path(L, g of bond 2, 1024)`, `add_path(F1, P1, 512)`, and `add_path(F2, P2, 512)`, and
    ///    `loop_complete`. The loop goes into [`crate::system::plan::PlanState::pseudo_fixed_line_loops`].
    ///
    /// # Panics
    ///
    /// For a new d node with the identity bit (not possible for these types), and for a new d node that counts as
    /// alignment specified: `process_new_constraint` comes with task B.4.
    fn make_pseudo_fixed_constraint(
        &mut self,
        p: Id<Partition>,
        [l, v]: [Id<GNode>; 2],
        kind: ConstraintKind,
        system: Id<NodeList<DNode>>,
        bonds: [Id<Bond>; 2],
        sets: [Id<GNode>; 2],
    ) {
        let new = self.make_unpruned_constraint(l, v, kind, system);
        assert!(
            self.d_nodes[new].flags & D_IDENTITY == 0,
            "the identity bit of a d node of pseudo_fixed_lines_case_1 (0x9dcdc0) is not possible"
        );
        self.set_alignment(new);
        assert!(
            !self.count_as_alignment_specified(new),
            "process_new_constraint (0x85d640) of a d node of pseudo_fixed_lines_case_1 (0x9dcdc0) comes with task B.4"
        );
        self.update_type_classes_of_new_d(p, new);
        let class = self.g_nodes[l].classes[0];
        let class = if kind == ConstraintKind::PERPENDICULAR {
            class.wrapping_neg()
        } else {
            class
        };
        self.update_parallel_class(p, v, class);
        if !self.collect_constraint_loops(p, 1) {
            return;
        }
        let mut steps = vec![CircleLoopStep::Add(new)];
        steps.extend(bonds.map(|h| CircleLoopStep::Add(self.bonds[h].d_node)));
        steps.extend(bonds.map(|h| CircleLoopStep::Path(l, self.bonds[h].g_node, GComp::LINE_OFFSET)));
        for (set, h) in sets.into_iter().zip(bonds) {
            steps.push(CircleLoopStep::Path(set, self.other_node(h), GComp::POSITION));
        }
        let steps = self.add_path_steps(steps);
        self.partitions[p]
            .plan
            .pseudo_fixed_line_loops
            .push(PseudoFixedLineLoop { steps });
    }

    /// `DCM2_g_node_util::alignment_unaffected_by_move(a, b, line, along)` (0x608aa0). O(1).
    ///
    /// The result is `true` unless `a` and `b` are points, `line` is a line, and one of the three has the bit 0x20
    /// of +488 ([`G_MOVED`]). Then:
    ///
    /// 1. With the values of `point_value(true)` and `line_direction(true, true)` (slots 50 and 52): w is the
    ///    direction of the line, turned to (y, −x) if `along` is `false`, and k = `D3U_normalise(a − b) · w`.
    /// 2. Each node with the bit reads its value again without the transform (`point_value(false)`,
    ///    `line_direction(false, true)`), and the same steps give k′.
    /// 3. The result is −A ≤ k′ · k (`comisd` with `setbe`, thus a NaN gives `true`), with A the angular
    ///    resolution of the globals of `a`.
    pub(crate) fn alignment_unaffected_by_move(
        &self,
        a: Id<GNode>,
        b: Id<GNode>,
        line: Id<GNode>,
        along: bool,
    ) -> bool {
        let moved = |g: Id<GNode>| self.g_nodes[g].flags & G_MOVED != 0;
        let kinds = (self.geometry(a).kind, self.geometry(b).kind, self.geometry(line).kind);
        if kinds != (GeometryKind::POINT, GeometryKind::POINT, GeometryKind::LINE)
            || !(moved(a) || moved(b) || moved(line))
        {
            return true;
        }
        let turn = |w: Vec2| if along { w } else { Vec2::new(w.y, -w.x) };
        let (mut pa, mut pb) = (self.pseudo_point_value(a, true), self.pseudo_point_value(b, true));
        let mut w = turn(self.pseudo_line_direction(line, true));
        let k = (pa - pb).normalised().dot(w);
        if moved(a) {
            pa = self.pseudo_point_value(a, false);
        }
        if moved(b) {
            pb = self.pseudo_point_value(b, false);
        }
        if moved(line) {
            w = turn(self.pseudo_line_direction(line, false));
        }
        let angular = self.globals.resolutions.angular;
        jbe(-angular, (pa - pb).normalised().dot(w) * k)
    }

    /// `point_value(transformed)` (slot 50, 0x5b7a20) of the point `g`: the cached position, with the transform of
    /// the apply-transforms state if `transformed` ([`Self::transformed_position`]). O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point with a value.
    fn pseudo_point_value(&self, g: Id<GNode>, transformed: bool) -> Vec2 {
        let Some(GeometryValue::Point { position }) = self.read_value(g) else {
            panic!("slot 50 of a geometry that is not a point in pseudo_fixed_lines_case_1 (0x9dcdc0): task K.3");
        };
        if transformed {
            self.transformed_position(g, position)
        } else {
            position
        }
    }

    /// `line_direction(transformed, true)` (slot 52) or `direction(true, true)` (slot 172) of the line `g`, with its
    /// read of a part child with no cache ([`Self::record_line_reads`]): the unit direction, with the rotation of
    /// the apply-transforms state if `transformed` ([`Self::line_direction`]). O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a line with a value.
    fn pseudo_line_direction(&self, g: Id<GNode>, transformed: bool) -> Vec2 {
        self.record_line_reads(g, &[LineRead::Direction]);
        let Some(GeometryValue::Line { direction, .. }) = self.read_value(g) else {
            panic!("slot 52 of a geometry that is not a line in pseudo_fixed_lines_case_1 (0x9dcdc0): task K.3");
        };
        if transformed {
            self.line_direction(g, direction)
        } else {
            direction.normalised()
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the fixed vertical line 1 (V), the free line 2 (L), and the fixed points 3 and 4 at `a` and `b`,
    /// each with a COINCIDENT to L (the dimensions 20 and 21). The result has the system and V, L, and the two points.
    fn figure(a: [f64; 2], b: [f64; 2]) -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [0.0, 2.0]));
        app.shapes.insert(2, Shape::Line([1.0, 0.0], [1.0, 1.0]));
        app.shapes.insert(3, Shape::Point(a));
        app.shapes.insert(4, Shape::Point(b));
        app.dimensions.insert(20, (DType::Coincident, 0.0));
        app.dimensions.insert(21, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|x| s.add_g(AppPtr::from_addr(x)).expect("a geometry"));
        let [v, l, p3, p4] = g;
        s.add_d(AppPtr::from_addr(20), p3, l).expect("a coincident");
        s.add_d(AppPtr::from_addr(21), p4, l).expect("a coincident");
        for x in [v, p3, p4] {
            s.fix(x);
        }
        (s, g)
    }

    /// The kinds and the ends of the d nodes of the system dimension list of the main partition, from the head.
    fn system_nodes(s: &System<TestApp>) -> Vec<(ConstraintKind, [Id<GNode>; 2])> {
        nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].system_dimensions)
            .into_iter()
            .map(|d| (s.d_nodes[d].kind, s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)))
            .collect()
    }

    #[test]
    fn two_fixed_points_on_a_vertical_gives_a_parallel_to_the_vertical_line() {
        let (mut s, [v, l, ..]) = figure([1.0, 0.0], [1.0, 5.0]);
        s.g_nodes[l].classes[0] = 4;
        let main = s.main;
        assert!(s.imply_constraints_to_pseudo_fixed_lines(main));
        assert_eq!(system_nodes(&s), [(ConstraintKind::PARALLEL, [l, v])]);
        assert_eq!(s.g_nodes[v].classes[0], 4, "V gets the parallel class of L");
        let loops = &s.partitions[main].plan.pseudo_fixed_line_loops;
        assert_eq!(loops.len(), usize::from(s.collect_constraint_loops(main, 1)));
        // The PARALLEL joins L and V, thus their classes agree and a second call makes no d node.
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        assert_eq!(system_nodes(&s).len(), 1);
    }

    #[test]
    fn two_fixed_points_on_a_horizontal_gives_a_perpendicular_with_the_negative_class() {
        let (mut s, [v, l, ..]) = figure([0.0, 2.0], [4.0, 2.0]);
        s.g_nodes[l].classes[0] = 4;
        let main = s.main;
        assert!(s.imply_constraints_to_pseudo_fixed_lines(main));
        assert_eq!(system_nodes(&s), [(ConstraintKind::PERPENDICULAR, [l, v])]);
        assert_eq!(s.g_nodes[v].classes[0], -4);
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
    }

    #[test]
    fn an_oblique_pair_of_points_or_one_point_gives_no_d_node() {
        let (mut s, _) = figure([0.0, 0.0], [3.0, 4.0]);
        let main = s.main;
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        assert!(system_nodes(&s).is_empty());
        // Two points at one position: the distance is not more than the linear resolution.
        let (mut s, _) = figure([1.0, 1.0], [1.0, 1.0]);
        let main = s.main;
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        // A free point has no fixed set, thus only one point counts.
        let (mut s, [.., p4]) = figure([1.0, 0.0], [1.0, 5.0]);
        s.g_nodes[p4].fixed = FixedState(2);
        let main = s.main;
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        assert!(system_nodes(&s).is_empty());
    }

    #[test]
    fn no_vertical_fixed_line_gives_no_d_node() {
        let (mut s, [v, ..]) = figure([1.0, 0.0], [1.0, 5.0]);
        s.g_nodes[v].fixed = FixedState(2);
        let main = s.main;
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        assert!(system_nodes(&s).is_empty());
    }

    #[test]
    fn a_line_that_is_parallel_already_is_skipped() {
        let (mut s, [v, l, ..]) = figure([1.0, 0.0], [1.0, 5.0]);
        s.g_nodes[l].classes[0] = 3;
        s.g_nodes[v].classes[0] = 3;
        let main = s.main;
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        s.g_nodes[v].classes[0] = -3;
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(main));
        assert!(system_nodes(&s).is_empty());
    }

    #[test]
    fn a_node_with_no_move_bit_has_its_alignment_unaffected() {
        let (mut s, [v, _, p3, p4]) = figure([1.0, 0.0], [1.0, 5.0]);
        assert!(s.alignment_unaffected_by_move(p3, p4, v, true));
        // With the bit, the values with and without the transform agree, thus k′ · k is 1.
        s.g_nodes[p3].flags |= G_MOVED;
        assert!(s.alignment_unaffected_by_move(p3, p4, v, true));
        assert!(s.alignment_unaffected_by_move(p3, p4, v, false));
    }
}
