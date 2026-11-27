//! The loop of slot 253 of `prune_overconstrained` (0x644410, decompiled lines 709 to 785, 0x644dae thru 0x644efb):
//! `add_implied_parallel(system_dimension_list, false, null, true, NOT_SPECIFIED, false)` on each d node with an
//! active first bond.
//!
//! Slot 253 (vtable offset 0x7e8) is `DCM2_d_node::add_implied_parallel` (0x408890) in the vtables of `DCM2_d_node`,
//! the symmetric, midpoint, midstar, equal distance, 2D pattern, copy, renormalise, scaling, and `ds` d nodes (read in
//! the relocations). The function makes a PARALLEL for a d node with the effective type DISTANCE between two lines,
//! if no PARALLEL joins the two lines and the two lines are not in one parallel class (refer to
//! `System::add_implied_parallel_with`). For a pattern d node, slot 253 is 0x7be2d0. The vtables of the other star d
//! nodes are not read.
//!
//! # The path of `x2_comsol_mirror` (measured with `gdb`)
//!
//! In the first pass of the rules of each measured prune from step 516 (the first seven), the loop of
//! `dimension_list` acts on one d node: the COINCIDENT with the creation number 34 (the flag word +296 0x101, the property bits +284 5) between the line
//! with the creation number 25 (parallel class 11, later 12) and the line with the creation number 2 (parallel class
//! −1). The new PARALLEL (the creation number 99 in the first act) goes to the head of `system_dimension_list`. At the
//! return of `make_constraint`, it has the flag word 0, the property bits 8, the rows 1, the three statuses 1, the
//! circle roots 1 and 1, the dimension data alignment +72 equal to 0, and the dimension flag word 0x22000000.
//! `set_circle_root` writes the roots 1 and 1 again, and `collect_constraint_loops(2)` gives `false`. The result of
//! the loop is `true`, and the rules start again at 0x647f90 with r14 equal to 1. Thus the next pass does not do the
//! loop.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::nodes::DNode;
use crate::system::{Partition, System};

/// The internal type 42: a star d node of a pattern star.
const PATTERN_STAR_D: i32 = 42;

impl<F: Application> System<F> {
    /// The loop of slot 253 of `prune_overconstrained` (0x644410, decompiled lines 709 to 780): slot 253 on each d
    /// node with an active first bond (+120, +52 is 0) of `dimension_list` (+104), then of `system_dimension_list`
    /// (+144), then of the list +2912 (empty in the port). The result is the `or` of the results (`or r14d, eax` at
    /// 0x644e17, 0x644e6d, and 0x644ec0). O(d · b) for d d nodes and b bonds of a line.
    ///
    /// The loop reads the next d node and the head of the list after each call. A new PARALLEL goes to the head of
    /// `system_dimension_list`, which is the end of the circular walk of that list. Thus the walk does not visit it,
    /// and a walk of the d nodes that the list has at its start gives the same calls.
    ///
    /// # Panics
    ///
    /// For a pattern d node that `DCM2_pattern_d_node::add_implied_parallel` (0x7be2d0) can change: task B.4. Also as
    /// `System::add_implied_parallel_with`.
    pub(crate) fn implied_parallels_of_the_prune(&mut self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let (dimensions, system) = (q.dimensions, q.system_dimensions);
        let mut result = false;
        for list in [dimensions, system] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                if self.bonds[self.d_nodes[d].bonds[0]].passive {
                    continue;
                }
                if self.d_nodes[d].kind.0 == PATTERN_STAR_D {
                    self.guard_pattern_implied_parallel(d);
                    continue;
                }
                result |= self.add_implied_parallel_with(d, system, false, true).is_some();
            }
        }
        result
    }

    /// The guard of `DCM2_pattern_d_node::add_implied_parallel(system_dimension_list, false, null, true, 0, false)`
    /// (0x7be2d0) in the loop of slot 253. O(1).
    ///
    /// The function returns 0 if the pattern node (slot 290) is not a linear pattern (the type 16), if it is not the
    /// node of the first bond, or if one of the two ends of the star (slots 282 and 283) is not an angular geometry
    /// (`an_angular_geometry(true)`, a subset of the types of `an_angular_geometry(false)`). Else it can make a
    /// PARALLEL between the two ends.
    ///
    /// # Panics
    ///
    /// Where the function can make the PARALLEL: task B.4.
    fn guard_pattern_implied_parallel(&self, d: Id<DNode>) {
        let Some(star) = self.pattern_star_of_d(d) else {
            return;
        };
        let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        assert!(
            self.geometry(first).kind != GeometryKind::LINEAR_PATTERN
                || !self.an_angular_geometry(self.gact_node(star))
                || !self.an_angular_geometry(self.goth_node(star)),
            "DCM2_pattern_d_node::add_implied_parallel (0x7be2d0) of the loop of slot 253 of prune_overconstrained \
             (0x644410) comes with task B.4"
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the shapes 1, 2, … and the dimension 10 of the type `kind` between the first two geometries.
    fn two_with_dimension(shapes: &[Shape], kind: DType, value: f64) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        app.dimensions.insert(10, (kind, value));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a dimension");
        (s, g, d)
    }

    /// The kinds of the d nodes of the system dimension list of the main partition, from the head.
    fn system_kinds(s: &System<TestApp>) -> Vec<ConstraintKind> {
        nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].system_dimensions)
            .into_iter()
            .map(|d| s.d_nodes[d].kind)
            .collect()
    }

    #[test]
    fn a_distance_of_two_lines_gets_one_implied_parallel() {
        let lines = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [-1.0, 0.0]),
        ];
        let (mut s, g, _) = two_with_dimension(&lines, DType::Distance, 1.0);
        let counter = s.globals.node_counter;
        assert!(s.implied_parallels_of_the_prune(s.main));
        assert_eq!(system_kinds(&s), [ConstraintKind::PARALLEL]);
        let parallel = s.d_lists[s.partitions[s.main].system_dimensions]
            .head()
            .expect("the PARALLEL");
        // The values that `gdb` reads at the return of `make_constraint` in `x2_comsol_mirror`: the flag word 0, the
        // property bits 8, and the rows 1. The two lines have opposite directions, thus `set_circle_root` writes the
        // line root 2 into +240 and +244 (`gdb` reads 1 and 1 for the two lines of the scenario).
        let node = &s.d_nodes[parallel];
        assert_eq!((node.flags, node.properties, node.rows), (0, 8, 1));
        assert_eq!(node.creation_number, counter.wrapping_add(1));
        assert_eq!(node.data.pp_alignment(), 0);
        assert_eq!(node.circle_roots, [2, 2]);
        let ends = node.bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [g[0], g[1]]);
        assert_eq!(s.parallel_as_well(parallel), None);
        // The PARALLEL joins the two lines, thus a second walk makes no new d node.
        assert!(!s.implied_parallels_of_the_prune(s.main));
        assert_eq!(system_kinds(&s).len(), 1);
    }

    /// A PATTERNED d node of the points 2 and 3 with a linear pattern of the line 1, and its pattern star, as in the
    /// tests of the module `patterns::prune_guards`. With `lines`, the two ends get the type of a line after the star
    /// is made. The result is the system and the three star d nodes.
    fn pattern_star(lines: bool) -> (System<TestApp>, [Id<DNode>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|x| s.add_g(AppPtr::from_addr(x)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        if lines {
            s.geometry_mut(g[1]).kind = GeometryKind::LINE;
            s.geometry_mut(g[2]).kind = GeometryKind::LINE;
        }
        let stars = s.star_d_nodes(s.d_nodes[d].star.expect("the PATTERNED d node has its star"));
        (s, stars)
    }

    #[test]
    fn the_pattern_guard_of_slot_253_passes_for_a_star_of_two_points() {
        let (mut s, stars) = pattern_star(false);
        assert!(stars.iter().all(|&x| s.d_nodes[x].kind.0 == PATTERN_STAR_D));
        for x in stars {
            s.guard_pattern_implied_parallel(x);
        }
        assert!(!s.implied_parallels_of_the_prune(s.main));
    }

    #[test]
    #[should_panic(expected = "DCM2_pattern_d_node::add_implied_parallel (0x7be2d0) of the loop of slot 253")]
    fn the_pattern_guard_of_slot_253_stops_for_a_star_of_two_lines() {
        let (s, stars) = pattern_star(true);
        for x in stars {
            s.guard_pattern_implied_parallel(x);
        }
    }

    #[test]
    fn the_loop_makes_no_parallel_for_one_parallel_class_points_or_a_passive_bond() {
        let lines = [Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 1.0], [1.0, 0.0])];
        let (mut s, g, d) = two_with_dimension(&lines, DType::Distance, 1.0);
        s.g_nodes[g[0]].classes[0] = 2;
        s.g_nodes[g[1]].classes[0] = 2;
        assert!(!s.implied_parallels_of_the_prune(s.main));
        s.g_nodes[g[1]].classes[0] = -1;
        let first = s.d_nodes[d].bonds[0];
        s.bonds[first].passive = true;
        assert!(!s.implied_parallels_of_the_prune(s.main));
        assert!(system_kinds(&s).is_empty());
        let points = [Shape::Point([0.0, 0.0]), Shape::Point([1.0, 0.0])];
        let (mut s, _, _) = two_with_dimension(&points, DType::Distance, 1.0);
        assert!(!s.implied_parallels_of_the_prune(s.main));
        assert!(system_kinds(&s).is_empty());
    }
}
