//! `DCM2_simplify_2d_patterns(unknown_list, system_dimension_list, patterned, global data)` (0x7df3d0): the rule of
//! `prune_overconstrained` (0x644410, decompiled line 1267) for the closed loops of linear patterns.

use dcm_frustum::app::Application;

use super::super::nodes::Bond;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The internal type 42: the d node of a pattern star (`DCM2_pattern_star`).
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);

impl<F: Application> System<F> {
    /// The guard of `DCM2_simplify_2d_patterns` (0x7df3d0). O(n + b) for n nodes of `unknown_list` and b bonds.
    ///
    /// The original returns 0 at once if the count of the PATTERNED constraints (global data +80, the third argument
    /// from `mov edx, [r15+50h]` at 0x645b78) is 2 or less. Else it does two walks of `unknown_list` from the head. Each
    /// walk takes each linear pattern node (the geometry type 16) one time, and pushes its active bonds of the type 42
    /// (`store_all_active(42, stack, null)`, 0x5ea880). For each bond of the stack, `DCM2_h_node::pattern_star` gives
    /// the star, and `DCM2_closed_2d_pattern::collect_loop` looks for a closed loop of the stars. The first walk then
    /// calls `DCM2_closed_2d_pattern::replace`, and the second walk calls `DCM2_closed_2d_parallels::handle_loop`. The
    /// result is 1 if one of them makes a change, and then the rule loop of `prune_overconstrained` starts again.
    ///
    /// A walk with an empty stack makes no change: the flags of the walk (`DCM2_flag`) are free again at the end. The
    /// port stops where a stack is not empty. No scenario has more than one PATTERNED constraint.
    ///
    /// # Panics
    ///
    /// For a linear pattern node with an active bond of the type 42 and more than 2 PATTERNED constraints:
    /// `collect_loop`, `replace`, and `handle_loop` come with task B.4.
    pub(crate) fn guard_simplify_2d_patterns(&self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        if partition.global_data.patterned <= 2 {
            return;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, partition.unknown) {
            if self.geometry(g).kind != GeometryKind::LINEAR_PATTERN {
                continue;
            }
            let mut stack: Vec<Id<Bond>> = Vec::new();
            self.store_active_bonds_of_kind(g, PATTERN_STAR_D, None, &mut stack);
            assert!(
                stack.is_empty(),
                "DCM2_closed_2d_pattern::collect_loop of DCM2_simplify_2d_patterns (0x7df3d0) comes with task B.4"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::PATTERN_STAR_D;
    use crate::model::arena::Id;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with a line 1, a point 2, and a linear pattern of the line in the main partition. The result also
    /// gives the pattern node and the point.
    fn system() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 2.0]));
        let line = s.add_g(AppPtr::from_addr(1)).expect("the line");
        let point = s.add_g(AppPtr::from_addr(2)).expect("the point");
        let node = s.add_pattern(AppPtr::from_addr(10), line).expect("a linear pattern");
        (s, node, point)
    }

    #[test]
    fn the_guard_does_nothing_with_two_patterned_constraints_or_no_star_bond() {
        let (mut s, node, point) = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        assert!(nodes_of(&s.g_nodes, &s.g_lists, unknown).contains(&node));
        s.partitions[main].global_data.patterned = 3;
        s.guard_simplify_2d_patterns(main);
        let list = s.partitions[main].system_dimensions;
        let d = s.make_constraint(node, point, PATTERN_STAR_D, list);
        s.activate(d);
        s.partitions[main].global_data.patterned = 2;
        s.guard_simplify_2d_patterns(main);
    }

    #[test]
    #[should_panic(expected = "collect_loop of DCM2_simplify_2d_patterns (0x7df3d0)")]
    fn the_guard_stops_at_a_star_bond_of_a_linear_pattern_with_three_patterned_constraints() {
        let (mut s, node, point) = system();
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let d = s.make_constraint(node, point, PATTERN_STAR_D, list);
        s.activate(d);
        s.partitions[main].global_data.patterned = 3;
        s.guard_simplify_2d_patterns(main);
    }
}
