//! The zero triangles of `prune_overconstrained` (0x644410): `DCM2_strip_zero_triangles` (0xa3dc60, decompiled line
//! 969) and the rule `DCM2_tan_tan_par_alignments` (0x267a60, line 608) of the pass after a start of the rules again.

use dcm_frustum::app::Application;

use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// The guard of `DCM2_tan_tan_par_alignments(unknown_list)` (0x267a60, decompiled line 608 of
    /// `prune_overconstrained`). The rule runs only in a pass after a start of the rules again (the low byte of
    /// `v346`, refer to [`super::prune::PruneRestart`]). O(n·b²) for n nodes and b bonds of a node.
    ///
    /// The rule walks each line of the list from the head, and the active bonds of the line. For a TANGENT to a circle
    /// (the types 2 and 12), `store_all_active(7)` of the circle gives its TANGENT bonds. For each one to a different
    /// node with the identity class (+144) of the line, more than 0, the rule reads the alignment bits (dd +120, bit
    /// 0x40) of the two d nodes, and it can change the alignments (slot 29, the status 2). Each other case gives
    /// `false` with no change.
    ///
    /// # Panics
    ///
    /// For two lines of one identity class with a TANGENT to the same circle: the alignments of the rule come with
    /// task B.5.
    pub(crate) fn guard_tan_tan_par_alignments(&self, p: Id<Partition>) {
        for line in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let class = self.g_nodes[line].identity_class;
            for h in self.active_bonds(line) {
                let circle = self.other_node(h);
                if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::TANGENT
                    || !matches!(self.geometry(circle).kind.0, 2 | 12)
                {
                    continue;
                }
                let mut tangents = Vec::new();
                self.store_active_bonds_of_kind(circle, ConstraintKind::TANGENT, None, &mut tangents);
                let acts = tangents.into_iter().any(|t| {
                    let other = self.other_node(t);
                    let other_class = self.g_nodes[other].identity_class;
                    other != line && other_class > 0 && other_class == class
                });
                assert!(
                    !acts,
                    "the alignments of DCM2_tan_tan_par_alignments (0x267a60) for two identical lines with a TANGENT to \
                     one circle come with task B.5"
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::system::System;
    use crate::system::prune::{PruneRestart, RestartSite};
    use crate::system::test_app::{Shape, TestApp};

    /// A circle (application pointer 1) with a TANGENT (10 and 11) to each of two lines (2 and 3). Return the system
    /// and the two lines.
    fn circle_and_two_tangent_lines() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 2],
    ) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, -1.0], [1.0, 0.0]));
        app.dimensions.insert(10, (DType::Tangent, 0.0));
        app.dimensions.insert(11, (DType::Tangent, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a TANGENT");
        s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a TANGENT");
        (s, [g[1], g[2]])
    }

    #[test]
    fn a_start_again_at_label_335_prevents_the_steps_of_the_first_pass() {
        let mut flags = PruneRestart::default();
        System::<TestApp>::restart_prune_rules(&mut flags, RestartSite::Label335);
        let expected = PruneRestart {
            simple_constraints_done: true,
            tangent_alignments: true,
            equivalents_done: true,
            implied_parallels_done: true,
        };
        assert_eq!(flags, expected);
        System::<TestApp>::restart_prune_rules(&mut flags, RestartSite::Label335);
        assert_eq!(flags, expected, "a second start again keeps the flags");
    }

    #[test]
    fn two_lines_of_different_classes_give_the_tangent_rule_no_work() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        s.g_nodes[a].identity_class = 1;
        s.g_nodes[b].identity_class = 2;
        s.guard_tan_tan_par_alignments(s.main);
        s.g_nodes[b].identity_class = 0;
        s.g_nodes[a].identity_class = 0;
        s.guard_tan_tan_par_alignments(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_tan_tan_par_alignments (0x267a60) for two identical lines")]
    fn two_identical_lines_with_a_tangent_to_one_circle_stop_the_tangent_rule() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        s.g_nodes[a].identity_class = 3;
        s.g_nodes[b].identity_class = 3;
        s.guard_tan_tan_par_alignments(s.main);
    }
}
