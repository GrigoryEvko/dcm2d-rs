//! The inline circle case of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, decompiled lines 1014
//! to 1088, `LABEL_106`): a TANGENT of a circle to a line L, a symmetry star of L whose axis goes through the centre
//! of the circle and is parallel to L, and a TANGENT of the circle to the star partner of L. The second TANGENT is
//! redundant, and the case prunes it.
//!
//! The case runs in the walk of the circles of the decompiled lines 826 to 1121, with a TANGENT count (global data
//! +44) of 2 or more. The walk reads the circle stack of the decompiled lines 383 to 445 from its top. For each circle,
//! the inline case of the lines 846 to 1008 (equal radii and parallel lines through the centres) comes first, then
//! this case, then `prune_circle_case_13` and `prune_circle_case_20`. These cases and the other cases of
//! the rule have no port (the rule body policy: the weight table of the module `prune_rules` gives them no hit).
//!
//! Measured with `gdb` in the CAD model of the seed 29354 (2026-12-03): `DCM2_d_node::prune(14)` with the return
//! address 0xa441f2 (the call at 0xa441ec) prunes the TANGENT of the circle to the line of the creation numbers 39,
//! 63, 87, and 111 in four solves. Then `propagate_ladder` of the symmetry ladder prunes two COINCIDENT d nodes.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, GNode};
use crate::system::{Partition, System};

/// The d node type of a star d node of a symmetry star (`SYMMETRY`)
const SYMMETRY: ConstraintKind = ConstraintKind(40);
/// The minimum TANGENT count (global data +44) of the walk of the circles (the test `v55 > 1`)
const MIN_TANGENTS: i32 = 2;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// The circle stack of 0xa41d80 (decompiled lines 383 to 445) in the read order of the walks: the circles (the
    /// types 2 and 12) of `unknown_list` from the head, each with no flag of `set_flag_on_identicals`, from the last
    /// push. With a circle count (global data +12) of 0 the stack is empty. O(n·b) in the nodes and their identicals.
    pub(crate) fn circle_case_stack(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        let q = &self.partitions[p];
        if q.global_data.circles <= 0 {
            return Vec::new();
        }
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, q.unknown) {
            if !is_circle(self.geometry(g).kind) || flagged.contains(&g) {
                continue;
            }
            stack.push(g);
            self.flag_active_identicals(g, &mut flagged);
        }
        stack.reverse();
        stack
    }

    /// The walk of the circles of 0xa41d80 (decompiled lines 826 to 1121) with only the ported case: the inline
    /// case of `LABEL_106` ([`Self::circle_star_tangent_prunes`]) for each circle of `circles` (the stack of
    /// [`Self::circle_case_stack`]), with a TANGENT count (global data +44) of 2 or more. The result is `true` if a
    /// case prunes. O(c·b³) for c circles and b bonds of a node.
    pub(crate) fn circle_walk_cases(&mut self, p: Id<Partition>, circles: &[Id<GNode>]) -> bool {
        if self.partitions[p].global_data.tangents < MIN_TANGENTS {
            return false;
        }
        let mut result = false;
        for &c in circles {
            result |= self.circle_star_tangent_prunes(c);
        }
        result
    }

    /// The inline case of the decompiled lines 1014 to 1088 of 0xa41d80 (`LABEL_106`) for the circle `c`. The result
    /// is `true` if the case prunes. O(b³) for b bonds of a node.
    ///
    /// P is `concentric_point(c, false)`; with no P the case does nothing. S is the stack of all the TANGENT bonds of
    /// `c` (`store_all_bonds(7)`, passive bonds also), read from the top. For each bond of S whose d node has an active
    /// first bond (+120, +52 is 0) and the help point class 0 (+280), and whose other node L is a line: each active
    /// SYMMETRY bond of L (`store_all_active(40)`, from the top) with its star partner Q (`DCM2_h_node::star_partner`)
    /// and its axis X (slot 287 of the d node). If P is `coincident_to` X, L is `parallel` to X, and S has a bond to
    /// the identity class of Q (`tangent_to(c, Q, &h, S)`, 0x5f2d20, the first from the top, passive bonds also),
    /// the d node of that bond gets `prune(14)` (slot 58). S stays as it is after a prune.
    pub(crate) fn circle_star_tangent_prunes(&mut self, c: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(c, false) else {
            return false;
        };
        let tangents = self.all_bonds_stack(c, ConstraintKind::TANGENT);
        let mut result = false;
        for &h in &tangents {
            let d = self.bonds[h].d_node;
            let first = self.d_nodes[d].bonds[0];
            let line = self.other_node(h);
            if self.bonds[first].passive
                || self.d_nodes[d].help_point_class != 0
                || self.geometry(line).kind != GeometryKind::LINE
            {
                continue;
            }
            for hs in self.active_stack(line, SYMMETRY) {
                let partner = self.star_partner(hs);
                let axis = self.star_axis(self.bonds[hs].d_node);
                if !self.coincident_to(centre, axis) || !self.g_parallel(line, axis) {
                    continue;
                }
                let Some(t) = self.tangent_bond_in(&tangents, partner) else {
                    continue;
                };
                let _ = self.prune_d_node(self.bonds[t].d_node, NodeStatus::Pruned);
                result = true;
            }
        }
        result
    }

    /// `DCM2_g_node::tangent_to(g, &h, stack)` (0x5f2d20) with a stack: the first bond of `stack` (in the read order,
    /// passive bonds also) whose other node has the identity class (+144, more than 0) of `g`. O(b).
    fn tangent_bond_in(&self, stack: &[Id<Bond>], g: Id<GNode>) -> Option<Id<Bond>> {
        let class = self.g_nodes[g].identity_class;
        stack.iter().copied().find(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0 && other == class
        })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The circle 1 with the centre point 2 (CONCENTRIC 21) on the axis 3 (the x axis, COINCIDENT 22), and the lines
    /// 4 (y = 1) and 5 (y = −1), symmetric about the axis (SYMMETRIC 20) and tangent to the circle (TANGENT 23 and
    /// 24). Return the system, the circle, and the two TANGENT d nodes.
    fn figure() -> (System<TestApp>, Id<GNode>, [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(4, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(5, Shape::Line([0.0, -1.0], [1.0, 0.0]));
        for (id, kind) in [
            (20, DType::Symmetric),
            (21, DType::Concentric),
            (22, DType::Coincident),
            (23, DType::Tangent),
            (24, DType::Tangent),
        ] {
            app.dimensions.insert(id, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [circle, centre, axis, upper, lower] =
            [1, 2, 3, 4, 5].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let symmetric = s
            .add_d3(AppPtr::from_addr(20), upper, lower, axis)
            .expect("a SYMMETRIC");
        s.activate(symmetric);
        let mut tangents = Vec::new();
        for (id, a, b) in [
            (21, circle, centre),
            (22, centre, axis),
            (23, circle, upper),
            (24, circle, lower),
        ] {
            let d = s.add_d(AppPtr::from_addr(id), a, b).expect("a constraint");
            s.activate(d);
            if id >= 23 {
                tangents.push(d);
            }
        }
        for (x, identity, parallel) in [
            (circle, 1, 0),
            (centre, 2, 0),
            (axis, 3, 5),
            (upper, 4, 5),
            (lower, 6, 5),
        ] {
            s.g_nodes[x].identity_class = identity;
            s.g_nodes[x].classes[0] = parallel;
        }
        (s, circle, [tangents[0], tangents[1]])
    }

    /// Exactly one of the two TANGENT d nodes is redundant: the case prunes one, and the other stays active.
    #[test]
    fn a_tangent_to_the_star_partner_of_a_tangent_line_is_pruned() {
        let (mut s, circle, tangents) = figure();
        assert!(s.circle_star_tangent_prunes(circle));
        let pruned = tangents.map(|d| s.d_status(d) == NodeStatus::Pruned as i32);
        assert_eq!(
            pruned.iter().filter(|&&x| x).count(),
            1,
            "one TANGENT is pruned: {pruned:?}"
        );
        // The stack S keeps passive bonds: the second call finds the pruned TANGENT again, and the active one stays.
        s.circle_star_tangent_prunes(circle);
        let again = tangents.map(|d| s.d_status(d) == NodeStatus::Pruned as i32);
        assert_eq!(again, pruned);
    }

    /// An axis that is not parallel to the tangent line, or no centre point on the axis, gives no prune.
    #[test]
    fn the_axis_must_be_parallel_to_the_line_and_go_through_the_centre() {
        let (mut s, circle, tangents) = figure();
        let axis = s.other_node(s.d_nodes[tangents[0]].bonds[0]);
        let axis = s.star_axis(
            s.active_stack(axis, super::SYMMETRY)
                .first()
                .map(|&h| s.bonds[h].d_node)
                .expect("a star bond of the line"),
        );
        s.g_nodes[axis].classes[0] = 7;
        assert!(!s.circle_star_tangent_prunes(circle));
        s.g_nodes[axis].classes[0] = 5;
        s.g_nodes[axis].identity_class = 0;
        assert!(!s.circle_star_tangent_prunes(circle));
        assert!(tangents.iter().all(|&d| s.d_status(d) != NodeStatus::Pruned as i32));
    }

    /// The walk of the circles needs a TANGENT count (global data +44) of 2 or more.
    #[test]
    fn the_walk_needs_two_tangents() {
        let (mut s, circle, tangents) = figure();
        let p = s.main;
        s.partitions[p].global_data.circles = 1;
        s.partitions[p].global_data.tangents = 1;
        let circles = s.circle_case_stack(p);
        assert_eq!(circles, vec![circle]);
        assert!(!s.circle_walk_cases(p, &circles));
        s.partitions[p].global_data.tangents = 2;
        assert!(s.circle_walk_cases(p, &circles));
        assert!(tangents.iter().any(|&d| s.d_status(d) == NodeStatus::Pruned as i32));
    }
}
