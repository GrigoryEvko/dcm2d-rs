//! `DCM2_imply_equal_radius_pattern_diamonds(unknown_list)` (0x7d85a0): the rule of `prune_overconstrained`
//! (0x644410, decompiled line 1425) for the equal radius diamonds of a pattern (task B.4).
//!
//! For each pattern node, the static `imply_equal_radius_pattern_diamonds(tree)` (0x7c8150) looks for two points P and
//! Q of the pattern tree on one circle C1, and a point R of the tree on a circle C2 with the radius class of C1. With
//! the bond data of the four COINCIDENT bonds, `DCM2_pat_top_eqr_pattern_diamonds` can then make a PATTERNED d node
//! between C1 and C2 (`DCM2_g_node::make_pattern_constraint`).
//!
//! Measured with `gdb` in `x2_comsol_pattern`, in the 161 CAD seeds of the generator that stopped at this rule, and in
//! 86 other CAD seeds with patterns (size 30): 6566 calls, 3313 trees, and 5390 tree nodes, all points. The points
//! have 4006 active COINCIDENT bonds, 592 of them to a circle C1 of a linear pattern. 17 C1 have only one COINCIDENT.
//! The other C1 have 1298 points Q, 723 of them not in the identity class of P. For each of these Q, `mult(P, Q)` and
//! `contains(Q)` give `false`. Thus the walk of the tree from Q never starts, and the rule gives 0.

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, GNode};
use super::super::{Partition, System};
use super::tree::{PatternTree, points_and_circles};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `DCM2_imply_equal_radius_pattern_diamonds(unknown_list)` (0x7d85a0). The result is `true` if the rule makes a
    /// constraint. O(p·(n + b)) for the p pattern nodes of `unknown_list` and the n nodes and b bonds of their trees.
    ///
    /// For each linear or circular pattern node of `unknown_list` (the types 16 and 17), from the head of the list: slot
    /// 135 (`pattern_node`, the node itself), the tree `DCM2_pattern_tree(pattern, true, true, false,
    /// points_and_circles)` ([`Self::pattern_tree_with`]), and [`Self::equal_radius_pattern_diamonds_of`].
    ///
    /// # Panics
    ///
    /// At the panics of [`Self::pattern_tree_with`] and [`Self::equal_radius_pattern_diamonds_of`].
    pub(crate) fn imply_equal_radius_pattern_diamonds(&self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let mut made = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if matches!(
                self.geometry(g).kind,
                GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
            ) {
                let tree = self.pattern_tree_with(g, Some(points_and_circles));
                made |= self.equal_radius_pattern_diamonds_of(&tree);
            }
        }
        made
    }

    /// The static `imply_equal_radius_pattern_diamonds(tree)` (0x7c8150) up to the walk of the tree from Q. The result
    /// is `false`. O(t·c·q) for the t nodes of the tree, the c COINCIDENT bonds of each point, and the q COINCIDENT bonds
    /// of each circle.
    ///
    /// For each node P of the tree that is a point, in the sequence of the list from the head (+8):
    ///
    /// 1. For each active COINCIDENT bond of P (`store_all_active(6)`, 0x5ea880, from the top of the stack), the node
    ///    C1 at the other end must be a circle (the type 2 or 12). For a circular pattern, C1 must not be concentric
    ///    (`DCM2_g_node::concentric`) to the reference of the pattern (slot 369).
    /// 2. C1 must have 2 or more active COINCIDENT bonds.
    /// 3. For each of them (from the top of the stack), the node Q at the other end must be a point. Q must not be in
    ///    the positive identity class (+144) of P, and `mult(it, Q)` (0x7fe2d0, from the tree node of P) must give
    ///    `false`. Then `contains(Q)` (0x7fe150) must give `true`.
    ///
    /// No measured call takes a tree node that is not a point, or a circular pattern with a circle C1. The port has
    /// these two skips from the disassembly: they come before the circle test of the guard that this function replaces,
    /// thus a named panic there could stop a model that the guard let continue. Each branch of step 3 that no measured
    /// call takes stops by name.
    ///
    /// # Panics
    ///
    /// For each branch of step 3 that no measured call takes (task B.4):
    ///
    /// - Q is not a point (the skip at 0x7c83da).
    /// - `mult(it, Q)` gives `true` (the skip at 0x7c8419).
    /// - `contains(Q)` gives `true`: the walk of the tree from Q (0x7c84e0).
    fn equal_radius_pattern_diamonds_of(&self, tree: &PatternTree) -> bool {
        let pattern = tree.pattern;
        let circular = self.geometry(pattern).kind == GeometryKind::CIRCULAR_PATTERN;
        let reference = self.pattern_reference(pattern);
        for (it, node) in tree.nodes.iter().enumerate() {
            let p = node.g;
            if self.geometry(p).kind != GeometryKind::POINT {
                continue;
            }
            let class_p = self.g_nodes[p].identity_class;
            for h in self.coincident_stack(p) {
                let c1 = self.other_node(h);
                if !matches!(
                    self.geometry(c1).kind,
                    GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
                ) || (circular && self.concentric(c1, reference))
                {
                    continue;
                }
                let on_c1 = self.coincident_stack(c1);
                if on_c1.len() <= 1 {
                    continue;
                }
                for hq in on_c1 {
                    let q = self.other_node(hq);
                    assert!(
                        self.geometry(q).kind == GeometryKind::POINT,
                        "the skip of a COINCIDENT of a circle to a node that is not a point in \
                         imply_equal_radius_pattern_diamonds (0x7c83da) comes with task B.4"
                    );
                    let class_q = self.g_nodes[q].identity_class;
                    if class_q > 0 && class_q == class_p {
                        continue;
                    }
                    assert!(
                        tree.mult_from(it, class_p, class_q).is_none(),
                        "the skip of a point with a multiplier from P in imply_equal_radius_pattern_diamonds (0x7c8419) \
                         comes with task B.4"
                    );
                    assert!(
                        !tree.contains(class_q),
                        "the walk of the tree from a point on a circle in imply_equal_radius_pattern_diamonds \
                         (0x7c84e0) comes with task B.4"
                    );
                }
            }
        }
        false
    }

    /// The active COINCIDENT bonds of `g` (`store_all_active(6, stack, null)`, 0x5ea880) from the top of the stack: the
    /// reverse of the sequence of the pushes. O(n + b) in the identicals of `g`.
    fn coincident_stack(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        bonds.reverse();
        bonds
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::super::prune_guards::tests::{constrain, points};
    use super::super::tree::tests::with_classes;
    use crate::model::kinds::ConstraintKind;
    use crate::system::test_app::Shape;

    #[test]
    fn a_point_on_a_circle_with_one_coincident_gives_no_constraint() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        assert!(!s.imply_equal_radius_pattern_diamonds(s.main));
    }

    /// Two points of one star on one circle: `mult(P, Q)` gives the multiplier of the star. No measured call skips Q
    /// there.
    #[test]
    #[should_panic(expected = "the skip of a point with a multiplier from P in imply_equal_radius_pattern_diamonds")]
    fn two_points_of_one_star_on_a_circle_stop_at_the_skip_of_the_multiplier() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[2], circle, ConstraintKind::COINCIDENT);
        let _ = s.imply_equal_radius_pattern_diamonds(s.main);
    }

    #[test]
    #[should_panic(expected = "the skip of a COINCIDENT of a circle to a node that is not a point")]
    fn a_circle_with_a_coincident_line_stops() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[0], circle, ConstraintKind::COINCIDENT);
        let _ = s.imply_equal_radius_pattern_diamonds(s.main);
    }

    /// A point of the tree and a point that is not in the tree on one circle: `contains(Q)` gives `false`.
    #[test]
    fn a_point_that_is_not_in_the_tree_gives_no_constraint() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        s.app.shapes.insert(5, Shape::Point([0.0, 2.0]));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        let point = s.add_g(AppPtr::from_addr(5)).expect("the point 5");
        s.g_nodes[point].identity_class = 7;
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        constrain(&mut s, point, circle, ConstraintKind::COINCIDENT);
        assert!(!s.imply_equal_radius_pattern_diamonds(s.main));
    }

    /// A point Q of the tree on the circle with no multiplier from P: the walk of the tree from Q.
    #[test]
    #[should_panic(expected = "the walk of the tree from a point on a circle in imply_equal_radius_pattern_diamonds")]
    fn a_point_of_the_tree_with_no_multiplier_stops_at_the_walk() {
        let (mut s, g, d) = points();
        with_classes(&mut s, &g);
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[2], circle, ConstraintKind::COINCIDENT);
        // A second tree for the same pattern: the tree node of g[2] gets another root, thus `mult` gives `false`.
        let star = s.d_nodes[d].star.expect("the PATTERNED d node has its star");
        let pattern = s.star_third_node(star);
        let mut tree = s.pattern_tree_with(pattern, Some(super::points_and_circles));
        tree.nodes[1].root = tree.nodes[1].g;
        let _ = s.equal_radius_pattern_diamonds_of(&tree);
    }
}
