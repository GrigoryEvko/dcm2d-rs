//! `DCM2_equivalent_and_symmetric(dimension_list, system_dimension_list, global)` (0xa62220, decompiled line 813 of
//! `prune_overconstrained`). The rule does not read its first argument.
//!
//! The rule returns `false` at once if the SYMMETRIC count (global data +52) is 0. Else it walks
//! `system_dimension_list` from the head. A d node of the type 41 (the star d node of the axis of a symmetry star)
//! with an active first bond gives the two ends A (slot 282) and B (slot 283) of the star and the axis X (the node of
//! the first bond). The rules of the geometry type of A are in [`System::equivalent_and_symmetric_of`]. The result is
//! `true` if one rule acts, and then the caller starts the rules again.
//!
//! The new d nodes go to the head of the list, thus the walk does not read them. A prune of a star does not move the
//! d node to a different list.
//!
//! Measured with `gdb` (the effect files of task C.1gk, and a breakpoint on each make and prune of the rule, task
//! C.1gs): the rule acts in 8 CAD models (size 30). In 7 models (the seeds 14701, 24381, 30828, 33723, 36706, 36905,
//! and 39557) the act is the IDENTICAL of two lines that are perpendicular to the axis (0xa62b33, then the prune at
//! 0xa62b47). In the seed 54 it is the IDENTICAL of a line of one identity class with its partner and the axis
//! (0xa62bed, then the prune at 0xa62433). `collect_constraint_loops(2)` is `false` in each measured call. The
//! circle and ellipse rules do not act in the measure.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The internal type 41: the star d node of the axis of a symmetry star.
const AXIS_SYMMETRY: i32 = 41;
/// The bit 0 of d node +296: an identity d node.
const D_IDENTITY: u32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_equivalent_and_symmetric` (0xa62220) of the partition `p`: refer to the module doc. O(s·b) for s star d
    /// nodes of the type 41 and b bonds at their ends, plus the makes.
    ///
    /// # Panics
    ///
    /// As [`Self::equivalent_and_symmetric_of`].
    pub(crate) fn equivalent_and_symmetric(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.symmetric == 0 {
            return false;
        }
        let system = self.partitions[p].system_dimensions;
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            let first = self.d_nodes[d].bonds[0];
            if self.d_nodes[d].kind.0 != AXIS_SYMMETRY || self.bonds[first].passive {
                continue;
            }
            result |= self.equivalent_and_symmetric_of(p, d, system);
        }
        result
    }

    /// The rules of [`Self::equivalent_and_symmetric`] for the type 41 d node `d` with the ends A and B and the axis X
    /// (decompiled lines 69 to 418). The result is `true` if a rule acts. O(b) in the bonds of the nodes, plus the
    /// makes.
    ///
    /// - A line A (lines 308 to 418): if A and B have one identity class (+144, more than 0), A is parallel to X, and
    ///   `allowed_implication(A, X)`: the IDENTICAL of A and X (if A is not X), then slot 58 of `d` with the status
    ///   15. Else, with A and B in different classes, if A is parallel to B, A is perpendicular to X, and
    ///   `allowed_implication(A, B)`: the IDENTICAL of A and B, then the prune of `d`.
    /// - A circle A (the types 2 and 12, lines 75 to 164): if A is concentric to B (the class +152) and
    ///   `allowed_implication(A, B)`: the IDENTICAL of A and B, the prune of `d`, then [`Self::centre_on_axis`].
    /// - An ellipse A (the type 3, lines 167 to 306): A must be concentric to B, and A and B must not have one
    ///   identity class. If A is parallel to B, A is parallel or perpendicular to X, and `allowed_implication(A,
    ///   B)`: the IDENTICAL of A and B and the prune of `d`. Then, in each case, [`Self::centre_on_axis`].
    ///
    /// The IDENTICAL is `make_constraint(IDENTICAL, .., NOT_SPECIFIED, false, true)` (0x5f12d0, [`Self::make_identical`])
    /// into `system_dimension_list`. Slot 58 of a symmetry star d node (`DCM2_star_d_node::prune`, 0x9caf90) prunes
    /// the whole star.
    ///
    /// # Panics
    ///
    /// If `collect_constraint_loops(2)` is `true` at an act: the `DCM2_constraint_loop` "equivalent_and_symmetric"
    /// comes with task B.4. Also as [`Self::centre_on_axis`].
    fn equivalent_and_symmetric_of(&mut self, p: Id<Partition>, d: Id<DNode>, system: Id<NodeList<DNode>>) -> bool {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 41 is a star d node of a symmetry star");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        match self.geometry(a).kind.0 {
            1 => {
                if class(self, a) > 0 && class(self, a) == class(self, b) {
                    if !self.g_parallel(a, axis) || !self.allowed_implication(a, axis) {
                        return false;
                    }
                    self.assert_no_equivalent_and_symmetric_loop(p);
                    if a != axis {
                        let _ = self.make_identical(p, a, axis, system);
                    }
                    self.prune_symmetry_star_d(d);
                    return true;
                }
                if !self.g_parallel(a, b) || !self.perpendicular(a, axis) || !self.allowed_implication(a, b) {
                    return false;
                }
                self.assert_no_equivalent_and_symmetric_loop(p);
                let _ = self.make_identical(p, a, b, system);
                self.prune_symmetry_star_d(d);
                true
            }
            2 | 12 => {
                if !self.concentric(a, b) || !self.allowed_implication(a, b) {
                    return false;
                }
                self.assert_no_equivalent_and_symmetric_loop(p);
                let _ = self.make_identical(p, a, b, system);
                self.prune_symmetry_star_d(d);
                let _ = self.centre_on_axis(p, a, axis, system);
                true
            }
            3 => {
                if !self.concentric(a, b) || (class(self, a) > 0 && class(self, a) == class(self, b)) {
                    return false;
                }
                let identical = self.g_parallel(a, b)
                    && (self.g_parallel(a, axis) || self.perpendicular(a, axis))
                    && self.allowed_implication(a, b);
                if identical {
                    self.assert_no_equivalent_and_symmetric_loop(p);
                    let _ = self.make_identical(p, a, b, system);
                    self.prune_symmetry_star_d(d);
                }
                self.centre_on_axis(p, a, axis, system) || identical
            }
            _ => false,
        }
    }

    /// The COINCIDENT of the axis X and the centre point of the circle or ellipse `a` (decompiled lines 108 to 139
    /// and 232 to 301). The result is `true` if the COINCIDENT is made. O(b) in the bonds of the centre point.
    ///
    /// `DCM2_g_node::a_concentric_point(a, list, false, null)` (0x5ffdc0) gives the concentric point Q of `a`
    /// (`concentric_point(false)`). If Q is symmetric to itself about X (slot 261 with `false`, that is Q is on X), or
    /// if `allowed_implication(X, Q)` is `false`, there is no make. Else `make_constraint(Q, COINCIDENT, list, null,
    /// true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) on X: refer to [`Self::make_prune_coincident`].
    ///
    /// # Panics
    ///
    /// For `a` with no concentric point: the new internal point and its CONCENTRIC of `a_concentric_point` come with
    /// task B.5.
    fn centre_on_axis(&mut self, p: Id<Partition>, a: Id<GNode>, axis: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let Some(centre) = self.concentric_point(a, false) else {
            panic!(
                "the new concentric point of a_concentric_point (0x5ffdc0) in DCM2_equivalent_and_symmetric (0xa62220) \
                 comes with task B.5"
            )
        };
        if self.self_symmetric_with(centre, axis, false) || !self.allowed_implication(axis, centre) {
            return false;
        }
        self.assert_no_equivalent_and_symmetric_loop(p);
        let _ = self.make_prune_coincident(p, axis, centre, list);
        true
    }

    /// `DCM2_g_node::make_constraint(g2, kind, list, null, true, null, true, NOT_SPECIFIED, a9, false)` (0x5f0ff0) on
    /// `g1` for a new d node of a rule of the prune: the d node constructor, slot 39 (`just_constructed`), and slot 51
    /// (`initialise(0, true, false)`) with slot 258 (`set_alignment`) and slot 210 (`update_type_classes`). Then,
    /// with the bit 0 of +296, `prune_identity_class(g1, class of g2, false, d)`. The alignment is not specified,
    /// thus `DCM2_pp_alignment_handler::add_constraint` does not occur. The result is the new d node at the head of
    /// `list`. O(1), plus the type classes and the identity walk.
    pub(crate) fn make_prune_coincident(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.make_unpruned_constraint(g1, g2, ConstraintKind::COINCIDENT, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        if self.d_nodes[d].flags & D_IDENTITY != 0 {
            let class = self.g_nodes[g2].identity_class;
            self.prune_identity_class_of_new(g1, class, d);
        }
        d
    }

    /// The test of `collect_constraint_loops(2)` before an act of [`Self::equivalent_and_symmetric_of`]. O(1).
    ///
    /// # Panics
    ///
    /// If the loops of the kind 2 are on: the `DCM2_constraint_loop` "equivalent_and_symmetric" comes with task B.4.
    fn assert_no_equivalent_and_symmetric_loop(&self, p: Id<Partition>) {
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the DCM2_constraint_loop of DCM2_equivalent_and_symmetric (0xa62220) comes with task B.4"
        );
    }
}

#[cfg(test)]
mod tests {
    use crate::system::System;
    use crate::system::test_app::TestApp;

    /// With no SYMMETRIC d node the count +52 is 0, and the rule gives `false`.
    #[test]
    fn no_symmetric_constraint_gives_false() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        assert!(!s.equivalent_and_symmetric(main));
    }
}
