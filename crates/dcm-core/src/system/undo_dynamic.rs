//! The undo flags of a dynamic solve: `set_undo_for_dynamic` of the g nodes, of the v nodes, and of their help
//! objects (notes section 123.4).
//!
//! A geometry keeps the flag in bit 0 of +372 (`DCM2_geometry::set_undo_for_dynamic`, 0x5b0440), and a help object
//! keeps it in its byte +24 (`DCM2_help_point::set_undo_for_dynamic`, 0x61c450). The resets of the geometry (0x5b4eb0)
//! and of the help parameter (0x61bcf0) read the flag in the states 4, 5, and 8. The plain resolve of a node clears
//! the flags if a root construction cleared `keep` (measured with `gdb` in `b3_point_ellipse_distance`), and
//! `clean_up_nodes` sets them again.
//!
//! Measured with `gdb` in `b3_ellipse_point_radii`: the first `re_evaluate` (step 14) clears the flag of the ellipse
//! (0x5b0440 with the type 3) and of its help parameter (0x61c450) one time each, and sets no flag. The original sets
//! the flags of the ellipse, of the point, and of the help parameter again only after the second `re_evaluate` (step
//! 23), after two calls of `clean_up_nodes`. The port gives the same five calls in the same order.

use dcm_frustum::app::Application;

use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{Bond, GNode, VNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// Slot 75 of the g node `g` with the arguments (`on`, false, true): refer to [`Self::set_g_undo_for_dynamic_with`].
    /// O(n) in the members of a set and of its split sets.
    pub(crate) fn set_g_undo_for_dynamic(&mut self, g: Id<GNode>, on: bool) {
        self.set_g_undo_for_dynamic_with(g, on, true);
    }

    /// Slot 75 of the g node `g`, `set_undo_for_dynamic(on, false, split_sets)`. The second argument is false for
    /// each caller of the port, thus the d nodes of the bonds do not change. O(n) in the members of a set and of its
    /// split sets.
    ///
    /// - A variable g node (0xb7be10) changes only the flag of its scalar freedom.
    /// - A set g node (`DCM2_set_g_node::set_undo_for_dynamic`, 0x964820) first calls slot 75 with (`on`, false,
    ///   false) on each member of its member list (slot 26), from the head. Then the base function runs with (`on`,
    ///   false, false). Last, with `on` false and `split_sets`, it stacks the split sets
    ///   ([`Self::split_sets_of`]) and calls slot 75 with (false, false, false) on each stacked set other than `g`.
    /// - The base function (`DCM2_g_node::set_undo_for_dynamic`, 0x5ee770): a geometry with none of the type bits
    ///   0xA703800 gets slot 41 (`set_undo_for_dynamic(on)`, 0x5b0440), and bit 0 of +372 becomes `on`. With `on`
    ///   false and `split_sets`, it stacks the split sets of `g` and calls slot 75 with (false, false, true) on each.
    ///   The stack of a node that is not a set is empty.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 12446: the constructor of the numerical g node
    /// (0x360200) calls 0x964820 for a split copy of an internal rigid set, and 0x5b0440 clears bit 0 of the copy
    /// geometry of its point member. The next re-evaluation thus resets that copy with the rigid concatenation.
    ///
    /// # Panics
    ///
    /// For a node with a type bit of a set (0x4000380) and no member list: a relative transform node (task B.5).
    pub(crate) fn set_g_undo_for_dynamic_with(&mut self, g: Id<GNode>, on: bool, split_sets: bool) {
        if self.is_app_set(g) {
            for member in self.set_members(g) {
                self.set_g_undo_for_dynamic_with(member, on, false);
            }
            self.base_set_g_undo_for_dynamic(g, on);
            if !on && split_sets {
                for set in self.split_sets_of(g) {
                    if set != g {
                        self.set_g_undo_for_dynamic_with(set, false, false);
                    }
                }
            }
            return;
        }
        assert!(
            self.geometry(g).type_bit & 0x0400_0380 == 0,
            "slot 75 (set_undo_for_dynamic) of a relative transform node comes with task B.5"
        );
        self.base_set_g_undo_for_dynamic(g, on);
        // The split sets of a node that is not a set: slot 228 of its original gives null, thus the stack is empty.
    }

    /// `DCM2_g_node_util::stack_all_split_sets(g)` (0x604bf0): slot 228 (`set_gnode`) of the original of `g` (slot
    /// 62, [`Self::split_original`]), then slot 228 of each split child of that set (`DCM2_g_node::child(i)`,
    /// 0x9b2eb0, from the index 0). Slot 228 of a set g node (0x2777c0) gives the node, and the base function
    /// (0x2834d0) gives null. A null result stops the walk, and the sets that the walk found stay on the stack. The
    /// stack gives its items from the top, that is, in the reverse sequence. O(c) in the split children.
    fn split_sets_of(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let original = self.split_original(g);
        let mut stack = Vec::new();
        if !self.is_app_set(original) {
            return stack;
        }
        stack.push(original);
        for &child in self.split_nodes.children.get(&original).into_iter().flatten() {
            if !self.is_app_set(child) {
                break;
            }
            stack.push(child);
        }
        stack.reverse();
        stack
    }

    /// The base slot 75 (`DCM2_g_node::set_undo_for_dynamic`, 0x5ee770) of `g` with no split set: refer to
    /// [`Self::set_g_undo_for_dynamic_with`]. O(1).
    pub(crate) fn base_set_g_undo_for_dynamic(&mut self, g: Id<GNode>, on: bool) {
        // Slot 75 of a variable g node (a public variable, the variable of a chain, or a rho variable) is
        // `DCM2_variable_g_node::set_undo_for_dynamic` (0xb7be10): only the byte +128 of its scalar freedom
        // (`DCM2_scalar_freedom::set_undo_for_dynamic`, 0x59a8c0) becomes `on`. `reset_for_compute` (0x599f50) reads it
        // in the states 4, 5, and 8.
        let node = &mut self.g_nodes[g];
        if let Some(rho) = node.rho_variable.as_deref_mut() {
            rho.undo_for_dynamic = on;
            return;
        }
        match (node.public_variable.as_deref_mut(), node.variable.as_deref_mut()) {
            (Some(public), _) => {
                public.undo_for_dynamic = on;
                return;
            }
            (None, Some(chain)) => {
                chain.undo_for_dynamic = on;
                return;
            }
            (None, None) => {}
        }
        let geometry = self.geometry_mut(g);
        if geometry.type_bit & NOT_GEOMETRY_BITS == 0 {
            geometry.flags_372 = if on {
                geometry.flags_372 | 1
            } else {
                geometry.flags_372 & !1
            };
        }
    }

    /// `DCM2_d_node::set_undo_for_dynamic(on)` (slot 114, 0x416690) of a d node, or `DCM2_v_node::set_undo_for_dynamic`
    /// (0xb85950) of an r node. O(1).
    ///
    /// For an internal d node of an equal derivative, slot 81 (`my_equal_derivative_d_node`) gives the equal derivative
    /// d node of its handler (+288), which gets slot 114 with `on` first. Then the d node function goes to the v node
    /// function. That function calls `DCM2_dimension_data::set_undo_hp_for_dynamic(on)` (0x3871f0): the help object of
    /// each end gets +24 = `on`. The help parameter and the help vector keep the flag (`reset_for_compute` reads it in
    /// the states 4, 5, and 8).
    pub(crate) fn set_v_undo_for_dynamic(&mut self, v: VNode, on: bool) {
        if let VNode::D(d) = v
            && let Some(super::equal_distance::EqualLink::Derivative { origin, .. }) = self.d_nodes[d].equal
        {
            self.set_v_undo_for_dynamic(VNode::D(origin), on);
        }
        let data = self.data_mut(v);
        for end in data.parameters.iter_mut().flatten() {
            end.help.undo_for_dynamic = on;
        }
        for end in data.vectors.iter_mut().flatten() {
            end.undo_for_dynamic = on;
        }
    }

    /// The undo step of `DCM2_g_node::resolve` (0x90f437 thru 0x90f490) after `DCM2_roots::calculate` gave `keep`
    /// false: for each bond h of the stack of `resolvable`, from the index 0, slot 75 of the g node of the bond list of
    /// h with (false, false, true), then slot 114 of the d node of h with `false`. O(s) in the stack.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::set_g_undo_for_dynamic`].
    pub(crate) fn clear_undo_for_dynamic(&mut self, stack: &[Id<Bond>]) {
        for &h in stack {
            let (g, d) = (self.bonds[h].g_node, self.bonds[h].d_node);
            self.set_g_undo_for_dynamic(g, false);
            self.set_v_undo_for_dynamic(VNode::D(d), false);
        }
    }

    /// The undo step of `clean_up_nodes` (0x640850, decompiled lines 145 and 146):
    /// `DCM2_g_node_list::set_undo_for_dynamic(true)` (0x72c160) on the unknown list (+56) and
    /// `DCM2_d_node_list::set_undo_for_dynamic(true)` (0x72e190) on `dimension_list` (+104) of the partition `p`. O(n)
    /// in the nodes.
    ///
    /// Each g node gets slot 75 with (true, false, true). The list function also walks the member list of a node
    /// (slot 26), but the clean up erased each set before this step. Each d node gets slot 114 with `true`.
    pub(crate) fn set_lists_undo_for_dynamic(&mut self, p: Id<Partition>) {
        let (unknown, dimensions) = (self.partitions[p].unknown, self.partitions[p].dimensions);
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.set_g_undo_for_dynamic(g, true);
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.set_v_undo_for_dynamic(VNode::D(d), true);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A system with an ellipse 1, a point 2, and a DISTANCE 10 with a help parameter on the ellipse.
    fn system() -> (System<TestApp>, Id<GNode>, Id<GNode>, Id<super::super::nodes::DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([3.5, 1.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.5);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::DISTANCE);
        (s, p, e, d)
    }

    #[test]
    fn the_resolve_step_clears_the_flags_of_the_node_and_of_the_help_parameter() {
        let (mut s, p, e, d) = system();
        let help = |s: &System<TestApp>| s.d_nodes[d].data.parameters[1].expect("an end").help.undo_for_dynamic;
        assert!(help(&s));
        assert_eq!(s.geometry(p).flags_372 & 1, 1);
        let h = s.d_nodes[d].bonds[0];
        assert_eq!(s.bonds[h].g_node, p);
        s.clear_undo_for_dynamic(&[h]);
        assert_eq!(s.geometry(p).flags_372 & 1, 0);
        assert_eq!(s.geometry(e).flags_372 & 1, 1, "the partner keeps its flag");
        assert!(!help(&s));
        // The clean up sets the flags of the unknown list and of the dimension list again.
        let main = s.main;
        s.set_lists_undo_for_dynamic(main);
        assert_eq!(s.geometry(p).flags_372 & 1, 1);
        assert!(help(&s));
    }

    #[test]
    fn a_split_parent_that_is_not_a_set_stacks_no_split_set() {
        let (mut s, p, e, _) = system();
        s.split_nodes.children.insert(p, vec![e]);
        s.set_g_undo_for_dynamic(p, false);
        assert_eq!(s.geometry(p).flags_372 & 1, 0);
    }

    #[test]
    fn a_split_set_clears_its_members_and_the_other_sets_of_its_split_family() {
        use crate::model::list::move_to_list;
        use crate::system::set_node::SetKind;
        let (mut s, p, e, _) = system();
        let main = s.main;
        let original = s
            .add_set_g_node(main, AppPtr::from_addr(20), SetKind::Rigid)
            .expect("a rigid set");
        let copy = s
            .add_set_g_node(main, AppPtr::from_addr(21), SetKind::Rigid)
            .expect("a rigid set");
        for (member, set) in [(p, original), (e, copy)] {
            let list = s.set_members_list(set);
            move_to_list(&mut s.g_nodes, &mut s.g_lists, member, Some(list), None);
        }
        s.split_nodes.children.insert(original, vec![copy]);
        s.split_nodes.parent.insert(copy, original);
        let held = |s: &System<TestApp>, g: Id<GNode>| s.geometry(g).flags_372 & 1;
        // The set function walks the members of its own list only when the flag goes on.
        s.set_g_undo_for_dynamic(copy, false);
        s.set_g_undo_for_dynamic(copy, true);
        assert_eq!(
            [held(&s, copy), held(&s, e), held(&s, original), held(&s, p)],
            [1, 1, 0, 0]
        );
        // With `on` false, the split family (the original set) also loses the flag.
        s.set_g_undo_for_dynamic(copy, false);
        assert_eq!(
            [held(&s, copy), held(&s, e), held(&s, original), held(&s, p)],
            [0, 0, 0, 0]
        );
        assert_eq!(
            s.split_sets_of(copy),
            vec![copy, original],
            "the stack gives its items from the top"
        );
    }
}
