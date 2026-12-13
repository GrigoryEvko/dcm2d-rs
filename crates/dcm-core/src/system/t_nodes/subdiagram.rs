//! The t node steps of `DCM2_subdiagram::not_resolvable()` (0xab9bb0, decompiled lines 222 thru 309, task C.1pr):
//! the fixed neighbours that are t nodes of interpolation conditions (step 8), and the test of the fixed neighbours
//! that the application did not fix (step 9).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{FixedState, GNode};

/// Bit 27 of the g node flag word +488 (bit 3 of the byte +491): `application_fixed` (0x5e35f0) reads it
const BIT_491_3: u32 = 0x0800_0000;

impl<F: Application> System<F> {
    /// The step 8 of `not_resolvable` (0xab9bb0): `true` if a fixed neighbour of `fixed` is a t node (slot 279,
    /// `t_node`) with an interpolation condition (+592) whose scalar class includes a contradiction, and whose curve
    /// (slot 377) or the set of that curve (`my_set(false)`) is a member of `members`. O(f·m) for f fixed neighbours
    /// and m members.
    ///
    /// # Panics
    ///
    /// For such a t node with no type class (the original reads a null pointer).
    pub(crate) fn interp_t_neighbour_not_resolvable(&self, members: &[Id<GNode>], fixed: &[Id<GNode>]) -> bool {
        for &g in fixed {
            let Some(data) = self.g_nodes[g].t_node.as_deref() else {
                continue;
            };
            if data.interp_condition.is_none() || !self.type_classes.class(self.t_class(g)).includes_contradiction() {
                continue;
            }
            let curve = self.t_parametric(g).expect("a t node has its curve");
            let set = self.my_set(curve);
            if members.iter().any(|&m| m == curve || Some(m) == set) {
                return true;
            }
        }
        false
    }

    /// The step 9 of `not_resolvable` (0xab9bb0) for a subdiagram that is not local (slot 13, `local_subdiagram`) and
    /// that has t nodes (+376): `true` if a fixed neighbour A that the application did not fix
    /// ([`Self::application_fixed`] is `false`) has a bond to another fixed neighbour B whose d node is not satisfied.
    /// O(f²·b) for f fixed neighbours and b bonds.
    ///
    /// For each A of `fixed` from the first, and each B of `fixed` at another index: the walk of all the bonds of A
    /// (the list +168, from the head). A d node with no star node (slot 279, `star_node`) and no third node (slot
    /// 172, `third_node`: the hx node +304, the third geometry of the port), whose other bond is on B, and that slot
    /// 107 (`satisfied(1, 0, false)`) gives as not satisfied makes the result `true`.
    ///
    /// # Panics
    ///
    /// For a `DCM2_external_equal_d_node` (its slot 172, 0x61f210, has no port here), and for the panics of the
    /// satisfied test.
    pub(crate) fn fixed_neighbours_not_resolvable(&self, fixed: &[Id<GNode>]) -> bool {
        for (i, &a) in fixed.iter().enumerate() {
            if self.application_fixed(a) {
                continue;
            }
            for (j, &b) in fixed.iter().enumerate() {
                if i == j {
                    continue;
                }
                for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds) {
                    let d = self.bonds[h].d_node;
                    if self.star_of_d(d).is_some() {
                        continue;
                    }
                    assert!(
                        !self.is_external_equal_d(d),
                        "the third node of a DCM2_external_equal_d_node (0x61f210) in not_resolvable (0xab9bb0) comes \
                         with task {}",
                        super::TASK
                    );
                    if self.d_nodes[d].extra[0].is_none()
                        && self.other_node(h) == b
                        && !self.d_node_satisfied_option(d, 1)
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `DCM2_g_node::application_fixed()` (0x5e35f0): a fixed node (+140 is 0) with the bit 3 of the byte +491, or a
    /// fixed node with the drag status 0, 4, or 9 or more (`ja` on the status, and on the status minus 5). O(1).
    #[must_use]
    pub fn application_fixed(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        node.fixed == FixedState::FIXED && (node.flags & BIT_491_3 != 0 || self.fixed_not_dragged(g))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::BIT_491_3;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn a_fixed_point_with_no_drag_is_application_fixed_and_a_free_point_is_not() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        assert!(!s.application_fixed(g), "a new point is free");
        s.fix(g);
        assert!(s.application_fixed(g));
        s.g_nodes[g].flags |= BIT_491_3;
        assert!(s.application_fixed(g), "the bit 3 of the byte +491 gives true at once");
        assert!(
            !s.fixed_neighbours_not_resolvable(&[g]),
            "one fixed neighbour has no pair"
        );
    }
}
