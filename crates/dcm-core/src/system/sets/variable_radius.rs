//! The variable radius member of a set (task G.7, part b): `DCM2_g_node::variable_radius_set(kind)` (0x900170),
//! which `check_set_resolvable` (0x900ef9) calls for a variable circle with support rows that do not go to its
//! centre.

use dcm_frustum::app::Application;

use super::D_IDENTITY;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// The set kind 2 of `check_set_resolvable`: `variable_radius_set` gives `false` for it.
const KIND_2: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_g_node::variable_radius_set(kind)` (0x900170) on `g`: `true` if `g` and each of its identicals are
    /// variable circles, and one of their bonds is a support of the radius. O(n·b) in the identicals and their active
    /// bonds.
    ///
    /// The steps of the original:
    ///
    /// 1. `false` if `g` is not a variable circle (`a_variable_circle`), or for the set kind 2.
    /// 2. `stack_identicals(stack, null, 0)` gives `g` and its identicals. The loop takes each node from the top.
    /// 3. A node that is not a variable circle gives `false`.
    /// 4. For each of the first (active count, +16) bonds of the node from the head: a bond that does not go to the
    ///    centre (`DCM2_h_node::to_circle_centre`), with a d node without the identity bit (bit 0 of d +296), is a
    ///    support of the radius. If `internal_to_resolvable_set(kind)` of its d node gives 1, the result is `false`.
    /// 5. The result is `true` if the loop found a support of the radius, else `false`.
    ///
    /// The result does not change with the order of the stack. The original returns the byte in `al`, and the
    /// caller reads only `al` (0x900efe).
    ///
    /// # Panics
    ///
    /// For a node with identicals (`stack_identicals`, task K.6b), and for the panics of
    /// [`Self::to_circle_centre`].
    #[must_use]
    pub fn variable_radius_set(&self, g: Id<GNode>, kind: i32) -> bool {
        if !self.a_variable_circle(g) || kind == KIND_2 {
            return false;
        }
        let mut found = false;
        for m in self.stack_identicals(g).into_iter().rev() {
            if !self.a_variable_circle(m) {
                return false;
            }
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if self.to_circle_centre(h) || self.d_nodes[d].flags & D_IDENTITY != 0 {
                    continue;
                }
                if self.internal_to_resolvable_set(d, kind) == 1 {
                    return false;
                }
                found = true;
            }
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A circle with no radius, a centre point with a `CONCENTRIC`, and an end point with a `COINCIDENT`. Each bond
    /// is active. The result is the system, the circle, and the centre.
    fn circle() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([1.5, 1.2], 0.6));
        s.app.shapes.insert(2, Shape::Point([1.5, 1.2]));
        s.app.shapes.insert(3, Shape::Point([2.1, 1.2]));
        let [c, centre, end] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Concentric, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.add_d(AppPtr::from_addr(10), c, centre).expect("add_d gives a node");
        s.add_d(AppPtr::from_addr(11), c, end).expect("add_d gives a node");
        for (g, n) in [(c, 2), (centre, 1), (end, 1)] {
            s.g_nodes[g].bond_counts.0[0] = n;
        }
        (s, c, centre)
    }

    #[test]
    fn a_variable_circle_with_a_point_on_it_is_a_variable_radius_set() {
        let (s, c, centre) = circle();
        assert!(s.a_variable_circle(c));
        assert!(s.variable_radius_set(c, 0));
        assert!(s.variable_radius_set(c, 1));
        // The set kind 2 and a node that is not a variable circle give `false`.
        assert!(!s.variable_radius_set(c, 2));
        assert!(!s.variable_radius_set(centre, 0));
    }

    #[test]
    fn a_circle_with_only_its_centre_has_no_support_of_the_radius() {
        let (mut s, c, _) = circle();
        // The active count 1 keeps only the first bond of the list: the walk sees one bond.
        s.g_nodes[c].bond_counts.0[0] = 1;
        let first = s.active_bonds(c)[0];
        let to_centre = s.to_circle_centre(first);
        assert_eq!(s.variable_radius_set(c, 0), !to_centre);
    }
}
