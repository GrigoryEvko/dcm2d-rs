//! The external bonds of a set (task G.7, part b): the static `find_external_bonds(g, stack, kind)` (0x8ffb40),
//! which `DCM2_g_node::get_active_bonds` (0x905980) calls for the code 6.

use dcm_frustum::app::Application;

use super::SetWalk;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The constraint type `EQUAL_RADIUS` (12): a bond of this type is not an external bond.
const EQUAL_RADIUS: i32 = 12;

impl<F: Application> System<F> {
    /// The static `find_external_bonds(g, stack, kind)` (0x8ffb40): the active bonds from the members of the set of
    /// `g` to the nodes that are not members. The result is a stack: the first item is the bottom, and the last item
    /// is the top. O(n·b) in the members and their bonds.
    ///
    /// The steps of the original:
    ///
    /// 1. `get_possibly_resolvable_set(stack, F, kind, false, &required, 0, null, null)` (0x8ffbd3) puts the members
    ///    on a g node stack, with the flag F on each member. The result of the walk is not read.
    /// 2. For each member from the top of that stack (the last member of the walk first), and for each of its first
    ///    (active count, +16) bonds from the head: a bond with a d node of a type that is not `EQUAL_RADIUS` (12) and
    ///    with an other node without F goes on the stack.
    /// 3. The flag F clears on each member.
    ///
    /// Measured with `gdb` in `g7_comsol_arc`: for the centre point with the code 6 and +292 = 0, the members are
    /// the point and the circle. The stack has the bond of the circle to the end point 2 at the bottom, and the bond
    /// of the point to the line 5 at the top.
    ///
    /// # Panics
    ///
    /// For the panics of the walk (`get_possibly_resolvable_set`).
    #[must_use]
    pub fn find_external_bonds(&self, g: Id<GNode>, kind: i32) -> Vec<Id<Bond>> {
        let mut walk = SetWalk::default();
        let _ = self.get_possibly_resolvable_set(g, &mut walk, kind, false, 0, None);
        let mut stack = Vec::new();
        for &m in walk.members.iter().rev() {
            for h in self.active_bonds(m) {
                let external = !walk.flagged.contains(&self.other_node(h));
                if external && self.d_nodes[self.bonds[h].d_node].kind.0 != EQUAL_RADIUS {
                    stack.push(h);
                }
            }
        }
        stack
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn the_external_bonds_of_a_centre_and_its_circle() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([1.5, 1.2], 0.6));
        s.app.shapes.insert(2, Shape::Point([2.1, 1.2]));
        s.app.shapes.insert(4, Shape::Point([1.5, 1.2]));
        s.app.shapes.insert(5, Shape::Line([1.5, 1.2], [1.0, 0.0]));
        let [circle, end, centre, line] =
            [1, 2, 4, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::Concentric, 0.0));
        s.app.dimensions.insert(13, (DType::Coincident, 0.0));
        let on_circle = s.add_d(AppPtr::from_addr(10), circle, end).expect("add_d gives a node");
        s.add_d(AppPtr::from_addr(12), circle, centre)
            .expect("add_d gives a node");
        let on_line = s
            .add_d(AppPtr::from_addr(13), line, centre)
            .expect("add_d gives a node");
        for (g, n) in [(circle, 2), (end, 1), (centre, 2), (line, 1)] {
            s.g_nodes[g].bond_counts.0[0] = n;
        }
        let stack = s.find_external_bonds(centre, 0);
        let d_of = |h| s.bonds[h].d_node;
        // The walk goes from the centre to the circle through the CONCENTRIC. The circle is the top member, thus its
        // bond goes on the stack first.
        assert_eq!(stack.iter().map(|&h| d_of(h)).collect::<Vec<_>>(), [on_circle, on_line]);
        assert_eq!(s.bonds[stack[0]].g_node, circle);
        assert_eq!(s.bonds[stack[1]].g_node, centre);
    }
}
