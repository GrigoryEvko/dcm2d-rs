//! The concentric point of a circle and the coincidence of a line to a point (task G.7, part b):
//! `DCM2_g_node::concentric_point(bool)` (0x5ffc30) with its static walk `concentric_point(g, F, bool)` (0x5ff160),
//! and `DCM2_g_node::all_coincident_to(g, d, h, stack)` (0x5f2390) with the null arguments of `calculate_s_index`.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The bit 0x8000 of the g node flags (+488, the sign bit of the byte +489): the walk of `concentric_point` stops at
/// the node.
const STOP_FLAG: u32 = 0x8000;
/// The property bit 1 (d +284, the value 2) of a `CONCENTRIC` d node: the walk of `concentric_point` goes through
/// its bonds.
const CONCENTRIC_PROPERTY: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_g_node::concentric_point(active)` (0x5ffc30) on `g`: the first point in a chain of bonds from `g` whose
    /// d nodes have the property bit 1 (d +284, a `CONCENTRIC`). The result is `g` if `g` is a point. O(n + b) in the
    /// nodes and bonds of the chain.
    ///
    /// A `DCM2_auto_reset_flag` (0x5ffc56) flags each node of the walk, and its destructor clears the flags. The
    /// static `concentric_point(g, F, active)` (0x5ff160) does the same steps on each node:
    ///
    /// 1. A node with the bit 0x8000 of +488 or with the flag F gives null. Else the node gets F.
    /// 2. A point (the type 0) is the result.
    /// 3. Without `active`: each bond of the bond list (+168) from the head, also a passive bond, with the property
    ///    bit 1 of its d node gives a recursive call on the other node of the bond.
    /// 4. With `active`: the walk stops at the first passive bond (h +52). A bond whose pair is not passive and whose
    ///    d node has the property bit 1 gives a recursive call with `active`.
    /// 5. The first result that is not null is the result, else null.
    ///
    /// Measured with `gdb` in `g7_comsol_arc`: `calculate_s_index` (0x910a99) gives the circle 1, and the result is
    /// the centre point 4 of the `CONCENTRIC` 12.
    #[must_use]
    pub(crate) fn concentric_point(&self, g: Id<GNode>, active: bool) -> Option<Id<GNode>> {
        let mut flagged = Vec::new();
        self.concentric_point_walk(g, active, &mut flagged)
    }

    /// The static `concentric_point(g, F, active)` (0x5ff160): one step of [`Self::concentric_point`]. `flagged`
    /// holds the nodes with the flag F. O(n + b) in the nodes and bonds of the chain, and O(n) for each test of F.
    fn concentric_point_walk(&self, g: Id<GNode>, active: bool, flagged: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        if self.g_nodes[g].flags & STOP_FLAG != 0 || flagged.contains(&g) {
            return None;
        }
        flagged.push(g);
        if self.geometry(g).kind == GeometryKind::POINT {
            return Some(g);
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if active && self.bonds[h].passive {
                break;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
            let concentric = self.d_nodes[self.bonds[h].d_node].properties & CONCENTRIC_PROPERTY != 0;
            if !concentric || (active && self.bonds[pair].passive) {
                continue;
            }
            if let Some(point) = self.concentric_point_walk(self.bonds[pair].g_node, active, flagged) {
                return Some(point);
            }
        }
        None
    }

    /// `DCM2_g_node::all_coincident_to(point, null, null, null)` (0x5f2390) on `g`: `true` if one `COINCIDENT` bond of
    /// `g` goes to a node in the identity class (+144) of `point`, with a class more than 0. O(b) in the bonds of `g`
    /// and of its identical nodes.
    ///
    /// The original puts the `COINCIDENT` bonds of `g` on a stack with `store_all_bonds(6, stack, null)` (0x5ecc80,
    /// [`Self::store_all_bonds_of_kind`]). It then reads the stack from the top. The first bond with the other node
    /// in the class gives `true`, because its d node (h +56) is not null. With the null arguments, the original
    /// writes no d node and no bond.
    ///
    /// Measured with `gdb` in `g7_comsol_arc`: the line 5 and the centre point 4 give `true` (0x910ab9).
    #[must_use]
    pub(crate) fn all_coincident_to(&self, g: Id<GNode>, point: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        let class = self.g_nodes[point].identity_class;
        stack.iter().rev().any(|&h| {
            let other = self.other_node(h);
            let c = self.g_nodes[other].identity_class;
            c > 0 && c == class
        })
    }

    /// `DCM2_g_node::all_coincident_to(point, &d, null, null)` (0x5f2390) of `g` with an out d node:
    /// the d node of a COINCIDENT bond of `g` (`store_all_bonds(6)`, read from the top) to the identity class (+144,
    /// more than 0) of `point`, or `None`. O(b).
    ///
    /// The walk prefers a bond whose two halves are active (+52 of the bond and of its pair): the first such bond
    /// ends the walk. Else the first bond with one active half, else the first bond with no active half.
    pub(crate) fn all_coincident_d(&self, g: Id<GNode>, point: Id<GNode>) -> Option<Id<DNode>> {
        self.all_coincident_bond(g, point).map(|h| self.bonds[h].d_node)
    }

    /// `DCM2_g_node::all_coincident_to(point, &d, &h, null)` (0x5f2390) of `g`: the bond that the original writes into
    /// `h`, with the selection of [`Self::all_coincident_d`]. Its d node is the d node of the result. O(b).
    pub(crate) fn all_coincident_bond(&self, g: Id<GNode>, point: Id<GNode>) -> Option<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        let class = self.g_nodes[point].identity_class;
        let mut found: Option<(Id<Bond>, bool)> = None;
        for &h in stack.iter().rev() {
            let c = self.g_nodes[self.other_node(h)].identity_class;
            if c <= 0 || c != class {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            match (self.bonds[h].passive, self.bonds[pair].passive) {
                (false, false) => return Some(h),
                (true, true) => {
                    if found.is_none() {
                        found = Some((h, false));
                    }
                }
                _ => {
                    if !found.is_some_and(|(_, half)| half) {
                        found = Some((h, true));
                    }
                }
            }
        }
        found.map(|(h, _)| h)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The arc of `g7_comsol_arc`: the circle, the centre point with a `CONCENTRIC`, the line with a `COINCIDENT` to
    /// the centre, and the end point with a `COINCIDENT` to the circle and to the line. Each node gets its own
    /// identity class, from 1. The result is the system and the circle, the centre, the line, and the end point.
    fn arc() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([1.5, 1.2], 0.6));
        s.app.shapes.insert(2, Shape::Point([1.5, 1.2]));
        s.app.shapes.insert(3, Shape::Line([1.5, 1.2], [1.0, 0.0]));
        s.app.shapes.insert(4, Shape::Point([2.1, 1.2]));
        let g = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        let [circle, centre, line, end] = g;
        s.app.dimensions.insert(10, (DType::Concentric, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.dimensions.insert(13, (DType::Coincident, 0.0));
        for (a, x, y) in [
            (10, circle, centre),
            (11, line, centre),
            (12, circle, end),
            (13, line, end),
        ] {
            s.add_d(AppPtr::from_addr(a), x, y).expect("add_d gives a node");
        }
        for (class, &node) in (1..).zip(&g) {
            s.g_nodes[node].identity_class = class;
        }
        (s, g)
    }

    #[test]
    fn the_concentric_point_of_a_circle_is_its_centre() {
        let (s, [circle, centre, line, end]) = arc();
        assert_eq!(s.concentric_point(circle, false), Some(centre));
        assert_eq!(s.concentric_point(circle, true), Some(centre));
        // A point is its own concentric point. A line has no CONCENTRIC bond.
        assert_eq!(s.concentric_point(end, false), Some(end));
        assert_eq!(s.concentric_point(line, false), None);
    }

    #[test]
    fn the_stop_flag_and_a_passive_bond_stop_the_walk() {
        let (mut s, [circle, centre, ..]) = arc();
        s.g_nodes[centre].flags |= super::STOP_FLAG;
        assert_eq!(s.concentric_point(circle, false), None);
        s.g_nodes[centre].flags &= !super::STOP_FLAG;
        let concentric = s.d_nodes.iter().find(|(_, d)| d.kind.0 == 2).expect("the CONCENTRIC").0;
        let [h1, h2] = s.d_nodes[concentric].bonds;
        s.bonds[h2].passive = true;
        // Without `active`, the walk also goes through a passive bond.
        assert_eq!(s.concentric_point(circle, false), Some(centre));
        assert_eq!(s.concentric_point(circle, true), None);
        s.bonds[h1].passive = true;
        assert_eq!(s.concentric_point(circle, true), None);
    }

    #[test]
    fn the_line_is_coincident_to_the_centre_class() {
        let (mut s, [circle, centre, line, end]) = arc();
        assert!(s.all_coincident_to(line, centre));
        assert!(s.all_coincident_to(line, end));
        // The circle has no COINCIDENT bond to the centre.
        assert!(!s.all_coincident_to(circle, centre));
        // A class of 0 or less gives no agreement.
        s.g_nodes[centre].identity_class = 0;
        s.g_nodes[line].identity_class = 0;
        assert!(!s.all_coincident_to(line, centre));
    }

    /// The d node of the COINCIDENT of the line and the end point. A passive half of the bond does not change the
    /// result, because the line has one bond to the class of the end point.
    #[test]
    fn the_coincident_d_node_of_the_line_and_the_end_point() {
        let (mut s, [circle, centre, line, end]) = arc();
        let d = s
            .d_nodes
            .iter()
            .find(|(_, x)| {
                x.kind.0 == 6 && x.bonds.iter().any(|&h| s.bonds[h].g_node == end) && {
                    x.bonds.iter().any(|&h| s.bonds[h].g_node == line)
                }
            })
            .expect("the COINCIDENT of the line and the end point")
            .0;
        assert_eq!(s.all_coincident_d(line, end), Some(d));
        assert_eq!(s.all_coincident_d(circle, centre), None);
        let h = s.d_nodes[d].bonds[0];
        s.bonds[h].passive = true;
        assert_eq!(s.all_coincident_d(line, end), Some(d));
    }

    #[test]
    fn an_end_point_on_a_line_through_the_centre_gives_the_case_4() {
        let (mut s, [_, centre, _, end]) = arc();
        let bonds = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[end].bonds);
        let [h1, h2] = [bonds[0], bonds[1]];
        // The two orders of the bonds give the same result.
        assert!(s.point_on_line_through_centre(h1, h2));
        assert!(s.point_on_line_through_centre(h2, h1));
        // The centre has a CONCENTRIC and a COINCIDENT, not two COINCIDENT bonds.
        let at_centre = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[centre].bonds);
        assert!(!s.point_on_line_through_centre(at_centre[0], at_centre[1]));
        // A class of 0 gives `false`.
        s.g_nodes[end].identity_class = 0;
        assert!(!s.point_on_line_through_centre(h1, h2));
        s.g_nodes[end].identity_class = 4;
        // A circle with no CONCENTRIC (no property bit 1) has no concentric point.
        let concentric = s.d_nodes.iter().find(|(_, d)| d.kind.0 == 2).expect("the CONCENTRIC").0;
        s.d_nodes[concentric].properties = 0;
        assert!(!s.point_on_line_through_centre(h1, h2));
    }
}
