//! The symmetry tests of two g nodes and an axis, which the rules of the symmetry stars use (task B.4, part y).
//!
//! - `DCM2_g_node::symmetric(b, axis, h)` (0xaded20): [`System::g_symmetric`]
//! - `DCM2_g_node::self_symmetric(axis, a2, h)` (slot 261, 0x270be0, and the node data slot 41,
//!   `DCM2_g_node_data::self_symmetric`, 0xade9f0): [`System::self_symmetric`]
//! - `DCM2_g_node::centre_on_line(line, a2, h)` (0xade880) with the static `is_centre_on_line` (0xade060)
//! - `DCM2_g_node::symmetry_bond(b, axis, d)` (0xade560) and `symmetric_with(b, axis)` (0xade860)
//! - `DCM2_d_node::class_number()` (0x40b820)
//!
//! The functions read the graph and change nothing. The flags of the original (`DCM2_flag` and the stack of the
//! flagged nodes) are local lists here, because the original clears them before it returns.
//!
//! Measured with `gdb` in `x2_comsol_mirror` (step 735, the abort 2846, the two pairs of `DCM2_symmetry_diamonds`):
//! `symmetric` of two points with different identity classes walks the SYMMETRY bonds of the first point and finds
//! none. `is_centre_on_line` runs one time for each point (no walk through a CONCENTRIC property), and
//! `symmetry_bond` runs one time (no walk through an identity). Each result is 0.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};

/// The bit 0x8000 of the g node flags (+488, the sign bit of the byte +489): `is_centre_on_line` ignores a
/// COINCIDENT to a node with the bit.
const STOP_FLAG: u32 = 0x8000;
/// The property bit 1 (d +284, the value 2): `is_centre_on_line` goes through the bonds of a d node with the bit.
const CONCENTRIC_PROPERTY: i32 = 2;
/// The bit 0 of the d node flag word (+296): an identity
const D_IDENTITY: u32 = 1;

/// The cause of a `true` result of [`System::g_symmetric`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Symmetric {
    /// The two nodes are identical, and the first one is symmetric about the axis (the out bond stays null)
    SelfSymmetric,
    /// The SYMMETRY bond of the first node whose star partner is the second node (the out bond `h`)
    Bond(Id<Bond>),
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::symmetric(b, axis, h)` (0xaded20) of `a`. O(n + b) in the identicals of `a`.
    ///
    /// 1. If the identity class (+144) of `a` is more than 0 and `b` has the same class: slot 261 of `a`
    ///    ([`Self::self_symmetric`] with `true`). The result does not give a bond.
    /// 2. Else `store_all_bonds(40, stack, null)` (0x5ecc80, [`Self::store_all_bonds_of_kind`]) of `a`. From the top
    ///    of the stack, the first bond whose star partner (`DCM2_h_node::star_partner`, 0x61dd70) and whose axis
    ///    (slot 287 of its d node, `star_third_node`) have the identity classes of `b` and of `axis` (more than 0)
    ///    is the result.
    ///
    /// # Panics
    ///
    /// For a SYMMETRY d node that is not a star d node of a symmetry star, and as [`Self::self_symmetric`].
    pub(crate) fn g_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> Option<Symmetric> {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if class(a) > 0 && class(b) == class(a) {
            return self.self_symmetric(a, axis, true).then_some(Symmetric::SelfSymmetric);
        }
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(a, ConstraintKind::SYMMETRY, None, &mut stack);
        stack
            .iter()
            .rev()
            .copied()
            .find(|&h| {
                let (partner, star_axis) = self.symmetry_bond_ends(h);
                let (cp, cx) = (class(partner), class(star_axis));
                cp > 0 && cp == class(b) && cx > 0 && cx == class(axis)
            })
            .map(Symmetric::Bond)
    }

    /// The star partner (`DCM2_h_node::star_partner`, 0x61dd70) and the axis (slot 287 of the d node,
    /// `DCM2_d_node::symmetry_axis`, 0x287d00, which gives slot 281, `star_third_node`) of a SYMMETRY bond `h`. O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node of a symmetry star.
    fn symmetry_bond_ends(&self, h: Id<Bond>) -> (Id<GNode>, Id<GNode>) {
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a SYMMETRY d node is a star d node of a symmetry star");
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)");
        (partner, self.star_third_node(star))
    }

    /// `DCM2_g_node::self_symmetric(axis, a2, null)` (slot 261, 0x270be0) of `g`: the slot 41 of the node data,
    /// `DCM2_g_node_data::self_symmetric` (0xade9f0). O(n + b) in the nodes of the walk of [`Self::centre_on_line`].
    ///
    /// - A point, a circle, and the type 12: [`Self::centre_on_line`].
    /// - A line: `DCM2_g_node::perpendicular(g, axis)` (0x48d0d0), or the identity class of `g` is more than 0 and is
    ///   the class of `axis`.
    ///
    /// # Panics
    ///
    /// For each other type: the base gives 0 for most types and has its own case for the ellipse, but the node data
    /// of a conic (0x308720) and of a spline (0x987f50) have their own slot 41, and the port does not read which data
    /// class each type has (task B.4).
    pub(crate) fn self_symmetric(&self, g: Id<GNode>, axis: Id<GNode>, a2: bool) -> bool {
        match self.geometry(g).kind {
            GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
                self.centre_on_line(g, axis, a2)
            }
            GeometryKind::LINE => {
                let class = self.g_nodes[g].identity_class;
                self.perpendicular(g, axis) || (class > 0 && self.g_nodes[axis].identity_class == class)
            }
            kind => panic!(
                "self_symmetric (slot 261, 0xade9f0) of a g node of the type {kind}: the node data of the type is not \
                 read (task B.4)"
            ),
        }
    }

    /// `DCM2_g_node::centre_on_line(line, a2, null)` (0xade880) of `g`. A `DCM2_flag` marks each node of the walk of
    /// the static `is_centre_on_line` (0xade060), and the function clears the flags before it returns. O(n + b) in
    /// the nodes and bonds of the walk, and O(n) for each test of the flag.
    pub(crate) fn centre_on_line(&self, g: Id<GNode>, line: Id<GNode>, a2: bool) -> bool {
        let mut flagged = Vec::new();
        self.is_centre_on_line(g, line, a2, &mut flagged)
    }

    /// The static `is_centre_on_line(g, line, a3, null, F, stack)` (0xade060). `flagged` holds the nodes with the flag
    /// F. O(n + b) in the nodes and bonds of the walk, and O(n) for each test of F.
    ///
    /// 1. A node with F gives 0. Else the node gets F.
    /// 2. A point: a COINCIDENT bond to a node without the bit 0x8000 of +488 and with the identity class of `line`
    ///    (more than 0) gives 1. With `a3`, each bond of the list (+168) counts. Without `a3`, the walk stops at the
    ///    first passive bond.
    /// 3. A point: then each of the first (active count) bonds that is a COINCIDENT with a t node at its pair (h +64,
    ///    +80) can give 1 through `DCM2_t_node::value_equal_to`. The bonds of the port have no t node (task B.2).
    /// 4. Another type: if the manager globals byte +19 (`use_best_code`) is clear and `g` and `line` are fixed (+140
    ///    is 0), `DCM2_line_intersects_point` of the line and the centre decides.
    /// 5. Else the walk goes through each bond whose d node has the property bit 1 (d +284, the value 2) with a
    ///    recursive call on the other node, with `a3`. Without `a3`, the walk stops at the first passive bond.
    ///
    /// # Panics
    ///
    /// For the step 4: the geometric test comes with task B.4.
    fn is_centre_on_line(&self, g: Id<GNode>, line: Id<GNode>, a3: bool, flagged: &mut Vec<Id<GNode>>) -> bool {
        if flagged.contains(&g) {
            return false;
        }
        flagged.push(g);
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let walked = |h: &&Id<Bond>| a3 || !self.bonds[**h].passive;
        if self.geometry(g).kind == GeometryKind::POINT {
            let class = self.g_nodes[line].identity_class;
            let on_line = bonds.iter().take_while(walked).any(|&h| {
                let other = self.other_node(h);
                let c = self.g_nodes[other].identity_class;
                self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT
                    && self.g_nodes[other].flags & STOP_FLAG == 0
                    && c > 0
                    && c == class
            });
            if on_line {
                return true;
            }
        } else {
            let fixed = |n: Id<GNode>| self.g_nodes[n].fixed == FixedState::FIXED;
            assert!(
                self.globals.use_best_code || !fixed(g) || !fixed(line),
                "DCM2_line_intersects_point of a fixed centre and a fixed line in is_centre_on_line (0xade060) comes \
                 with task B.4"
            );
        }
        bonds.iter().take_while(walked).any(|&h| {
            self.d_nodes[self.bonds[h].d_node].properties & CONCENTRIC_PROPERTY != 0
                && self.is_centre_on_line(self.other_node(h), line, a3, flagged)
        })
    }

    /// `DCM2_g_node::symmetry_bond(b, axis, skip)` (0xade560) of `g`: the SYMMETRY d node of `g` and `b` about `axis`.
    /// `DCM2_g_node::symmetric_with(b, axis)` (0xade860) is `symmetry_bond(b, axis, null)` with a result that is not
    /// null. O(n + b) in the identicals of `g`.
    ///
    /// 1. If the identity class (+144) of `g` is more than 0 and is the class of `b` or of `axis`, the result is null.
    /// 2. For each of the first (active count) bonds of `g` from the head: a SYMMETRY d node whose star partner and
    ///    axis have the classes of `b` and `axis` (more than 0) is the result. Else an identity d node (bit 0 of +296)
    ///    that is not `skip` goes onto a stack.
    /// 3. From the top of the stack, a recursive call on the other node of each bond, with its d node as `skip`.
    ///
    /// # Panics
    ///
    /// As [`Self::g_symmetric`].
    pub(crate) fn symmetry_bond(
        &self,
        g: Id<GNode>,
        b: Id<GNode>,
        axis: Id<GNode>,
        skip: Option<Id<DNode>>,
    ) -> Option<Id<DNode>> {
        let class = |n: Id<GNode>| self.g_nodes[n].identity_class;
        if class(g) > 0 && (class(b) == class(g) || class(axis) == class(g)) {
            return None;
        }
        let mut stack = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                let (partner, star_axis) = self.symmetry_bond_ends(h);
                let (cp, cx) = (class(partner), class(star_axis));
                if cp > 0 && cp == class(b) && cx > 0 && cx == class(axis) {
                    return Some(d);
                }
            }
            if Some(d) != skip && self.d_nodes[d].flags & D_IDENTITY != 0 {
                stack.push(h);
            }
        }
        stack
            .iter()
            .rev()
            .find_map(|&h| self.symmetry_bond(self.other_node(h), b, axis, Some(self.bonds[h].d_node)))
    }

    /// `DCM2_d_node::class_number()` (0x40b820): the class (+544) of the equal size of the helper object (+288), or 0
    /// with no helper object. O(1).
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node: the port does not read its +288 (task B.4).
    pub(crate) fn class_number(&self, d: Id<DNode>) -> i32 {
        match self.d_nodes[d].equal {
            None => 0,
            Some(EqualLink::Handler { size, .. }) => self.equal_size(size).class,
            Some(EqualLink::Owner { .. }) => {
                panic!("class_number (0x40b820) of an EQUAL_DISTANCE d node reads its +288, which comes with task B.4")
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::Symmetric;
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 symmetric about the line 3, and the point 4 with a COINCIDENT 11 to the line 3. Each node
    /// gets its own identity class, from 1. The result has the g nodes 1 to 4, the SYMMETRIC d node, and the
    /// COINCIDENT.
    fn symmetric_points() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 0.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        let c = s.add_d(AppPtr::from_addr(11), g[3], g[2]).expect("a COINCIDENT");
        s.activate(c);
        s.prepare_symmetric_for_resolve(d, true);
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g, d, c)
    }

    #[test]
    fn two_mirror_points_are_symmetric_through_their_symmetry_bond() {
        let (s, g, ..) = symmetric_points();
        let Some(Symmetric::Bond(h)) = s.g_symmetric(g[0], g[1], g[2]) else {
            panic!("the symmetry bond of the point 1");
        };
        assert_eq!(s.bonds[h].g_node, g[0]);
        let d = s.symmetry_bond(g[0], g[1], g[2], None).expect("the SYMMETRY d node");
        assert_eq!(s.bonds[h].d_node, d);
        // The axis must have the class of the third node of the star.
        assert_eq!(s.g_symmetric(g[0], g[1], g[3]), None);
        assert_eq!(s.symmetry_bond(g[0], g[1], g[3], None), None);
        // A node in the class of the axis is never in a symmetry bond.
        assert_eq!(s.symmetry_bond(g[0], g[1], g[0], None), None);
    }

    #[test]
    fn two_identical_nodes_are_symmetric_only_if_the_first_one_is_on_the_axis() {
        let (mut s, g, ..) = symmetric_points();
        s.g_nodes[g[3]].identity_class = 9;
        assert_eq!(s.g_symmetric(g[3], g[3], g[2]), Some(Symmetric::SelfSymmetric));
        assert_eq!(s.g_symmetric(g[3], g[3], g[0]), None);
    }

    #[test]
    fn a_point_is_self_symmetric_with_a_coincident_to_the_axis() {
        let (mut s, g, ..) = symmetric_points();
        assert!(s.self_symmetric(g[3], g[2], true));
        assert!(!s.self_symmetric(g[0], g[2], true));
        // The bit 0x8000 of the line stops the test.
        s.g_nodes[g[2]].flags |= super::STOP_FLAG;
        assert!(!s.self_symmetric(g[3], g[2], true));
        s.g_nodes[g[2]].flags &= !super::STOP_FLAG;
        // An identity class of 0 does not agree.
        s.g_nodes[g[2]].identity_class = 0;
        assert!(!s.self_symmetric(g[3], g[2], true));
    }

    #[test]
    fn a_passive_coincident_counts_only_with_a3() {
        let (mut s, g, _, c) = symmetric_points();
        let h = s.d_nodes[c].bonds[0];
        s.passify_bond(h);
        assert!(s.centre_on_line(g[3], g[2], true));
        assert!(!s.centre_on_line(g[3], g[2], false));
    }

    #[test]
    fn a_line_is_self_symmetric_if_it_is_perpendicular_to_the_axis_or_identical_to_it() {
        let (mut s, g, ..) = symmetric_points();
        assert!(s.self_symmetric(g[2], g[2], true));
        s.g_nodes[g[2]].identity_class = 0;
        assert!(!s.self_symmetric(g[2], g[2], true));
    }

    #[test]
    fn the_class_number_of_a_d_node_without_a_helper_is_zero() {
        let (s, _, d, c) = symmetric_points();
        assert_eq!(s.class_number(c), 0);
        assert_eq!(s.class_number(d), 0);
    }
}
