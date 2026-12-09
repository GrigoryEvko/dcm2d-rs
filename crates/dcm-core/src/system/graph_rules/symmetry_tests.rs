//! The symmetry tests of two g nodes and an axis, which the rules of the symmetry stars use (task B.4, part y).
//!
//! - `DCM2_g_node::symmetric(b, axis, h)` (0xaded20): [`System::g_symmetric`]
//! - `DCM2_g_node::self_symmetric(axis, a2, h)` (slot 261, 0x270be0, and the node data slot 41,
//!   `DCM2_g_node_data::self_symmetric`, 0xade9f0): [`System::self_symmetric`]
//! - `DCM2_g_node::centre_on_line(line, a2, h)` (0xade880) with the static `is_centre_on_line` (0xade060)
//! - `DCM2_g_node::symmetric_with(b, axis)` (0xade860) with `symmetry_bond(b, axis, null)` (0xade560)
//! - `DCM2_d_node::class_number()` (0x40b820)
//!
//! The functions read the graph and change nothing. The port has the measured path of each function. Each other
//! branch stops with a named panic.
//!
//! Measured with `gdb` in `x2_comsol_mirror` (step 735, the abort 2846, the two pairs of `DCM2_symmetry_diamonds`):
//! `symmetric` of two points with different identity classes walks the SYMMETRY bonds of the first point and finds
//! none. `is_centre_on_line` runs one time for each point (no walk through a CONCENTRIC property), and
//! `symmetry_bond` runs one time (no walk through an identity). Each result is 0. `symmetry_bond` has a full port. A
//! probe of each branch in the port
//! (all scenarios of `tests/port.rs`) sees only these branches and the handler branch of `class_number` (two times in
//! `b4_comsol` and in `j1_b4_journal`, from reading, with the agreement of each callback).
//!
//! In the calls of `sym_sym_ladder` (the module `symmetry_sym_sym`), `is_centre_on_line` also walks through the
//! bonds with the CONCENTRIC property: in `x2_comsol_mirror` from a point to two other points of its identity class.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{DNode, GNode};

/// The bit 0x8000 of the g node flags (+488, the sign bit of the byte +489): `is_centre_on_line` ignores a
/// COINCIDENT to a node with the bit.
const STOP_FLAG: u32 = 0x8000;
/// The property bit 1 (d +284, the value 2): `is_centre_on_line` goes through the bonds of a d node with the bit.
const CONCENTRIC_PROPERTY: i32 = 2;
/// The bit 0 of the d node flag word (+296): an identity
const D_IDENTITY: u32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_g_node::symmetric(b, axis, null)` (0xaded20) of `a`. O(n + b) in the identicals of `a`.
    ///
    /// 1. If `a` and `b` have the same identity class (+144, more than 0), the result is slot 261 of `a`
    ///    (`self_symmetric(axis, true, null)`, [`Self::self_symmetric`]).
    /// 2. Else `store_all_bonds(40, stack, null)` (0x5ecc80, [`Self::store_all_bonds_of_kind`]) of `a`, read from the
    ///    top: the result is `true` for the first bond whose star partner has the identity class of `b` and whose axis
    ///    (slot 287 of the d node) has the identity class of `axis` (each more than 0).
    /// 3. Else the result is `false`.
    ///
    /// Measured: in the first port, each call had different classes and no SYMMETRY bond (the result 0).
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetric`], and for a SYMMETRY d node that is not a star d node or has no axis.
    pub(crate) fn g_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if class(a) > 0 && class(b) == class(a) {
            return self.self_symmetric(a, axis);
        }
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(a, ConstraintKind::SYMMETRY, None, &mut stack);
        stack.iter().rev().any(|&h| {
            let partner = class(self.star_partner(h));
            let d_axis = self
                .symmetry_axis(self.bonds[h].d_node)
                .expect("a SYMMETRY d node has an axis (slot 287)");
            partner > 0 && partner == class(b) && class(d_axis) > 0 && class(d_axis) == class(axis)
        })
    }

    /// `DCM2_g_node::self_symmetric(axis, true, null)` (slot 261, 0x270be0) of `g`: the slot 41 of the node data,
    /// `DCM2_g_node_data::self_symmetric` (0xade9f0). For a point, the result is [`Self::centre_on_line`]. For a line,
    /// the result is [`Self::line_self_symmetric`]. O(b) in the bonds of `g`.
    ///
    /// No g node class has its own slot 261. Thus the two call paths of the callers (the test of the slot address)
    /// give the same result.
    ///
    /// # Panics
    ///
    /// As [`Self::is_centre_on_line`] and [`Self::conic_self_symmetric`]. The node data of a conic (the type 6) has its
    /// own slot 41 (0x308720). A circle and the type 12 use the walk of `is_centre_on_line` with a new flag. An
    /// ellipse (3) uses the same walk only if it is parallel (0x48d0b0) or perpendicular (0x48d0d0) to `axis`, else
    /// the result is `false`. The node data of a spline (5) has its own slot 41 (0x987f50), which gives `false`. Each
    /// other type, for example a star node (15) or a pattern (16 and 17), gives the `default` case, `false`.
    pub(crate) fn self_symmetric(&self, g: Id<GNode>, axis: Id<GNode>) -> bool {
        self.self_symmetric_with(g, axis, true)
    }

    /// `DCM2_g_node::self_symmetric(axis, all_bonds, null)` (slot 261, 0x270be0, then 0xade9f0) of `g`: refer to
    /// [`Self::self_symmetric`]. With `all_bonds` `false`, the walk of `is_centre_on_line` (0xade060) reads the bonds of
    /// each node from the head up to the first passive bond (h +52 is 1), and the recursion has the same argument.
    /// O(b) in the bonds of the walk.
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetric`].
    pub(crate) fn self_symmetric_with(&self, g: Id<GNode>, axis: Id<GNode>, all_bonds: bool) -> bool {
        match self.geometry(g).kind.0 {
            0 => self.centre_on_line(g, axis, all_bonds),
            2 | 12 => self.is_centre_on_line(g, axis, all_bonds, &mut HashSet::new()),
            1 => self.line_self_symmetric(g, axis),
            3 if self.same_parallel_class(g, axis) || self.perpendicular(g, axis) => {
                self.is_centre_on_line(g, axis, all_bonds, &mut HashSet::new())
            }
            // An ellipse that is not parallel or perpendicular to the axis, and the node data of a spline
            // (`DCM2_spline_g_node_data::self_symmetric`, 0x987f50).
            3 | 5 => false,
            6 => self.conic_self_symmetric(g, axis, all_bonds),
            // The `default` case of the switch, for example a star node (the type 15) or a pattern (16 and 17).
            _ => false,
        }
    }

    /// `DCM2_conic_g_node_data::self_symmetric(axis, all_bonds, null)` (slot 41 of the node data of a conic, 0x308720)
    /// of the conic `g`, with its control points C0, C1, and C2 (slot 33). O(b) in the bonds of C0 and its identicals.
    ///
    /// `store_all_bonds(40, stack, null)` of C0 ([`Self::store_all_bonds_of_kind`]), read from the top. The result
    /// is `true` at the first bond h with these properties:
    ///
    /// 1. The axis of the d node of h (slot 287) has the identity class (+144) of `axis`, more than 0.
    /// 2. The star partner of h has the identity class of C2, more than 0.
    /// 3. `all_bonds` is `true`, or h is not passive (+52), or C0, C2, and `axis` are not fixed (+140).
    /// 4. C1 is coincident to `axis` (`DCM2_g_node::coincident_to`, 0x5f2150).
    ///
    /// Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For a conic with no control point 0, 1, or 2: the original reads the g node of a null pointer.
    pub(super) fn conic_self_symmetric(&self, g: Id<GNode>, axis: Id<GNode>, all_bonds: bool) -> bool {
        let control = |i: usize| {
            self.conic_control_point(g, i)
                .unwrap_or_else(|| panic!("self_symmetric (0x308720) of a conic with no control point {i}"))
        };
        let (c0, c2) = (control(0), control(2));
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(c0, ConstraintKind::SYMMETRY, None, &mut stack);
        stack.into_iter().rev().any(|h| {
            let d_axis = self
                .symmetry_axis(self.bonds[h].d_node)
                .expect("a SYMMETRY d node has an axis (slot 287)");
            let a = class(d_axis);
            if a <= 0 || class(axis) != a {
                return false;
            }
            let p = class(self.star_partner(h));
            let free = [c0, c2, axis].iter().all(|&x| self.g_nodes[x].fixed.0 == 0);
            p > 0
                && p == class(c2)
                && (all_bonds || !self.bonds[h].passive || free)
                && self.coincident_to(control(1), axis)
        })
    }

    /// The line case of `DCM2_g_node_data::self_symmetric` (0xade9f0, the type 1) for the line `g`: `true` if `g` is
    /// perpendicular to `axis` (`DCM2_g_node::perpendicular`, 0x48d0d0), or if `g` has the identity class (+144) of
    /// `axis` (more than 0). The flag of the function and its out bond have no effect on a line. O(1).
    pub(crate) fn line_self_symmetric(&self, g: Id<GNode>, axis: Id<GNode>) -> bool {
        let class = self.g_nodes[g].identity_class;
        self.perpendicular(g, axis) || (class > 0 && self.g_nodes[axis].identity_class == class)
    }

    /// `DCM2_g_node::centre_on_line(line, all_bonds, null)` (0xade880) of the point `g`: the static `is_centre_on_line`
    /// (0xade060, [`Self::is_centre_on_line`]) with a new flag, which the function removes from the visited nodes at
    /// the end. O(n + b) for n nodes and b bonds of the walk.
    ///
    /// # Panics
    ///
    /// As [`Self::is_centre_on_line`].
    pub(crate) fn centre_on_line(&self, g: Id<GNode>, line: Id<GNode>, all_bonds: bool) -> bool {
        assert!(
            self.geometry(g).kind == GeometryKind::POINT,
            "is_centre_on_line (0xade060) of a node that is not a point comes with task B.4"
        );
        self.is_centre_on_line(g, line, all_bonds, &mut HashSet::new())
    }

    /// One node of the walk `is_centre_on_line(g, line, all_bonds, null, flag, stack)` (0xade060). A node in `visited`
    /// gives 0. Else the node goes into `visited` (the flag and the stack of the original). O(n + b) for n nodes and b
    /// bonds of the walk.
    ///
    /// The steps that follow are for `all_bonds` `true`. With `false`, each walk of the bonds of a node stops at the
    /// first passive bond (decompiled lines 161 and 267).
    ///
    /// 1. For a point (the type 0): the result is 1 if a COINCIDENT bond of the list (+168), passive bonds also, goes
    ///    to a node without the bit 0x8000 of +488 and with the identity class of `line` (more than 0). Then the
    ///    original walks the first (active count) COINCIDENT bonds for a t node at their pair (h +64, +80), which the
    ///    bonds of the port do not have (task B.2).
    /// 2. For each other type: the walk goes on if the manager globals byte +19 ("use best code") is set, or if `g`
    ///    or `line` is not fixed (+140 is not 0).
    /// 3. The walk goes through each bond of the list (passive bonds also) whose d node has the property bit 1 (d
    ///    +284, the value 2), to its other node. The first result 1 gives 1.
    ///
    /// Measured with `gdb` in the calls of `sym_sym_ladder` (refer to the module `symmetry_sym_sym`): in
    /// `x2_comsol_mirror`, the walk from a point goes through two other points of its identity class 5 (one is fixed)
    /// and gives 0. In 25 generated models, the walk reaches points, and in 3 of them also a circle or an ellipse.
    /// No circle and no ellipse of the walk is fixed, the byte +19 is 0, and no walk calls
    /// `DCM2_line_intersects_point` or `DCM2_t_node::value_equal_to`.
    ///
    /// # Panics
    ///
    /// For a node that is not a point, if `g` and `line` are fixed and the byte +19 is 0: the test of the centre
    /// (slot 169 of the geometry and `DCM2_line_intersects_point` at 0xade53b) comes with task B.4.
    fn is_centre_on_line(
        &self,
        g: Id<GNode>,
        line: Id<GNode>,
        all_bonds: bool,
        visited: &mut HashSet<Id<GNode>>,
    ) -> bool {
        if !visited.insert(g) {
            return false;
        }
        let mut bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        if !all_bonds && let Some(i) = bonds.iter().position(|&h| self.bonds[h].passive) {
            bonds.truncate(i);
        }
        if self.geometry(g).kind == GeometryKind::POINT {
            let class = self.g_nodes[line].identity_class;
            let on_line = bonds.iter().any(|&h| {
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
            let free = |x: Id<GNode>| self.g_nodes[x].fixed.0 != 0;
            assert!(
                self.globals.use_best_code || free(g) || free(line),
                "DCM2_line_intersects_point (0xade53b) of the centre of {g:?} in is_centre_on_line comes with task B.4"
            );
        }
        bonds.iter().any(|&h| {
            self.d_nodes[self.bonds[h].d_node].properties & CONCENTRIC_PROPERTY != 0
                && self.is_centre_on_line(self.other_node(h), line, all_bonds, visited)
        })
    }

    /// `DCM2_g_node::symmetric_with(b, axis)` (0xade860) of `g`: `symmetry_bond(b, axis, null)` (0xade560,
    /// [`Self::symmetry_bond`]) is not null. O(n + b) in the identicals of `g`.
    ///
    /// The measured path (`x2_comsol_mirror`): the identity class (+144) of `g` is not the class of `b` or of `axis`,
    /// and the first (active count) bonds of `g` have no SYMMETRY d node and no identity (bit 0 of d +296). The result
    /// is 0.
    pub(crate) fn symmetric_with(&self, g: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> bool {
        self.symmetry_bond(g, b, axis, None).is_some()
    }

    /// `DCM2_g_node::symmetry_bond(b, axis, from)` (0xade560) of `g`: the SYMMETRY d node that makes `g` symmetric to
    /// `b` about `axis`, or `None`. O(n + b) in the identicals of `g`.
    ///
    /// 1. If the identity class (+144) of `g` is more than 0 and is the class of `b` or of `axis`, the result is null.
    /// 2. Each of the first (active count, +16) bonds of the list +168 of `g`, from the head: a SYMMETRY (the type 40)
    ///    whose star partner has the class of `b` and whose axis (slot 287) has the class of `axis` (each more than
    ///    0) is the result. Else a bond whose d node is not `from` and is an identity (bit 0 of +296) goes onto a
    ///    stack.
    /// 3. Each bond of the stack, the last push first: the function on the other node of the bond, with its d node as
    ///    `from`. The first result that is not null is the result.
    ///
    /// The walk has no flag: only `from` stops a walk back through the same identity.
    pub(crate) fn symmetry_bond(
        &self,
        g: Id<GNode>,
        b: Id<GNode>,
        axis: Id<GNode>,
        from: Option<Id<DNode>>,
    ) -> Option<Id<DNode>> {
        let class = |n: Id<GNode>| self.g_nodes[n].identity_class;
        let c = class(g);
        if c > 0 && (class(b) == c || class(axis) == c) {
            return None;
        }
        let mut stack = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                let partner = class(self.star_partner(h));
                if partner > 0 && partner == class(b) {
                    let d_axis = self.symmetry_axis(d).expect("a SYMMETRY d node has an axis (slot 287)");
                    if class(d_axis) > 0 && class(d_axis) == class(axis) {
                        return Some(d);
                    }
                }
            }
            if Some(d) != from && self.d_nodes[d].flags & D_IDENTITY != 0 {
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
            Some(
                EqualLink::Handler { size, .. }
                | EqualLink::Derivative { size, .. }
                | EqualLink::Parameter { size, .. },
            ) => self.equal_size(size).class,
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
    fn a_point_with_no_symmetry_bond_is_not_symmetric() {
        let (s, g, ..) = symmetric_points();
        assert!(!s.g_symmetric(g[3], g[0], g[2]));
        assert!(!s.symmetric_with(g[3], g[0], g[2]));
    }

    #[test]
    fn the_symmetry_bond_of_a_point_gives_its_partner_about_the_axis() {
        let (s, g, ..) = symmetric_points();
        assert!(s.g_symmetric(g[0], g[1], g[2]));
        assert!(!s.g_symmetric(g[0], g[3], g[2]), "a node that is not the partner");
    }

    #[test]
    fn two_identical_nodes_read_the_self_symmetry() {
        let (s, g, ..) = symmetric_points();
        assert_eq!(s.g_symmetric(g[3], g[3], g[2]), s.self_symmetric(g[3], g[2]));
    }

    #[test]
    fn the_symmetry_bond_of_a_point_makes_it_symmetric_with_its_partner() {
        let (mut s, g, ..) = symmetric_points();
        assert!(s.symmetric_with(g[0], g[1], g[2]));
        assert!(!s.symmetric_with(g[0], g[3], g[2]), "a node that is not the partner");
        assert!(!s.symmetric_with(g[0], g[1], g[3]), "an axis of another class");
        // A node in the class of the axis is never symmetric.
        s.g_nodes[g[2]].identity_class = s.g_nodes[g[0]].identity_class;
        assert!(!s.symmetric_with(g[0], g[1], g[2]));
    }

    /// The point 5 has a COINCIDENT to the point 1, which has the SYMMETRY bond. The walk goes through the identity.
    #[test]
    fn symmetry_bond_walks_through_an_identity() {
        let (mut s, g, ..) = symmetric_points();
        s.app.shapes.insert(5, Shape::Point([0.5, 1.0]));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        let p5 = s.add_g(AppPtr::from_addr(5)).unwrap();
        let c = s.add_d(AppPtr::from_addr(12), p5, g[0]).expect("a COINCIDENT");
        s.activate(c);
        s.g_nodes[p5].identity_class = 5;
        s.d_nodes[c].flags |= super::D_IDENTITY;
        assert!(s.symmetric_with(p5, g[1], g[2]));
        s.d_nodes[c].flags &= !super::D_IDENTITY;
        assert!(
            !s.symmetric_with(p5, g[1], g[2]),
            "a COINCIDENT that is not an identity"
        );
        s.d_nodes[c].flags |= super::D_IDENTITY;
        assert_eq!(
            s.symmetry_bond(p5, g[1], g[2], Some(c)),
            None,
            "the walk does not go back through `from`"
        );
    }

    #[test]
    fn a_point_is_self_symmetric_with_a_coincident_to_the_axis() {
        let (mut s, g, _, c) = symmetric_points();
        assert!(s.self_symmetric(g[3], g[2]));
        assert!(!s.self_symmetric(g[0], g[2]));
        // A passive COINCIDENT also counts.
        let h = s.d_nodes[c].bonds[0];
        s.passify_bond(h);
        assert!(s.self_symmetric(g[3], g[2]));
        // The bit 0x8000 of the line stops the test.
        s.g_nodes[g[2]].flags |= super::STOP_FLAG;
        assert!(!s.self_symmetric(g[3], g[2]));
        s.g_nodes[g[2]].flags &= !super::STOP_FLAG;
        // An identity class of 0 does not agree.
        s.g_nodes[g[2]].identity_class = 0;
        assert!(!s.self_symmetric(g[3], g[2]));
    }

    #[test]
    fn a_line_is_self_symmetric_if_it_is_perpendicular_to_the_axis_or_on_it() {
        let (mut s, g, ..) = symmetric_points();
        // The parallel classes (+148) are 0: the line is not perpendicular, and its own identity class is the class
        // of the axis.
        assert!(s.self_symmetric(g[2], g[2]));
        s.g_nodes[g[2]].identity_class = 0;
        assert!(!s.self_symmetric(g[2], g[2]));
        s.g_nodes[g[2]].classes[0] = 2;
        assert!(!s.self_symmetric(g[2], g[2]));
        // The test reads only the parallel classes: the classes −2 and 2 make the line perpendicular to the node 4.
        s.g_nodes[g[2]].classes[0] = -2;
        s.g_nodes[g[3]].classes[0] = 2;
        assert!(s.self_symmetric(g[2], g[3]));
    }

    /// An ellipse that is not parallel or perpendicular to the axis and a spline are not symmetric to themselves. An
    /// ellipse parallel to the axis uses the walk of `is_centre_on_line`.
    #[test]
    fn an_ellipse_needs_a_parallel_axis_and_a_spline_is_not_self_symmetric() {
        let (mut s, g, ..) = symmetric_points();
        s.geometry_mut(g[3]).kind = crate::model::kinds::GeometryKind::ELLIPSE;
        assert!(!s.self_symmetric(g[3], g[2]));
        s.g_nodes[g[3]].classes[0] = 7;
        s.g_nodes[g[2]].classes[0] = 7;
        let mut visited = std::collections::HashSet::new();
        let walk = s.is_centre_on_line(g[3], g[2], true, &mut visited);
        assert_eq!(s.self_symmetric(g[3], g[2]), walk);
        s.g_nodes[g[2]].classes[0] = -7;
        assert_eq!(s.self_symmetric(g[3], g[2]), walk);
        s.geometry_mut(g[3]).kind = crate::model::kinds::GeometryKind::SPLINE;
        assert!(!s.self_symmetric(g[3], g[2]));
    }

    /// The type 6 goes to the slot 41 of the node data of a conic (0x308720), which reads the control points of the
    /// conic data. A point with the type 6 has no conic data.
    #[test]
    #[should_panic(expected = "the g node is a conic (type 6)")]
    fn a_conic_reads_its_control_points_in_self_symmetric() {
        let (mut s, g, ..) = symmetric_points();
        s.geometry_mut(g[3]).kind = crate::model::kinds::GeometryKind::CONIC;
        s.self_symmetric(g[3], g[2]);
    }

    /// A circle uses the walk of `is_centre_on_line`, and a pattern node gives the `default` case.
    #[test]
    fn a_circle_walks_and_a_pattern_is_not_self_symmetric() {
        let (mut s, g, ..) = symmetric_points();
        s.geometry_mut(g[3]).kind = crate::model::kinds::GeometryKind::CIRCLE;
        let mut visited = std::collections::HashSet::new();
        let walk = s.is_centre_on_line(g[3], g[2], true, &mut visited);
        assert_eq!(s.self_symmetric(g[3], g[2]), walk);
        s.geometry_mut(g[3]).kind = crate::model::kinds::GeometryKind::LINEAR_PATTERN;
        assert!(!s.self_symmetric(g[3], g[2]));
    }

    /// The point 5 has a COINCIDENT to the point 4, and the point 4 has the COINCIDENT to the line 3. The walk goes
    /// through the bond with the property bit 1 to the point 4. The walk also goes through a free circle 6 with a
    /// CONCENTRIC to the point 5, and a visited node gives 0.
    #[test]
    fn the_walk_goes_through_the_concentric_property() {
        let (mut s, g, ..) = symmetric_points();
        s.app.shapes.insert(5, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(6, Shape::Circle([2.0, 0.0], 0.5));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.dimensions.insert(13, (DType::Concentric, 0.0));
        let (p5, c6) = (
            s.add_g(AppPtr::from_addr(5)).unwrap(),
            s.add_g(AppPtr::from_addr(6)).unwrap(),
        );
        let coincident = s.add_d(AppPtr::from_addr(12), p5, g[3]).expect("a COINCIDENT");
        let concentric = s.add_d(AppPtr::from_addr(13), c6, p5).expect("a CONCENTRIC");
        s.activate(coincident);
        s.activate(concentric);
        s.d_nodes[coincident].properties |= super::CONCENTRIC_PROPERTY;
        s.d_nodes[concentric].properties |= super::CONCENTRIC_PROPERTY;
        s.g_nodes[p5].identity_class = 5;
        s.g_nodes[c6].identity_class = 6;
        assert!(s.self_symmetric(p5, g[2]), "the point 4 is on the line");
        assert!(!s.self_symmetric(p5, g[0]), "no node of the walk is on the point 1");
        // Without the property bit, the COINCIDENT is not a path.
        s.d_nodes[coincident].properties &= !super::CONCENTRIC_PROPERTY;
        assert!(!s.self_symmetric(p5, g[2]));
    }

    /// A fixed circle on the walk with a fixed line needs the test of the centre of the circle.
    #[test]
    #[should_panic(expected = "DCM2_line_intersects_point (0xade53b) of the centre of")]
    fn a_fixed_circle_on_the_walk_stops() {
        let (mut s, g, ..) = symmetric_points();
        s.app.shapes.insert(6, Shape::Circle([0.5, -1.0], 0.5));
        s.app.dimensions.insert(13, (DType::Concentric, 0.0));
        let c6 = s.add_g(AppPtr::from_addr(6)).unwrap();
        let concentric = s.add_d(AppPtr::from_addr(13), c6, g[1]).expect("a CONCENTRIC");
        s.activate(concentric);
        s.d_nodes[concentric].properties |= super::CONCENTRIC_PROPERTY;
        s.fix(c6);
        s.fix(g[2]);
        s.self_symmetric(g[1], g[2]);
    }

    #[test]
    fn the_class_number_of_a_d_node_without_a_helper_is_zero() {
        let (s, _, d, c) = symmetric_points();
        assert_eq!(s.class_number(c), 0);
        assert_eq!(s.class_number(d), 0);
    }
}
