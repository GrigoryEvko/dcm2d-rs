//! The g node queries of the type 41 rules of `DCM2_prune_implied_by_symmetry` (0xa810c0, task B.4, part v), which
//! the module `symmetry_self_rules` uses:
//!
//! - `DCM2_g_node::symmetric_to(axis, false, &d, false, false)` (0xae0730): [`System::symmetric_to`]
//! - `DCM2_g_node::intersection_point(b, &h1, &h2)` (0x5f3020): [`System::intersection_point`]
//! - `DCM2_g_node::parallel_line_to(line, &d)` (0x5f1bb0): [`System::parallel_line_to`]
//! - `DCM2_g_node::symmetry_between(b, &h)` (0xadeea0): [`System::symmetry_between`]
//! - `DCM2_g_node::coincident_to(g, &h, stack)` (0x5f2270): [`System::coincident_bond_in`] and
//!   [`System::coincident_bond_to`]
//! - `DCM2_g_node::store_all_bonds(type, stack, null)` (0x5ecc80) read from the top: [`System::all_bonds_stack`]
//! - `DCM2_g_node::set_flag_on_identicals(flag, null, null, false)` (0x5efc50) with the stack of the flag:
//!   [`System::flag_identicals_in_order`]
//! - `DCM2_g_node::type_class()` (0xb39120): [`System::node_type_class`]
//!
//! The functions read the graph and change nothing.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{GComp, TypeClass};

/// The bit 0 of the d node flag word (+296): an identity (`DCM2_g_node::identity_dnode`, 0x5ead40)
const D_IDENTITY: u32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_g_node::symmetric_to(axis, false, &d, false, false)` (0xae0730) of `g`: the node that is symmetric to `g`
    /// about `axis`, with the d node that the original writes into `d`. O(n + b) in the identicals of `g`.
    ///
    /// 1. If `g` is symmetric to itself about `axis` (slot 261, [`Self::self_symmetric`]), the result is `g`, and `d`
    ///    stays null.
    /// 2. Else the walk of [`Self::symmetry_to_axis_walk`] pushes the bonds of the SYMMETRY star d nodes (the type
    ///    40) of `g` and of its identicals whose star has the axis `axis`.
    /// 3. With no bond, the result is null. Else `d` is the d node of the top of the stack (the last push), and the
    ///    result is the star partner of that bond (`DCM2_h_node::star_partner`, 0x61dd70), which can be null.
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetric`] (a node that is not a point or a line).
    pub(crate) fn symmetric_to(&self, g: Id<GNode>, axis: Id<GNode>) -> Option<(Id<GNode>, Option<Id<DNode>>)> {
        if self.self_symmetric(g, axis) {
            return Some((g, None));
        }
        let mut stack = Vec::new();
        self.symmetry_to_axis_walk(g, None, axis, &mut stack);
        let &h = stack.last()?;
        let d = self.bonds[h].d_node;
        let star = self
            .symmetry_star_of_d(d)
            .expect("a SYMMETRY d node (the type 40) is a star d node of a symmetry star");
        let partner = self.star_partner_of(star, self.bonds[h].g_node)?;
        Some((partner, Some(d)))
    }

    /// `DCM2_g_node::symmetric_to(axis, false, &d, true, false)` (0xae0730) of `g`: the same walk as
    /// [`Self::symmetric_to`], but the pops of the stack (decompiled lines 194 thru 210) skip each bond whose star
    /// (slot 324, slot 279, then slot 131) has no active centre (`DCM2_rigid_star_node::active_centre`, 0x9319d0).
    /// The result is the node and the d node that the original writes into `d`. O(n + b) in the identicals of `g`.
    ///
    /// 1. If `g` is symmetric to itself about `axis`, the result is `(g, None)`.
    /// 2. Else the first bond from the top of the stack with an active centre gives its d node and its star partner,
    ///    which can be `None`. With no such bond, the result is `(None, None)`.
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetric`], and for a bond of the stack whose star is not a rigid star.
    pub(crate) fn symmetric_to_active_centre(
        &self,
        g: Id<GNode>,
        axis: Id<GNode>,
    ) -> (Option<Id<GNode>>, Option<Id<DNode>>) {
        if self.self_symmetric(g, axis) {
            return (Some(g), None);
        }
        let mut stack = Vec::new();
        self.symmetry_to_axis_walk(g, None, axis, &mut stack);
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            let star = self
                .symmetry_star_of_d(d)
                .expect("a SYMMETRY d node (the type 40) is a star d node of a symmetry star");
            let rigid = self.g_nodes[star]
                .rigid_star
                .expect("the star of a SYMMETRY d node is a rigid star (slot 131)");
            if rigid.active_centre() {
                return (self.star_partner_of(star, self.bonds[h].g_node), Some(d));
            }
        }
        (None, None)
    }

    /// The walk of [`Self::symmetric_to`] (0xae0730, decompiled lines 263 thru 579) on the node `n`, without the d
    /// node `skip` (the identity bond of the level before). O(n + b) in the identicals.
    ///
    /// For each of the first (active count, list +16) bonds h of the bond list (+168) of `n`, with its d node D:
    ///
    /// 1. D = `skip` is ignored.
    /// 2. An identity (bit 0 of D +296) continues the walk on the other node of h, with `skip` = D.
    /// 3. A SYMMETRY d node (the type 40) whose three star d nodes (star +528, +536, +544) are not ignored
    ///    (`DCM2_d_node::ignore`), and whose axis (slot 287) has the identity class (+144, more than 0) of `axis`:
    ///    h goes onto `stack` if the class of `n` is 0 or less, or is not the class of the other node of h.
    ///
    /// The original has three identity levels of its own loop. At the fourth level it calls the template
    /// `store_all_active<DCM2_symmetry_to_given_axis>(filter, stack, D)` (0xae0ecf, the function 0xae19e0) on the
    /// other node: the same steps, with `identity_dnode` (0x5ead40, the bit 0 of +296) and the filter `is_true`
    /// (0xae1930, the star test and the class of the axis). The template unrolls three levels and then calls itself,
    /// thus the walk has no last level.
    fn symmetry_to_axis_walk(&self, n: Id<GNode>, skip: Option<Id<DNode>>, axis: Id<GNode>, stack: &mut Vec<Id<Bond>>) {
        for h in self.active_bonds(n) {
            let d = self.bonds[h].d_node;
            if Some(d) == skip {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.symmetry_to_axis_walk(other, Some(d), axis, stack);
            } else if self.d_nodes[d].kind == ConstraintKind::SYMMETRY && self.symmetry_star_about(d, axis) {
                let class = self.g_nodes[n].identity_class;
                if class <= 0 || class != self.g_nodes[other].identity_class {
                    stack.push(h);
                }
            }
        }
    }

    /// The star test of [`Self::symmetry_to_axis_walk`] for the SYMMETRY d node `d`: no star d node of its star is
    /// ignored, and the axis of the star (slot 287, the third node) has the identity class of `axis` (more than 0).
    /// O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star: the original reads a null pointer then.
    pub(crate) fn symmetry_star_about(&self, d: Id<DNode>, axis: Id<GNode>) -> bool {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a SYMMETRY d node (the type 40) is a star d node of a symmetry star");
        if self.star_d_nodes(star).into_iter().any(|x| self.d_ignore(x)) {
            return false;
        }
        let class = self.g_nodes[self.star_third_node(star)].identity_class;
        class > 0 && class == self.g_nodes[axis].identity_class
    }

    /// `DCM2_g_node::intersection_point(b, &h1, &h2)` (0x5f3020) of `a`: the first point P at the other end of an
    /// active COINCIDENT bond h1 of `a` for which an active COINCIDENT bond h2 of `b` goes to a node with the identity
    /// class (+144, more than 0) of P. The result is (P, h1, h2), or `None`. O(m·n) in the COINCIDENT bonds of the
    /// two nodes.
    ///
    /// The two stacks come from `store_all_active(6)` (0x5ea880), and the walk reads each stack from its top. With no
    /// bond on one of the two stacks, the result is `None`.
    pub(crate) fn intersection_point(&self, a: Id<GNode>, b: Id<GNode>) -> Option<(Id<GNode>, Id<Bond>, Id<Bond>)> {
        let first = self.active_stack(a, ConstraintKind::COINCIDENT);
        if first.is_empty() {
            return None;
        }
        let second = self.active_stack(b, ConstraintKind::COINCIDENT);
        first.iter().find_map(|&h| {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                return None;
            }
            let class = self.g_nodes[point].identity_class;
            second
                .iter()
                .find(|&&k| {
                    let c = self.g_nodes[self.other_node(k)].identity_class;
                    c > 0 && c == class
                })
                .map(|&k| (point, h, k))
        })
    }

    /// `DCM2_g_node::parallel_line_to(line, &d)` (0x5f1bb0) of `g`: the first line at the other end of an active
    /// COINCIDENT bond of `g` (`store_all_active(6)`, read from the top) that is parallel to `line`
    /// (`DCM2_g_node::parallel`, 0x48d0b0), with the d node of the bond that the original writes into `d`. O(b).
    pub(crate) fn parallel_line_to(&self, g: Id<GNode>, line: Id<GNode>) -> Option<(Id<GNode>, Id<DNode>)> {
        self.active_stack(g, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| (self.other_node(h), self.bonds[h].d_node))
            .find(|&(l, _)| self.geometry(l).kind == GeometryKind::LINE && self.same_parallel_class(l, line))
    }

    /// `DCM2_g_node::symmetry_between(b, &h)` (0xadeea0) of `a`: the first SYMMETRY bond of `a` (`store_all_bonds(40)`,
    /// passive bonds also, read from the top) whose star partner (`DCM2_h_node::star_partner`) has the identity class
    /// (+144, more than 0) of `b`. The result is the bond that the original writes into `h`. O(b).
    ///
    /// # Panics
    ///
    /// For a SYMMETRY bond with no star partner (the original reads a null pointer).
    pub(crate) fn symmetry_between(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<Bond>> {
        let class = self.g_nodes[b].identity_class;
        self.all_bonds_stack(a, ConstraintKind::SYMMETRY)
            .into_iter()
            .find(|&h| {
                let c = self.g_nodes[self.star_partner(h)].identity_class;
                c > 0 && c == class
            })
    }

    /// `DCM2_g_node::coincident_to(g, &h, stack)` (0x5f2270) with a stack: the first bond of `stack` (in the read
    /// order of the original, the top first) whose other node has the identity class (+144, more than 0) of `g`, or
    /// `None`. The original does not read its own node when the stack is not null. O(b).
    pub(crate) fn coincident_bond_in(&self, stack: &[Id<Bond>], g: Id<GNode>) -> Option<Id<Bond>> {
        let class = self.g_nodes[g].identity_class;
        stack.iter().copied().find(|&h| {
            let c = self.g_nodes[self.other_node(h)].identity_class;
            c > 0 && c == class
        })
    }

    /// `DCM2_g_node::coincident_to(g, &h, null)` (0x5f2270) of `a`: [`Self::coincident_bond_in`] with the stack of
    /// the active COINCIDENT bonds of `a` (`store_all_active(6)`, 0x5ea880). O(n + b) in the identicals of `a`.
    pub(crate) fn coincident_bond_to(&self, a: Id<GNode>, g: Id<GNode>) -> Option<Id<Bond>> {
        self.coincident_bond_in(&self.active_stack(a, ConstraintKind::COINCIDENT), g)
    }

    /// The stack of `DCM2_g_node::store_all_bonds(kind, stack, null)` (0x5ecc80, [`Self::store_all_bonds_of_kind`])
    /// of `g`, in the read order of the original: the last push first. Passive bonds also go onto the stack. O(n + b)
    /// in the identicals of `g`.
    pub(crate) fn all_bonds_stack(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, kind, None, &mut stack);
        stack.reverse();
        stack
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, null, false)` (0x5efc50) of `g`, with the flagged nodes in
    /// the sequence of the stack of a `DCM2_auto_reset_flag` (`notify_flagged_node`, 0x330710): the first flagged
    /// node first. O(n²) in the identicals of `g` (a test of the flag is a search of `flagged`).
    ///
    /// A node that has the flag does not change. Else the node gets the flag, then each node at the other end of the
    /// first (active count) identity bonds (bit 0 of d +296) of its list, in the sequence of the list, gets the same
    /// steps. [`Self::flag_active_identicals`] gives the same set without the sequence.
    pub(crate) fn flag_identicals_in_order(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) {
        if flagged.contains(&g) {
            return;
        }
        flagged.push(g);
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0 {
                self.flag_identicals_in_order(self.other_node(h), flagged);
            }
        }
    }

    /// `DCM2_g_node::type_class()` (0xb39120) of `g`: the type class of the type node of `g` for the full mask of its
    /// geometry type (`DCM2_g_node::g_comp`, 0x27b2a0) and the active tt of its global data (+216), or `None`. O(1)
    /// for a class.
    ///
    /// # Panics
    ///
    /// As [`crate::system::type_classes::TypeClasses::type_class`]: if the types tables are not complete.
    pub(crate) fn node_type_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes
            .type_class(g, GComp::of_kind(self.geometry(g).kind), tt)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The lines 1 and 2 symmetric about the line 3 (the SYMMETRIC 10, with its star), the point 4 with a COINCIDENT
    /// 11 to the line 1 and a COINCIDENT 12 to the line 2, and the point 5 with a COINCIDENT 13 to the line 3. Each
    /// node gets its own identity class, from 1. The result has the g nodes 1 to 5 and the SYMMETRIC d node.
    fn symmetric_lines() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Line([0.0, 1.0], [1.0, 1.0]),
            Shape::Line([0.0, -1.0], [1.0, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 1.0]),
            Shape::Point([3.0, 0.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        for a in 11..=13 {
            s.app.dimensions.insert(a, (DType::Coincident, 0.0));
        }
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        for (a, x, y) in [(11, g[3], g[0]), (12, g[3], g[1]), (13, g[4], g[2])] {
            let c = s.add_d(AppPtr::from_addr(a), x, y).expect("a COINCIDENT");
            s.activate(c);
        }
        s.prepare_symmetric_for_resolve(d, true);
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g, d)
    }

    #[test]
    fn the_symmetric_node_of_an_end_is_the_other_end() {
        let (s, g, _) = symmetric_lines();
        let (partner, d) = s.symmetric_to(g[0], g[2]).expect("the line 2");
        assert_eq!(partner, g[1]);
        let d = d.expect("the d node of the star bond");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::SYMMETRY);
        assert_eq!(s.symmetric_to(g[1], g[2]).map(|x| x.0), Some(g[0]));
        // The axis is not symmetric to a node about an end, and the class of the axis decides the star test.
        assert_eq!(s.symmetric_to(g[2], g[0]), None);
        let mut t = s;
        t.g_nodes[g[2]].identity_class = 0;
        assert_eq!(t.symmetric_to(g[0], g[2]), None);
    }

    #[test]
    fn a_node_on_the_axis_is_symmetric_to_itself() {
        let (mut s, g, _) = symmetric_lines();
        // The line 1 in the identity class of the axis is on the axis.
        s.g_nodes[g[0]].identity_class = 3;
        assert_eq!(s.symmetric_to(g[0], g[2]), Some((g[0], None)));
    }

    #[test]
    fn the_intersection_point_of_two_lines_is_their_common_point() {
        let (s, g, _) = symmetric_lines();
        let (point, h1, h2) = s.intersection_point(g[0], g[1]).expect("the point 4");
        assert_eq!(point, g[3]);
        assert_eq!((s.bonds[h1].g_node, s.bonds[h2].g_node), (g[0], g[1]));
        assert_eq!(s.intersection_point(g[0], g[2]), None);
        assert_eq!(
            s.intersection_point(g[3], g[0]),
            None,
            "the point 4 has no point partner"
        );
    }

    #[test]
    fn the_coincident_bond_goes_to_the_class_of_the_node() {
        let (s, g, _) = symmetric_lines();
        let h = s.coincident_bond_to(g[3], g[1]).expect("the COINCIDENT 12");
        assert_eq!(s.other_node(h), g[1]);
        assert_eq!(s.coincident_bond_to(g[3], g[2]), None);
        let stack = s.all_bonds_stack(g[2], ConstraintKind::COINCIDENT);
        assert_eq!(stack.len(), 1);
        assert_eq!(s.coincident_bond_in(&stack, g[4]), Some(stack[0]));
        assert_eq!(s.coincident_bond_in(&stack, g[3]), None);
        // A passive bond stays on the stack of store_all_bonds.
        let mut t = s;
        t.passify_bond(stack[0]);
        assert_eq!(t.all_bonds_stack(g[2], ConstraintKind::COINCIDENT), stack);
        assert_eq!(t.coincident_bond_to(g[2], g[4]), None);
    }

    #[test]
    fn the_flag_of_the_identicals_keeps_the_sequence() {
        let (mut s, g, _) = symmetric_lines();
        let mut flagged = Vec::new();
        s.flag_identicals_in_order(g[1], &mut flagged);
        s.flag_identicals_in_order(g[0], &mut flagged);
        s.flag_identicals_in_order(g[1], &mut flagged);
        assert_eq!(flagged, [g[1], g[0]]);
        // An identity bond takes the walk to the other node.
        let h = s.coincident_bond_to(g[3], g[0]).expect("the COINCIDENT 11");
        let d = s.bonds[h].d_node;
        s.d_nodes[d].flags |= super::D_IDENTITY;
        let mut flagged = Vec::new();
        s.flag_identicals_in_order(g[3], &mut flagged);
        assert_eq!(flagged, [g[3], g[0]]);
    }
}
