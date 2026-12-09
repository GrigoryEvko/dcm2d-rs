//! The kept bonds of a candidate of `DCM2_pre_resolve_general` (0x861a20, task B.4, part v): the tests of a circle
//! (decompiled lines 1230 thru 1266) and of a point or a line with two kept bonds (decompiled lines 1479 thru 1616).
//!
//! # The measured path (`gdb` in `x2_comsol_mirror`, the first solve of step 516)
//!
//! - The circle 62 has the star d node of its symmetry (the top of the kept stack) and the internal EQUAL_RADIUS of
//!   the symmetry. The star d node is pre-resolvable and the EQUAL_RADIUS is between the two ends of the star, thus
//!   the star d node is the d node of the pre-resolve, and the EQUAL_RADIUS is the second d node.
//! - The line 48 has two COINCIDENTs to the points 46 and 44. The two points have no star with a common third node
//!   (`common_pre_res_support_g_node` is false), thus the line is not pre-resolved.
//! - The points 19, 21, 23, and 25 have two COINCIDENTs each, to the circle 12 and a line. Thus they are not
//!   pre-resolved.

use dcm_frustum::app::Application;

use super::{D_IDENTITY, PATTERN_STAR_BOND as PATTERN_STAR, STAR_KINDS};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The d node of the pre-resolve and the second d node (`constraint`) of a candidate with two kept bonds
pub type KeptPair = (Id<DNode>, Option<Id<DNode>>);

impl<F: Application> System<F> {
    /// `prg_between_same(a, b)` (0x85fb70): `true` if the d nodes `a` and `b` are between the same two nodes, in each
    /// sequence. For a d node of [`Self::prg_pre_res_support`], the two nodes are the gact node and the goth node of
    /// its star. The original tests `a` first: if `a` is supported, `b` gives the ends of its two bonds. O(1).
    #[must_use]
    pub fn prg_between_same(&self, a: Id<DNode>, b: Id<DNode>, level: i32) -> bool {
        let star_ends = |d: Id<DNode>| {
            let star = self
                .star_of_d(d)
                .expect("a supported d node is a star d node (slot 279)");
            (self.gact_node(star), self.goth_node(star))
        };
        let ends = |d: Id<DNode>| self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node).into();
        let (x, y) = if self.prg_pre_res_support(a, level) {
            (star_ends(a), ends(b))
        } else if self.prg_pre_res_support(b, level) {
            (ends(a), star_ends(b))
        } else {
            (ends(a), ends(b))
        };
        (x.1 == y.1 && x.0 == y.0) || (x.1 == y.0 && x.0 == y.1)
    }

    /// `common_pre_res_support_g_node(a, b)` (0x861830): `true` if a star of `a` and a star of `b` have the same third
    /// node (slot 281). The stars are the stars of the bonds of [`Self::store_all_active_of_kinds`] with the types 42,
    /// 40, and 64. O(s·b) for s star bonds and b bonds of a node.
    #[must_use]
    pub fn common_pre_res_support_g_node(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let third = |h: Id<Bond>| {
            let star = self
                .star_of_d(self.bonds[h].d_node)
                .expect("a star bond has a star (slot 279)");
            self.star_third_node(star)
        };
        let mut bonds = Vec::new();
        self.store_all_active_of_kinds(a, STAR_KINDS, None, &mut bonds);
        let flagged: Vec<Id<GNode>> = bonds.iter().map(|&h| third(h)).collect();
        bonds.clear();
        self.store_all_active_of_kinds(b, STAR_KINDS, None, &mut bonds);
        bonds.iter().rev().any(|&h| flagged.contains(&third(h)))
    }

    /// The test of a circle candidate with one or two kept bonds in `DCM2_pre_resolve_general` (0x862e60, decompiled
    /// lines 1230 thru 1266). `kept` holds the kept bonds in the sequence of the bond list. The result is the d node
    /// of the pre-resolve and the second d node, or `None`. O(1).
    ///
    /// - One kept bond: its d node must be an identity (bit 0 of +296).
    /// - Two kept bonds: T is the d node of the top of the stack (the last kept bond of the list), and S the d node of
    ///   the second bond. If T is pre-resolvable ([`Self::prg_pre_resolvable_d_node`]) and S is an EQUAL_RADIUS, T
    ///   and S must be between the same nodes ([`Self::prg_between_same`]). Then the result is (T, S).
    /// - Each other number of kept bonds gives `None`.
    ///
    /// # Panics
    ///
    /// For two kept bonds with the EQUAL_RADIUS on the top (decompiled lines 1261 thru 1265): task B.4.
    #[must_use]
    pub fn prg_circle_kept(&self, kept: &[Id<Bond>], level: i32) -> Option<KeptPair> {
        match *kept {
            [h] => {
                let d = self.bonds[h].d_node;
                (self.d_nodes[d].flags & D_IDENTITY != 0).then_some((d, None))
            }
            [second, top] => {
                let (s, t) = (self.bonds[second].d_node, self.bonds[top].d_node);
                if self.prg_pre_resolvable_d_node(t, level) && self.d_nodes[s].kind == ConstraintKind::EQUAL_RADIUS {
                    return self.prg_between_same(t, s, level).then_some((t, Some(s)));
                }
                if !self.prg_pre_resolvable_d_node(s, level) || self.d_nodes[t].kind != ConstraintKind::EQUAL_RADIUS {
                    return None;
                }
                assert!(
                    !self.prg_between_same(t, s, level),
                    "the circle candidate with the EQUAL_RADIUS on the top of the kept bonds in \
                     DCM2_pre_resolve_general (0x863c53, decompiled lines 1261 thru 1265) comes with task B.4"
                );
                None
            }
            _ => None,
        }
    }

    /// The test of a point or a line `g` with two kept bonds in `DCM2_pre_resolve_general` (decompiled lines 1479 thru
    /// 1616). `kept` holds the two kept bonds in the sequence of the bond list. The result is the d node of the
    /// pre-resolve and the second d node, or `None`. O(s·b) for s star bonds and b bonds of a node.
    ///
    /// T is the d node of the top of the stack (the last kept bond of the list), and S the d node of the second bond.
    /// P and Q are the other ends of the two bonds. A line with a pattern star or an identity T and a PARALLEL S gives
    /// (T, S) if [`Self::prg_between_same`] of T and S is true, else `None`. A line with a pattern star S, or with an
    /// identity S and a PARALLEL T, gives (S, T) if T is a PARALLEL and `prg_between_same(T, S)` is true
    /// (`LABEL_484`), else `None`. Each other candidate needs two COINCIDENTs, with P and Q two points for a line, or
    /// two lines for a point.
    /// At the level 3, P and Q must have stars with a common third node
    /// ([`Self::common_pre_res_support_g_node`], decompiled line 1559). Then the result is (T, S), as for a circle
    /// (`LABEL_345` and `LABEL_159`). At the other levels, P and Q must have the same pattern node, which is not null
    /// (`single_pattern_node_associated`, 0x85f340). Then the result is (T, S).
    ///
    /// Measured with `gdb` in the CAD seed 2002: the line 18 has the COINCIDENTs to the points 16 (T) and 20 (S),
    /// which are on the symmetries of one axis. Slot 185 of T (0x8617c0) gives the next node 16, and slot 185 of S
    /// gives the second next node 20.
    #[must_use]
    pub fn prg_two_kept(&self, g: Id<GNode>, kept: [Id<Bond>; 2], level: i32) -> Option<KeptPair> {
        let [second, top] = kept;
        let (s, t) = (self.bonds[second].d_node, self.bonds[top].d_node);
        let line = self.geometry(g).kind.0 == 1;
        if line {
            // Decompiled lines 1510 thru 1540: a pattern star or an identity with a PARALLEL between the same nodes.
            let (ks, kt) = (self.d_nodes[s].kind, self.d_nodes[t].kind);
            let identity = |d: Id<DNode>| self.d_nodes[d].flags & D_IDENTITY != 0;
            if (kt == PATTERN_STAR || identity(t)) && ks == ConstraintKind::PARALLEL {
                return self.prg_between_same(t, s, level).then_some((t, Some(s)));
            }
            if ks == PATTERN_STAR || (identity(s) && kt == ConstraintKind::PARALLEL) {
                // `LABEL_484`: S becomes the d node of the pre-resolve, and T the second d node.
                return (kt == ConstraintKind::PARALLEL && self.prg_between_same(t, s, level)).then_some((s, Some(t)));
            }
        }
        let (p, q) = (self.other_node(top), self.other_node(second));
        let partner_kind = if line { 0 } else { 1 };
        let coincident = |d: Id<DNode>| self.d_nodes[d].kind == ConstraintKind::COINCIDENT;
        if !coincident(t)
            || !coincident(s)
            || self.geometry(p).kind.0 != partner_kind
            || self.geometry(q).kind.0 != partner_kind
        {
            return None;
        }
        if level == 3 {
            return self.common_pre_res_support_g_node(p, q).then_some((t, Some(s)));
        }
        // `LABEL_157`: the two nodes must have one pattern node, which is not null.
        let pattern = self.single_pattern_node_associated(p);
        (pattern.is_some() && pattern == self.single_pattern_node_associated(q)).then_some((t, Some(s)))
    }

    /// The static `single_pattern_node_associated(g)` (0x85f340): the pattern node (`DCM2_h_node::pattern_node`,
    /// [`Self::bond_pattern_node`]) of the active pattern star bonds of `g` (`store_all_active(42)`, from the top), if
    /// all the bonds after the first with a pattern node give the same node. Else, and with no bond, `None`. O(n + b)
    /// in the identicals of `g`.
    fn single_pattern_node_associated(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, PATTERN_STAR, None, &mut bonds);
        let mut found = None;
        for &h in bonds.iter().rev() {
            let pattern = self.bond_pattern_node(h);
            match found {
                Some(node) if pattern != Some(node) => return None,
                Some(_) => {}
                None => found = pattern,
            }
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{Bond, DNode, GNode};
    use crate::system::pre_resolve_general::pruned::tests::{bond_of, mirror, star_d_node};
    use crate::system::test_app::TestApp;

    /// The star bond of the symmetry of `g` and `partner` in the bond list of `g`.
    fn star_bond(s: &System<TestApp>, g: Id<GNode>, partner: Id<GNode>) -> Id<Bond> {
        s.active_bonds(g)
            .into_iter()
            .find(|&h| {
                let d = s.bonds[h].d_node;
                s.d_nodes[d].kind == ConstraintKind::SYMMETRY
                    && s.star_of_d(d).and_then(|star| s.star_partner_of(star, g)) == Some(partner)
            })
            .expect("a star bond of the symmetry")
    }

    /// The internal EQUAL_RADIUS of the symmetry of the circles `a` and `b`.
    fn equal_radius(s: &System<TestApp>, a: Id<GNode>, b: Id<GNode>) -> Id<DNode> {
        s.symmetric_equal_radii
            .values()
            .flatten()
            .flatten()
            .copied()
            .find(|&d| {
                let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
                ends == [a, b] || ends == [b, a]
            })
            .expect("an internal EQUAL_RADIUS")
    }

    #[test]
    fn a_star_d_node_and_the_equal_radius_of_its_symmetry_are_between_the_same_nodes() {
        let (s, g, radius) = super::super::tests::mirror_circles();
        let star = s.bonds[star_bond(&s, g[0], g[1])].d_node;
        let other = equal_radius(&s, g[0], g[2]);
        assert!(s.prg_between_same(star, radius, 3));
        assert!(s.prg_between_same(radius, star, 3));
        assert!(s.prg_between_same(radius, radius, 3));
        assert!(!s.prg_between_same(star, other, 3));
        assert!(!s.prg_between_same(radius, other, 3));
    }

    #[test]
    fn a_circle_with_its_star_on_the_top_and_the_equal_radius_is_pre_resolved_with_the_two() {
        let (s, g, radius) = super::super::tests::mirror_circles();
        let star = star_bond(&s, g[0], g[1]);
        let equal = bond_of(&s, radius, g[0]);
        assert_eq!(
            s.prg_circle_kept(&[equal, star], 3),
            Some((s.bonds[star].d_node, Some(radius)))
        );
        assert_eq!(s.prg_circle_kept(&[star], 3), None);
        assert_eq!(s.prg_circle_kept(&[equal, star, star], 3), None);
        let other = bond_of(&s, equal_radius(&s, g[0], g[2]), g[0]);
        assert_eq!(s.prg_circle_kept(&[other, star], 3), None);
    }

    #[test]
    #[should_panic(expected = "the circle candidate with the EQUAL_RADIUS on the top")]
    fn a_circle_with_the_equal_radius_on_the_top_stops() {
        let (s, g, radius) = super::super::tests::mirror_circles();
        let star = star_bond(&s, g[0], g[1]);
        let _ = s.prg_circle_kept(&[star, bond_of(&s, radius, g[0])], 3);
    }

    #[test]
    fn two_points_of_symmetries_about_one_axis_have_a_common_star_node() {
        let m = mirror();
        let [a, a2, l, _, b, _, _, c] = m.g;
        assert!(m.s.common_pre_res_support_g_node(a, b));
        assert!(m.s.common_pre_res_support_g_node(a2, l));
        assert!(!m.s.common_pre_res_support_g_node(a, c));
        assert!(!m.s.common_pre_res_support_g_node(c, a));
    }

    #[test]
    fn a_point_with_a_star_bond_and_a_coincident_is_not_pre_resolved() {
        let m = mirror();
        let [a, ..] = m.g;
        let kept = [
            bond_of(&m.s, m.coincident[0], a),
            bond_of(&m.s, star_d_node(&m.s, a), a),
        ];
        assert_eq!(m.s.prg_two_kept(a, kept, 3), None);
    }

    #[test]
    fn a_line_with_two_coincidents_to_points_of_a_common_star_is_pre_resolved_with_the_two() {
        let m = mirror();
        let [_, _, l, ..] = m.g;
        let kept = [bond_of(&m.s, m.coincident[0], l), bond_of(&m.s, m.coincident[2], l)];
        assert_eq!(
            m.s.prg_two_kept(l, kept, 3),
            Some((m.coincident[2], Some(m.coincident[0])))
        );
    }

    /// Outside the level 3, the two points need one pattern node (`single_pattern_node_associated`, 0x85f340). The
    /// points of the mirror have symmetry stars and no pattern star, thus the line is not pre-resolved.
    #[test]
    fn a_line_with_two_coincidents_to_points_with_no_pattern_node_is_not_pre_resolved_at_the_level_2() {
        let m = mirror();
        let [a, _, l, _, b, ..] = m.g;
        assert_eq!(m.s.single_pattern_node_associated(a), None);
        assert_eq!(m.s.single_pattern_node_associated(b), None);
        let kept = [bond_of(&m.s, m.coincident[0], l), bond_of(&m.s, m.coincident[2], l)];
        assert_eq!(m.s.prg_two_kept(l, kept, 2), None);
    }
}
