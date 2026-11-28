//! The pruned bonds of a candidate of `DCM2_pre_resolve_general` (0x861a20, task B.4, part v): the search for the
//! mirror of each pruned bond (decompiled lines 1661 thru 1915), and the prune of the pruned d nodes (decompiled
//! lines 1925 thru 2002).
//!
//! # The measured path (`gdb` in `x2_comsol_mirror`, the first solve of step 516)
//!
//! Nine candidates have pruned bonds. The kept d node of each is the star d node of a symmetry (the type 40). The
//! pruned d nodes are 13 COINCIDENTs and one CONCENTRIC. For each one:
//!
//! - The tests of the d node pass: two active bonds, no bit 1 of +296, two ends of different identity classes, and
//!   slot 220 of the kept d node gives null.
//! - Each end has one star bond (`store_all_active(42, 40, 64)`), and the two stars have the same axis.
//!   `prg_multiplier` gives 0 for the two star d nodes.
//! - `are_constrained` of the two star partners is true. For a COINCIDENT, `coincident_to` (0x5f2150) gives the
//!   COINCIDENT of the two partners, and `same_help_points` is true (the help point classes are 0 and 0). For the
//!   CONCENTRIC, `concentric` and `path_between(1)` are true, and the out d node is null.
//!
//! Then each pruned d node gets slot 58 (`prune(14)`) from the top of the stack: the status 14 and two passive
//! bonds. The CONCENTRIC of the point 60 and the circle 62 also gives the circle the flag of its identicals.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::{D_IDENTITY, STAR_KINDS};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::status::NodeStatus;
use crate::numeric::equivalence::a_concentric_type;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};

/// Bit 1 of the d node flags (+296): a d node between fixed geometries
const D_BETWEEN_FIXED: u32 = 2;

impl<F: Application> System<F> {
    /// The loop of the pruned bonds of a candidate in `DCM2_pre_resolve_general` (0x863d0e thru 0x8641c8, decompiled
    /// lines 1661 thru 1915). `kept` is the d node of the pre-resolve, and `pruned` holds the pruned bonds in the
    /// sequence of the bond list. The result is the stack of the d nodes to prune (+v342), in the sequence of the
    /// pushes, or `None` if a pruned bond has no mirror (v136 is 0). O(p·s²·b) for p pruned bonds, s star bonds of
    /// an end, and b bonds of a node.
    ///
    /// The loop takes the bonds from the top of the stack, thus the last bond of the list first. The d node of each
    /// bond goes onto the stack before its tests: refer to [`Self::prg_pruned_bond_has_mirror`]. The original first
    /// tests the star (slot 279) of the d node for the flag A. Only a star with the flag A makes a pruned bond of a
    /// star d node, and the port gives the flag A to no star (refer to [`Self::prune_pre_resolve_case_2`]). Thus the
    /// d node has no star, and the test is false.
    ///
    /// # Panics
    ///
    /// For a PARALLEL (`prg_between_same` at 0x864282 and `prg_od_case_1` at 0x864aef), and where
    /// [`Self::prg_pruned_bond_has_mirror`] panics: task B.4.
    #[must_use]
    pub fn prg_pruned_bonds(&self, kept: Id<DNode>, pruned: &[Id<Bond>]) -> Option<Vec<Id<DNode>>> {
        let mut stack = Vec::with_capacity(pruned.len());
        for &h in pruned.iter().rev() {
            let d = self.bonds[h].d_node;
            assert!(
                self.d_nodes[d].kind != ConstraintKind::PARALLEL,
                "a pruned PARALLEL in DCM2_pre_resolve_general (prg_between_same at 0x864282, decompiled lines 1686 \
                 thru 1711) comes with task B.4"
            );
            stack.push(d);
            if !self.prg_pruned_bond_has_mirror(h, kept) {
                return None;
            }
        }
        Some(stack)
    }

    /// The tests of one pruned bond `h` with the d node D in `DCM2_pre_resolve_general` (0x863d98 thru 0x8641b2,
    /// decompiled lines 1750 thru 1865). The result is `true` if D has a mirror. O(s²·b) for s star bonds of an end
    /// and b bonds of a node.
    ///
    /// 1. A passive bond of D, the bit 1 of +296 (between fixed), or two ends of the same identity class (+144, more
    ///    than 0) give `false`.
    /// 2. A is the end of `h`, and B is the other end. For each star bond b1 of A and each star bond b2 of B
    ///    ([`Self::store_all_active_of_kinds`] with the types 42, 40, and 64, each from the top of its stack), with
    ///    the stars s1 and s2 (slot 279) and the star partners P1 and P2 (`DCM2_h_node::star_partner`): s1 and s2 must
    ///    have the same third node (slot 281), and [`Self::prg_multiplier`] must give the same value for (b2, B, P2)
    ///    and (b1, A, P1).
    /// 3. Then [`Self::are_constrained`] of P2 and P1 with the type of D. If it is true and gives no d node, or a d node
    ///    with [`Self::same_help_points`], D has a mirror.
    ///
    /// The original also calls `are_constrained(P1, slot 287 of b1)` for a symmetry star d node (40) and a D of the
    /// types 4 and 5. These types stop before the search.
    ///
    /// # Panics
    ///
    /// For a PERPENDICULAR (the flags and `search_for_pp_aligned` at 0x864a35), and where [`Self::prg_multiplier`] and
    /// [`Self::are_constrained`] panic: task B.4.
    #[must_use]
    pub fn prg_pruned_bond_has_mirror(&self, h: Id<Bond>, _kept: Id<DNode>) -> bool {
        let d = self.bonds[h].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.bonds[h1].passive || self.bonds[h2].passive || self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 {
            return false;
        }
        let a = self.bonds[h].g_node;
        let b = self.other_node(h);
        let class = self.g_nodes[b].identity_class;
        if class > 0 && class == self.g_nodes[a].identity_class {
            return false;
        }
        // Slot 220 of the kept d node (`pattern_d_node`, 0x7bee80 for a pattern d node) and then slot 5 of the data of
        // its PATTERNED d node (slot 300) select the path only for a D of the types 4 and 5 (decompiled lines 1767
        // thru 1776). The port stops before for these types, thus the result of slot 5 does not change the path.
        let kind = self.d_nodes[d].kind;
        assert!(
            kind != ConstraintKind::PERPENDICULAR,
            "a pruned PERPENDICULAR in DCM2_pre_resolve_general (search_for_pp_aligned at 0x864a35, decompiled lines \
             1774 thru 1915) comes with task B.4"
        );
        let mut first = Vec::new();
        self.store_all_active_of_kinds(a, STAR_KINDS, None, &mut first);
        let mut second = Vec::new();
        self.store_all_active_of_kinds(b, STAR_KINDS, None, &mut second);
        for &b1 in first.iter().rev() {
            let (d1, s1, p1) = self.prg_star_bond(b1);
            for &b2 in second.iter().rev() {
                let (d2, s2, p2) = self.prg_star_bond(b2);
                if self.star_third_node(s2) != self.star_third_node(s1) {
                    continue;
                }
                let m2 = self.prg_multiplier(d2, b, p2);
                if m2 != self.prg_multiplier(d1, a, p1) {
                    continue;
                }
                let Some(out) = self.are_constrained(p2, p1, kind, d) else {
                    continue;
                };
                if out.is_none_or(|x| self.same_help_points(x, d)) {
                    return true;
                }
            }
        }
        false
    }

    /// The d node, the star (slot 279), and the star partner (`DCM2_h_node::star_partner`, 0x61dd70) of the star
    /// bond `h`. O(1).
    ///
    /// # Panics
    ///
    /// If the d node is not a star d node, or the end of `h` is not an end of the star: the original reads a null
    /// pointer then.
    fn prg_star_bond(&self, h: Id<Bond>) -> (Id<DNode>, Id<GNode>, Id<GNode>) {
        let d = self.bonds[h].d_node;
        let star = self.star_of_d(d).expect("a star bond has a star (slot 279)");
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("the end of a star bond has a star partner (DCM2_h_node::star_partner, 0x61dd70)");
        (d, star, partner)
    }

    /// `prg_multiplier(d, g, partner)` (0x85f410): the multiplier of the star d node `d` from `g` to its star
    /// `partner`. O(1).
    ///
    /// A symmetry star d node (40) gives 0. The other types read slot 216 (the equal relative transform star), which
    /// is null for a star d node of a pattern star (42). Then, with c the identity class (+144), A = `star_orig_gact`
    /// (slot 282), and B = `star_orig_goth` (slot 283), for the type 42 (decompiled lines 32 thru 70):
    ///
    /// 1. c(g) ≤ 0 gives 666.
    /// 2. If c(g) = c(A): c(partner) ≤ 0 gives 666, c(B) = c(partner) gives slot 293 (`pattern_multiplier(A, B)`,
    ///    0x7be5b0), and c(B) ≠ c(A) gives 666.
    /// 3. Else c(B) ≠ c(g) gives 666, and c(partner) ≤ 0 gives 666.
    /// 4. Then c(A) ≠ c(partner) gives 666, else slot 293 with (B, A).
    ///
    /// Slot 293 is the multiplier of the data of the PATTERNED d node (slot 22, 0x3801e0, refer to
    /// [`Self::signed_pattern_multiplier`]).
    ///
    /// # Panics
    ///
    /// For a type that is not 40 or 42: task B.4.
    #[must_use]
    pub fn prg_multiplier(&self, d: Id<DNode>, g: Id<GNode>, partner: Id<GNode>) -> i32 {
        /// The result of `prg_multiplier` for no multiplier.
        const NONE: i32 = 666;
        let kind = self.d_nodes[d].kind;
        if kind == ConstraintKind::SYMMETRY {
            return 0;
        }
        let Some(star) = self.pattern_star_of_d(d) else {
            panic!(
                "prg_multiplier (0x85f410) of the type {} from {g:?} to {partner:?} comes with task B.4",
                kind.0
            )
        };
        let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let (cg, ca, cb) = (class(g), class(a), class(b));
        if cg <= 0 {
            return NONE;
        }
        let cp = class(partner);
        if cg == ca {
            if cp <= 0 {
                return NONE;
            }
            if cb == cp {
                return self.signed_pattern_multiplier(origin, a, b);
            }
            if cb != ca {
                return NONE;
            }
        } else if cb != cg || cp <= 0 {
            return NONE;
        }
        if ca != cp {
            return NONE;
        }
        self.signed_pattern_multiplier(origin, b, a)
    }

    /// `are_constrained(a1, a2, kind, d, &out)` (0x85f5b0): `None` if no constraint of the type `kind` other than `d`
    /// connects `a1` and `a2`. Else the d node that the original writes into `out`, or `None` for no d node. O(n + b)
    /// in the nodes and the bonds of the walks.
    ///
    /// - CONCENTRIC (2): if one of the two nodes is not fixed (+140), `DCM2_g_node::concentric` (0x48d0f0) and
    ///   [`Self::concentric_path_between`] without `d`. There is no d node.
    /// - COINCIDENT (6): if one of the two nodes has no fixed set (`DCM2_g_node::fixed_set`, 0x5e6aa0),
    ///   `DCM2_g_node::coincident_to` (0x5f2150) gives the d node.
    /// - Each other type that is not 4, 5, or 7 gives `None`.
    ///
    /// # Panics
    ///
    /// For two fixed nodes or two fixed sets (`DCM2_geometries_concentric` at 0x85f802, `DCM2_geometries_coincident` at
    /// 0x85f6f5), and for the types 4, 5, and 7: task B.4.
    #[must_use]
    pub fn are_constrained(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        kind: ConstraintKind,
        d: Id<DNode>,
    ) -> Option<Option<Id<DNode>>> {
        match kind {
            ConstraintKind::CONCENTRIC => {
                let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED;
                assert!(
                    !fixed(a1) || !fixed(a2),
                    "DCM2_geometries_concentric of two fixed nodes in are_constrained (0x85f802) comes with task B.4"
                );
                (self.concentric(a1, a2) && self.concentric_path_between(a1, a2, d)).then_some(None)
            }
            ConstraintKind::COINCIDENT => {
                assert!(
                    self.fixed_set_node(a1, None).is_none() || self.fixed_set_node(a2, None).is_none(),
                    "DCM2_geometries_coincident of two fixed sets in are_constrained (0x85f6f5) comes with task B.4"
                );
                self.coincident_d_node(a1, a2).map(Some)
            }
            ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR | ConstraintKind::TANGENT => {
                panic!("are_constrained (0x85f5b0) of the type {} comes with task B.4", kind.0)
            }
            _ => None,
        }
    }

    /// `DCM2_g_node_util::path_between(a1, a2, 1, d)` (0x60df00) with the bond type 1: `true` if a walk along the
    /// active concentric bonds ([`Self::am_i_concentric`]) of d nodes other than `d` goes from `a1` to `a2`. O(n + b)
    /// in the nodes and the bonds of the walk.
    ///
    /// The walk takes the nodes from the top of a stack, and each new node gets a flag before its push.
    #[must_use]
    pub fn concentric_path_between(&self, a1: Id<GNode>, a2: Id<GNode>, d: Id<DNode>) -> bool {
        let mut flagged = HashSet::from([a1]);
        let mut stack = vec![a1];
        while let Some(g) = stack.pop() {
            if g == a2 {
                return true;
            }
            for h in self.active_bonds(g) {
                let x = self.bonds[h].d_node;
                if x == d || !self.am_i_concentric(x) {
                    continue;
                }
                let other = self.other_node(h);
                if flagged.insert(other) {
                    stack.push(other);
                }
            }
        }
        false
    }

    /// `DCM2_d_node::am_i_of_type(1)` (0x406300) with the bond type 1: a CONCENTRIC, or an identity (bit 0 of +296)
    /// whose first end is of a concentric type (`a_concentric_geometry`, 0x5913b0). O(1).
    #[must_use]
    pub fn am_i_concentric(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind == ConstraintKind::CONCENTRIC {
            return true;
        }
        node.flags & D_IDENTITY != 0 && a_concentric_type(self.geometry(self.bonds[node.bonds[0]].g_node).kind.0)
    }

    /// `DCM2_d_node_util::same_help_points(a, b)` (0x418250). O(1).
    ///
    /// If the help point classes (+280) are the same, the result is `true` for the class 0 or 1 (the test is
    /// unsigned). Else the result is `true` if `help_point_combination` (0x40af20) of `b` is 0.
    #[must_use]
    pub fn same_help_points(&self, a: Id<DNode>, b: Id<DNode>) -> bool {
        let class = self.d_nodes[a].help_point_class;
        if class == self.d_nodes[b].help_point_class {
            return (class as u32) <= 1;
        }
        self.help_point_combination(b) == 0
    }

    /// The prune of the pruned d nodes of the candidate `g` in `DCM2_pre_resolve_general` (0x862f05 thru 0x8633fe,
    /// decompiled lines 1925 thru 2002). `stack` is the result of [`Self::prg_pruned_bonds`]. O(p·n) for p pruned d
    /// nodes and n identicals.
    ///
    /// Each d node from the top of the stack gets slot 58 (`prune(14)`, refer to [`Self::prg_prune_d_node`]). For a
    /// CONCENTRIC, X is the end of its first bond, or the end of the second bond if the first end has the identity
    /// class (+144, more than 0) of `g`. If X has no flag D, X and its identicals get the flag D
    /// (`set_flag_on_identicals`, 0x5efc50). The first such X is kept, and each next X gets a new CONCENTRIC to it.
    ///
    /// # Panics
    ///
    /// For a second X (`make_constraint` of a CONCENTRIC at 0x863292), for a PARALLEL or a PERPENDICULAR
    /// (`make_constraint` at 0x863425), and where [`Self::prg_prune_d_node`] panics: task B.4.
    pub fn prg_prune_pruned(&mut self, g: Id<GNode>, stack: &[Id<DNode>]) {
        let mut flagged = HashSet::new();
        let mut first: Option<Id<GNode>> = None;
        for &d in stack.iter().rev() {
            self.prg_prune_d_node(d);
            let kind = self.d_nodes[d].kind;
            assert!(
                !matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR),
                "make_constraint of the pruned parallel lines in DCM2_pre_resolve_general (0x863425) comes with task \
                 B.4"
            );
            if kind != ConstraintKind::CONCENTRIC {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let mut x = self.bonds[h1].g_node;
            let class = self.g_nodes[x].identity_class;
            if class > 0 && class == self.g_nodes[g].identity_class {
                x = self.bonds[h2].g_node;
            }
            if flagged.contains(&x) {
                continue;
            }
            self.flag_active_identicals(x, &mut flagged);
            assert!(
                first.is_none(),
                "make_constraint of a CONCENTRIC of the pruned d nodes in DCM2_pre_resolve_general (0x863292) comes \
                 with task B.4"
            );
            first = Some(x);
        }
    }

    /// Slot 58 of a pruned d node `d` with the status 14 (0x862f53): `DCM2_d_node::prune(14)` (0x4145f0). With no
    /// helper object (+288) and no t node, that function is `prune_without_t_nodes` (0x4144f0): the status 14 and two
    /// passive bonds. O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a star d node (`DCM2_star_d_node::prune`, 0x9caf90) or a d node with a helper object (slot 13 of the
    /// helper): task B.4.
    pub fn prg_prune_d_node(&mut self, d: Id<DNode>) {
        assert!(
            self.star_of_d(d).is_none(),
            "slot 58 of a pruned star d node in DCM2_pre_resolve_general (0x862f53) comes with task B.4"
        );
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) comes with task B.4"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::{Bond, DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The nodes of [`mirror`]
    pub(crate) struct Mirror {
        /// The system
        pub s: System<TestApp>,
        /// The points A, A', B, and B', the lines L and L', the axis, and the free point C
        pub g: [Id<GNode>; 8],
        /// The COINCIDENTs (A, L), (A', L'), and (B, L)
        pub coincident: [Id<DNode>; 3],
    }

    /// A mirror about the x axis: the points A (1) and B (5) on the line L (3), and their mirrors A' (2), B' (6), and
    /// L' (4). The SYMMETRIC d nodes are (A, A'), (L, L'), and (B, B'). The COINCIDENTs are (A, L), (A', L'), and
    /// (B, L). The point C (8) has no bond. Each node has its own identity class.
    pub(crate) fn mirror() -> Mirror {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 1.0], [1.0, 1.0]));
        s.app.shapes.insert(4, Shape::Line([0.0, -1.0], [1.0, -1.0]));
        s.app.shapes.insert(5, Shape::Point([0.25, 1.0]));
        s.app.shapes.insert(6, Shape::Point([0.25, -1.0]));
        s.app.shapes.insert(7, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(8, Shape::Point([3.0, 3.0]));
        let g = [1, 2, 3, 4, 5, 6, 7, 8].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        for (a, (x, y)) in [(20, (0, 1)), (21, (2, 3)), (22, (4, 5))] {
            s.app.dimensions.insert(a, (DType::Symmetric, 0.0));
            let d = s
                .add_d3(AppPtr::from_addr(a), g[x], g[y], g[6])
                .expect("two geometries and an axis");
            s.activate(d);
        }
        let coincident = [(30, (0, 2)), (31, (1, 3)), (32, (4, 2))].map(|(a, (x, y))| {
            s.app.dimensions.insert(a, (DType::Coincident, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), g[x], g[y]).expect("a coincident");
            s.activate(d);
            d
        });
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        Mirror { s, g, coincident }
    }

    /// The bond of `d` in the bond list of `g`.
    pub(crate) fn bond_of(s: &System<TestApp>, d: Id<DNode>, g: Id<GNode>) -> Id<Bond> {
        s.d_nodes[d]
            .bonds
            .into_iter()
            .find(|&h| s.bonds[h].g_node == g)
            .expect("an end of the d node")
    }

    /// The star d node of the symmetry (40) in the bond list of `g`.
    pub(crate) fn star_d_node(s: &System<TestApp>, g: Id<GNode>) -> Id<DNode> {
        s.active_bonds(g)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .find(|&d| s.d_nodes[d].kind == ConstraintKind::SYMMETRY)
            .expect("a symmetry star bond")
    }

    #[test]
    fn the_coincident_of_a_point_and_a_line_has_the_coincident_of_their_mirrors() {
        let m = mirror();
        let (s, [a, ..]) = (&m.s, m.g);
        let kept = star_d_node(s, a);
        let pruned = bond_of(s, m.coincident[0], a);
        assert_eq!(s.prg_pruned_bonds(kept, &[pruned]), Some(vec![m.coincident[0]]));
    }

    #[test]
    fn a_passive_mirror_coincident_gives_no_mirror() {
        let mut m = mirror();
        let a = m.g[0];
        m.s.make_passive(m.coincident[1]);
        let kept = star_d_node(&m.s, a);
        let pruned = bond_of(&m.s, m.coincident[0], a);
        assert_eq!(m.s.prg_pruned_bonds(kept, &[pruned]), None);
    }

    #[test]
    fn a_pruned_d_node_with_a_passive_bond_or_ends_of_one_class_has_no_mirror() {
        let mut m = mirror();
        let [a, _, l, ..] = m.g;
        let kept = star_d_node(&m.s, a);
        let pruned = bond_of(&m.s, m.coincident[0], a);
        m.s.g_nodes[l].identity_class = m.s.g_nodes[a].identity_class;
        assert!(!m.s.prg_pruned_bond_has_mirror(pruned, kept));
        m.s.g_nodes[l].identity_class = 0;
        assert!(m.s.prg_pruned_bond_has_mirror(pruned, kept));
        m.s.make_passive(m.coincident[0]);
        assert!(!m.s.prg_pruned_bond_has_mirror(pruned, kept));
    }

    #[test]
    #[should_panic(expected = "a pruned PARALLEL in DCM2_pre_resolve_general")]
    fn a_pruned_parallel_stops() {
        let mut m = mirror();
        let [a, ..] = m.g;
        let kept = star_d_node(&m.s, a);
        let pruned = bond_of(&m.s, m.coincident[0], a);
        m.s.d_nodes[m.coincident[0]].kind = ConstraintKind::PARALLEL;
        let _ = m.s.prg_pruned_bonds(kept, &[pruned]);
    }

    #[test]
    fn the_multiplier_of_a_symmetry_star_is_zero() {
        let m = mirror();
        let [a, a2, ..] = m.g;
        assert_eq!(m.s.prg_multiplier(star_d_node(&m.s, a), a, a2), 0);
    }

    #[test]
    #[should_panic(expected = "prg_multiplier (0x85f410) of the type 6")]
    fn the_multiplier_of_a_coincident_stops() {
        let m = mirror();
        let [a, _, l, ..] = m.g;
        let _ = m.s.prg_multiplier(m.coincident[0], a, l);
    }

    #[test]
    fn are_constrained_gives_the_coincident_of_the_mirrors() {
        let m = mirror();
        let (s, [a, a2, l, l2, ..]) = (&m.s, m.g);
        let [own, mirrored, _] = m.coincident;
        assert_eq!(s.coincident_d_node(l2, a2), Some(mirrored));
        assert!(s.coincident_to(l2, a2));
        assert_eq!(
            s.are_constrained(l2, a2, ConstraintKind::COINCIDENT, own),
            Some(Some(mirrored))
        );
        assert_eq!(s.are_constrained(l2, a, ConstraintKind::COINCIDENT, own), None);
        assert_eq!(s.are_constrained(l2, a2, ConstraintKind::DISTANCE, own), None);
        assert_eq!(s.coincident_d_node(l, a2), None);
    }

    /// The circle 9 and the point 10 at its centre, with a CONCENTRIC, and the circle 11 with a CONCENTRIC to the
    /// circle 9. The three nodes have the concentric class 7, and the identity classes 1, 2, and 3. The result is the
    /// system, the three nodes, and the two CONCENTRICs.
    fn concentric() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 2]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(9, Shape::Circle([0.5, 1.0], 0.25));
        s.app.shapes.insert(10, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(11, Shape::Circle([0.5, 1.0], 0.5));
        let g = [9, 10, 11].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let d = [(20, g[0], g[1]), (21, g[0], g[2])].map(|(a, x, y)| {
            s.app.dimensions.insert(a, (DType::Concentric, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a concentric");
            s.activate(d);
            d
        });
        for (class, x) in (1..).zip(g) {
            s.g_nodes[x].classes[1] = 7;
            s.g_nodes[x].identity_class = class;
        }
        (s, g, d)
    }

    #[test]
    fn the_concentric_path_goes_along_the_concentric_bonds_without_the_given_d_node() {
        let (s, [inner, point, outer], [first, second]) = concentric();
        assert!(s.am_i_concentric(first));
        let m = mirror();
        assert!(!m.s.am_i_concentric(m.coincident[0]));
        assert!(!s.concentric_path_between(point, outer, first));
        assert!(!s.concentric_path_between(point, outer, second));
        assert!(s.concentric_path_between(inner, outer, first));
        assert!(s.concentric_path_between(inner, inner, second));
    }

    #[test]
    fn two_concentric_nodes_with_a_path_are_constrained_with_no_d_node() {
        let (mut s, [inner, point, outer], [first, second]) = concentric();
        assert_eq!(
            s.are_constrained(inner, outer, ConstraintKind::CONCENTRIC, first),
            Some(None)
        );
        assert_eq!(
            s.are_constrained(inner, outer, ConstraintKind::CONCENTRIC, second),
            None
        );
        assert_eq!(s.are_constrained(point, outer, ConstraintKind::CONCENTRIC, first), None);
        s.g_nodes[outer].classes[1] = 8;
        assert_eq!(s.are_constrained(inner, outer, ConstraintKind::CONCENTRIC, first), None);
    }

    #[test]
    fn the_same_help_points_compare_the_classes_or_the_combination() {
        let mut m = mirror();
        let [own, mirrored, _] = m.coincident;
        assert!(m.s.same_help_points(own, mirrored));
        m.s.d_nodes[own].help_point_class = 2;
        m.s.d_nodes[mirrored].help_point_class = 2;
        assert!(!m.s.same_help_points(own, mirrored));
        m.s.d_nodes[mirrored].help_point_class = 1;
        assert_eq!(m.s.help_point_combination(mirrored), 0);
        assert!(m.s.same_help_points(own, mirrored));
        m.s.d_nodes[mirrored].data.help_points[0] = true;
        assert_eq!(m.s.help_point_combination(mirrored), 2);
        assert!(!m.s.same_help_points(own, mirrored));
    }

    #[test]
    fn the_prune_of_the_pruned_d_nodes_gives_the_status_14_and_two_passive_bonds() {
        let mut m = mirror();
        let [a, ..] = m.g;
        let [own, mirrored, _] = m.coincident;
        m.s.prg_prune_pruned(a, &[own]);
        assert_eq!(m.s.d_status(own), NodeStatus::Pruned as i32);
        assert!(m.s.d_nodes[own].bonds.iter().all(|&h| m.s.bonds[h].passive));
        assert!(m.s.d_nodes[mirrored].bonds.iter().all(|&h| !m.s.bonds[h].passive));
    }

    #[test]
    fn the_prune_of_one_concentric_flags_its_other_end() {
        let (mut s, [inner, ..], [first, _]) = concentric();
        s.prg_prune_pruned(inner, &[first]);
        assert_eq!(s.d_status(first), NodeStatus::Pruned as i32);
    }

    #[test]
    #[should_panic(expected = "make_constraint of a CONCENTRIC of the pruned d nodes")]
    fn the_prune_of_two_concentrics_to_two_nodes_stops_at_the_new_concentric() {
        let (mut s, [inner, ..], [first, second]) = concentric();
        s.prg_prune_pruned(inner, &[first, second]);
    }
}
