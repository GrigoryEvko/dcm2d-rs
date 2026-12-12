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
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::numeric::equivalence::a_concentric_type;
use crate::system::System;
use crate::system::effectively_fixed::geometries_coincident;
use crate::system::failure::rig::{geometries_concentric, geometries_parallel, geometries_perpendicular};
use crate::system::nodes::{Bond, DNode, FixedState, GNode};

/// Bit 1 of the d node flags (+296): a d node between fixed geometries
const D_BETWEEN_FIXED: u32 = 2;

/// The two flags of one call of `DCM2_pre_resolve_general` on the d nodes of the searches for an aligned parallel
/// (`search_for_pp_aligned`, 0x8606d0). The flags stay set for all the candidates of the call.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PpFlags {
    /// The flag `v363`: the d nodes of a search that found an alignment
    pub aligned: HashSet<Id<DNode>>,
    /// The flag `v365`: the d nodes of a search that found no alignment
    pub unaligned: HashSet<Id<DNode>>,
    /// The flag A (`v357`): the stars of `prune_pre_resolve_case_2` (0x860d70). Each bond of a d node whose star
    /// (slot 279) has the flag is pruned, and needs no mirror.
    pub duplicate_stars: HashSet<Id<GNode>>,
}

/// The result of the loop of the pruned bonds of a candidate: refer to [`System::prg_pruned_bonds_with`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PrgPruned {
    /// The stack of the d nodes to prune (+v342), in the sequence of the pushes
    pub stack: Vec<Id<DNode>>,
    /// The second d node of the candidate (`constraint`)
    pub constraint: Option<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The loop of the pruned bonds of a candidate in `DCM2_pre_resolve_general` (0x863d0e thru 0x8641c8, decompiled
    /// lines 1661 thru 1915). `kept` is the d node of the pre-resolve, and `pruned` holds the pruned bonds in the
    /// sequence of the bond list. The result is the stack of the d nodes to prune (+v342), in the sequence of the
    /// pushes, or `None` if a pruned bond has no mirror (v136 is 0). O(p·s²·b) for p pruned bonds, s star bonds of
    /// an end, and b bonds of a node.
    ///
    /// The loop takes the bonds from the top of the stack, thus the last bond of the list first. The d node of each
    /// bond goes onto the stack before its tests: refer to [`Self::prg_pruned_bond_has_mirror`]. The original first
    /// tests the star (slot 279) of the d node for the flag A: refer to [`Self::prg_pruned_bonds_with`].
    ///
    /// # Panics
    ///
    /// For a PARALLEL, and where [`Self::prg_pruned_bond_has_mirror`] panics: task B.4. Refer to
    /// [`Self::prg_pruned_bonds_with`].
    #[must_use]
    pub fn prg_pruned_bonds(&self, kept: Id<DNode>, pruned: &[Id<Bond>]) -> Option<Vec<Id<DNode>>> {
        assert!(
            pruned
                .iter()
                .all(|&h| self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::PARALLEL),
            "a pruned PARALLEL in DCM2_pre_resolve_general (prg_between_same at 0x864282, decompiled lines 1686 thru \
             1711) needs the level, the second d node, and the flags: use prg_pruned_bonds_with"
        );
        self.prg_pruned_bonds_with(kept, None, pruned, 0, &mut PpFlags::default())
            .map(|result| result.stack)
    }

    /// The loop of the pruned bonds of a candidate in `DCM2_pre_resolve_general` (0x863d0e thru 0x8641c8, decompiled
    /// lines 1661 thru 1915), with the second d node `constraint` of the kept bonds, the converted `level`, and the d
    /// nodes with the flags `v363` and `v365` (`pp`, refer to [`Self::prg_pruned_bond_has_mirror_with`]). The result is
    /// the stack of the d nodes to prune and the second d node, or `None` if a pruned bond has no mirror. O(p·(s²·b +
    /// n + e)) for p pruned bonds, s star bonds of an end, b bonds of a node, and the n nodes and e bonds of the search
    /// for an aligned parallel.
    ///
    /// For a PARALLEL D (decompiled lines 1683 thru 1711), with no second d node yet and
    /// [`Self::prg_between_same`] of the kept d node and D: if the kept d node is a COINCIDENT, D becomes the second
    /// d node and does not go onto the stack. Each other PARALLEL goes onto the stack and gets the tests of
    /// [`Self::prg_pruned_bond_has_mirror_with`]. A d node whose star (slot 279) has the flag A of `pp`
    /// ([`Self::prune_pre_resolve_case_2`]) goes onto the stack with no test (decompiled line 1751).
    ///
    /// # Measured (`gdb` in `x2_comsol_mirror`, n = 4172, 4972, 5776, 6588, and 7556)
    ///
    /// The kept d node is the COINCIDENT cn 202 of the lines g 5 and g 49. The first pruned bond is the PARALLEL cn
    /// 203 of the same lines: `prg_between_same` gives 1, and it becomes the second d node. The second is the
    /// PARALLEL cn 239 of g 49 and g 51: `prg_between_same` gives 0, and the aligned search gives 1. Thus the
    /// candidate gets no pre-resolve.
    ///
    /// # Panics
    ///
    /// For a kept pattern star d node of a linear pattern (`prg_od_case_1` at 0x864aef), and for a PARALLEL that
    /// becomes the second d node of a candidate whose pruned bonds all have a mirror (slot 185 of that PARALLEL at
    /// decompiled line 2057). Also where [`Self::prg_pruned_bond_has_mirror_with`] panics: task B.4.
    #[must_use]
    pub fn prg_pruned_bonds_with(
        &self,
        kept: Id<DNode>,
        constraint: Option<Id<DNode>>,
        pruned: &[Id<Bond>],
        level: i32,
        pp: &mut PpFlags,
    ) -> Option<PrgPruned> {
        let mut stack = Vec::with_capacity(pruned.len());
        let mut second = constraint;
        for &h in pruned.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::PARALLEL
                && second.is_none()
                && self.prg_between_same(kept, d, level)
            {
                let kept_kind = self.d_nodes[kept].kind;
                let linear = kept_kind == ConstraintKind(42)
                    && self.star_of_d(kept).is_some_and(|star| {
                        self.geometry(self.star_third_node(star)).kind == GeometryKind::LINEAR_PATTERN
                    });
                assert!(
                    !linear,
                    "prg_od_case_1 (0x864aef) of a pruned PARALLEL of a linear pattern star in \
                     DCM2_pre_resolve_general comes with task B.4"
                );
                if kept_kind == ConstraintKind::COINCIDENT {
                    second = Some(d);
                    continue;
                }
            }
            stack.push(d);
            // A d node whose star has the flag A needs no mirror (decompiled line 1751, LABEL_396).
            if self.star_of_d(d).is_some_and(|star| pp.duplicate_stars.contains(&star)) {
                continue;
            }
            if !self.prg_pruned_bond_has_mirror_with(h, kept, pp) {
                return None;
            }
        }
        assert!(
            second == constraint,
            "a pruned PARALLEL as the second d node of DCM2_pre_resolve_general (decompiled lines 1702 and 2057) comes \
             with task B.4"
        );
        Some(PrgPruned {
            stack,
            constraint: second,
        })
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
    /// 3. Then [`Self::are_constrained`] of P2 and P1 with the type of D. For a symmetry star d node (40) of b1 and a D
    ///    of the types 4 and 5, a `false` gives a second call, `are_constrained(P1, axis)`, with the axis of s1 (slot
    ///    287, `DCM2_d_node::symmetry_axis`, 0x287d00: slot 281 of the star d node). If a call is true and gives no d
    ///    node, or a d node with [`Self::same_help_points`], D has a mirror.
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_pruned_bond_has_mirror_with`] panics: task B.4.
    #[must_use]
    pub fn prg_pruned_bond_has_mirror(&self, h: Id<Bond>, kept: Id<DNode>) -> bool {
        self.prg_pruned_bond_has_mirror_with(h, kept, &mut PpFlags::default())
    }

    /// The tests of one pruned bond `h` with the d node D (refer to [`Self::prg_pruned_bond_has_mirror`]), with the d
    /// nodes of the flags `v363` and `v365` (`pp`) of this call of `DCM2_pre_resolve_general`. O(s²·b + n + e) for s
    /// star bonds of an end, b bonds of a node, and the n nodes and e bonds of [`Self::search_for_pp_aligned`].
    ///
    /// For a PARALLEL or a PERPENDICULAR D, after the tests of step 1 (decompiled lines 1767 thru 1779 and 1867 thru
    /// 1915): a kept pattern star d node of a linear pattern (slot 220 of the kept d node, `pattern_d_node`, then slot 5
    /// of the data of its PATTERNED d node, `is_circular_pattern`, false) gives the star search. Else:
    ///
    /// 1. The flag `v363` on D: D has no mirror (`LABEL_384`).
    /// 2. The flag `v365` on D: the star search of steps 2 and 3 (`LABEL_372`).
    /// 3. Else [`Self::search_for_pp_aligned`] from the first end of D. If it gives `true`, each d node of the search
    ///    gets the flag `v363`, and D has no mirror. Else each d node of the search gets the flag `v365`, and the star
    ///    search follows.
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_multiplier`] and [`Self::are_constrained`] panic: task B.4.
    #[must_use]
    pub fn prg_pruned_bond_has_mirror_with(&self, h: Id<Bond>, kept: Id<DNode>, pp: &mut PpFlags) -> bool {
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
        // Slot 220 of the kept d node (`pattern_d_node`, 0x7bee80 for a pattern d node), then slot 5 of the data of its
        // PATTERNED d node (slot 300, `is_circular_pattern`): a kept pattern star d node of a linear pattern goes to
        // the star search (`LABEL_372`) for each type of D (decompiled lines 1767 thru 1776).
        let linear_pattern = self
            .pattern_star_origin(kept)
            .is_some_and(|origin| !self.patterned_d(origin).is_some_and(|data| data.circular));
        let kind = self.d_nodes[d].kind;
        let angular = !linear_pattern && matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR);
        if angular && pp.aligned.contains(&d) {
            return false;
        }
        if angular && !pp.unaligned.contains(&d) {
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            let (aligned, flagged) = self.search_for_pp_aligned(first);
            if aligned {
                pp.aligned.extend(flagged);
                return false;
            }
            pp.unaligned.extend(flagged);
        }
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
                let out = self.are_constrained(p2, p1, kind, d).or_else(|| {
                    // `symmetry_axis` (slot 287) of the star d node of b1: the third node of its star.
                    (self.d_nodes[d1].kind == ConstraintKind::SYMMETRY && angular)
                        .then(|| self.are_constrained(p1, self.star_third_node(s1), kind, d))
                        .flatten()
                });
                let Some(out) = out else {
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
    ///   [`Self::concentric_path_between`] without `d`. Two fixed nodes give `DCM2_geometries_concentric(g1, g2, L, A)`
    ///   (0x85f802) of their geometries. There is no d node.
    /// - COINCIDENT (6): if one of the two nodes has no fixed set (`DCM2_g_node::fixed_set`, 0x5e6aa0),
    ///   `DCM2_g_node::coincident_to` (0x5f2150) gives the d node. Two fixed sets give `DCM2_geometries_coincident(F1,
    ///   F2, L, A)` (0x85f6f5) of the geometries of the sets, with no d node.
    /// - PARALLEL (4) and PERPENDICULAR (5): if one of the two nodes has no fixed set, `DCM2_g_node::parallel`
    ///   (0x48d0b0) or `perpendicular` (0x48d0d0) of the classes, and [`Self::path_between`] with the bond type 3
    ///   ([`Self::am_i_of_type`] 3) without `d`. Two fixed sets give `DCM2_geometries_parallel` or
    ///   `DCM2_geometries_perpendicular` of their geometries. There is no d node.
    /// - Each other type that is not 7 gives `None`.
    ///
    /// L and A are the linear and the angular resolutions of the manager globals of `a1` (+64, +88 and +96).
    ///
    /// The type 7 (TANGENT) of the original: if one of the two nodes has no fixed set, the d node of the bond of
    /// `DCM2_g_node::tangent_to(a1, a2, &h, null)` (0x5f2d20, `tangent_bond_to`), if it is not `d`. Two fixed sets
    /// give `DCM2_geometries_tangent(F1, F2, L)` (0x5cd530) of the geometries of the sets, with no d node. Task C.1or
    /// measured that body with `gdb` in the matrix session 4574: the one call gives 0, because the bond of
    /// `tangent_to` is a bond of `d` itself, and a port of the body gives the same result. But the port then goes into
    /// the numeric solve (`post_iteration_check` asks `circle_allow_zero_radius`), and the original does not call
    /// `DCM2_subdiagram::solve_numerically` before the output of the statuses (all `G_NOT_CHANGED`). Thus the body
    /// stays a named stop until that later path has a port.
    ///
    /// # Panics
    ///
    /// For the type 7 (TANGENT): task B.4.
    #[must_use]
    pub fn are_constrained(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        kind: ConstraintKind,
        d: Id<DNode>,
    ) -> Option<Option<Id<DNode>>> {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let fixed_sets = || Some((self.fixed_set_node(a1, None)?, self.fixed_set_node(a2, None)?));
        match kind {
            ConstraintKind::CONCENTRIC => {
                let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED;
                if fixed(a1) && fixed(a2) {
                    let (g1, g2) = (self.bond_geometry(a1), self.bond_geometry(a2));
                    return geometries_concentric(&g1, &g2, r.linear, &view).then_some(None);
                }
                (self.concentric(a1, a2) && self.concentric_path_between(a1, a2, d)).then_some(None)
            }
            ConstraintKind::COINCIDENT => {
                if let Some((f1, f2)) = fixed_sets() {
                    let (g1, g2) = (self.bond_geometry(f1), self.bond_geometry(f2));
                    return geometries_coincident(&g1, &g2, r.linear, r.angular, &self.bond_globals()).then_some(None);
                }
                self.coincident_d_node(a1, a2).map(Some)
            }
            ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR => {
                let parallel = kind == ConstraintKind::PARALLEL;
                if let Some((f1, f2)) = fixed_sets() {
                    let (g1, g2) = (self.bond_geometry(f1), self.bond_geometry(f2));
                    let result = if parallel {
                        geometries_parallel(&g1, &g2, r.angular, &view)
                    } else {
                        geometries_perpendicular(&g1, &g2, r.angular, &view)
                    };
                    return result.then_some(None);
                }
                let classes = if parallel {
                    self.g_parallel(a1, a2)
                } else {
                    self.g_perpendicular(a1, a2)
                };
                (classes && self.path_between(a1, a2, 3, Some(d))).then_some(None)
            }
            ConstraintKind::TANGENT => {
                panic!("are_constrained (0x85f5b0) of the type {} comes with task B.4", kind.0)
            }
            _ => None,
        }
    }

    /// `DCM2_g_node_util::path_between(a1, a2, 1, d)` (0x60df00) with the bond type 1 (a CONCENTRIC): refer to
    /// [`Self::path_between`]. O(n + b) in the nodes and the bonds of the walk.
    #[must_use]
    pub fn concentric_path_between(&self, a1: Id<GNode>, a2: Id<GNode>, d: Id<DNode>) -> bool {
        self.path_between(a1, a2, 1, Some(d))
    }

    /// `search_for_pp_aligned(g, a2, a3)` (0x8606d0) with two new flags: a2 on the g nodes and a3 on the d nodes. The
    /// result is `true` if a d node of the search has the bit `ALIGNMENT_SPECIFIED` (0x40 of the dimension data
    /// +120, slot 40), and the d nodes with the flag a3. O(n + e) for the n nodes and the e bonds of the search.
    ///
    /// `g` gets a2. Then for each bond of the full bond list of `g` (+168, the count +20) with a PARALLEL or a
    /// PERPENDICULAR d node: the d node gets a3, its bit makes the result `true`, and the other end with no a2 gets
    /// the same search. The function goes through all the bonds: a `true` does not stop it. The calls go to a depth
    /// of n at most.
    #[must_use]
    pub fn search_for_pp_aligned(&self, g: Id<GNode>) -> (bool, HashSet<Id<DNode>>) {
        let mut nodes = HashSet::new();
        let mut flagged = HashSet::new();
        let aligned = self.search_for_pp_aligned_from(g, &mut nodes, &mut flagged);
        (aligned, flagged)
    }

    /// One call of `search_for_pp_aligned` (0x8606d0) on `g`, with the g nodes of the flag a2 (`nodes`) and the d
    /// nodes of the flag a3 (`flagged`). O(n + e) in the nodes and the bonds of the search.
    fn search_for_pp_aligned_from(
        &self,
        g: Id<GNode>,
        nodes: &mut HashSet<Id<GNode>>,
        flagged: &mut HashSet<Id<DNode>>,
    ) -> bool {
        use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
        nodes.insert(g);
        let count = usize::try_from(self.g_nodes[g].bond_counts.0[1]).unwrap_or(0);
        let mut aligned = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .take(count)
        {
            let d = self.bonds[h].d_node;
            if !matches!(
                self.d_nodes[d].kind,
                ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR
            ) {
                continue;
            }
            flagged.insert(d);
            if self.d_nodes[d].data.flags & ALIGNMENT_SPECIFIED != 0 {
                aligned = true;
            }
            let other = self.other_node(h);
            if !nodes.contains(&other) {
                aligned |= self.search_for_pp_aligned_from(other, nodes, flagged);
            }
        }
        aligned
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
    /// A PARALLEL or a PERPENDICULAR gives X in the same way, with the same flag D and its own first node L: each next
    /// X gets a new PARALLEL to L if X is parallel to L (`DCM2_g_node::parallel`, 0x48d0b0), else a new PERPENDICULAR
    /// (`make_constraint(X, 5 − parallel, L, null, ...)`, 0x5f12d0, `make_triangle_constraint` with the system
    /// dimension list of the partition of X).
    ///
    /// # Panics
    ///
    /// For a second X of a CONCENTRIC (`make_constraint` of a CONCENTRIC at 0x863292), and where
    /// [`Self::prg_prune_d_node`] panics: task B.4.
    pub fn prg_prune_pruned(&mut self, g: Id<GNode>, stack: &[Id<DNode>]) {
        let mut flagged = HashSet::new();
        let mut first: Option<Id<GNode>> = None;
        let mut first_line: Option<Id<GNode>> = None;
        for &d in stack.iter().rev() {
            self.prg_prune_d_node(d);
            let kind = self.d_nodes[d].kind;
            let angular = matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR);
            if kind != ConstraintKind::CONCENTRIC && !angular {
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
            if angular {
                // 0x8633b0 thru 0x863425: the decompiled lines 1968 thru 1993.
                match first_line {
                    Some(line) => {
                        let kind = if self.g_parallel(x, line) {
                            ConstraintKind::PARALLEL
                        } else {
                            ConstraintKind::PERPENDICULAR
                        };
                        let list = self.partitions[self.partition_of(x)].system_dimensions;
                        let _ = self.make_triangle_constraint(x, line, kind, list);
                    }
                    None => first_line = Some(x),
                }
                continue;
            }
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
    /// passive bonds. O(1), plus the moves of the bonds. A star d node has `DCM2_star_d_node::prune` (0x9caf90,
    /// `prune_star_d_with`): the prune of its whole star.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (slot 13 of the helper): task B.4. As `prune_star_d_with`: a star d node
    /// with a helper object, or a partition with t nodes.
    pub fn prg_prune_d_node(&mut self, d: Id<DNode>) {
        if self.star_of_d(d).is_some() {
            self.prune_star_d_with(d, NodeStatus::Pruned);
            return;
        }
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) comes with task B.4"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::collections::HashSet;

    use super::PpFlags;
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

    /// The nodes of [`parallels`]
    struct Parallels {
        /// The system
        s: System<TestApp>,
        /// The lines 41, 42, 43, and 44
        g: [Id<GNode>; 4],
        /// The COINCIDENT (41, 42)
        coincident: Id<DNode>,
        /// The PARALLELs (41, 42), (42, 43), and (44, 41)
        parallel: [Id<DNode>; 3],
    }

    /// The lines 41, 42, and 43 with a COINCIDENT (41, 42), the PARALLELs (41, 42) and (42, 43), and the free line 44
    /// with a PARALLEL (44, 41) that is not active. Each line has its own identity class.
    fn parallels() -> Parallels {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, y) in [(41, 0.0), (42, 0.0), (43, 1.0), (44, 2.0)] {
            s.app.shapes.insert(a, Shape::Line([0.0, y], [1.0, y]));
        }
        let g = [41, 42, 43, 44].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        s.app.dimensions.insert(50, (DType::Coincident, 0.0));
        let coincident = s.add_d(AppPtr::from_addr(50), g[0], g[1]).expect("a coincident");
        s.activate(coincident);
        let parallel = [(51, (0, 1)), (52, (1, 2)), (53, (3, 0))].map(|(a, (x, y))| {
            s.app.dimensions.insert(a, (DType::Parallel, 0.0));
            s.add_d(AppPtr::from_addr(a), g[x], g[y]).expect("a parallel")
        });
        s.activate(parallel[0]);
        s.activate(parallel[1]);
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        Parallels {
            s,
            g,
            coincident,
            parallel,
        }
    }

    #[test]
    fn the_aligned_search_goes_along_all_the_parallel_bonds() {
        use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
        let Parallels {
            mut s,
            g: [l1, _, l3, _],
            parallel: [first, second, passive],
            ..
        } = parallels();
        let (aligned, flagged) = s.search_for_pp_aligned(l3);
        assert!(!aligned);
        assert_eq!(flagged, [first, second, passive].into_iter().collect());
        s.d_nodes[passive].data.flags |= ALIGNMENT_SPECIFIED;
        assert!(s.search_for_pp_aligned(l1).0);
        assert!(s.search_for_pp_aligned(l3).0);
    }

    #[test]
    fn a_pruned_parallel_of_the_kept_coincident_is_the_second_d_node_and_an_aligned_parallel_has_no_mirror() {
        use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
        let Parallels {
            mut s,
            g: [l1, l2, ..],
            coincident,
            parallel: [first, second, _],
        } = parallels();
        s.d_nodes[second].data.flags |= ALIGNMENT_SPECIFIED;
        let pruned = [bond_of(&s, second, l2), bond_of(&s, first, l1)];
        let mut flags = PpFlags::default();
        assert_eq!(s.prg_pruned_bonds_with(coincident, None, &pruned, 3, &mut flags), None);
        assert_eq!(flags.aligned.len(), 3);
        assert!(flags.aligned.contains(&first) && flags.aligned.contains(&second));
        assert!(flags.unaligned.is_empty());
        assert!(!s.prg_pruned_bond_has_mirror_with(pruned[0], coincident, &mut PpFlags::default()));
    }

    /// The flag `v363` gives no mirror with no search (`LABEL_384`).
    #[test]
    fn a_pruned_parallel_with_the_aligned_flag_has_no_mirror() {
        let p = parallels();
        let second = p.parallel[1];
        let mut flags = PpFlags {
            aligned: HashSet::from([second]),
            ..PpFlags::default()
        };
        let h = bond_of(&p.s, second, p.g[1]);
        assert!(!p.s.prg_pruned_bond_has_mirror_with(h, p.coincident, &mut flags));
        assert_eq!(flags.aligned, HashSet::from([second]));
    }

    /// A search with no alignment gives the flag `v365` to the d nodes of the search, and the star search follows. The
    /// lines have no star bond, thus the PARALLEL has no mirror. A second call does no search.
    #[test]
    fn a_pruned_parallel_with_no_aligned_parallel_gets_the_star_search() {
        let mut p = parallels();
        let h = bond_of(&p.s, p.parallel[1], p.g[1]);
        let mut flags = PpFlags::default();
        assert!(!p.s.prg_pruned_bond_has_mirror_with(h, p.coincident, &mut flags));
        assert!(flags.aligned.is_empty());
        assert_eq!(flags.unaligned, p.parallel.into_iter().collect());
        // With the flag v365, an alignment that appears is not seen again.
        p.s.d_nodes[p.parallel[2]].data.flags |= crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
        assert!(!p.s.prg_pruned_bond_has_mirror_with(h, p.coincident, &mut flags));
        assert!(flags.aligned.is_empty());
    }

    #[test]
    #[should_panic(expected = "a pruned PARALLEL as the second d node")]
    fn a_pruned_parallel_as_the_second_d_node_of_a_full_candidate_stops() {
        let p = parallels();
        let pruned = [bond_of(&p.s, p.parallel[0], p.g[0])];
        let _ =
            p.s.prg_pruned_bonds_with(p.coincident, None, &pruned, 3, &mut PpFlags::default());
    }

    /// `are_constrained` of two lines with a PARALLEL class takes the path of the active angular bonds without the d
    /// node of the call.
    #[test]
    fn two_parallel_lines_are_constrained_through_an_active_parallel_path() {
        let mut p = parallels();
        let [l1, l2, l3, _] = p.g;
        for &x in &[l1, l2, l3] {
            p.s.g_nodes[x].classes[0] = 7;
        }
        let kind = ConstraintKind::PARALLEL;
        assert_eq!(p.s.are_constrained(l1, l3, kind, p.parallel[2]), Some(None));
        assert_eq!(p.s.are_constrained(l1, l3, kind, p.parallel[1]), None);
        let perpendicular = ConstraintKind::PERPENDICULAR;
        assert_eq!(p.s.are_constrained(l1, l3, perpendicular, p.parallel[2]), None);
        p.s.g_nodes[l3].classes[0] = -7;
        assert_eq!(p.s.are_constrained(l1, l3, perpendicular, p.parallel[2]), Some(None));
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
