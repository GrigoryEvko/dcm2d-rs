//! The rule `imply_ed_case_5` (0x8c4aa0) of `DCM2_constraints_implied_by_equal_distances` (0x8d03c0) and its helpers
//! `find_ll_from_pl` (0x8c4550), `find_pp1_from_ll` (0x8c3bb0), and `find_pl_from_ll` (0x8c3eb0): the merge of two
//! equal size classes whose distances measure the two pairs of opposite sides of one rectangle.
//!
//! Measured with `gdb` in the COMSOL model of the seed 21173 (task C.1jh): `imply_ed_case_5` gives `true` (return
//! address 0x8d0549), thus `DCM2_constraints_implied_by_equal_distances` gives `true` at the call site 0x645c0b, and
//! `prune_overconstrained` starts its rules again.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};

impl<F: Application> System<F> {
    /// The loop of `imply_ed_case_5` in `DCM2_constraints_implied_by_equal_distances` (0x8d03c0, decompiled lines 152
    /// thru 204) for the partition `p`: each equal size (slot 266) of the unknown list from its head, with no flag,
    /// gets [`Self::imply_ed_case_5`], then the flag on its identicals. The walk reads the next node after the call,
    /// and stops at the head of the list (read again after each call). The result is `true` if a call gives `true`.
    /// O(n) calls.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_case_5`].
    pub(crate) fn imply_ed_case_5_all(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut flagged = HashSet::new();
        let mut result = false;
        loop {
            if self.g_nodes[g].equal_size.is_some() && !flagged.contains(&g) {
                result |= self.imply_ed_case_5(g);
                self.flag_active_identicals(g, &mut flagged);
            }
            let head = self.g_lists[unknown].head();
            match self.g_nodes[g].links.next() {
                Some(next) if Some(next) != head => g = next,
                _ => return result,
            }
        }
    }

    /// The static `imply_ed_case_5(&es)` (0x8c4aa0) of the equal size `es` with the class C (+544). The result is
    /// `true` if the rule merges an equal size into `es`. O(h·b⁴) in the active hes nodes and the bonds of the walk.
    ///
    /// 1. With no active hes node (`DCM2_equal_size_util`, the count +1064), the result is `false`.
    /// 2. For each active hes node (`get_next_hes`) with the ends A (the first bond +120) and B, the equal sizes of
    ///    other classes that the ends give ([`Self::case_5_sizes`]) go onto a stack. Each size of that stack (from
    ///    the top) with no flag, and not in the identity class (+144, more than 0) of `es`, goes onto the merge
    ///    stack and gets the flag on its identicals.
    /// 3. Each size E of the merge stack (from the top) whose class (+544) is not the class of `es` (read again for
    ///    each E) gets slot 368 of `es` (`make_equal(E, null, null)`, [`Self::equal_dist_make_equal`]), and the
    ///    result is `true`.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals ([`Self::equal_size_util_counts`]), for slot 368 of an equal size that is
    /// not a `DCM2_equal_dist`, and as [`Self::equal_dist_make_equal`].
    fn imply_ed_case_5(&mut self, es: Id<GNode>) -> bool {
        if self.equal_size_util_counts(es).active_hes == 0 {
            return false;
        }
        let class = self.equal_size(es).class;
        let identity = self.g_nodes[es].identity_class;
        let mut flagged = HashSet::new();
        let mut merge = Vec::new();
        for d in self.active_hes(es) {
            let [a, b] = self.hes_ends(d);
            let mut found = Vec::new();
            self.case_5_sizes(a, b, class, &mut found);
            while let Some(e) = found.pop() {
                let c = self.g_nodes[e].identity_class;
                if flagged.contains(&e) || (c > 0 && c == identity) {
                    continue;
                }
                merge.push(e);
                self.flag_active_identicals(e, &mut flagged);
            }
        }
        let mut result = false;
        while let Some(e) = merge.pop() {
            if self.equal_size(e).class == self.equal_size(es).class {
                continue;
            }
            assert!(
                self.is_equal_dist(es),
                "slot 368 (make_equal) of an equal size that is not a DCM2_equal_dist in imply_ed_case_5 (0x8c4aa0) \
                 is not ported"
            );
            result = true;
            self.equal_dist_make_equal(es, e, None, None);
        }
        result
    }

    /// Step 2 of [`Self::imply_ed_case_5`] for the ends A and B of one hes node: the equal sizes of the classes
    /// other than `class` go onto `found`. O(b⁴) in the COINCIDENT bonds of the walk.
    ///
    /// - A line and B a point: M is [`Self::find_ll_from_pl`] of B and A. With M, [`Self::find_pp1_from_ll`] and
    ///   [`Self::find_pl_from_ll`] of M and A.
    /// - A line and B not a point: `find_pp1_from_ll` and `find_pl_from_ll` of A and B.
    /// - A point and B not a point: M is `find_ll_from_pl` of A and B. With M, `find_pp1_from_ll` and
    ///   `find_pl_from_ll` of M and B.
    /// - Two points: [`Self::case_5_points`].
    /// - A of a different type: nothing.
    fn case_5_sizes(&self, a: Id<GNode>, b: Id<GNode>, class: i32, found: &mut Vec<Id<GNode>>) {
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        let (line, other) = if ka == GeometryKind::LINE {
            if kb == GeometryKind::POINT {
                let Some(m) = self.find_ll_from_pl(b, a, class, found) else {
                    return;
                };
                (m, a)
            } else {
                (a, b)
            }
        } else if ka == GeometryKind::POINT {
            if kb == GeometryKind::POINT {
                self.case_5_points(a, b, class, found);
                return;
            }
            let Some(m) = self.find_ll_from_pl(a, b, class, found) else {
                return;
            };
            (m, b)
        } else {
            return;
        };
        self.find_pp1_from_ll(line, other, class, found);
        self.find_pl_from_ll(line, other, class, found);
    }

    /// The two-point branch of [`Self::imply_ed_case_5`] for the points A and B (decompiled lines 172 thru 499).
    /// O(b⁴) in the COINCIDENT bonds of the walk.
    ///
    /// 1. With the line N through A and B (`line_through_points(A, B, null, null, true)`): the first line L1 of the
    ///    active COINCIDENT stack of A (`store_all_active(6)`, from the top) and the first line L2 of the stack of B,
    ///    parallel to L1 (`DCM2_g_node::parallel`), with L1 perpendicular to N. The size of
    ///    `any_equal_distances(L1, L2)` goes onto `found` if its class is not `class`. Then
    ///    [`Self::find_pl_from_ll`] and [`Self::find_pp1_from_ll`] of L1 and L2.
    /// 2. With two bonds or more in the stack of A and in the stack of B: L is the first line of the stack of A that
    ///    is coincident to B (`coincident_to(B, L, stack of B)`). Each line X of the stack of A, not perpendicular
    ///    to L and not in the identity class (+144, more than 0) of L, and each line Y of the stack of B parallel to
    ///    X and not in the class of X or of L: each point P of the stack of X, not in the class of A, and each bond
    ///    of `store_all_active_equal_dist(P)` (from the top) to a point Q, not in the class of B, coincident to Y
    ///    (`coincident_to(Q, Y)`), with the line through P and Q parallel to L: the size of the d node of the bond
    ///    goes onto `found` if its class (`DCM2_d_node::class_number`) is not `class`.
    fn case_5_points(&self, a: Id<GNode>, b: Id<GNode>, class: i32, found: &mut Vec<Id<GNode>>) {
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let identity = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let lines_of = |g: Id<GNode>| -> Vec<Id<GNode>> {
            self.active_stack(g, ConstraintKind::COINCIDENT)
                .into_iter()
                .map(|h| self.other_node(h))
                .collect()
        };
        if let Some(n) = self.line_through_points(a, b) {
            let (on_a, on_b) = (lines_of(a), lines_of(b));
            let pair = on_a
                .iter()
                .filter(|&&l1| kind(l1) == GeometryKind::LINE)
                .find_map(|&l1| {
                    on_b.iter()
                        .find(|&&l2| {
                            kind(l2) == GeometryKind::LINE && self.g_parallel(l1, l2) && self.perpendicular(l1, n)
                        })
                        .map(|&l2| (l1, l2))
                });
            if let Some((l1, l2)) = pair {
                self.push_case_5_size(l1, l2, class, found);
                self.find_pl_from_ll(l1, l2, class, found);
                self.find_pp1_from_ll(l1, l2, class, found);
            }
        }
        let on_a = self.active_stack(a, ConstraintKind::COINCIDENT);
        if on_a.len() <= 1 {
            return;
        }
        let on_b = self.active_stack(b, ConstraintKind::COINCIDENT);
        if on_b.len() <= 1 {
            return;
        }
        let Some(l) = on_a
            .iter()
            .map(|&h| self.other_node(h))
            .find(|&l| kind(l) == GeometryKind::LINE && self.coincident_bond_in(&on_b, l).is_some())
        else {
            return;
        };
        let cl = identity(l);
        for x in on_a.iter().map(|&h| self.other_node(h)) {
            let cx = identity(x);
            if kind(x) != GeometryKind::LINE || self.perpendicular(x, l) || (cx > 0 && cx == cl) {
                continue;
            }
            for y in on_b.iter().map(|&h| self.other_node(h)) {
                if kind(y) != GeometryKind::LINE || !self.g_parallel(y, x) {
                    continue;
                }
                let cy = identity(y);
                if cy > 0 && (cy == cx || cy == cl) {
                    continue;
                }
                for pt in lines_of(x) {
                    let cp = identity(pt);
                    if kind(pt) != GeometryKind::POINT || (cp > 0 && cp == identity(a)) {
                        continue;
                    }
                    let mut bonds = Vec::new();
                    self.store_all_active_equal_dist(pt, None, &mut bonds);
                    for &h in bonds.iter().rev() {
                        self.case_5_point_bond(h, [pt, b, y, l], class, found);
                    }
                }
            }
        }
    }

    /// The inner test of step 2 of [`Self::case_5_points`] for the equal distance bond `h` of the point P (or of an
    /// identical of P), with the point B, the line Y, and the line L. O(b).
    fn case_5_point_bond(&self, h: Id<Bond>, [pt, b, y, l]: [Id<GNode>; 4], class: i32, found: &mut Vec<Id<GNode>>) {
        let q = self.other_node(h);
        let cq = self.g_nodes[q].identity_class;
        if self.geometry(q).kind != GeometryKind::POINT
            || (cq > 0 && cq == self.g_nodes[b].identity_class)
            || !self.coincident_to(q, y)
        {
            return;
        }
        if self.line_through_points(pt, q).is_some_and(|m| self.g_parallel(m, l)) {
            let d = self.bonds[h].d_node;
            if self.class_number(d) != class {
                found.push(
                    self.equal_size_of_d(d)
                        .expect("an internal equal distance has its equal size (slot 77)"),
                );
            }
        }
    }

    /// The push of the helpers of [`Self::imply_ed_case_5`]: with D = `any_equal_distances(g, a)`
    /// ([`Self::equal_distance_to`]), the equal size of D (slot 77) goes onto `found` if the class of D
    /// (`DCM2_d_node::class_number`) is not `class`. O(b).
    fn push_case_5_size(&self, g: Id<GNode>, a: Id<GNode>, class: i32, found: &mut Vec<Id<GNode>>) {
        if let Some(d) = self.equal_distance_to(g, a)
            && self.class_number(d) != class
        {
            found.push(
                self.equal_size_of_d(d)
                    .expect("an internal equal distance has its equal size (slot 77)"),
            );
        }
    }

    /// The static `find_ll_from_pl(P, L, &M, class, stack)` (0x8c4550): M is the first line of the active
    /// COINCIDENT stack of P (`store_all_active(6)`, from the top) that is parallel to L (`DCM2_g_node::parallel`).
    /// With M, [`Self::push_case_5_size`] of M and L. The result is M, or `None` (the result `false`). O(b).
    fn find_ll_from_pl(
        &self,
        pt: Id<GNode>,
        l: Id<GNode>,
        class: i32,
        found: &mut Vec<Id<GNode>>,
    ) -> Option<Id<GNode>> {
        let m = self
            .active_stack(pt, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .find(|&m| self.geometry(m).kind == GeometryKind::LINE && self.g_parallel(m, l))?;
        self.push_case_5_size(m, l, class, found);
        Some(m)
    }

    /// The static `find_pp1_from_ll(L1, L2, class, stack)` (0x8c3bb0): each node X of the active COINCIDENT stack of
    /// L1 and each node Y of the stack of L2 (the two from the top), not in one identity class (+144, more than 0),
    /// whose line through X and Y (`line_through_points(X, Y, null, null, true)`) is perpendicular to L1: the
    /// [`Self::push_case_5_size`] of X and Y. O(b²) in the COINCIDENT bonds of the two lines.
    fn find_pp1_from_ll(&self, l1: Id<GNode>, l2: Id<GNode>, class: i32, found: &mut Vec<Id<GNode>>) {
        let on_1 = self.active_stack(l1, ConstraintKind::COINCIDENT);
        let on_2 = self.active_stack(l2, ConstraintKind::COINCIDENT);
        for x in on_1.iter().map(|&h| self.other_node(h)) {
            for y in on_2.iter().map(|&h| self.other_node(h)) {
                let cx = self.g_nodes[x].identity_class;
                if cx > 0 && cx == self.g_nodes[y].identity_class {
                    continue;
                }
                if self
                    .line_through_points(x, y)
                    .is_some_and(|n| self.perpendicular(n, l1))
                {
                    self.push_case_5_size(x, y, class, found);
                }
            }
        }
    }

    /// The static `find_pl_from_ll(L1, L2, class, stack)` (0x8c3eb0): each point P of the active COINCIDENT stack of
    /// L1 (from the top) gives [`Self::push_case_5_size`] of P and L2. Then each point Q of the stack of L2 gives
    /// `push_case_5_size` of Q and L1. O(b²) in the COINCIDENT and equal distance bonds.
    fn find_pl_from_ll(&self, l1: Id<GNode>, l2: Id<GNode>, class: i32, found: &mut Vec<Id<GNode>>) {
        for (line, other) in [(l1, l2), (l2, l1)] {
            for h in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let pt = self.other_node(h);
                if self.geometry(pt).kind == GeometryKind::POINT {
                    self.push_case_5_size(pt, other, class, found);
                }
            }
        }
    }
}
