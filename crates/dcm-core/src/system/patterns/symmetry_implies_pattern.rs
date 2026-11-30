//! `DCM2_symmetry_implies_pattern(unknown_list, system_dimension_list, count)` (0x7fbde0): a rule of
//! `prune_overconstrained` (0x644410, decompiled line 1277) that implies a PATTERNED constraint from two symmetries
//! and two patterns (task B.4).
//!
//! A point g with a pattern star bond to Y and a symmetry star bond to its partner Q about the axis X: if Q has a pattern
//! star bond of the same pattern P to Z with the same multiplier, and if Y and Z are symmetric about a second axis W,
//! then the two axes X and W are patterned by P. The rule makes that PATTERNED constraint, unless it is already there.
//!
//! Measured with `gdb` in the generated CAD models 2056 and 1968 (the smallest models of the guard of this rule): of
//! the 33 calls, 24 have no PATTERNED constraint (the count is 0), and in the other 9 calls no star bond pair gets to
//! slot 367 (`equal_multipliers`). Each call gives 0.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The internal type 40: the d node of a symmetry star.
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);

impl<F: Application> System<F> {
    /// `DCM2_symmetry_implies_pattern(unknown_list, system_dimension_list, count)` (0x7fbde0) of the partition `p`,
    /// with the count of the PATTERNED constraints of its global data (+80). The result is `true` if the rule made a
    /// constraint. O(n·s·b³) for the n points, their s symmetry star bonds, and b pattern star bonds of each node.
    ///
    /// A count of 0 or an empty unknown list gives `false`. Else the walk takes each point g of the list from the head
    /// that has no flag of the auto reset flag (`set_flag_on_identicals` flags g and its identicals). The stacks are
    /// `store_all_active` (0x5ea880), each walked from the top ([`Self::stack_of_kind`]). c(n) is the identity class
    /// (+144) of a g node, and a test `c(a) = c(b)` also needs `c(a) > 0`.
    ///
    /// 1. A = the pattern star bonds (the type 42) of g. An empty A goes to the next point. S = the symmetry star bonds
    ///    (the type 40) of g.
    /// 2. For each h of S: Q is the star partner (`DCM2_h_node::star_partner`) and X the axis (slot 287,
    ///    `symmetry_axis`, of the d node of h). For each k of A: Y is the star partner, P the pattern node (slot 290)
    ///    of the d node of k, and m the multiplier (slot 293, `pattern_multiplier(g of k, Y)`).
    /// 3. For each l of the pattern star bonds of Q: Z is the star partner and P2 the pattern node. c(P2) = c(P), and
    ///    slot 367 of P (`equal_multipliers(m2, m, false)`, with m2 the multiplier of l) must be `true`.
    /// 4. W is the axis of the last bond of the symmetry star bonds of Y whose star partner has c = c(Z). With no W, the
    ///    next l.
    /// 5. If a pattern star bond e of X has a star partner with c = c(W), a pattern node with c = c(P), and
    ///    `equal_multipliers(m3, m, false)` with m3 its multiplier, the constraint is there: the next l. Also c(X) =
    ///    c(W) gives the next l.
    /// 6. Else the rule makes the constraint (decompiled lines 210 thru 274): refer to [`Self::implied_pattern_of`].
    ///
    /// # Panics
    ///
    /// For the step 6 (task B.4), and for the panics of `equal_multipliers`.
    pub(crate) fn symmetry_implies_pattern(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        if partition.global_data.patterned == 0 {
            return false;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |a: Id<GNode>, b: Id<GNode>| class(a) > 0 && class(a) == class(b);
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, partition.unknown) {
            if self.geometry(g).kind != GeometryKind::POINT || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let patterns = self.stack_of_kind(g, PATTERN_STAR_D);
            if patterns.is_empty() {
                continue;
            }
            for h in self.stack_of_kind(g, SYMMETRY_STAR_D) {
                let partner = self.symmetry_bond_partner(h);
                let axis = self.symmetry_bond_axis(h);
                for &k in &patterns {
                    let (y, pattern, m) = self.pattern_bond_parts(k);
                    for l in self.stack_of_kind(partner, PATTERN_STAR_D) {
                        let (z, other, m2) = self.pattern_bond_parts(l);
                        if !same(other, pattern) || !self.equal_multipliers(pattern, m2, m) {
                            continue;
                        }
                        let mut second = None;
                        for n in self.stack_of_kind(y, SYMMETRY_STAR_D) {
                            if same(self.symmetry_bond_partner(n), z) {
                                second = Some(self.symmetry_bond_axis(n));
                            }
                        }
                        let Some(second) = second else {
                            continue;
                        };
                        let there = self.stack_of_kind(axis, PATTERN_STAR_D).into_iter().any(|e| {
                            let (end, node, m3) = self.pattern_bond_parts(e);
                            same(end, second) && same(node, pattern) && self.equal_multipliers(pattern, m3, m)
                        });
                        if there || same(axis, second) {
                            continue;
                        }
                        self.implied_pattern_of(g, axis, y, second);
                    }
                }
            }
        }
        false
    }

    /// The step 6 of [`Self::symmetry_implies_pattern`] (decompiled lines 210 thru 274) for the point `g`, the axis X
    /// of its symmetry, the star partner Y of its pattern star bond, and the second axis W. O(1) up to the stop.
    ///
    /// With L the linear resolution (manager globals +88): a = (v(g) − b(X)) × d(X) and b = (v(Y) − b(W)) × d(W), with
    /// v the value (slot 50 with `true`), b the base point (slot 51 with `true`), and d the direction (slot 52 with
    /// `(true, true)`), read in this sequence. If L·L > b·a, `get_a_flipped_representative` (0x7fbab0) replaces X (or
    /// else W) by an identical line with the opposite direction. Then `make_pattern_constraint(X, W, P, m, list, null,
    /// true)` (0x7a4d00), slot 253 of the pattern star of the new d node, and the constraint loop
    /// "symmetry_implies_pattern_case1" with `collect_constraint_loops(2)`.
    ///
    /// # Panics
    ///
    /// Always, after the reads: `get_a_flipped_representative` or `make_pattern_constraint` comes with task B.4.
    fn implied_pattern_of(&self, g: Id<GNode>, axis: Id<GNode>, y: Id<GNode>, second: Id<GNode>) -> ! {
        let view = self.bond_globals().view;
        let (gx, gw) = (self.bond_geometry(axis), self.bond_geometry(second));
        let v = self.bond_geometry(g).value(&view);
        let b = gx.line_base_point(&view);
        let d = gx.line_direction(&view, true, true);
        let vy = self.bond_geometry(y).value(&view);
        let bw = gw.line_base_point(&view);
        let dw = gw.line_direction(&view, true, true);
        let first = (v - b).cross(d);
        let other = (vy - bw).cross(dw);
        let linear = self.globals.resolutions.linear;
        if linear * linear > other * first {
            panic!(
                "get_a_flipped_representative (0x7fbab0) of DCM2_symmetry_implies_pattern (0x7fbde0) comes with task B.4"
            );
        }
        panic!("make_pattern_constraint (0x7a4d00) of DCM2_symmetry_implies_pattern (0x7fbde0) comes with task B.4");
    }

    /// The star partner (`DCM2_h_node::star_partner`, 0x61dd70) of the symmetry star bond `h`. O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no star partner.
    fn symmetry_bond_partner(&self, h: Id<Bond>) -> Id<GNode> {
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.star_partner_of(star, self.bonds[h].g_node)
            .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)")
    }

    /// Slot 287 (`symmetry_axis`) of the d node of the symmetry star bond `h`: the third node of its star. O(1).
    fn symmetry_bond_axis(&self, h: Id<Bond>) -> Id<GNode> {
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.star_third_node(star)
    }

    /// The star partner Y (`DCM2_h_node::star_partner`), the pattern node P (slot 290, the third node of the star),
    /// and the multiplier (slot 293, `pattern_multiplier(g of h, Y)`, [`Self::signed_pattern_multiplier`] of the
    /// PATTERNED d node of the star) of the pattern star bond `h`. O(1).
    ///
    /// # Panics
    ///
    /// For a bond that is not a bond of a pattern star.
    fn pattern_bond_parts(&self, h: Id<Bond>) -> (Id<GNode>, Id<GNode>, i32) {
        let d = self.bonds[h].d_node;
        let star = self
            .pattern_star_of_d(d)
            .expect("a d node of the type 42 is a star d node of a pattern star");
        let mine = self.bonds[h].g_node;
        let partner = self
            .star_partner_of(star, mine)
            .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
        let origin = self
            .pattern_star_origin(d)
            .expect("a pattern star has its PATTERNED d node (+560)");
        let m = self.signed_pattern_multiplier(origin, mine, partner);
        (partner, self.star_third_node(star), m)
    }
}

#[cfg(test)]
mod tests {
    use super::super::prune_guards::tests::points;

    #[test]
    fn a_point_with_a_pattern_star_and_no_symmetry_star_gives_false() {
        let (mut s, _, _) = points();
        assert!(!s.symmetry_implies_pattern(s.main));
        s.partitions[s.main].global_data.patterned = 0;
        assert!(!s.symmetry_implies_pattern(s.main));
    }
}
