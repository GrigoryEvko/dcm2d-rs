//! `DCM2_prune_implied_by_midstars(unknown_list, global_data)` (0x6ec550), decompiled line 2172 of
//! `prune_overconstrained`, after `DCM2_process_equal_para_fixed_norm`. The caller does not read the result.
//!
//! Found with `gdb` in the generated `matrix` model of the seed 745 (task C.1nh): the points 1, 2, and 3 have an
//! EQUAL_DISTANCE of the pairs (1, 2) and (2, 3) and a MIDPOINT of 2 on 1 and 3. The rule prunes the internal distance
//! of the pair (2, 3), thus `equal_bond_pruned` prunes the other one, and the solve moves the points with the
//! MIDPOINT only.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;

impl<F: Application> System<F> {
    /// `DCM2_prune_implied_by_midstars(unknown_list, global_data)` (0x6ec550) for the partition `p`. The result is
    /// `true` if the rule pruned a node. O(n·b²) in the points of the unknown list and their bonds.
    ///
    /// With no MIDSTAR_CEN count (global data +92), the result is `false`. Else the walk of the unknown list from its
    /// head (the head is read again after each node) takes each point P with no flag. P and its identicals get the
    /// flag (`set_flag_on_identicals`), then:
    ///
    /// 1. The stacks E (`store_all_active(MIDSTAR_END)`) and S (`store_all_active(40)`) of P, read from index 0 of
    ///    the top pointer, thus from the last push.
    ///    For each bond e of E that is not passive (+52 is not 1), with the star M of its d node (slot 279), the
    ///    partner Q of P in M (`DCM2_h_node::star_partner`), the centre C of M (the g node of the first bond of the
    ///    star d node +544), and the line N through P and C (`line_through_points(P, C, null, null, true)`): the first
    ///    bond s of S whose star partner is in the identity class of Q (+144, more than 0), whose axis A (slot 287)
    ///    is perpendicular to N (`DCM2_g_node::perpendicular`) and coincident to C (`coincident_to(A, C, null,
    ///    null)`), and for which slot 367 of M (`prune_whole(14)`) gives `true`, stops the walk of S.
    /// 2. If the EQUAL_DISTANCE count (global data +60) is not 0: for each bond c of `store_all_active(MIDSTAR_CEN)`
    ///    of P, from the last push, with the two ends G (`gact_node`) and H (`goth_node`) of the star at the other end of
    ///    c: each internal equal distance D1 of an active DISTANCE bond of G (read from the top of the stack) to a
    ///    point of the identity class of P, and each internal equal distance D2 of an active DISTANCE bond of H (read
    ///    from the top) to a point of the identity class of P, with the class number of D1
    ///    (`DCM2_d_node::class_number`), gives slot 58 of D2 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_star_whole`] and [`Self::prune_d_node`].
    pub(crate) fn prune_implied_by_midstars(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.midstar_centres == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut flagged = HashSet::new();
        let mut result = false;
        loop {
            if self.geometry(g).kind == GeometryKind::POINT && !flagged.contains(&g) {
                self.flag_active_identicals(g, &mut flagged);
                result |= self.midstar_end_prunes(g);
                if self.partitions[p].global_data.equal_distances != 0 {
                    result |= self.midstar_centre_prunes(g);
                }
            }
            let head = self.g_lists[unknown].head();
            match self.g_nodes[g].links.next() {
                Some(next) if Some(next) != head => g = next,
                _ => return result,
            }
        }
    }

    /// Step 1 of [`Self::prune_implied_by_midstars`] for the point `g`. O(e·s) in the MIDSTAR_END and SYMMETRY bonds
    /// of `g`.
    fn midstar_end_prunes(&mut self, g: Id<GNode>) -> bool {
        let mut ends = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::MIDSTAR_END, None, &mut ends);
        if ends.is_empty() {
            return false;
        }
        let mut symmetries = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::SYMMETRY, None, &mut symmetries);
        if symmetries.is_empty() {
            return false;
        }
        let mut result = false;
        // The original reads the two stacks from index 0 of their top pointers: the last push first.
        symmetries.reverse();
        for e in ends.into_iter().rev() {
            if self.bonds[e].passive {
                continue;
            }
            let star = self
                .star_of_d(self.bonds[e].d_node)
                .expect("a MIDSTAR_END d node is a star d node of a midpoint star");
            // `DCM2_h_node::star_partner(e)` reads the end of the bond, which can be an identical of `g`.
            let partner = self
                .star_partner_of(star, self.bonds[e].g_node)
                .expect("an end of a midpoint star has a partner (DCM2_h_node::star_partner)");
            let centre = self.star_third_node(star);
            let Some(line) = self.line_through_points(g, centre) else {
                continue;
            };
            let class = self.g_nodes[partner].identity_class;
            for &s in &symmetries {
                let other = self.g_nodes[self.star_partner(s)].identity_class;
                if other <= 0 || other != class {
                    continue;
                }
                let symmetry = self
                    .symmetry_star_of_d(self.bonds[s].d_node)
                    .expect("a d node of the type 40 is a star d node of a symmetry star");
                let axis = self.star_third_node(symmetry);
                if self.perpendicular(axis, line)
                    && self.coincident_to(axis, centre)
                    && self.prune_star_whole(star, NodeStatus::Pruned)
                {
                    result = true;
                    break;
                }
            }
        }
        result
    }

    /// Step 2 of [`Self::prune_implied_by_midstars`] for the point `g`. O(c·b²) in the MIDSTAR_CEN bonds of `g` and
    /// the DISTANCE bonds of the ends of their stars.
    fn midstar_centre_prunes(&mut self, g: Id<GNode>) -> bool {
        let mut centres = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::MIDSTAR_CEN, None, &mut centres);
        let class = self.g_nodes[g].identity_class;
        let in_class = |s: &Self, x: Id<GNode>| {
            let c = s.g_nodes[x].identity_class;
            s.geometry(x).kind == GeometryKind::POINT && c > 0 && c == class
        };
        let mut result = false;
        for c in centres.into_iter().rev() {
            let star = self.other_node(c);
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            let mut first = Vec::new();
            self.store_active_bonds_of_kind(gact, ConstraintKind::DISTANCE, None, &mut first);
            for &h1 in first.iter().rev() {
                let d1 = self.bonds[h1].d_node;
                if !in_class(self, self.other_node(h1)) || !self.an_internal_equal_distance(d1) {
                    continue;
                }
                let mut second = Vec::new();
                self.store_active_bonds_of_kind(goth, ConstraintKind::DISTANCE, None, &mut second);
                for &h2 in second.iter().rev() {
                    let d2 = self.bonds[h2].d_node;
                    if in_class(self, self.other_node(h2))
                        && self.an_internal_equal_distance(d2)
                        && self.class_number(d2) == self.class_number(d1)
                    {
                        let _ = self.prune_d_node(d2, NodeStatus::Pruned);
                        result = true;
                    }
                }
            }
        }
        result
    }
}
