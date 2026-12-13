//! `DCM2_prune_equal_distance_case_p9(point)` (0x88caf0) of `DCM2_prune_equal_distance_consistencies` (0x8d0f00):
//! the prune of an internal equal distance of a point A to a line X, when a symmetry about X maps the line through A
//! onto a line through the other end of an equal internal distance.
//!
//! Measured with `gdb` in the `matrix` seed 3373 (task C.1qk): the rule prunes internal distances 22 times
//! (`DCM2_d_node::prune(14)` from 0x88ce26), for the points 15, 23, and others. With no body for the rule, the port
//! kept these internal distances active.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;

/// The type of the star d nodes of a symmetry star
const SYMMETRY_STAR_D: i32 = 40;

impl<F: Application> System<F> {
    /// `DCM2_prune_equal_distance_case_p9(point)` (0x88caf0) of the point A. The result is the count of the prunes
    /// after which A still has an internal equal distance. O(c·s·h·b) for c COINCIDENT bonds, s star bonds, h hes
    /// nodes, and b bonds of the tests.
    ///
    /// The rule returns 0 if A has no active internal equal distance (`any_equal_distances`, 0x464930). Else, with
    /// each stack read from its top:
    ///
    /// 1. Each active COINCIDENT of A (`store_all_active(6)`) to a line L, and each active symmetry star bond h of L
    ///    (`store_all_active(40)`) whose star partner P is a line not in the identity class (+144, more than 0) of
    ///    L: the axis X of the star d node (slot 287) must be a line parallel to L (`DCM2_g_node::parallel`), and E is
    ///    the internal equal distance of A to X (`any_equal_distances(X)`, 0x4649b0), which must not be null.
    /// 2. The active hes nodes of the equal size of E (`DCM2_equal_size_util::get_next_hes`): with the ends Q1 and
    ///    Q2 of the internal distance of a hes node, Q is the end that is not in the class of X (Q2 if Q1 is in the
    ///    class, else Q1 if Q2 is in the class, else the next hes node). Q must be a point, not in the class of A,
    ///    and `coincident_to(P)`.
    /// 3. With such a Q: slot 58 of E (`prune(14)`), `DCM2_prune_repeated_constraint(E, null, null, 0, 0)`, and
    ///    `DCM2_prune_repeated_equal_distance(E, null, 0)`. If A still has an internal equal distance, the count
    ///    increases and the walk goes on with the next star bond. Else the rule returns the count.
    ///
    /// # Panics
    ///
    /// For the panics of the prunes.
    pub(crate) fn ed_case_p9(&mut self, a: Id<GNode>) -> i32 {
        if !self.any_equal_distances(a) {
            return 0;
        }
        let mut count = 0;
        for hc in self.active_stack(a, ConstraintKind::COINCIDENT) {
            let l = self.other_node(hc);
            if self.geometry(l).kind != GeometryKind::LINE {
                continue;
            }
            for hs in self.active_stack(l, ConstraintKind(SYMMETRY_STAR_D)) {
                let Some(star) = self.symmetry_star_of_d(self.bonds[hs].d_node) else {
                    continue;
                };
                let Some(partner) = self.star_partner_of(star, self.bonds[hs].g_node) else {
                    continue;
                };
                let class = self.g_nodes[l].identity_class;
                if self.geometry(partner).kind != GeometryKind::LINE
                    || (class > 0 && self.g_nodes[partner].identity_class == class)
                {
                    continue;
                }
                let x = self.star_third_node(star);
                if self.geometry(x).kind != GeometryKind::LINE || !self.g_parallel(l, x) {
                    continue;
                }
                let Some(e) = self.equal_distance_to(a, x) else {
                    continue;
                };
                if !self.p9_coincident_end(a, x, partner, e) {
                    continue;
                }
                let _ = self.prune_d_node(e, NodeStatus::Pruned);
                let _ = self.prune_repeated_constraint_with(e, None, false, false);
                self.prune_repeated_equal_distance_with_hits(e, &[]);
                if !self.any_equal_distances(a) {
                    return count;
                }
                count += 1;
            }
        }
        count
    }

    /// The walk of the hes nodes of [`Self::ed_case_p9`]: `true` if an active hes node of the equal size of `e` has an
    /// end Q opposite to the class of `x` that is a point, not in the class of `a`, and with an active COINCIDENT to
    /// the class of `partner`. O(h·b).
    fn p9_coincident_end(&self, a: Id<GNode>, x: Id<GNode>, partner: Id<GNode>, e: Id<DNode>) -> bool {
        let Some(size) = self.equal_size_of_d(e) else {
            return false;
        };
        let (x_class, a_class) = (self.g_nodes[x].identity_class, self.g_nodes[a].identity_class);
        let hes: Vec<Id<DNode>> = self
            .stack_all_identicals(size)
            .into_iter()
            .flat_map(|s| {
                let es = self.equal_size(s);
                es.hes[..es.active].to_vec()
            })
            .collect();
        hes.into_iter().any(|h| {
            let [q1, q2] = self.d_nodes[h].bonds.map(|b| self.bonds[b].g_node);
            let in_x = |q: Id<GNode>| x_class > 0 && self.g_nodes[q].identity_class == x_class;
            let q = if in_x(q1) {
                q2
            } else if in_x(q2) {
                q1
            } else {
                return false;
            };
            self.geometry(q).kind == GeometryKind::POINT
                && !(a_class > 0 && self.g_nodes[q].identity_class == a_class)
                && self.coincident_to(q, partner)
        })
    }
}
