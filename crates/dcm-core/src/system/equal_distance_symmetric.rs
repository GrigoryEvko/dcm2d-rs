//! Three rules of `DCM2_prune_equal_distance_consistencies` (0x8d0f00) that a `gdb` probe of the equal size gate
//! (task C.1ne) found active in the generated `matrix` models (refer to the module `equal_distance_consistencies`):
//!
//! - `DCM2_prune_equal_distance_case_6` (0x874570), for each line: an equal distance of the line that a ladder of
//!   SYMMETRIC stars repeats (the seeds 19, 57, 73, 74, 78, and 89).
//! - `DCM2_prune_equal_distance_case_94` (0x89eda0), for each circle with an active COINCIDENT bond: the equal
//!   distances from the centre of the circle to the points on the circle.
//! - `DCM2_prune_equal_distance_case_28` (0x88f160), for each circle: the equal distances from the centre of the
//!   circle to its tangent lines.
//!
//! The module also has `DCM2_d_node::defines_equal_distance` (0x408300) of `_case_28`.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;

impl<F: Application> System<F> {
    /// `DCM2_prune_equal_distance_case_6(line)` (0x874570). The result is the count of the prunes. O(b·L) in the
    /// equal distances of the line and the length L of the ladders.
    ///
    /// The walk reads the stack of `store_all_active_equal_dist` of the line from index 0 of its top pointer, thus from
    /// the last push (each push writes below the top pointer). Each bond h that is not passive (+52 is not 1), to a
    /// node G of a different identity class (+144, or with a class of 0 or less), calls
    /// [`Self::case_6_prune_symmetric`] two times with the class number of the d node of h
    /// (`DCM2_d_node::class_number`): first (line, G), then (G, line).
    ///
    /// Measured with `gdb` in the `matrix` session of the seed 579 (the first `re_evaluate`): the line 12 has the
    /// internal distances to the points 4 and 9, and `case_6_prune_symmetric` prunes the internal distance to the
    /// point 9 (`DCM2_h_node::passify` from `DCM2_equal_dimension_handler::prune`).
    pub(crate) fn ed_case_6(&mut self, line: Id<GNode>) -> i32 {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(line, None, &mut stack);
        let class = self.g_nodes[line].identity_class;
        let mut count = 0;
        for h in stack.into_iter().rev() {
            if self.bonds[h].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            let other_class = self.g_nodes[other].identity_class;
            if other_class > 0 && other_class == class {
                continue;
            }
            let number = self.class_number(d);
            count += self.case_6_prune_symmetric(line, other, number, d);
            count += self.case_6_prune_symmetric(other, line, number, d);
        }
        count
    }

    /// The static `case_6_prune_symmetric(a1, a2, class, d)` (0x872720): the rungs of the SYMMETRIC ladder of the
    /// equal distance `d` of the nodes `a1` and `a2`. The result is the count of the prunes. O(L·b) for a ladder of
    /// the length L.
    ///
    /// The walk reads the active SYMMETRY bonds (the type 40) of `a1` (`store_all_active(40)`) from the top pointer of
    /// the stack, thus from the last push. For each bond h whose star partner P (`DCM2_h_node::star_partner`) is not
    /// in the identity class of `a2`:
    ///
    /// 1. Q is the node symmetric to `a2` about the axis of the d node of h (slot 287): `symmetric_to(axis, true,
    ///    null, false, false)` (0xae0730).
    /// 2. E is the first equal distance of P to the class of Q (`DCM2_g_node::any_equal_distances(P, Q)`, 0x4649b0).
    ///    If E is not `d` and has the class number `class`, E gets slot 58 (`prune(14)`). An E that is not an internal
    ///    equal distance then gets `DCM2_prune_repeated_constraint(E, null, null, false, false)` (0x8e70d0) and
    ///    `DCM2_prune_repeated_equal_distance(E, null, false)` (0x8e62a0), but the walk of
    ///    `store_all_active_equal_dist` gives only internal equal distances.
    /// 3. The count gets 1, plus the result of the next rung: (P, Q).
    pub(crate) fn case_6_prune_symmetric(&mut self, a1: Id<GNode>, a2: Id<GNode>, class: i32, d: Id<DNode>) -> i32 {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::SYMMETRY, None, &mut stack);
        let wanted = self.g_nodes[a2].identity_class;
        let mut count = 0;
        for h in stack.into_iter().rev() {
            let partner = self.star_partner(h);
            let partner_class = self.g_nodes[partner].identity_class;
            if partner_class > 0 && partner_class == wanted {
                continue;
            }
            // Slot 287 (`symmetry_axis`) of the d node of h: the third node of its symmetry star.
            let star = self
                .symmetry_star_of_d(self.bonds[h].d_node)
                .expect("a d node of the type 40 is a star d node of a symmetry star");
            let axis = self.star_third_node(star);
            let Some(q) = self.symmetric_to_through_all_with_d(a2, axis).0 else {
                continue;
            };
            let Some(e) = self.equal_distance_to(partner, q) else {
                continue;
            };
            if e == d || self.class_number(e) != class {
                continue;
            }
            let _ = self.prune_d_node(e, NodeStatus::Pruned);
            if !self.an_internal_equal_distance(e) {
                let _ = self.prune_repeated_constraint_with(e, None, false, false);
                self.prune_repeated_equal_distance_with_hits(e, &[]);
            }
            count += 1 + self.case_6_prune_symmetric(partner, q, class, d);
        }
        count
    }

    /// `DCM2_prune_equal_distance_case_94(circle)` (0x89eda0). The result is the count of the prunes. O(b²) in the
    /// equal distances of the centre and the COINCIDENT bonds of their ends.
    ///
    /// C is the concentric point of the circle (`concentric_point(circle, false)`), and E the first equal distance of
    /// C to the class of the circle (`any_equal_distances(C, circle)`). With no C or no E, the result is 0. Else, if
    /// `store_all_active_equal_dist` of C has two bonds or more: each bond h, from the last push, to a point X that is
    /// not in the identity class of C and that is coincident to the circle (`coincident_to(X, circle, null, null)`),
    /// whose d node has the equal size of the identity class (+144, more than 0) of the equal size of E (slot 77), gets
    /// slot 58 (`prune(14)`) of its d node. A prune with the result `true` adds 1.
    pub(crate) fn ed_case_94(&mut self, circle: Id<GNode>) -> i32 {
        let Some(centre) = self.concentric_point(circle, false) else {
            return 0;
        };
        let Some(e) = self.equal_distance_to(centre, circle) else {
            return 0;
        };
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(centre, None, &mut stack);
        if stack.len() <= 1 {
            return 0;
        }
        let centre_class = self.g_nodes[centre].identity_class;
        let mut count = 0;
        for h in stack.into_iter().rev() {
            let x = self.other_node(h);
            if self.geometry(x).kind != GeometryKind::POINT {
                continue;
            }
            let class = self.g_nodes[x].identity_class;
            if (class > 0 && class == centre_class) || !self.coincident_to(x, circle) {
                continue;
            }
            let d = self.bonds[h].d_node;
            if !self.same_equal_size_class(e, d) {
                continue;
            }
            if self.prune_d_node(d, NodeStatus::Pruned) {
                count += 1;
            }
        }
        count
    }

    /// `DCM2_prune_equal_distance_case_28(circle)` (0x88f160). The result is the count of the prunes. O(t·c) in the
    /// TANGENT bonds of the circle and the COINCIDENT bonds of its centre.
    ///
    /// C is the concentric point of the circle and E the first equal distance of C to the class of the circle, as in
    /// [`Self::ed_case_94`]. With no C or no E, the result is 0. "Of the size of E" means that the equal size of a d
    /// node (slot 76) has the identity class (+144, more than 0) of the equal size of E. For each active TANGENT bond
    /// of the circle (`store_all_active(7)`, from the last push) to a line L with an internal equal distance
    /// (`any_equal_distances()`):
    ///
    /// 1. If the first equal distance F of C to the class of L is of the size of E: if E does not define the equal
    ///    distance (`DCM2_d_node::defines_equal_distance`, [`Self::defines_equal_distance`]), E gets slot 58
    ///    (`prune(14)`) and the rule stops with the count 1 more. Else, if F does not define it, F gets slot 58.
    /// 2. For each active COINCIDENT bond of C (`store_all_active(6)`, from the last push) to a line M: if the first equal
    ///    distance G of L to the class of M is of the size of E, then if E does not define the equal distance, E gets
    ///    slot 58 and the rule stops. Else, if G does not define it, G gets slot 58.
    ///
    /// Each slot 58 adds 1 to the count.
    pub(crate) fn ed_case_28(&mut self, circle: Id<GNode>) -> i32 {
        let Some(centre) = self.concentric_point(circle, false) else {
            return 0;
        };
        let Some(e) = self.equal_distance_to(centre, circle) else {
            return 0;
        };
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(circle, ConstraintKind::TANGENT, None, &mut tangents);
        let mut count = 0;
        for h in tangents.into_iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE || !self.any_equal_distances(line) {
                continue;
            }
            if let Some(f) = self.equal_distance_to(centre, line)
                && self.same_equal_size_class(e, f)
            {
                if !self.defines_equal_distance(e) {
                    let _ = self.prune_d_node(e, NodeStatus::Pruned);
                    return count + 1;
                }
                if !self.defines_equal_distance(f) {
                    let _ = self.prune_d_node(f, NodeStatus::Pruned);
                    count += 1;
                }
            }
            let mut coincident = Vec::new();
            self.store_active_bonds_of_kind(centre, ConstraintKind::COINCIDENT, None, &mut coincident);
            for k in coincident.into_iter().rev() {
                let m = self.other_node(k);
                if self.geometry(m).kind != GeometryKind::LINE {
                    continue;
                }
                let Some(g) = self.equal_distance_to(line, m) else {
                    continue;
                };
                if !self.same_equal_size_class(e, g) {
                    continue;
                }
                if !self.defines_equal_distance(e) {
                    let _ = self.prune_d_node(e, NodeStatus::Pruned);
                    return count + 1;
                }
                if !self.defines_equal_distance(g) {
                    let _ = self.prune_d_node(g, NodeStatus::Pruned);
                    count += 1;
                }
            }
        }
        count
    }

    /// `true` if the equal sizes of the d nodes `a` and `b` (slot 76 or slot 77) have the same identity class (+144),
    /// and that class is more than 0. A d node with no equal size gives `false`. O(1).
    fn same_equal_size_class(&self, a: Id<DNode>, b: Id<DNode>) -> bool {
        let class = |d: Id<DNode>| self.equal_size_of_d(d).map(|s| self.g_nodes[s].identity_class);
        matches!((class(a), class(b)), (Some(x), Some(y)) if x > 0 && x == y)
    }

    /// `DCM2_d_node::defines_equal_distance()` (0x408300) of `d`, with
    /// `DCM2_equal_distance_handler::defines_equal_distance` (0x46f390) of its handler (+288). O(1).
    ///
    /// A d node with no equal distance handler gives `false`. Else the result is `true` if slot 147 of `d`
    /// (`between_rigid(true)`) is `true`, or if one end is a circle (the types 2 and 12) that is unmovable (slot 94
    /// with 0) or in a rigid set (`my_set(true)`), and the other end is a point concentric to it
    /// (`DCM2_g_node::concentric`). The original tests the first end as the circle first.
    pub(crate) fn defines_equal_distance(&self, d: Id<DNode>) -> bool {
        if !self.an_internal_equal_distance(d) {
            return false;
        }
        if self.d_between_rigid(d, true) {
            return true;
        }
        let [g1, g2] = self.d_ends(d);
        let circle = |g: Id<GNode>| {
            matches!(
                self.geometry(g).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            )
        };
        let held =
            |g: Id<GNode>| self.unmovable(g) || self.my_set(g).is_some_and(|set| self.geometry(set).kind.0 == 10);
        let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        if circle(g1) && held(g1) && point(g2) && self.concentric(g1, g2) {
            return true;
        }
        circle(g2) && held(g2) && point(g1) && self.concentric(g2, g1)
    }
}
