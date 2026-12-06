//! `DCM2_imply_from_midpoint_polygon(unknown_list)` (0x6ef400, decompiled line 1249 of `prune_overconstrained`), with
//! its static helpers `is_midpoint_on_line_and_circle` (0x6e3ab0) and `stack_polygon` (0x6e3f10). Task C.1lw.
//!
//! The rule finds a closed polygon of equal sides around a circle: each side is a line tangent to the circle, the
//! corners are points with equal distances, and each side has the midpoint of a symmetry or of a MIDPOINT. Then the
//! midpoint of the first side is on the circle, and the rule makes the COINCIDENT of the midpoint and the circle.
//! The result is always `false`, thus the rules do not start again.
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799: the `make_constraint` of the rule
//! (0x6ef865) runs only in the seed 373. In the CAD profile, the walk gets to `is_midpoint_on_line_and_circle` in 1129
//! models that agree.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, GNode};
use crate::system::{Partition, System};

/// The identity bit of the flag word +296 of a d node.
const D_IDENTITY: u32 = 1;
/// The depth at which `stack_polygon` gives `false` (`cmp [rbp+a8], 0Bh` at 0x6e3f41).
const MAX_DEPTH: u32 = 11;
/// The type of the end bonds of a symmetry star (`SYMMETRY`).
const SYMMETRY_END: ConstraintKind = ConstraintKind(40);
/// The type of the end bonds of a midpoint star (`MIDSTAR_END`).
const MIDSTAR_END: ConstraintKind = ConstraintKind(47);

impl<F: Application> System<F> {
    /// `DCM2_imply_from_midpoint_polygon(unknown_list)` (0x6ef400). O(n·b³·w) for n circles, b bonds of a node, and w
    /// the work of [`Self::stack_polygon`].
    ///
    /// Each circle C (the types 2 and 12) of `unknown_list`, from the head. The stacks of `store_all_active` go from
    /// their top, thus each walk of a bond list below goes in the opposite order of the list:
    ///
    /// 1. Each active TANGENT bond of C to a line L.
    /// 2. Each active COINCIDENT bond of L to a point P.
    /// 3. Each active DISTANCE bond of P to a point Q, if Q does not have the identity class of P, Q is coincident to
    ///    L, and the DISTANCE has an equal size class k (`DCM2_d_node::class_number`, 0x40b820) that is not 0.
    /// 4. `is_midpoint_on_line_and_circle(P, Q, L, null)` gives the midpoint M of the side, which must not be
    ///    coincident to C.
    /// 5. With a new flag on Q: `stack_polygon(L, Q, C, P, k, 1)`. If it is true, `make_constraint(M, C, COINCIDENT,
    ///    system_dimension_list, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0).
    ///
    /// # Panics
    ///
    /// For a new COINCIDENT that counts as alignment specified (`process_new_constraint`, task X.6).
    pub(crate) fn imply_from_midpoint_polygon(&mut self, p: Id<Partition>) {
        let reversed = |s: &Self, g: Id<GNode>, kind: ConstraintKind| {
            let mut bonds = Vec::new();
            s.store_active_bonds_of_kind(g, kind, None, &mut bonds);
            bonds.reverse();
            bonds
        };
        for circle in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !matches!(self.geometry(circle).kind.0, 2 | 12) {
                continue;
            }
            for t in reversed(self, circle, ConstraintKind::TANGENT) {
                let line = self.other_node(t);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                for c in reversed(self, line, ConstraintKind::COINCIDENT) {
                    let point = self.other_node(c);
                    if self.geometry(point).kind != GeometryKind::POINT {
                        continue;
                    }
                    for h in reversed(self, point, ConstraintKind::DISTANCE) {
                        let q = self.other_node(h);
                        if self.geometry(q).kind != GeometryKind::POINT {
                            continue;
                        }
                        let class = self.g_nodes[q].identity_class;
                        if (class > 0 && class == self.g_nodes[point].identity_class) || !self.coincident_to(q, line) {
                            continue;
                        }
                        let k = self.class_number(self.bonds[h].d_node);
                        if k == 0 {
                            continue;
                        }
                        let Some(midpoint) = self.midpoint_on_line_and_circle(point, q, line, None) else {
                            continue;
                        };
                        if self.coincident_to(midpoint, circle) {
                            continue;
                        }
                        let mut flagged = HashSet::new();
                        if self.stack_polygon(line, q, circle, point, &mut flagged, k, 1) {
                            self.make_midpoint_polygon_coincident(p, midpoint, circle);
                        }
                    }
                }
            }
        }
    }

    /// The make of step 5 of [`Self::imply_from_midpoint_polygon`]: the d node constructor, slot 39, and slot 51
    /// (`initialise(0, true, false)`) with slot 258 (`set_alignment`) and slot 210 (`update_type_classes(true,
    /// true)`). A COINCIDENT of a point and a circle has no identity bit. O(1), plus the type classes.
    fn make_midpoint_polygon_coincident(&mut self, p: Id<Partition>, midpoint: Id<GNode>, circle: Id<GNode>) {
        let system = self.partitions[p].system_dimensions;
        let d = self.make_unpruned_constraint(midpoint, circle, ConstraintKind::COINCIDENT, system);
        self.set_alignment(d);
        assert!(
            !self.count_as_alignment_specified(d),
            "process_new_constraint (0x85d640) of the COINCIDENT of DCM2_imply_from_midpoint_polygon (0x6ef400) comes \
             with task X.6"
        );
        self.update_type_classes_of_new_d(p, d);
        assert!(
            self.d_nodes[d].flags & D_IDENTITY == 0,
            "the identity bit of a COINCIDENT between a point and a circle is not possible"
        );
    }

    /// `is_midpoint_on_line_and_circle(a1, a2, a3, a4, &m)` (0x6e3ab0): the midpoint m of the side of `a1` and `a2`
    /// on the line `a3`, or `None`. O(b²) in the bonds of `a1` and of the axes.
    ///
    /// 1. Each active SYMMETRY bond (the type 40) of `a1`, from the top of the stack, whose star partner
    ///    (`DCM2_h_node::star_partner`, 0x61dd70) has the identity class (+144, more than 0) of `a2`: if the third
    ///    node of the star (the axis, slot 281) is a line, the first point of its active COINCIDENT bonds (from the
    ///    top) that is coincident to `a3`, and with `a4` also to `a4`.
    /// 2. Else each active MIDSTAR_END bond (the type 47) of `a1` in the same way: the third node of the star (the
    ///    centre), if it is a point coincident to `a3` (and with `a4` to `a4`).
    fn midpoint_on_line_and_circle(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Option<Id<GNode>>,
    ) -> Option<Id<GNode>> {
        let on_side = |g: Id<GNode>| self.coincident_to(g, a3) && a4.is_none_or(|c| self.coincident_to(g, c));
        let class = self.g_nodes[a2].identity_class;
        let third_of_partner = |h: Id<Bond>| {
            let star = self
                .star_of_d(self.bonds[h].d_node)
                .expect("a star end bond of is_midpoint_on_line_and_circle (0x6e3ab0) has a star");
            let partner = self
                .star_partner_of(star, self.bonds[h].g_node)
                .expect("a star end has a partner (DCM2_h_node::star_partner, 0x61dd70)");
            let c = self.g_nodes[partner].identity_class;
            (c > 0 && c == class).then(|| self.star_third_node(star))
        };
        let mut symmetries = Vec::new();
        self.store_active_bonds_of_kind(a1, SYMMETRY_END, None, &mut symmetries);
        for &h in symmetries.iter().rev() {
            let Some(axis) = third_of_partner(h) else {
                continue;
            };
            if self.geometry(axis).kind != GeometryKind::LINE {
                continue;
            }
            let mut points = Vec::new();
            self.store_active_bonds_of_kind(axis, ConstraintKind::COINCIDENT, None, &mut points);
            let found = points
                .iter()
                .rev()
                .map(|&x| self.other_node(x))
                .find(|&v| self.geometry(v).kind == GeometryKind::POINT && on_side(v));
            if found.is_some() {
                return found;
            }
        }
        let mut ends = Vec::new();
        self.store_active_bonds_of_kind(a1, MIDSTAR_END, None, &mut ends);
        ends.iter()
            .rev()
            .filter_map(|&h| third_of_partner(h))
            .find(|&centre| self.geometry(centre).kind == GeometryKind::POINT && on_side(centre))
    }

    /// `stack_polygon(a1, a2, a3, a4, stack, flag, k, depth)` (0x6e3f10): `true` if the sides from the line `a1`
    /// through the corner `a2` close the polygon at the corner `a4`. The stack of the lines has no reader, thus the
    /// port does not keep it. O(b³) for each level, and 10 levels at most.
    ///
    /// 1. The depth 11 gives `false`. Else `a1` and its identicals get the flag.
    /// 2. Each active COINCIDENT bond of `a2` (from the top) to a line L with no flag that is not tangent to `a1`
    ///    (`DCM2_g_node::tangent_to`), and each active COINCIDENT bond of L (from the top) to a point v that does not
    ///    have the identity class of `a2`.
    /// 3. `is_midpoint_on_line_and_circle(a2, v, L, a3)` must be true, and an active DISTANCE bond of `a2` (from the
    ///    top) must go to an identical of v with the equal size class k.
    /// 4. If v is an identical of `a4`, or `stack_polygon(L, v, a3, a4, stack, flag, k, depth + 1)` is true, the
    ///    result is `true`.
    #[allow(clippy::too_many_arguments)]
    fn stack_polygon(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        k: i32,
        depth: u32,
    ) -> bool {
        if depth == MAX_DEPTH {
            return false;
        }
        self.flag_active_identicals(a1, flagged);
        let mut coincidents = Vec::new();
        self.store_active_bonds_of_kind(a2, ConstraintKind::COINCIDENT, None, &mut coincidents);
        let class2 = self.g_nodes[a2].identity_class;
        for &h in coincidents.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE || flagged.contains(&line) || self.tangent_to(line, a1) {
                continue;
            }
            let mut points = Vec::new();
            self.store_active_bonds_of_kind(line, ConstraintKind::COINCIDENT, None, &mut points);
            for &x in points.iter().rev() {
                let v = self.other_node(x);
                let class = self.g_nodes[v].identity_class;
                if self.geometry(v).kind != GeometryKind::POINT || (class > 0 && class == class2) {
                    continue;
                }
                if self.midpoint_on_line_and_circle(a2, v, line, Some(a3)).is_none() {
                    continue;
                }
                let mut distances = Vec::new();
                self.store_active_bonds_of_kind(a2, ConstraintKind::DISTANCE, None, &mut distances);
                let equal = distances.iter().rev().any(|&e| {
                    let c = self.g_nodes[self.other_node(e)].identity_class;
                    c > 0 && c == class && self.class_number(self.bonds[e].d_node) == k
                });
                if !equal {
                    continue;
                }
                let closed = class > 0 && class == self.g_nodes[a4].identity_class;
                if closed || self.stack_polygon(line, v, a3, a4, flagged, k, depth + 1) {
                    return true;
                }
            }
        }
        false
    }
}
