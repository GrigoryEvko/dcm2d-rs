//! The point and line parts of the fixed occ walk of `DCM2_prune_constrained_to_fixed` (0x4fc030): the circle part
//! of a point (decompiled lines 903 thru 1169), the parts of a line (lines 1170 thru 1480), `fixed_occ_case_5_patt`
//! (0x4cd520), and `fixed_occ_case_8` (0x4cc460). Refer to the module `fixed_occ`.

use super::not_ported;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::nodes::GNode;
use crate::system::star::gm_distance_to_point;
use crate::system::{Partition, System};
use d3u::geom::Vec2;
use dcm_frustum::app::Application;

/// A circle: the type 2 or 12.
const fn circle(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_util::fixed_circle_centre(g, &c)` (0x607ae0): the value (slot 169, `true`) of the fixed set of
    /// `g`, else of the first node with a fixed set at a CONCENTRIC of `g` (from the top), else `None`. O(b).
    pub(super) fn fo_fixed_circle_centre(&self, g: Id<GNode>) -> Option<Vec2> {
        let view = self.bond_globals().view;
        let f = self.fixed_set_node(g, None).or_else(|| {
            self.active_stack(g, ConstraintKind::CONCENTRIC)
                .into_iter()
                .find_map(|h| self.fixed_set_node(self.other_node(h), None))
        })?;
        Some(self.bond_geometry(f).value(&view))
    }

    /// Two nodes of the same identity class (+144, more than 0). O(1).
    pub(super) fn fo_same_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].identity_class;
        class > 0 && class == self.g_nodes[b].identity_class
    }

    /// The circle part of a point P (decompiled lines 903 thru 1169). O(b⁷) in the bonds of the walk.
    ///
    /// With the fixed set F of P (its value p, slot 50): each COINCIDENT of F to a circle C1 with a concentric point Q
    /// (`concentric_point(C1, false)`), each COINCIDENT of Q to a line M, each COINCIDENT of M to a point R of another
    /// identity class than Q, each CONCENTRIC of R to a circle C2, each TANGENT of C2 to a line with a fixed set T
    /// perpendicular to M, each TANGENT of C1 to a line with a fixed set U parallel to T, and each COINCIDENT of C2 to
    /// a point with a fixed set V (its value v): if `distance(p, U) ≤ L`, `distance(v, T) ≤ L`, and
    /// `(p − v) × direction(U) ≤ L`, the COINCIDENT of C2 is pruned. Each stack is read from its top.
    pub(super) fn fo_point_circles(&mut self, g: Id<GNode>) {
        let Some(f) = self.fixed_set_node(g, None) else {
            return;
        };
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let pv = self.bond_geometry(f).value(&view);
        let kind = |s: &Self, n: Id<GNode>| s.geometry(n).kind;
        for c1 in self.fo_others(&self.fo_stack(f, ConstraintKind::COINCIDENT)) {
            if kind(self, c1) != GeometryKind::CIRCLE {
                continue;
            }
            let Some(q) = self.concentric_point(c1, false) else {
                continue;
            };
            for m in self.fo_others(&self.fo_stack(q, ConstraintKind::COINCIDENT)) {
                if kind(self, m) != GeometryKind::LINE {
                    continue;
                }
                for r in self.fo_others(&self.fo_stack(m, ConstraintKind::COINCIDENT)) {
                    if kind(self, r) != GeometryKind::POINT || self.fo_same_class(r, q) {
                        continue;
                    }
                    for c2 in self.fo_others(&self.fo_stack(r, ConstraintKind::CONCENTRIC)) {
                        if kind(self, c2) != GeometryKind::CIRCLE {
                            continue;
                        }
                        for t in self.fo_others(&self.fo_stack(c2, ConstraintKind::TANGENT)) {
                            if kind(self, t) != GeometryKind::LINE {
                                continue;
                            }
                            let Some(ft) = self.fixed_set_node(t, None) else {
                                continue;
                            };
                            if !self.perpendicular(ft, m) {
                                continue;
                            }
                            for u in self.fo_others(&self.fo_stack(c1, ConstraintKind::TANGENT)) {
                                if kind(self, u) != GeometryKind::LINE {
                                    continue;
                                }
                                let Some(fu) = self.fixed_set_node(u, None) else {
                                    continue;
                                };
                                if !self.g_parallel(fu, ft) {
                                    continue;
                                }
                                for h in self.fo_stack(c2, ConstraintKind::COINCIDENT) {
                                    let v = self.other_node(h);
                                    if kind(self, v) != GeometryKind::POINT {
                                        continue;
                                    }
                                    let Some(fv) = self.fixed_set_node(v, None) else {
                                        continue;
                                    };
                                    if !jbe(gm_distance_to_point(pv, &self.bond_geometry(fu), &view), linear) {
                                        continue;
                                    }
                                    let vv = self.bond_geometry(fv).value(&view);
                                    if !jbe(gm_distance_to_point(vv, &self.bond_geometry(ft), &view), linear) {
                                        continue;
                                    }
                                    let u_dir = self.bond_geometry(fu).line_direction(&view, true, true);
                                    if jbe((pv - vv).cross(u_dir), linear) {
                                        self.fo_prune(self.bonds[h].d_node);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// The symmetry part of a line L (decompiled lines 1174 thru 1222), with a SYMMETRIC count (the global data +52).
    /// O(b²).
    ///
    /// For each SYMMETRY of L from the top, with the partner Q and the axis X (slot 2296): the intersection point I of
    /// Q and X (`intersection_point`). If I and L have fixed sets that are coincident (`DCM2_geometries_coincident`
    /// with L and A), the COINCIDENT of Q and I (`coincident_to(Q, I, &d)`) is pruned.
    ///
    /// # Panics
    ///
    /// If Q and I have no such COINCIDENT: the original then prunes the d node of an earlier read (task K.3).
    pub(super) fn fo_line_symmetries(&mut self, p: Id<Partition>, l: Id<GNode>) {
        if self.partitions[p].global_data.symmetric == 0 {
            return;
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        for h in self.fo_stack(l, ConstraintKind::SYMMETRY) {
            let (partner, axis) = self.fo_star_partner_axis(h);
            let Some((i, ..)) = self.intersection_point(partner, axis) else {
                continue;
            };
            let Some(fi) = self.fixed_set_node(i, None) else {
                continue;
            };
            let Some(fl) = self.fixed_set_node(l, None) else {
                continue;
            };
            let (a, b) = (self.bond_geometry(fi), self.bond_geometry(fl));
            if crate::system::effectively_fixed::geometries_coincident(&a, &b, r.linear, r.angular, &view) {
                let Some(d) = self.coincident_d_node(partner, i) else {
                    not_ported(
                        "the fixed occ symmetry part with no COINCIDENT of the partner",
                        0x4f_d7f0,
                    );
                };
                self.fo_prune(d);
            }
        }
    }

    /// The linear pattern part of a line L (decompiled lines 1224 thru 1248), with a PATTERNED count (the global data
    /// +80): for each of the active bonds of L (the count +16, from the head of the list +168) whose d node is a
    /// PARALLEL (the type 4) to a linear pattern node (the type 16), `fixed_occ_case_5_patt` of that node. O(b · c).
    pub(super) fn fo_line_patterns(&mut self, l: Id<GNode>) {
        for h in self.active_bonds(l) {
            let other = self.other_node(h);
            if self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::PARALLEL
                && self.geometry(other).kind == GeometryKind::LINEAR_PATTERN
            {
                self.fo_case_5_patt(other);
            }
        }
    }

    /// `fixed_occ_case_5_patt(N)` (0x4cd520) for a linear pattern node N: each of the active bonds of N (the count
    /// +16, from the head) whose d node is a pattern star d node (the type 42) with two ends that are splines (the type
    /// 5) goes on to the parameter values of the COINCIDENT bonds of the two splines. O(b).
    ///
    /// # Panics
    ///
    /// For two spline ends: the parameter values and `DCM2_geometries_patterned` come with task K.3.
    pub(super) fn fo_case_5_patt(&mut self, n: Id<GNode>) {
        for h in self.active_bonds(n) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind.0 != 42 {
                continue;
            }
            let Some(star) = self.star_of_d(d) else {
                continue;
            };
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            if self.geometry(gact).kind == GeometryKind::SPLINE && self.geometry(goth).kind == GeometryKind::SPLINE {
                not_ported("fixed_occ_case_5_patt of two patterned splines", 0x4c_d5a0);
            }
        }
    }

    /// `fixed_occ_case_8(L)` (0x4cc460) for a line L with two or more TANGENT constraints (the global data +44).
    /// O(t² · b) for t TANGENT bonds of L.
    ///
    /// For each pair of active TANGENT bonds of L (the first i from the top, the second k after it) to the circles C1
    /// and C2 (the types 2 and 12) of different identity classes, with the fixed centres c1 and c2
    /// ([`Self::fo_fixed_circle_centre`]): C1 must have a TANGENT to a line M of another identity class than L that is
    /// parallel to L (the first from the top). If `|c2 − c1|` is not less than the linear resolution: with no fixed
    /// direction of L (`fixed_direction`) the case returns. Else if `|normalise(c2 − c1) · direction| ≤ A` and C2 has
    /// a TANGENT to M (`tangent_to(C2, M, &h)`), that TANGENT is pruned.
    pub(super) fn fo_case_8(&mut self, p: Id<Partition>, l: Id<GNode>) {
        if self.partitions[p].global_data.tangents <= 1 {
            return;
        }
        let tangents = self.fo_others(&self.fo_stack(l, ConstraintKind::TANGENT));
        if tangents.len() <= 1 {
            return;
        }
        let r = self.globals.resolutions;
        for (i, &c1) in tangents.iter().enumerate() {
            if !circle(self.geometry(c1).kind) {
                continue;
            }
            let Some(centre_1) = self.fo_fixed_circle_centre(c1) else {
                continue;
            };
            let Some(m) = self
                .fo_others(&self.fo_stack(c1, ConstraintKind::TANGENT))
                .into_iter()
                .find(|&m| {
                    self.geometry(m).kind == GeometryKind::LINE && !self.fo_same_class(m, l) && self.g_parallel(m, l)
                })
            else {
                continue;
            };
            for &c2 in &tangents[i + 1..] {
                if !circle(self.geometry(c2).kind) || self.fo_same_class(c2, c1) {
                    continue;
                }
                let Some(centre_2) = self.fo_fixed_circle_centre(c2) else {
                    continue;
                };
                let v = centre_2 - centre_1;
                if r.linear > v.length() {
                    continue;
                }
                let Some(direction) = self.fixed_direction(l) else {
                    return;
                };
                if jbe(v.normalised().dot(direction).abs(), r.angular)
                    && let Some(h) = self.tangent_bond_to(c2, m)
                {
                    self.fo_prune(self.bonds[h].d_node);
                }
            }
        }
    }

    /// The relative transform parts of a line L (decompiled lines 1252 thru 1480), with a relative transform count
    /// (the global data +164). O(1) with no relative transform.
    ///
    /// # Panics
    ///
    /// With a relative transform and a fixed set of L: the EQUAL_RELATIVE_TRANSFORM walks and
    /// `prune_rt_ladder_case_20` come with task K.3.
    pub(super) fn fo_line_relative_transforms(&mut self, p: Id<Partition>, l: Id<GNode>) {
        if self.partitions[p].global_data.relative_transforms != 0 && self.fixed_set_node(l, None).is_some() {
            not_ported("the relative transform parts of the fixed occ walk", 0x4f_d8f0);
        }
    }
}
