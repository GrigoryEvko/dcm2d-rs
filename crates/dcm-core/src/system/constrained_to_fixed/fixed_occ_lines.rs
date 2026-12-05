//! The point and line parts of the fixed occ walk of `DCM2_prune_constrained_to_fixed` (0x4fc030): the circle part
//! of a point (decompiled lines 903 thru 1169), the parts of a line (lines 1170 thru 1480), `fixed_occ_case_5_patt`
//! (0x4cd520), and `fixed_occ_case_8` (0x4cc460). Refer to the module `fixed_occ`.

use std::collections::HashSet;

use super::not_ported;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::ert_star::{ERT_CEN, ERT_END};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::star::gm_distance_to_point;
use crate::system::{Partition, System};
use d3u::geom::Vec2;
use dcm_frustum::app::Application;

/// The levels of `prune_rt_ladder_case_20` (0x4cced0) that the recursion budget of the system (+2672) permits: each
/// level takes 1750 of the budget. The budget is 400000 at the entry of the measured prunes (refer to the module
/// `fixed_pattern`), thus the level 228 makes it negative.
const RT_LADDER_LEVELS: usize = 228;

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
        let globals = self.bond_globals();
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
            if crate::system::effectively_fixed::geometries_coincident(&a, &b, r.linear, r.angular, &globals) {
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

    /// The relative transform parts of a line L (decompiled lines 1252 thru 1480), with the relative transform count
    /// n (the global data +164). O(1) with no relative transform. Each stack is read from its top.
    ///
    /// 1. With n > 1 and the fixed set F of L: [`Self::fo_rt_parallel_pins`].
    /// 2. With n > 0 and the fixed set F of L: the direction D of F (slot 52 `(true, true)`). Each COINCIDENT of F to
    ///    a point P (the type 0) with a fixed set gets [`Self::fo_prune_rt_ladder_case_20`] of (P, L) with D and a new
    ///    flag (`DCM2_auto_reset_flag` of the flag controller of the global data).
    ///
    /// # Panics
    ///
    /// For the panics of the two parts.
    pub(super) fn fo_line_relative_transforms(&mut self, p: Id<Partition>, l: Id<GNode>) {
        let count = self.partitions[p].global_data.relative_transforms;
        if count > 1
            && let Some(f) = self.fixed_set_node(l, None)
        {
            self.fo_rt_parallel_pins(f);
        }
        if count == 0 {
            return;
        }
        let Some(f) = self.fixed_set_node(l, None) else {
            return;
        };
        let view = self.bond_globals().view;
        let direction = self.bond_geometry(f).line_direction(&view, true, true);
        for point in self.fo_others(&self.fo_stack(f, ConstraintKind::COINCIDENT)) {
            if self.geometry(point).kind == GeometryKind::POINT && self.fixed_set_node(point, None).is_some() {
                let mut flag = HashSet::new();
                self.fo_prune_rt_ladder_case_20(point, l, direction, &mut flag, 0);
            }
        }
    }

    /// The part of the relative transform count n > 1 (decompiled lines 1252 thru 1374) for the fixed set F of a line.
    /// O(e² · (c + b)) in the e pins of F, the c pins of the relative transform nodes, and their bonds.
    ///
    /// With two or more EQUAL_RELATIVE_TRANSFORM_END pins at F: each pin i (from the top) whose star partner P is
    /// parallel to F and whose star d node d1 has the angle and the centre component (slots 303 and 304) is compared
    /// with each pin j after it. The partner of j must have the identity class of P (more than 0), d2 must have the
    /// two components, and the relative transform node T2 of d2 (slot 295, `pin_hub`) must not be the node T1 of
    /// d1. Then each EQUAL_RELATIVE_TRANSFORM_CEN pin of T2 whose star has a point gact (slot 282) with a fixed set J
    /// (else the goth, slot 283, with a fixed set J and the other node X) is searched: X needs two or more END pins,
    /// and one of them on T2 with a star partner that has a fixed set K. With `|normalise(J − K) × D| ≤ A` (the values
    /// of slot 50, the direction D of F), d1 loses its centre component (slot 267, `prune_centre_component`), and the
    /// walk goes to the next i.
    ///
    /// The index of the outer loop and the start of the inner loop come from the register `ebp` (0x4fda18 and
    /// 0x4fe804), which holds the geometry type 1 of the line at the entry: thus i goes 0, 1, 2, ..., and j starts at
    /// i + 1.
    fn fo_rt_parallel_pins(&mut self, f: Id<GNode>) {
        let pins = self.fo_stack(f, ERT_END);
        if pins.len() <= 1 {
            return;
        }
        let angular = self.globals.resolutions.angular;
        let view = self.bond_globals().view;
        for (i, &h1) in pins.iter().enumerate() {
            let p1 = self.fo_ert_partner(h1);
            if !self.g_parallel(p1, f) {
                continue;
            }
            let d1 = self.bonds[h1].d_node;
            if !(self.active_angle_component(d1) && self.active_centre_component(d1)) {
                continue;
            }
            let t1 = self.pin_hub_of_d(d1);
            let class = self.g_nodes[p1].identity_class;
            for &h2 in &pins[i + 1..] {
                let c = self.g_nodes[self.fo_ert_partner(h2)].identity_class;
                if c <= 0 || c != class {
                    continue;
                }
                let d2 = self.bonds[h2].d_node;
                if !(self.active_angle_component(d2) && self.active_centre_component(d2)) {
                    continue;
                }
                let Some(t2) = self.pin_hub_of_d(d2) else {
                    not_ported("the relative transform node of an END pin with no hub", 0x4f_e7f6);
                };
                if t1 == Some(t2) {
                    continue;
                }
                let Some((j, k)) = self.fo_rt_fixed_pair(t2) else {
                    continue;
                };
                let (a, b) = (self.bond_geometry(j).value(&view), self.bond_geometry(k).value(&view));
                let d = self.bond_geometry(f).line_direction(&view, true, true);
                if jbe((a - b).normalised().cross(d).abs(), angular) {
                    self.fo_prune_centre_component(d1);
                    break;
                }
            }
        }
    }

    /// The search of [`Self::fo_rt_parallel_pins`] at the relative transform node `t2` (decompiled lines 1279 thru
    /// 1335): the fixed sets (J, K) of the first EQUAL_RELATIVE_TRANSFORM_CEN pin of `t2` (from the top) that has
    /// them. O(c · b) in the pins and their bonds.
    fn fo_rt_fixed_pair(&self, t2: Id<GNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        for h in self.fo_stack(t2, ERT_CEN) {
            let d = self.bonds[h].d_node;
            let gact = self.star_orig_gact(d);
            if self.geometry(gact).kind != GeometryKind::POINT {
                continue;
            }
            let goth = self.star_orig_goth(d);
            let (j, x) = if let Some(j) = self.fixed_set_node(gact, None) {
                (j, goth)
            } else if let Some(j) = self.fixed_set_node(goth, None) {
                (j, gact)
            } else {
                continue;
            };
            let ends = self.fo_stack(x, ERT_END);
            if ends.len() <= 1 {
                continue;
            }
            let k = ends.iter().find_map(|&e| {
                (self.pin_hub_of_d(self.bonds[e].d_node) == Some(t2))
                    .then(|| self.fixed_set_node(self.fo_ert_partner(e), None))
                    .flatten()
            });
            if let Some(k) = k {
                return Some((j, k));
            }
        }
        None
    }

    /// `prune_rt_ladder_case_20(a1, a2, D, flag)` (0x4cced0): the walk along the ladders of the equal relative
    /// transform pins from the two nodes `a1` and `a2`. O(n · e²) in the n nodes of the ladder and their e pins.
    ///
    /// 1. The recursion budget of the system (+2672) decreases by 1750 for the level: refer to the panics.
    /// 2. `a1` and `a2` get the flag with their identicals (`set_flag_on_identicals`, 0x5efc50).
    /// 3. A is the stack of the END pins of `a1`, B the stack of `a2`. With an empty stack, nothing more occurs.
    /// 4. Each pin x of A whose star partner P1 has no flag, with the fixed set F1 of P1 (or none): s1 tells if the
    ///    gact of the star of x (slot 279) has the identity class of `a1` (more than 0). Each pin y of B whose star
    ///    partner P2 has no flag, is parallel to `a2`, has the centre component (slot 304), the relative transform
    ///    node of x (slot 295), and the same s2 as s1:
    ///    - With no F1: the walk continues from (P1, P2).
    ///    - With the fixed set F2 of P2: if `|(F1 − F2) × D| ≤ L` (the values of slots 50 and 51), y loses its centre
    ///      component (slot 267) and the walk continues from (P1, P2). Else the next y.
    ///    - Else each COINCIDENT of P2 (from the top) to a point Q that is not in the identity class of P1 (or with no
    ///      class), with a fixed set FQ: with `|(F1 − FQ) × D| ≤ L`, y loses its centre component, and the search
    ///      stops. Then the walk continues from (P1, P2).
    ///
    /// # Panics
    ///
    /// At the end of the recursion budget (the sticky byte +2676): task K.3.
    fn fo_prune_rt_ladder_case_20(
        &mut self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        direction: Vec2,
        flag: &mut HashSet<Id<GNode>>,
        depth: usize,
    ) {
        if depth >= RT_LADDER_LEVELS {
            not_ported(
                "the end of the recursion budget (+2672) in prune_rt_ladder_case_20",
                0x4c_cf3c,
            );
        }
        self.ctf_set_flag_on_identicals(a1, None, false, flag);
        self.ctf_set_flag_on_identicals(a2, None, false, flag);
        let first = self.fo_stack(a1, ERT_END);
        if first.is_empty() {
            return;
        }
        let second = self.fo_stack(a2, ERT_END);
        if second.is_empty() {
            return;
        }
        let linear = self.globals.resolutions.linear;
        let view = self.bond_globals().view;
        for &x in &first {
            let p1 = self.fo_ert_partner(x);
            if flag.contains(&p1) {
                continue;
            }
            let f1 = self.fixed_set_node(p1, None);
            let dx = self.bonds[x].d_node;
            let s1 = self.fo_rt_same_class(dx, a1);
            let hub = self.pin_hub_of_d(dx);
            for &y in &second {
                let p2 = self.fo_ert_partner(y);
                if flag.contains(&p2) || !self.g_parallel(p2, a2) {
                    continue;
                }
                let dy = self.bonds[y].d_node;
                if !self.active_centre_component(dy)
                    || self.pin_hub_of_d(dy) != hub
                    || self.fo_rt_same_class(dy, a2) != s1
                {
                    continue;
                }
                let Some(f1) = f1 else {
                    self.fo_prune_rt_ladder_case_20(p1, p2, direction, flag, depth + 1);
                    continue;
                };
                let v1 = self.bond_geometry(f1).value(&view);
                if let Some(f2) = self.fixed_set_node(p2, None) {
                    let v2 = self.bond_geometry(f2).value(&view);
                    if jbe((v1 - v2).cross(direction).abs(), linear) {
                        self.fo_prune_centre_component(dy);
                        self.fo_prune_rt_ladder_case_20(p1, p2, direction, flag, depth + 1);
                    }
                    continue;
                }
                let class = self.g_nodes[p1].identity_class;
                for q in self.fo_others(&self.fo_stack(p2, ConstraintKind::COINCIDENT)) {
                    if self.geometry(q).kind != GeometryKind::POINT {
                        continue;
                    }
                    let c = self.g_nodes[q].identity_class;
                    if c > 0 && c == class {
                        continue;
                    }
                    let Some(fq) = self.fixed_set_node(q, None) else {
                        continue;
                    };
                    let vq = self.bond_geometry(fq).value(&view);
                    if jbe((v1 - vq).cross(direction).abs(), linear) {
                        self.fo_prune_centre_component(dy);
                        break;
                    }
                }
                self.fo_prune_rt_ladder_case_20(p1, p2, direction, flag, depth + 1);
            }
        }
    }

    /// The star partner (`DCM2_h_node::star_partner`, 0x61dd70) of an equal relative transform pin `h`: slot 277 of
    /// its star d node with the g node of `h` ([`Self::star_partner_of`]). O(1).
    ///
    /// # Panics
    ///
    /// For a pin with no star or no partner.
    fn fo_ert_partner(&self, h: Id<Bond>) -> Id<GNode> {
        let d = self.bonds[h].d_node;
        self.star_of_d(d)
            .and_then(|star| self.star_partner_of(star, self.bonds[h].g_node))
            .expect("an EQUAL_RELATIVE_TRANSFORM_END pin has a star partner (DCM2_h_node::star_partner)")
    }

    /// The test of `prune_rt_ladder_case_20` (0x4cced0) on the star d node `d` of a pin of `a`: the gact of the star
    /// of `d` (slot 279) has an identity class (+144) more than 0, and `a` has the same class. O(1).
    fn fo_rt_same_class(&self, d: Id<DNode>, a: Id<GNode>) -> bool {
        let star = self
            .star_of_d(d)
            .expect("a pin of an equal relative transform star has its star");
        let class = self.g_nodes[self.gact_node(star)].identity_class;
        class > 0 && self.g_nodes[a].identity_class == class
    }

    /// Slot 267 of the star d node `d` of a pin (`DCM2_rigid_star_d_node::prune_centre_component`, 0x9cb710):
    /// `DCM2_rigid_star_node::prune_centre_component` (0x932080) of its star
    /// ([`Self::prune_rigid_star_centre_component`]). O(1).
    fn fo_prune_centre_component(&mut self, d: Id<DNode>) {
        let star = self
            .star_of_d(d)
            .expect("a pin of an equal relative transform star has its star");
        let _ = self.prune_rigid_star_centre_component(star);
    }
}
