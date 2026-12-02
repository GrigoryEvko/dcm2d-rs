//! The guards of three rules of `prune_overconstrained` (0x644410) after the decompiled line 1283 that the port does
//! not have (task C.1gk). Each guard reads the tests of its rule up to the act that the measure of task C.1gk saw, and
//! stops there with a named panic. A guard can stop also where the original does not act, because it does not do the
//! last tests of the act (refer to each guard).
//!
//! The measure: `gdb` on the original with a breakpoint on each function that changes the graph, between the call and
//! the return of the rule, on the generated CAD profile (size 30, 39,996 models). Refer to the table of the module
//! `prune_rules`.

use dcm_frustum::app::Application;

use super::nodes::{Bond, GNode};
use super::zero_tangent_triangle::touch_point;
use super::{Partition, System};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The internal type 41: the d node of a symmetry star that `DCM2_symmetric_d_node::make_star` makes.
const SYMMETRY_STAR: i32 = 41;
/// The d node type 40: a bond of a symmetry star.
const SYMMETRY: ConstraintKind = ConstraintKind(40);

/// `DCM2_st_prune_imply_er_case_3(a1, a2)` (0xa88190): `true` if the centres of the two circles that move are at
/// the same side of the line through the two touch points. `a1` is the bond data of the COINCIDENT of the circle C to
/// the point P, and `a2` of the COINCIDENT of the circle E to the point Q. O(1).
///
/// 1. p1 and p2 are the touch points of `a1` and of `a2` ([`touch_point`]), in this sequence. c1 and c2 are the
///    centres of the geometries that move (slot 53 with `true`), `a1` first.
/// 2. v = p2 − p1. If the linear resolution L is not more than |v| (`comisd` with `jbe`, thus also for a NaN), u is
///    `D3U_normalise(v)`. Else u is `!D3U_normalise(c1 − c2)` = (y, −x), with the two centres read again.
/// 3. a = `D3U_normalise(c1 − p1)` and b = `D3U_normalise(c2 − p1)`. The result is `(u × a)·(u × b) > −A` (`comisd`
///    with `setnbe`, thus a NaN gives `false`). A is the angular resolution, and `×` is `D3U_vec2::operator*`.
///
/// # Panics
///
/// As [`touch_point`].
fn st_prune_imply_er_case_3(a1: &BondData, a2: &BondData) -> bool {
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let p1 = touch_point(a1);
    let p2 = touch_point(a2);
    let c1 = a1.moving().value(a1.view());
    let c2 = a2.moving().value(a2.view());
    let v = p2 - p1;
    let u = if jbe(linear, v.length()) {
        v.normalised()
    } else {
        let n = (c1 - c2).normalised();
        d3u::geom::Vec2::new(n.y, -n.x)
    };
    let a = (c1 - p1).normalised();
    let b = (c2 - p1).normalised();
    u.cross(a) * u.cross(b) > -angular
}

impl<F: Application> System<F> {
    /// `true` for a circle type (2 or 12). O(1).
    fn circle_type(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind.0, 2 | 12)
    }

    /// The guard of `DCM2_constraints_implied_by_equal_radii(unknown_list, system_dimension_list, +56, global)`
    /// (0x8db5f0, decompiled line 1295 of `prune_overconstrained`). O(c·b³) for c circles with b COINCIDENT bonds.
    ///
    /// The rule acts only with an EQUAL_RADIUS count (global data +56) that is not 0. For each circle C (the types 2
    /// and 12) of `unknown_list`:
    ///
    /// - `prune_imply_er_case_2` (decompiled lines 41 thru 330): an active TANGENT of C to a circle D of a different
    ///   identity class with the equal radius class of C (`DCM2_g_node::equal_radius`, 0x48d110). The original then
    ///   tests `tangent_alignment` and `DCM2_dm_circle_root_tangent_outside` of the TANGENT, and makes the IDENTICAL
    ///   of C and D (`make_constraint` at 0x8dbe55). Measured: the CAD seed 13921.
    /// - `prune_imply_er_case_3` (lines 345 thru 515): an active COINCIDENT of C to a point P, an active COINCIDENT of P
    ///   to a circle E of a different identity class with the equal radius class of C (not two fixed sets), and an
    ///   active COINCIDENT of E to a point Q of a different identity class from P that is coincident to C. If no line
    ///   goes through P and Q, or C and E are not symmetric about it, and if [`st_prune_imply_er_case_3`] of the bond
    ///   data of the two COINCIDENT bonds (C to P, E to Q) is `true`, the original makes the IDENTICAL of C and E
    ///   (`make_constraint` at 0x8dc237). Measured: the CAD seeds 1054, 9280, 20783, and 39458. Without the
    ///   geometry test, the guard stopped the agreeing CAD seed 32184.
    ///
    /// The other cases of the rule (`prune_imply_er_case_1`, the concentric point case, and the tangent line case)
    /// change nothing in the measure.
    ///
    /// # Panics
    ///
    /// Before the act of the case 2 (without the root tests) and at the act of the case 3: task C.1gk. Also as
    /// [`st_prune_imply_er_case_3`].
    pub(crate) fn guard_constraints_implied_by_equal_radii(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.equal_radii == 0 {
            return;
        }
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.circle_type(c) {
                continue;
            }
            for h in self.active_stack(c, ConstraintKind::TANGENT) {
                let d = self.other_node(h);
                assert!(
                    !(self.circle_type(d) && !self.same_identity(d, c) && self.equal_radius_classes(d, c)),
                    "the IDENTICAL of two tangent circles with equal radii of prune_imply_er_case_2 in \
                     DCM2_constraints_implied_by_equal_radii (0x8db5f0) comes with task C.1gk"
                );
            }
            for hp in self.active_stack(c, ConstraintKind::COINCIDENT) {
                let point = self.other_node(hp);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                self.guard_equal_radii_case_3(c, hp);
            }
        }
    }

    /// The case 3 of [`Self::guard_constraints_implied_by_equal_radii`] for the circle `c` and its COINCIDENT bond `hp`
    /// to a point. O(b²).
    fn guard_equal_radii_case_3(&self, c: Id<GNode>, hp: Id<Bond>) {
        let point = self.other_node(hp);
        for he in self.active_stack(point, ConstraintKind::COINCIDENT) {
            let e = self.other_node(he);
            if !self.circle_type(e) || self.same_identity(e, c) || !self.equal_radius_classes(e, c) {
                continue;
            }
            if self.fixed_set_node(c, None).is_some() && self.fixed_set_node(e, None).is_some() {
                continue;
            }
            for hq in self.active_stack(e, ConstraintKind::COINCIDENT) {
                let q = self.other_node(hq);
                if self.geometry(q).kind != GeometryKind::POINT
                    || self.same_identity(q, point)
                    || !self.coincident_to(q, c)
                {
                    continue;
                }
                let symmetric = self
                    .line_through_points(point, q)
                    .is_some_and(|line| self.g_symmetric(c, e, line));
                if symmetric {
                    continue;
                }
                let b1 = self.load_into_bond(hp, false).0;
                let b2 = self.load_into_bond(hq, false).0;
                assert!(
                    !st_prune_imply_er_case_3(&b1, &b2),
                    "the IDENTICAL of two circles with equal radii through two points of prune_imply_er_case_3 in \
                     DCM2_constraints_implied_by_equal_radii (0x8db5f0) comes with task C.1gk"
                );
            }
        }
    }

    /// The guard of `DCM2_constraints_implied_by_zero_radius_circles(unknown_list, system_dimension_list, global)`
    /// (0xa0d600, decompiled line 1348 of `prune_overconstrained`). O(c·b) for c circles with b bonds.
    ///
    /// For each circle C (the types 2 and 12) of `unknown_list` with no fixed set, or with a fixed set whose radius
    /// is not more than the linear resolution, the rule takes the concentric point CP of C
    /// (`concentric_point(false)`). If CP is coincident to C (a circle of the radius 0), each active COINCIDENT of C
    /// to a point P of a different identity class from CP gets the IDENTICAL of P and CP if
    /// `DCM2_g_node::allowed_implication` (0x5ef3e0) is true ("imply_zero_radius_circle_case_1"). Measured: the CAD
    /// seed 13921, which stops before at the zero radius test of `valid_radius`.
    ///
    /// # Panics
    ///
    /// Before the act, without the radius test of a fixed set and without `allowed_implication`: task C.1gk.
    pub(crate) fn guard_constraints_implied_by_zero_radius_circles(&self, p: Id<Partition>) {
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.circle_type(c) {
                continue;
            }
            let Some(centre) = self.concentric_point(c, false) else {
                continue;
            };
            if !self.coincident_to(centre, c) {
                continue;
            }
            for h in self.active_stack(c, ConstraintKind::COINCIDENT) {
                let point = self.other_node(h);
                assert!(
                    self.geometry(point).kind != GeometryKind::POINT || self.same_identity(point, centre),
                    "the IDENTICAL of a point and the centre of a circle of the radius 0 in \
                     DCM2_constraints_implied_by_zero_radius_circles (0xa0d600) comes with task C.1gk"
                );
            }
        }
    }

    /// The guard of `DCM2_prune_sym_fixed_occ(system_dimension_list)` (0xa96b70, decompiled line 2054 of
    /// `prune_overconstrained`). O(s·b³) for s symmetry star d nodes.
    ///
    /// For each d node S of the type 41 of the list that does not `ignore`, with a point as its first star geometry
    /// (slot 282), the rule calls `prune_occ_to_fixed_1` to `_6` on the first star d node of the star. Only
    /// `prune_occ_to_fixed_3` (0xa8e2d0) changes the graph in the measure (the CAD seed 7725):
    ///
    /// 1. The axis X (`symmetry_axis`, slot 287) must be a line. With A the g node of the first bond of the star d
    ///    node and B its star partner (slot 277), exactly one of A and B must have a fixed set F
    ///    (`DCM2_g_node::fixed_set`). Let G be the other one.
    /// 2. For each active COINCIDENT of G to a line L, each active COINCIDENT of L to a point Q of a different identity
    ///    class from G, and each active SYMMETRY (40) bond of Q whose axis has the identity class of X: the star
    ///    partner of the bond must have a fixed set.
    /// 3. Then the original tests `angle_to_fixed` of X and L and the geometry, and gives `prune(14)` (slot 58) to the
    ///    COINCIDENT of L and Q.
    ///
    /// # Panics
    ///
    /// At the step 3, before its tests: task C.1gk.
    pub(crate) fn guard_prune_sym_fixed_occ(&self, p: Id<Partition>) {
        for s in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            if self.d_nodes[s].kind.0 != SYMMETRY_STAR || self.d_ignore(s) {
                continue;
            }
            let Some(star) = self.symmetry_star_of_d(s) else {
                continue;
            };
            if self.geometry(self.gact_node(star)).kind != GeometryKind::POINT {
                continue;
            }
            let [first, _, _] = self.star_d_nodes(star);
            self.guard_prune_occ_to_fixed_3(first);
        }
    }

    /// The steps 1 and 2 of [`Self::guard_prune_sym_fixed_occ`] for the first star d node `d`. O(b³).
    fn guard_prune_occ_to_fixed_3(&self, d: Id<super::nodes::DNode>) {
        let Some(axis) = self.symmetry_axis(d) else {
            return;
        };
        if self.geometry(axis).kind != GeometryKind::LINE {
            return;
        }
        let h = self.d_nodes[d].bonds[0];
        let a = self.bonds[h].g_node;
        let b = self.star_partner(h);
        let (fa, fb) = (self.fixed_set_node(a, None), self.fixed_set_node(b, None));
        if fa.is_some() == fb.is_some() {
            return;
        }
        let free = if fb.is_some() { a } else { b };
        for hl in self.active_stack(free, ConstraintKind::COINCIDENT) {
            let line = self.other_node(hl);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for hq in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let q = self.other_node(hq);
                if self.geometry(q).kind != GeometryKind::POINT || self.same_identity(q, free) {
                    continue;
                }
                for hs in self.active_stack(q, SYMMETRY) {
                    let ds = self.bonds[hs].d_node;
                    let same_axis = self.symmetry_axis(ds).is_some_and(|x| self.same_identity(x, axis));
                    assert!(
                        !same_axis || self.fixed_set_node(self.star_partner(hs), None).is_none(),
                        "the prune of a COINCIDENT of prune_occ_to_fixed_3 in DCM2_prune_sym_fixed_occ (0xa96b70) \
                         comes with task C.1gk"
                    );
                }
            }
        }
    }
}
