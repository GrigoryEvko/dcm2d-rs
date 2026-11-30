//! The circle parts of the fixed occ walk of `DCM2_prune_constrained_to_fixed` (0x4fc030, decompiled lines 1481
//! thru 1598): the TANGENT part and `fixed_occ_case_14` (0x4e8870). Refer to the module `fixed_occ`.

use super::not_ported;
use crate::branch::jbe;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{FixedState, GNode};
use crate::system::star::gm_distance_to_point;
use d3u::geom::Vec2;
use dcm_frustum::app::Application;

/// The bit of the d node flags (+296) that `fixed_occ_case_14` tests: a d node with it is not pruned.
const D_FLAG_2: u32 = 0x2;

/// The line of the callers of `DCM2_g_node_util::solve_to_fixed` in the circle cases: a `DCM2_line` made from the
/// point (1, 1) and the direction (1, 1), with identity transforms and no application.
fn unit_line() -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::new(1.0, 1.0),
            direction: Vec2::new(1.0, 1.0),
        },
    )
}

impl<F: Application> System<F> {
    /// The parts of a circle C (decompiled lines 1481 thru 1598): the TANGENT part ([`Self::fo_circle_tangents`]) and
    /// `fixed_occ_case_14`. TODO(task K.3): port `fixed_occ_case_4`, `fixed_occ_case_11`, `fixed_occ_case_13`,
    /// `fixed_occ_case_15`, and `fixed_occ_case_16`. O(c) for the cost c of the case.
    pub(super) fn fo_circle(&mut self, c: Id<GNode>) {
        self.fo_circle_tangents(c);
        self.fo_case_14(c);
    }

    /// The TANGENT part of a circle C (decompiled lines 1485 thru 1593). O(t² · n) for t TANGENT bonds and the cost n
    /// of `fixed_direction`.
    ///
    /// 1. C must be free (+140 is not 0) and have a fixed centre c1 (`DCM2_g_node_util::fixed_circle_centre`,
    ///    [`Self::fo_fixed_circle_centre`]).
    /// 2. For each active TANGENT of C (from the top) to a line L with a fixed direction u
    ///    (`DCM2_g_node::fixed_direction`, [`Self::fixed_direction`]), the active TANGENT bonds of L, if there are two or
    ///    more. For each of them (from the top) to a node C2 of another identity class than C that is not concentric
    ///    with C (`DCM2_g_node::concentric`) and has an equal radius (`DCM2_g_node::equal_radius(C, false)`), with a
    ///    fixed centre c2: if L ≤ |c1 − c2| and |u × normalise(c1 − c2)| ≤ A, the original compares the bond data of
    ///    the two TANGENT bonds (`DCM2_st_implied_parallel_case_1`, 0xa86f60) and can prune the TANGENT of C2.
    ///
    /// `fixed_direction` reads the direction of the fixed line (slot 172): a part child sends `DCM_line_direction`.
    /// Measured with `gdb` in the CAD model of the seed 37069 (size 30): `DCM2_prune_constrained_to_fixed` reads the
    /// direction of a part child through `DCM2_g_node::fixed_direction` (0x5ed5a0) after `fixed_occ_case_18`.
    ///
    /// # Panics
    ///
    /// At the compare of the bond data (`DCM2_collect_bond_data` and `DCM2_st_implied_parallel_case_1`), which has
    /// no port (task K.3).
    fn fo_circle_tangents(&mut self, c: Id<GNode>) {
        if self.g_nodes[c].fixed == FixedState::FIXED {
            return;
        }
        let Some(c1) = self.fo_fixed_circle_centre(c) else {
            return;
        };
        let r = self.globals.resolutions;
        for h in self.fo_stack(c, ConstraintKind::TANGENT) {
            let l = self.other_node(h);
            if self.geometry(l).kind != GeometryKind::LINE {
                continue;
            }
            let Some(u) = self.fixed_direction(l) else {
                continue;
            };
            let tangents = self.fo_stack(l, ConstraintKind::TANGENT);
            if tangents.len() <= 1 {
                continue;
            }
            for c2 in self.fo_others(&tangents) {
                if self.fo_same_class(c2, c) || self.concentric(c2, c) || !self.equal_radius_classes(c2, c) {
                    continue;
                }
                let Some(centre_2) = self.fo_fixed_circle_centre(c2) else {
                    continue;
                };
                let v = c1 - centre_2;
                if r.linear > v.length() {
                    continue;
                }
                if jbe(u.cross(v.normalised()).abs(), r.angular) {
                    not_ported(
                        "DCM2_st_implied_parallel_case_1 of the TANGENT part of a circle in the fixed occ walk",
                        0xa8_6f60,
                    );
                }
            }
        }
    }

    /// `fixed_occ_case_14(C)` (0x4e8870) for a circle C with no fixed set, active TANGENT and COINCIDENT bonds, and a
    /// concentric point Q (`concentric_point(C, false)`) with active COINCIDENT bonds. O(t · k · q · s) for the
    /// stacks and the cost s of `DCM2_g_node_util::solve_to_fixed`.
    ///
    /// For each TANGENT of C to a line M (from the top) that `DCM2_g_node_util::solve_to_fixed(M, line)` solves
    /// ([`Self::solve_line_to_fixed_into`] with the line (1, 1), (1, 1)): each COINCIDENT of C to a point with a
    /// fixed set F whose value (slot 50) has a distance to the solved M less than L, and each active COINCIDENT of Q
    /// (+52 is 0) with no bit 0x2 of its d node flags (+296) to a line N perpendicular to M that the function also
    /// solves: if the value of F (read again) has a distance to the solved N less than L, the COINCIDENT of Q is
    /// pruned.
    fn fo_case_14(&mut self, c: Id<GNode>) {
        if self.fixed_set_node(c, None).is_some() {
            return;
        }
        let tangents = self.fo_stack(c, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            return;
        }
        let coincidents = self.fo_stack(c, ConstraintKind::COINCIDENT);
        if coincidents.is_empty() {
            return;
        }
        let Some(q) = self.concentric_point(c, false) else {
            return;
        };
        let centre_bonds = self.fo_stack(q, ConstraintKind::COINCIDENT);
        if centre_bonds.is_empty() {
            return;
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for m in self.fo_others(&tangents) {
            if self.geometry(m).kind != GeometryKind::LINE {
                continue;
            }
            let Some(solved_m) = self.solve_line_to_fixed_into(m, unit_line()) else {
                continue;
            };
            for point in self.fo_others(&coincidents) {
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let Some(f) = self.fixed_set_node(point, None) else {
                    continue;
                };
                let v = self.bond_geometry(f).value(&view);
                if jbe(linear, gm_distance_to_point(v, &solved_m, &view)) {
                    continue;
                }
                for &h in &centre_bonds {
                    let d = self.bonds[h].d_node;
                    let n = self.other_node(h);
                    if self.bonds[h].passive
                        || self.d_nodes[d].flags & D_FLAG_2 != 0
                        || self.geometry(n).kind != GeometryKind::LINE
                        || !self.perpendicular(m, n)
                    {
                        continue;
                    }
                    let Some(solved_n) = self.solve_line_to_fixed_into(n, unit_line()) else {
                        continue;
                    };
                    let v = self.bond_geometry(f).value(&view);
                    if linear > gm_distance_to_point(v, &solved_n, &view) {
                        self.fo_prune(d);
                    }
                }
            }
        }
    }
}
