//! The circle parts of the fixed occ walk of `DCM2_prune_constrained_to_fixed` (0x4fc030, decompiled lines 1481
//! thru 1598): `fixed_occ_case_14` (0x4e8870). Refer to the module `fixed_occ`.

use crate::branch::jbe;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::GNode;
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
    /// The parts of a circle C (decompiled lines 1481 thru 1598). Only `fixed_occ_case_14` has a port.
    /// TODO(task K.3): port `fixed_occ_case_4`, `fixed_occ_case_11`, the TANGENT part, `fixed_occ_case_13`,
    /// `fixed_occ_case_15`, and `fixed_occ_case_16`. O(c) for the cost c of the case.
    pub(super) fn fo_circle(&mut self, c: Id<GNode>) {
        self.fo_case_14(c);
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
