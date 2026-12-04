//! The rule `DCM2_constraints_implied_by_zero_radius_circles` (0xa0d600, decompiled line 1348 of
//! `prune_overconstrained`).
//!
//! A circle C whose centre point CP is on C itself has the radius 0. Thus each point P that is COINCIDENT to C is the
//! same point as CP, and the rule makes the IDENTICAL of P and CP.
//!
//! Measured with `gdb` (task C.1iz): the CAD model 13921 makes such an IDENTICAL, after the EQUAL_RADIUS of
//! `DCM2_imply_equal_radii_from_rigid_radii` (0x8dd550).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::type_classes::GComp;
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `DCM2_constraints_implied_by_zero_radius_circles(unknown_list, system_dimension_list, global)` (0xa0d600). The
    /// result is `true` if the rule makes an IDENTICAL. O(c·b) for c circles with b bonds, plus the makes.
    ///
    /// Each circle C (the types 2 and 12) of `unknown_list` from the head, with no flag of `set_flag_on_identicals`,
    /// gets the flag ([`Self::flag_active_identicals`]). If C has no fixed set (`fixed_set(null, null)`, 0x5e6aa0),
    /// or the radius (slot 54) of its fixed set is not more than the linear resolution (`comisd` with `ja` to the
    /// skip, thus a NaN goes on), CP is `concentric_point(C, false)`. If CP is `coincident_to` C: each bond of
    /// `store_all_active(C, COINCIDENT)` from the top, to a point P whose identity class (+144) is 0 or less or is
    /// not the class of CP, with `allowed_implication(P, CP)` (0x5ef3e0):
    ///
    /// 1. With `collect_constraint_loops(2)`, a loop "imply_zero_radius_circle_case_1" gets `add_path(C, CP, 512)`
    ///    and the d node of the bond.
    /// 2. `make_constraint(P, IDENTICAL, CP, system_dimension_list, null, null, NOT_SPECIFIED, false, true)`
    ///    (0x5f12d0, [`Self::make_identical`]). The loop gets the new d node, then `loop_complete`.
    ///
    /// # Panics
    ///
    /// For the panics of the make.
    pub(crate) fn constraints_implied_by_zero_radius_circles(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut result = false;
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !matches!(self.geometry(c).kind.0, 2 | 12) || flagged.contains(&c) {
                continue;
            }
            self.flag_active_identicals(c, &mut flagged);
            let view = self.bond_globals().view;
            let linear = self.globals.resolutions.linear;
            let small_fixed_set = self
                .fixed_set_node(c, None)
                .is_none_or(|f| jbe(self.bond_geometry(f).radius(&view).abs(), linear));
            if !small_fixed_set {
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
                let class = self.g_nodes[point].identity_class;
                if self.geometry(point).kind != GeometryKind::POINT
                    || (class > 0 && class == self.g_nodes[centre].identity_class)
                    || !self.allowed_implication(point, centre)
                {
                    continue;
                }
                let members = self.collect_constraint_loops(p, 2).then(|| {
                    let mut members = self.equivalence_path(c, centre, GComp::POSITION);
                    members.push(self.bonds[h].d_node);
                    members
                });
                let list = self.partitions[p].system_dimensions;
                let d = self.make_identical(p, point, centre, list);
                if let Some(mut members) = members {
                    members.push(d);
                    self.partitions[p].plan.zero_radius_circle_loops.push(members);
                }
                result = true;
            }
        }
        result
    }
}
