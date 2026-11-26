//! The circle paths of the compute of a node (task G.7): `DCM2_g_node::apply_internal` of a circle with the radius
//! node of `DCM_add_r`.

use dcm_frustum::app::Application;

use super::not_ported;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::status::TStatus;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::GNode;
use crate::system::resolve::RESOLVED;

impl<F: Application> System<F> {
    /// `DCM2_g_node::apply_internal()` (slot 188, 0x8fd530) of a circle (the type 2). O(1).
    ///
    /// A circle with no radius bond (+176), or with a radius node that is not resolved, gives the status 2. Else
    /// the value of the radius node (`DCM2_r_node::effective_value`, 0x93e070) goes into the circle. If
    /// `DCM2_g_misc::valid_radius` (0x5d5a20) accepts the value, `then_offset_1` adds the difference between the
    /// value and the radius in the present view (slot 54, `circle_radius(true)`). The result is
    /// `DCM2_v_node::value_t_status` (0xb856d0), which gives 2 for a radius node with no variable (+128).
    ///
    /// # Panics
    ///
    /// For a value that is not more than the linear resolution: `allow_zero_radius` (0x5b16d0) calls the frustum,
    /// and the failure path sets the status of the radius node (open items of task G.7).
    pub(super) fn apply_circle_internal(&mut self, g: Id<GNode>) -> TStatus {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return TStatus::Exact;
        };
        if node.radius_bond_counts.0[0] == 0 {
            return TStatus::Exact;
        }
        let head = self.radius_bond_lists[list]
            .head()
            .expect("a radius bond list with an active count has a head");
        let r = self.radius_bonds[head].r_node;
        if self.r_nodes[r].s_status[status_slot(self.globals.apply_state.0)] != RESOLVED {
            return TStatus::Exact;
        }
        let value = self.r_nodes[r].data.value();
        let linear = self.globals.resolutions.linear;
        // `comisd L, v` and `jbe` (0x5d5a29): a NaN value is valid.
        if !jbe(linear, value) {
            not_ported(
                "the zero radius test and the failure path of apply_internal (allow_zero_radius, 0x5b16d0)",
                0x8f_d530,
                "G.7",
            );
        }
        let view = self.bond_globals().view;
        let radius = self.bond_geometry(g).radius(&view);
        self.then_offset_1(g, value - radius);
        TStatus::Exact
    }
}
