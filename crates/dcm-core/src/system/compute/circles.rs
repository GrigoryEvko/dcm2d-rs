//! The circle paths of the compute of a node (task G.7): `DCM2_g_node::apply_internal` of a circle with the radius
//! node of `DCM_add_r`.

use dcm_frustum::app::Application;

use super::not_ported;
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
    /// `valid_radius` accepts a value of L or more. A value in [−L, L) is valid if `allow_zero_radius` (0x5b16d0,
    /// [`Self::allow_zero_radius`]) gives `true`, which can call the frustum. Else [`Self::invalid_radius`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::invalid_radius`].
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
        // Slot 158 of a renormalise r node (0x93f750) measures the radius of the circle of its radius freedom.
        let value = self
            .renormalise_effective_value(r)
            .unwrap_or_else(|| self.r_nodes[r].data.value());
        if !self.valid_radius(g, value) {
            return self.invalid_radius(g, r);
        }
        let view = self.bond_globals().view;
        let radius = self.bond_geometry(g).radius(&view);
        self.then_offset_1(g, value - radius);
        // Slot 96 (`value_t_status`): `DCM2_v_node::value_t_status` (0xb856d0) gives 2 for an r node with no variable,
        // and a renormalise r node (0x93ef60) reads the t status of its radius freedom.
        self.renormalise_value_t_status(r).unwrap_or(TStatus::Exact)
    }

    /// The failure path of `apply_internal` (0x8fd530) for a radius value that `valid_radius` (0x5d5a20) refuses (a
    /// value less than −L, or a value less than L that `allow_zero_radius` refuses). The result is 0 (`Failed`). O(1).
    ///
    /// In the states 2, 5, 6, 12, and 13 (`CSWTCH.180` at 0xba4070 for the states 2 thru 13), in the states 7 thru 9,
    /// or with bit 2 of the g node byte +488 clear: slot 29 of the radius node (`set_status(8)`). Measured in
    /// `comsol_drag_failed`: the radius −1.0 in the state 4 with the flag word 0x20c00101 of the circle.
    ///
    /// # Panics
    ///
    /// With bit 2 of +488 set in the other states: the rigid set test (slot 217 and `DCM2_rig::rigid_set`, which give
    /// the status 6, 7, or 8) comes with task G.7.
    ///
    /// `DCM2_g_node::apply_ellipse_internals` (0x8fd1a0) has the same path for a radius with L > |v|, but it does not
    /// use the result.
    pub(crate) fn invalid_radius(&mut self, g: Id<GNode>, r: Id<crate::system::nodes::RNode>) -> TStatus {
        /// `CSWTCH.180` (0xba4070): the states 2 thru 13 that set the status 8 at once.
        const STATUS_8_STATES: [bool; 12] = [
            true, false, false, true, true, false, false, false, false, false, true, true,
        ];
        let state = self.globals.apply_state.0;
        let listed = state
            .checked_sub(2)
            .and_then(|i| usize::try_from(i).ok())
            .and_then(|i| STATUS_8_STATES.get(i))
            .is_some_and(|&b| b);
        if !(listed || (7..=9).contains(&state) || self.g_nodes[g].flags & 4 == 0) {
            not_ported(
                "the rigid set test of an invalid radius in apply_internal (DCM2_rig::rigid_set)",
                0x8f_d530,
                "G.7",
            );
        }
        self.r_nodes[r].s_status[status_slot(state)] = 8;
        TStatus::Failed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A circle at (0, 0) with the radius 2 and the r node of a radius drag, resolved in the state 4.
    fn dragged_circle() -> (System<TestApp>, Id<GNode>, Id<crate::system::nodes::RNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let r = s.set_drag_radius(c, 2).expect("an r node");
        s.globals.apply_state = ApplyState(4);
        s.r_nodes[r].s_status[status_slot(4)] = RESOLVED;
        (s, c, r)
    }

    #[test]
    fn a_negative_radius_gives_the_status_8_and_a_failure() {
        let (mut s, c, r) = dragged_circle();
        assert!(s.set_r_value(r, -1.0));
        s.g_nodes[c].flags &= !4;
        assert_eq!(s.apply_circle_internal(c), TStatus::Failed);
        assert_eq!(s.r_nodes[r].s_status[status_slot(4)], 8);
        // The state 2 sets the status 8 also with bit 2 of +488.
        s.globals.apply_state = ApplyState(2);
        s.r_nodes[r].s_status[status_slot(2)] = RESOLVED;
        s.g_nodes[c].flags |= 4;
        assert_eq!(s.apply_circle_internal(c), TStatus::Failed);
        // A valid value changes the radius of the slot of the state.
        s.r_nodes[r].s_status[status_slot(2)] = RESOLVED;
        assert!(s.set_r_value(r, 3.0));
        assert_eq!(s.apply_circle_internal(c), TStatus::Exact);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(c).radius(&view), 3.0);
    }

    /// The radius 0.0 asks `allow_zero_radius` (0x5b16d0): with option 10050 off it is not valid, and with the option
    /// on the circle gets the radius 0.
    #[test]
    fn a_zero_radius_reads_allow_zero_radius() {
        let (mut s, c, r) = dragged_circle();
        assert!(s.set_r_value(r, 0.0));
        s.g_nodes[c].flags &= !4;
        let _ = s
            .globals
            .options
            .set_key(crate::options::keys::ALLOW_ZERO_RADIUS, 0, || false);
        assert_eq!(s.apply_circle_internal(c), TStatus::Failed);
        s.r_nodes[r].s_status[status_slot(4)] = RESOLVED;
        let _ = s
            .globals
            .options
            .set_key(crate::options::keys::ALLOW_ZERO_RADIUS, 1, || false);
        assert_eq!(s.apply_circle_internal(c), TStatus::Exact);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(c).radius(&view), 0.0);
    }

    #[test]
    #[should_panic(expected = "the rigid set test of an invalid radius in apply_internal")]
    fn a_negative_radius_with_bit_2_in_the_state_4_stops() {
        let (mut s, c, r) = dragged_circle();
        assert!(s.set_r_value(r, -1.0));
        s.g_nodes[c].flags |= 4;
        let _ = s.apply_circle_internal(c);
    }
}
