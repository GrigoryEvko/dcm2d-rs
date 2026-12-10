//! The output of the public variables and of the e nodes after a solve: `variable_new_value`, `v_status`, and
//! `e_status` (notes section 47.5), and the public statuses of the e nodes.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::{DNodeStatus, GNodeStatus};

use super::nodes::{GNode, VNode};
use super::output::convert_not_changed;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::status::convert_not_consistent;
use crate::options::keys;

impl<F: Application> System<F> {
    /// `DCM2_variable_g_node::apply_transform()` (slot 207, 0xb7e040) in `output_all_transforms` (0x634db0). O(1).
    ///
    /// `has_zero_transform`: the transform of the scalar freedom ([`super::variables::PublicVariable::transform_in`])
    /// is zero if its absolute value is not more than the tolerance. The tolerance is the relative tolerance (manager
    /// globals +104), or the linear accuracy (g2 globals +88) for the variable of a d node or an r node that is not an
    /// angle (slot 105 of the node). A
    /// transform that is not zero sends `variable_new_value` (`DCM2_variable::output_value`) with the value of the
    /// state, unless option 1038200 is on. The manager globals byte +32 is 0.
    ///
    /// Then `update_some_caches_post_evaluation` (0x5a6a10) is true, because the manager globals byte +254 is 1 and
    /// +32 is 0 (measured with `gdb` in `e2_variable_distance` and `e2_comsol`). Thus the start value gets the value of
    /// the state (`set_start_value`).
    pub(crate) fn output_public_variable(&mut self, v: Id<GNode>) {
        // Slot 55 (`system(false)`) of an internal variable (the variables of an arc length) is true: the function
        // does nothing.
        if self.system_node(v) {
            return;
        }
        let state = self.globals.apply_state;
        let data = self.public_variable(v);
        // `variable_v` and its slot 105 (`an_angle`): an angle gives the relative tolerance, each other d node and r
        // node the linear accuracy. The kind 1 of the variable stands in for the slot of a d node. Measured in the api seed 3392: the variable of a RADIUS has the transform 8e-15
        // after a solve, which is less than the linear accuracy, and the original sends no `variable_new_value`.
        let angle = data.kind == 1;
        let tolerance = match data.dimension {
            Some(VNode::D(_)) if !angle => self.globals.linear_accuracy,
            Some(VNode::R(r)) if !self.r_an_angle(r) => self.globals.linear_accuracy,
            _ => self.globals.resolutions.relative,
        };
        let value = data.value_in(state);
        let transform = data.transform_in(state);
        if !crate::branch::jbe(transform.abs(), tolerance) && !self.globals.options.flag(keys::VTK_FRUSTUM_MODE) {
            self.app.variable_new_value(value, self.geometry(v).app);
        }
        self.set_start_value(v, value);
    }

    /// `DCM2_gm_change_status(old, new, freedom)` (0x5c2160) for a variable: the callback `v_status` on a change of the
    /// public status, with the conversion of the status version. O(1).
    pub(crate) fn change_v_status(&self, old: i32, new: i32, av: AppPtr) {
        if old == new || av.is_null() {
            return;
        }
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let status = |v: i32| {
            let v = convert_not_consistent(version, v);
            GNodeStatus::try_from(dcm_types::ffi::g_node_status(v)).expect("the status maps give the values 0 to 11")
        };
        self.app.v_status(status(old), status(new), av);
    }

    /// `DCM2_e_node_list::output_status(sel)` (0x72f230) with `DCM2_v_node::output_status` (0xb858b0): the callback
    /// `e_status` of each e node with a change, from the head of the e node list. O(e).
    pub(crate) fn output_e_statuses(&self, p: Id<Partition>, sel: bool) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &self.e_nodes[e];
            let old = node.previous_status[usize::from(!sel)];
            if old != node.status && !node.app().is_null() {
                self.e_status_callback(old, node.status, node.app(), node.equation.flags);
            }
        }
    }

    /// `DCM2_frustum_wrapper::e_status(old, new, equation, version)` (0x560500): the callback `e_status` with the two
    /// conversions of the status version (option 10060). An equation of the PGM (the bit 2 of the flag word `flags`,
    /// slot 21 of the PGM interface) gets no callback. O(1).
    pub(crate) fn e_status_callback(&self, old: i32, new: i32, ae: AppPtr, flags: u32) {
        if flags & super::e_node::FLAG_PGM != 0 {
            return;
        }
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let convert = |v: i32| {
            let v = convert_not_changed(version, convert_not_consistent(version, v));
            DNodeStatus::try_from(dcm_types::ffi::d_node_status(v)).expect("the status maps give the values 0 to 11")
        };
        self.app.e_status(convert(old), convert(new), ae);
    }

    /// `set_list_output_statuses` on the e node list (+184): each e node gets `DCM2_v_node::set_output_status(s)`
    /// (slot 43, 0xb854d0) with `dcm_status()` (0xb86180): +216 becomes the worse of +216 and the public status of the
    /// internal status. O(e).
    pub(crate) fn set_e_output_statuses(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        let k = super::edit::status_slot(self.globals.apply_state.0);
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &mut self.e_nodes[e];
            let s = crate::model::status::d_node_status_of(node.s_status[k]);
            node.status = super::statuses::worse_d_node_status(node.status, s);
        }
    }

    /// `DCM2_e_node_list::reset_status()` (0x72f330): `DCM2_v_node::reset_status` (0xb861a0) for each e node, as
    /// [`Self::reset_d_status`] does for a d node. O(e).
    pub(crate) fn reset_e_statuses(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        let k = super::edit::status_slot(self.globals.apply_state.0);
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &mut self.e_nodes[e];
            if matches!(node.s_status[k], 3 | 6..=10) {
                node.s_status[k] = 11;
            }
            if k == 0 {
                node.status = 0;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::system::System;
    use crate::system::test_app::TestApp;

    #[test]
    fn a_variable_with_a_zero_transform_sends_no_new_value_and_the_reset_keeps_a_resolved_e_node() {
        let mut app = TestApp::default();
        app.variables.borrow_mut().insert(2, 1.0);
        app.equations.insert(4, (0, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let e = s.add_equation(AppPtr::from_addr(4)).expect("equation 4");
        let _ = s.app.take_log();
        s.output_public_variable(v);
        assert!(s.app.take_log().is_empty());
        s.globals.apply_state = crate::model::view::ApplyState(4);
        s.public_variable_set_value(v, 1.5);
        s.output_public_variable(v);
        assert_eq!(s.app.take_log(), ["variable_new_value(1.5, 2)"]);
        // The output writes the value of the state into the start value: the read of the state 0 gives it.
        s.globals.apply_state = crate::model::view::ApplyState(0);
        assert_eq!(s.variable_value(v), 1.5);
        // The reset gives the status 11 to the status 10, and the public status 0 in the state 0.
        let p = s.partition_of_e(e);
        let k = super::super::edit::status_slot(0);
        s.e_nodes[e].s_status[k] = 10;
        s.e_nodes[e].status = 11;
        s.reset_e_statuses(p);
        assert_eq!((s.e_nodes[e].s_status[k], s.e_nodes[e].status), (11, 0));
        s.set_e_output_statuses(p);
        assert_eq!(s.e_nodes[e].status, 11);
    }
}
