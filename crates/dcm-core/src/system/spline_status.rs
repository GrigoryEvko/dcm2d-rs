//! The statuses of the interpolation conditions of a spline (the dwords +204, +208, and +212 and the byte +216 of a
//! `DCM2_ic_node`): `process_statuses` (0x6480f0) writes the status of each condition, and the output of the spline
//! (`DCM2_spline_g_node_data::output_status`, 0x989300) sends the callback `spline_status` if one status changed.
//!
//! `gdb` measured the first five solves of `x2_comsol_spline` with an output: each `G_COI` condition has its DEPENDENCE
//! (+152, a d node of the type 15 between the spline and the point of the condition), no bond at +144, and no s node
//! (+184) or object +192. Thus `set_ic_node_statuses` (0x622d40) writes the public status (+216) of the DEPENDENCE,
//! 11, into +212. The previous statuses (+204 and +208) are 0, because COMSOL adds the spline again before each solve.
//! Thus the output of the `InterpolationCurve` (with `sel` 0) calls `spline_status` one time in each solve, and the
//! `CubicBezier` (no condition list) calls it in none.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use super::spline_interp::InterpCondition;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};

/// The type bits of a set geometry (0x4000380): `set_ic_node_statuses` (0x62d6b0) also walks the members of such a
/// node (slot 26).
const SET_TYPE_BITS: u32 = 0x0400_0380;

impl InterpCondition {
    /// `DCM2_ic_node::status_changed(sel)` (0x6226d0): `true` if +212 is not the previous status of `sel` (+208 for
    /// `sel`, +204 else), or if the byte +216 is set. A `true` result clears the byte +216. O(1).
    pub fn status_changed(&mut self, sel: bool) -> bool {
        let old = self.previous_statuses[usize::from(sel)];
        if self.solve_status != old || self.last_command_9 {
            self.last_command_9 = false;
            return true;
        }
        false
    }
}

impl<F: Application> System<F> {
    /// `set_ic_node_statuses(list)` (0x62d6b0), which `process_statuses` (0x6480f0) calls with its argument a3 on the
    /// unresolved list (+80) and then on the resolved list (+72): slot 56 of the node data of each node of `list`,
    /// from the head ([`Self::spline_set_ic_node_statuses`] for a spline). The base slot (0x3125e0) does nothing. A
    /// node with a set type bit (0x4000380) also gives slot 56 to each member of slot 26. O(n + m) in the n nodes and
    /// the m conditions.
    ///
    /// The members of a set are not walked again: a member that is a set gives slot 56 only to itself.
    pub fn set_ic_node_statuses(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.node_set_ic_node_statuses(g);
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                for m in self.set_members(g) {
                    self.node_set_ic_node_statuses(m);
                }
            }
        }
    }

    /// Slot 56 (`set_ic_node_statuses`) of the node data (+120) of `g`: [`Self::spline_set_ic_node_statuses`] for a
    /// spline, else the base slot (0x3125e0), which does nothing. O(m) in the conditions.
    fn node_set_ic_node_statuses(&mut self, g: Id<GNode>) {
        if self.geometry(g).spline.is_some() {
            self.spline_set_ic_node_statuses(g);
        }
    }

    /// `DCM2_spline_g_node_data::set_ic_node_statuses()` (slot 56 of the node data, 0x622d40) of the spline `g`: the
    /// loop of `DCM2_ic_node::set_output_status` (0x6224f0) on each condition of the list +344, from the head. A spline
    /// with no condition list does nothing. O(m) in the m conditions.
    ///
    /// The status +212 of a condition comes from the d node of the bond +144, else of the bond +152 (the DEPENDENCE of
    /// the condition). The port writes no bond into +144: `process_cp_dependent` (0x6274f0) stops, and
    /// `process_interp_dependent` (0x627ab0) stops before `DCM2_ic_node::make_constraint` (0x621b70), which only the
    /// condition types other than `G_COI` call. `process_t_interp_g_coi` (0x620fa0) writes the ic t node into +184. The
    /// port writes no object into +192 (`make_ted_star`, 0x6212e0, has no port). With the d node, an ic t node that is
    /// not resolved gives the status 3. Else the status is the public status of the d node (+216), or 1 if the two
    /// bonds of the d node are on the same g node and the fixed state of the spline (+140) is 0 or 1 (`jbe`).
    ///
    /// # Panics
    ///
    /// For a condition with no DEPENDENCE (the status of the regenerated spline, the decompiled lines 19 thru 35), and
    /// for a d node with its two bonds on the same g node: no scenario reaches them (task B.3).
    pub fn spline_set_ic_node_statuses(&mut self, g: Id<GNode>) {
        for i in 0..self.spline(g).conditions.len() {
            let Some(bond) = self.spline(g).conditions[i].dependence else {
                panic!(
                    "DCM2_spline_g_node_data::set_ic_node_statuses (0x622d40) of a condition with no DEPENDENCE (the \
                     status of the regenerated spline) comes with task B.3"
                );
            };
            // An ic t node (+184) that is not resolved (`DCM2_s_node::resolved`, 0x9d6ff0) gives the status 3
            // (LABEL_5).
            if let Some(t) = self.spline(g).conditions[i].t_node
                && !self.g_resolved(t)
            {
                self.spline_mut(g).conditions[i].solve_status = 3;
                continue;
            }
            let d = self.bonds[bond].d_node;
            let [first, second] = self.d_nodes[d].bonds;
            assert!(
                self.bonds[first].g_node != self.bonds[second].g_node,
                "DCM2_spline_g_node_data::set_ic_node_statuses (0x622d40) of a condition with a d node on one g node \
                 comes with task B.3"
            );
            let status = self.d_nodes[d].status;
            self.spline_mut(g).conditions[i].solve_status = status;
        }
    }

    /// The spline part of `DCM2_spline_g_node_data::output_status(sel)` (0x989300), after the base function
    /// (0x5de910): `DCM2_ic_node::status_changed(sel)` (0x6226d0) on each condition of the list +344, from the head,
    /// until one gives `true`. Then the callback `spline_status` (frustum slot 53, 0x54de00) with the application
    /// pointer of the spline (geometry +40). O(m) in the m conditions.
    ///
    /// The original tests slot 55 (`system(false)`) of the node before the base function, and the base function tests
    /// slot 316 (`part_parent`). Thus the caller calls this function also for a part child.
    pub(crate) fn spline_output_status(&mut self, g: Id<GNode>, sel: bool) {
        // The frustum method (0x54de00) calls nothing, and takes no journal line number, with option 1038200
        // (`FVTK_FRUSTUM_MODE`) or the manager globals byte +32 (0 in the port).
        let frustum_mode = self.globals.options.flag(crate::options::keys::VTK_FRUSTUM_MODE);
        let geometry = self.geometry_mut(g);
        let ag = geometry.app;
        let Some(spline) = geometry.spline.as_deref_mut() else {
            return;
        };
        if spline.conditions.iter_mut().any(|c| c.status_changed(sel)) && !frustum_mode {
            self.app.spline_status(ag);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_change_test_reads_the_previous_status_of_the_selector_and_clears_the_byte() {
        let mut c = InterpCondition::new(0, 1);
        c.previous_statuses = [11, 2];
        c.solve_status = 11;
        assert!(!c.status_changed(false), "+212 is +204");
        assert!(c.status_changed(true), "+212 is not +208");
        c.last_command_9 = true;
        assert!(c.status_changed(false), "the byte +216 gives a change");
        assert!(!c.last_command_9, "a change clears the byte +216");
        assert!(!c.status_changed(false));
    }
}
