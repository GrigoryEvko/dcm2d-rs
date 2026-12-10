//! The change marks of the nodes and the changed status of a partition (notes section 27.2).
//!
//! Each g node (+316), d node, and r node (`DCM2_v_node` +144) has a change mark: 0 "changed until `re_evaluate`"
//! (`CHANGED_UNTIL_RE_EVALUATE`), 1 "changed until `evaluate`" (`CHANGED_UNTIL_EVALUATE`), or 2 "no change". The
//! constructors write 2, and `initialise` does not write the mark. Only `changed()` (task K.4) writes 0 or 1, and
//! COMSOL does not call it. Thus each mark of a COMSOL model stays 2.
//!
//! The changed status of a partition (+2776) is 0 (no change), 1 (only marks "until `evaluate`"), 2 (only marks
//! "until `re_evaluate`"), 3 (the two kinds), or 4 (not known: calculate it again). The reset writes 4.
//!
//! The slice has no system dimension list (+144), no list at +136, and no system radius list (+152). Thus the
//! functions of this module skip these lists: they are empty. An e node is also a `DCM2_v_node`: the e list functions
//! (`worst_changed_status` 0x72f4b0, `reset_changed` 0x72f470) read and write the same mark at +144. An add of a term
//! writes the mark 0, and the reset after a solve writes 2 again (measured with `gdb` in `e2_comsol`).

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};

/// The mark "no change": the g node constructor (0x5e4ee0) writes the qword 0x2FFFFFFFF at +312, and the v node
/// constructor (0xb85ef0) writes the qword 2 at +144.
pub const NO_CHANGE: i32 = 2;
/// The mark `CHANGED_UNTIL_RE_EVALUATE` of `DCM_changed_longevity`
pub const CHANGED_UNTIL_RE_EVALUATE: i32 = 0;
/// The mark `CHANGED_UNTIL_EVALUATE` of `DCM_changed_longevity`
pub const CHANGED_UNTIL_EVALUATE: i32 = 1;
/// The option 10430, which `DCM2_dimension_data::can_incrementally_update_value` (0x3854d0) reads for a rigid
/// dimension
const OPTION_10430: i32 = 10_430;

/// The step of `worst_changed_status` for one node with the mark `mark` (0x72bed0, 0x72e090, and 0x72eea0).
///
/// The status 0 or 4 becomes `2 − mark` for a mark of 0 thru 2 (an unsigned compare in the original). The status 1
/// becomes 3 for the mark 0, and the status 2 becomes 3 for the mark 1. The other statuses do not change. Thus 3 is
/// the worst status, and a fold of this step over a list gives the worst status of the list.
#[must_use]
pub const fn worst_changed(status: i32, mark: i32) -> i32 {
    match status {
        0 | 4 if 0 <= mark && mark < 3 => 2 - mark,
        1 if mark == 0 => 3,
        2 if mark == 1 => 3,
        _ => status,
    }
}

/// `DCM2_g_node::reset_changed(a)` (0x5f4050) and `DCM2_v_node::reset_changed(a)` (0xb863a0): the mark becomes 2 if
/// `a` is false or the mark is 0. Thus `a` = true clears only the marks "until `re_evaluate`".
#[must_use]
pub const fn reset_mark(mark: i32, a: bool) -> i32 {
    if !a || mark == 0 { NO_CHANGE } else { mark }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_list::worst_changed_status(status)` (0x72bed0) on one list, from the head: the fold of
    /// [`worst_changed`] over the marks (+316). After each node with a member list (slot 26), the function folds the
    /// member list with the same status ([`Self::g_list_tree`]). O(n) in the nodes and the members.
    #[must_use]
    pub fn g_list_worst_changed(&self, list: Id<NodeList<GNode>>, status: i32) -> i32 {
        self.g_list_tree(list)
            .into_iter()
            .fold(status, |s, g| worst_changed(s, self.g_nodes[g].changed))
    }

    /// `DCM2_d_node_list::worst_changed_status(status)` (0x72e090) on one list, from the head: the fold of
    /// [`worst_changed`] over the marks (+144). O(n).
    #[must_use]
    pub fn d_list_worst_changed(&self, list: Id<NodeList<DNode>>, status: i32) -> i32 {
        nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .fold(status, |s, d| worst_changed(s, self.d_nodes[d].changed))
    }

    /// `DCM2_r_node_list::worst_changed_status(status)` (0x72eea0) on one list, from the head. The code is the code
    /// of the d list. `None` is the empty radius list of a partition with no r node. O(n).
    #[must_use]
    pub fn r_list_worst_changed(&self, list: Option<Id<NodeList<RNode>>>, status: i32) -> i32 {
        list.map_or(status, |l| {
            nodes_of(&self.r_nodes, &self.r_lists, l)
                .into_iter()
                .fold(status, |s, r| worst_changed(s, self.r_nodes[r].changed))
        })
    }

    /// `DCM2_idimension_system::calculate_changed_status()` (0x62ea90, the part after the test): the changed status
    /// (+2776) becomes the worst status of the node lists. The fold starts at 0. O(n) in the nodes.
    ///
    /// The sequence of the lists: the dimension list (+104), the system dimension list (+144), the list at +136, the
    /// radius list (+160), the system radius list (+152), the e list (+184), then the unknown (+56), the resolved
    /// (+72), and the unresolved list (+80). The slice has only the dimension list, the radius list, and the three g
    /// lists. With all marks 2, the result is 0.
    pub fn calculate_changed_status(&mut self, p: Id<Partition>) -> i32 {
        let q = &self.partitions[p];
        let (dimensions, radii) = (q.dimensions, q.radii);
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        let mut status = self.d_list_worst_changed(dimensions, 0);
        status = self.r_list_worst_changed(radii, status);
        status = self.e_list_worst_changed(p, status);
        for list in [unknown, resolved, unresolved] {
            status = self.g_list_worst_changed(list, status);
        }
        self.partitions[p].changed_status = status;
        status
    }

    /// `DCM2_idimension_system::reset_changed(a)` (0x65a230): [`reset_mark`] on each node of the lists of
    /// [`Self::calculate_changed_status`], in the same sequence. O(n) in the nodes.
    ///
    /// The g list function (0x72bb30) resets each node, then the member list of a node with one (slot 26), from the
    /// head ([`Self::g_list_tree`]). A member of a set thus loses the mark of `DCM_changed_g` (measured with `gdb` in
    /// the api session 300: the mark "until `re_evaluate`" of the member app#7 goes, and the second `changed_g` of
    /// app#7 resets its public status).
    pub fn reset_changed(&mut self, p: Id<Partition>, a: bool) {
        let q = &self.partitions[p];
        let (dimensions, radii) = (q.dimensions, q.radii);
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            let node = &mut self.d_nodes[d];
            node.changed = reset_mark(node.changed, a);
        }
        if let Some(radii) = radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                node.changed = reset_mark(node.changed, a);
            }
        }
        self.reset_e_changed(p, a);
        for list in [unknown, resolved, unresolved] {
            for g in self.g_list_tree(list) {
                let node = &mut self.g_nodes[g];
                node.changed = reset_mark(node.changed, a);
            }
        }
    }

    /// The end of `DCM2_idimension_system::changed(node, longevity)` (0x65a4e0, 0x65a5a0, 0x65a6c0, and 0x65a7e0)
    /// after the propagate of the node. `old` is the mark of the node before the propagate. O(1).
    ///
    /// The incremental status (+2816) 1 or 3 becomes 2. The changed status (+2776) 0 becomes 1 for "until
    /// `evaluate`" and 2 for "until `re_evaluate`". The status 1 with "until `re_evaluate`" and the status 2 with
    /// "until `evaluate`" become 3. A mark that was not 2 gives the changed status 4.
    pub fn note_partition_change(&mut self, p: Id<Partition>, longevity: i32, old: i32) {
        let partition = &mut self.partitions[p];
        if partition.incremental_status & !2 == 1 {
            partition.incremental_status = 2;
        }
        match partition.changed_status {
            1 if longevity == CHANGED_UNTIL_RE_EVALUATE => partition.changed_status = 3,
            2 if longevity == CHANGED_UNTIL_EVALUATE => partition.changed_status = 3,
            0 => partition.changed_status = i32::from(longevity != CHANGED_UNTIL_EVALUATE) + 1,
            _ => {}
        }
        if old != NO_CHANGE {
            partition.changed_status = 4;
        }
    }

    /// `DCM2_idim_sys_manager::changed(g, longevity)` (0x6937c0) of `DCM_changed_g`: [`Self::partition_changed_g`] of
    /// `g`, then of each part child of `g` (`DCM2_g_node::part_child(i)`, from the index 0), each in its own
    /// partition (slot 224). The manager status (+2240) does not change. O(c) in the part children.
    pub fn changed_g(&mut self, g: Id<GNode>, longevity: i32) {
        let p = self.partition_of(g);
        self.partition_changed_g(p, g, longevity);
        for child in self.g_nodes[g].part_children.clone() {
            let q = self.partition_of(child);
            self.partition_changed_g(q, child, longevity);
        }
    }

    /// `DCM2_idimension_system::changed(g, longevity)` (0x65a4e0). O(1).
    ///
    /// With the last command 8 (the replace path), nothing changes. Else, if the mark of `g` (+316) is 2 or not
    /// `longevity`: `DCM2_g_node::propagate_changed` (0x5f5a50, a direct call, also for a variable g node), then
    /// [`Self::note_partition_change`].
    ///
    /// `propagate_changed` writes the mark, and the public status (+496) and the two previous statuses (+500, +504)
    /// get `G_FIXED` (1) for the fixed state (+140) 0, `G_FROZEN` (2) for the fixed state 1, and else 0. It makes no
    /// callback.
    pub fn partition_changed_g(&mut self, p: Id<Partition>, g: Id<GNode>, longevity: i32) {
        if self.partitions[p].last_command == 8 {
            return;
        }
        let old = self.g_nodes[g].changed;
        if old != NO_CHANGE && longevity == old {
            return;
        }
        let node = &mut self.g_nodes[g];
        node.changed = longevity;
        let status = match node.fixed {
            super::nodes::FixedState::FIXED => 1,
            super::nodes::FixedState::FROZEN => 2,
            _ => 0,
        };
        (node.status, node.previous_status) = (status, [status, status]);
        self.note_partition_change(p, longevity, old);
    }

    /// `DCM2_idim_sys_manager::changed(d, longevity)` (0x693840) of `DCM_changed_d`. O(1).
    ///
    /// 1. Slot 111 (`DCM2_v_node::changed_has_no_effect`, 0xb85b40, [`Self::changed_has_no_effect`]) gives `true`:
    ///    nothing changes.
    /// 2. [`Self::partition_changed_d`] in the partition of `d` (slot 224).
    /// 3. The manager status (+2240, [`System::manager_changed`]) gets the rules of `update_changed_status`
    ///    (0x68bde0): 0 becomes 1 for "until `evaluate`" and 2 for "until `re_evaluate`", 1 with "until
    ///    `re_evaluate`" and 2 with "until `evaluate`" become 3, and the status 4 returns with no other step. Each
    ///    other path makes the counter object (+2200) if there is none.
    pub fn changed_d(&mut self, d: Id<DNode>, longevity: i32) {
        if self.changed_has_no_effect(d) {
            return;
        }
        let p = self.partition_of_d(d);
        self.partition_changed_d(p, d, longevity);
        self.note_manager_change(longevity);
    }

    /// `DCM2_idim_sys_manager::changed(r, longevity)` (0x693920) of `DCM_changed_r`. The code is the code of
    /// [`Self::changed_d`] (0x693840) with the r node functions. O(1).
    ///
    /// 1. Slot 111 (`DCM2_v_node::changed_has_no_effect`, 0xb85b40) gives `true`: nothing changes. The dimension data
    ///    of an r node (slot 40) is `DCM2_v_node::dimension_data` (0xb85480), which gives +112.
    /// 2. [`Self::partition_changed_r`] in the partition of `r` (slot 224).
    /// 3. The manager status (+2240, [`System::manager_changed`]) with the rules of [`Self::changed_d`].
    pub fn changed_r(&mut self, r: Id<RNode>, longevity: i32) {
        let p = self.partition_of_r(r);
        if self.data_change_has_no_effect(p, &self.r_nodes[r].data) {
            return;
        }
        self.partition_changed_r(p, r, longevity);
        self.note_manager_change(longevity);
    }

    /// `DCM2_idim_sys_manager::changed(e, longevity)` (0x693a00) of `DCM_changed_e`: `DCM2_idimension_system::changed(e,
    /// longevity)` (0x65a7e0) in the partition of `e` (slot 224). Slot 111 is not read, and the
    /// manager status does not change. O(1).
    pub fn changed_e_node(&mut self, e: Id<super::e_node::ENode>, longevity: i32) {
        let p = self.partition_of_walked(super::queries::Walked::E(e));
        self.changed_e(p, e, longevity);
    }

    /// The end of `DCM2_idim_sys_manager::changed(d, longevity)` (0x693840) and of `changed(r, longevity)` (0x693920):
    /// the manager status (+2240, [`System::manager_changed`]) gets the rules of `update_changed_status` (0x68bde0).
    /// 0 becomes 1 for "until `evaluate`" and 2 for "until `re_evaluate`", 1 with "until `re_evaluate`" and 2 with
    /// "until `evaluate`" become 3, and the status 4 returns with no other step. Each other path makes the counter
    /// object (+2200) if there is none. O(1).
    fn note_manager_change(&mut self, longevity: i32) {
        let status = &mut self.manager_changed[0];
        match *status {
            1 if longevity == CHANGED_UNTIL_RE_EVALUATE => *status = 3,
            2 if longevity == CHANGED_UNTIL_EVALUATE => *status = 3,
            0 => *status = i32::from(longevity != CHANGED_UNTIL_EVALUATE) + 1,
            4 => return,
            _ => {}
        }
        self.changed_counter.get_or_insert(0);
    }

    /// `DCM2_v_node::changed_has_no_effect()` (slot 111, 0xb85b40) of a d node: `true` if the `e_status` of its
    /// partition (+2788) is 1, the flag bit 0 of the dimension data (+120) is set, and
    /// `DCM2_dimension_data::can_incrementally_update_value` (0x3854d0) does not give 1. That function gives 1 for a
    /// rigidity (+88) that is not 1, else the value of option 10430. The caller reads the low byte of `value ^ 1`.
    /// O(1).
    #[must_use]
    pub fn changed_has_no_effect(&self, d: Id<DNode>) -> bool {
        self.data_change_has_no_effect(self.partition_of_d(d), &self.d_nodes[d].data)
    }

    /// The body of `DCM2_v_node::changed_has_no_effect()` (slot 111, 0xb85b40) for the dimension data `data` of a v
    /// node in the partition `p`. Refer to [`Self::changed_has_no_effect`]. O(1).
    fn data_change_has_no_effect(&self, p: Id<Partition>, data: &crate::model::dimension::DimensionData) -> bool {
        if self.partitions[p].e_status != 1 || data.flags & 1 == 0 {
            return false;
        }
        let can = if data.rigidity == 1 {
            self.globals.options.get(OPTION_10430)
        } else {
            1
        };
        (can ^ 1) & 0xff != 0
    }

    /// `DCM2_idimension_system::changed(d, longevity)` (0x65a5a0). O(1).
    ///
    /// With the last command 8, nothing changes. Else, if the mark of `d` (+144) is 2 or not `longevity`: slot 110
    /// (`DCM2_d_node::propagate_changed(longevity, version)`, 0x3ffd70, with the version of option 10060), then
    /// [`Self::note_partition_change`].
    ///
    /// `propagate_changed` writes the mark, then `DCM2_dimension_data::status(+216, D_UNKNOWN, version)` (0x3846d0):
    /// with an application pointer (+24) and a status that is not `D_UNKNOWN` (0), the callback `d_status(status,
    /// D_UNKNOWN)` with the conversions of the version. Then the status (+216) and the two previous statuses (+220,
    /// +224) get `D_UNKNOWN`. Last, a d node with a variable (+128) gives
    /// [`Self::variable_propagate_changed`] of the variable.
    pub fn partition_changed_d(&mut self, p: Id<Partition>, d: Id<DNode>, longevity: i32) {
        if self.partitions[p].last_command == 8 {
            return;
        }
        let old = self.d_nodes[d].changed;
        if old != NO_CHANGE && longevity == old {
            return;
        }
        let node = &mut self.d_nodes[d];
        node.changed = longevity;
        let (status, app, data_flags) = (node.status, node.app, node.data.flags);
        self.unknown_status_callback(status, app, data_flags);
        let node = &mut self.d_nodes[d];
        (node.status, node.previous_status) = (0, [0, 0]);
        if let Some(v) = self.v_variable_g(super::nodes::VNode::D(d)) {
            self.variable_propagate_changed(v, longevity);
        }
        self.note_partition_change(p, longevity, old);
    }

    /// `DCM2_variable_g_node::propagate_changed(longevity)` (0xb7f0e0) of the public variable `v`, from slot 110 of
    /// its d node or r node. O(e) in the e nodes of the variable.
    ///
    /// 1. The mark (+316) gets `longevity`. The previous status +504 gets the status (+496), and the status becomes 0.
    /// 2. Slot 208 (`DCM2_g_node::output_status(0)`, 0x277460) calls `DCM2_g_node_data::output_status(0)` (0x5de910):
    ///    the callback `v_status(previous, 0)` if the two differ. Then +504 becomes 0.
    /// 3. Slot 27 of the scalar freedom (+208): `DCM2_scalar_freedom::reset_transform(false)` (0x599a60).
    /// 4. Slot 369: `DCM2_variable_g_node::set_value(value(true), false, false)` (0xb7d820) with the value of the
    ///    present state.
    /// 5. Each cf node of the list +344 (from the head, the active ones and then the passive ones, as
    ///    [`Self::public_cf_list`] gives them) that is an e node term (slot 4): slot 110 of its e node
    ///    (`DCM2_e_node::propagate_changed`, 0x458620) with `longevity`. In the ineq session 1221, the passive cf node of
    ///    an inequality is at the tail, thus its `e_status` callback comes last.
    ///
    /// The slots were read with `gdb` in the API model of seed 249.
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable.
    pub fn variable_propagate_changed(&mut self, v: Id<GNode>, longevity: i32) {
        let node = &mut self.g_nodes[v];
        node.changed = longevity;
        node.previous_status[1] = node.status;
        node.status = 0;
        self.output_g_status(v, false);
        self.g_nodes[v].previous_status[1] = 0;
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let epsilon = self.globals.resolutions.relative;
        let variable = self.public_variable_mut(v);
        let undo_for_dynamic = variable.undo_for_dynamic;
        crate::model::scalar_freedom::reset_transform(
            &mut variable.transforms,
            state,
            false,
            undo_for_dynamic,
            undone,
            epsilon,
        );
        let value = variable.value_in(state);
        self.public_variable_set_value_with(v, value, false);
        let equations: Vec<_> = self
            .public_cf_list(v)
            .into_iter()
            .filter_map(|(cf, _)| match cf {
                super::variable_solve::Cf::Equation(e) => Some(e),
                super::variable_solve::Cf::Dimension(_) | super::variable_solve::Cf::Radius(_) => None,
            })
            .collect();
        for e in equations {
            self.propagate_changed_e(e, longevity);
        }
    }

    /// `DCM2_idimension_system::changed(r, longevity)` (0x65a6c0). The code is the code of
    /// [`Self::partition_changed_d`] (0x65a5a0) with slot 110 of the r node. O(1).
    ///
    /// `DCM2_r_node::propagate_changed(longevity, version)` (0x93e510) writes the mark (+144), then
    /// `DCM2_dimension_data::status(+216, D_UNKNOWN, version)` (0x3846d0) of the dimension data of slot 40 (+112):
    /// the callback `d_status(status, D_UNKNOWN)` for an application pointer (+24) and a status that is not
    /// `D_UNKNOWN`. Then the status (+216) and the two previous statuses (+220, +224) get `D_UNKNOWN`. Last, an r node
    /// with a variable (+128) gives [`Self::variable_propagate_changed`] of the variable.
    pub fn partition_changed_r(&mut self, p: Id<Partition>, r: Id<RNode>, longevity: i32) {
        if self.partitions[p].last_command == 8 {
            return;
        }
        let old = self.r_nodes[r].changed;
        if old != NO_CHANGE && longevity == old {
            return;
        }
        let node = &mut self.r_nodes[r];
        node.changed = longevity;
        let (status, app, data_flags) = (node.status, node.app, node.data.flags);
        self.unknown_status_callback(status, app, data_flags);
        let node = &mut self.r_nodes[r];
        (node.status, node.previous_status) = (0, [0, 0]);
        if let Some(v) = self.v_variable_g(super::nodes::VNode::R(r)) {
            self.variable_propagate_changed(v, longevity);
        }
        self.note_partition_change(p, longevity, old);
    }

    /// `DCM2_dimension_data::status(status, D_UNKNOWN, version)` (0x3846d0) of a d node or an r node: with an
    /// application pointer and a status that is not `D_UNKNOWN` (0), the callback `d_status(status, D_UNKNOWN)` with
    /// the conversions of the version (option 10060). The wrapper (0x5602c0) calls slot 50 of the profile manager in
    /// place of the application for the flag 0x20 of the data flags `data_flags` (+120). O(1).
    fn unknown_status_callback(&mut self, status: i32, app: dcm_types::AppPtr, data_flags: u32) {
        if status == 0 || app.is_null() {
            return;
        }
        let version = self.globals.options.get(crate::options::keys::VERSION_NUMBER);
        let convert = |v: i32| {
            let v =
                super::output::convert_not_changed(version, crate::model::status::convert_not_consistent(version, v));
            dcm_types::enums::DNodeStatus::try_from(dcm_types::ffi::d_node_status(v))
                .expect("the status maps give the values 0 to 11 only")
        };
        if data_flags & crate::model::dimension::flags::VALUE_ARGUMENT != 0 {
            self.pgm_frustum_manager(0x56_02c0)
                .d_status(convert(status) as i32, convert(0) as i32, app);
        } else {
            self.app.d_status(convert(status), convert(0), app);
        }
    }

    /// `DCM2_idimension_system::reset_incremental_things(a)` (0x65a470). O(n) in the nodes.
    ///
    /// Each node of the resolved list (+72) loses the bit 0 of +488. With `a` and a changed status that is not 0,
    /// `reset_changed(false)` clears all marks, and the changed status becomes 0. The incremental compute status
    /// (+2816) becomes 0.
    pub fn reset_incremental_things(&mut self, p: Id<Partition>, a: bool) {
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            self.g_nodes[g].flags &= !1;
        }
        self.partitions[p].incremental_status = 0;
        if a && self.partitions[p].changed_status != 0 {
            self.reset_changed(p, false);
            self.partitions[p].changed_status = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::move_to_list;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// Make a system with two points, a distance between them, and a radius on a circle.
    fn system() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([5.0, 0.0], 1.0));
        app.dimensions.insert(9, (DType::Distance, 1.0));
        app.dimensions.insert(10, (DType::Radius, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        (s, [g1, g2, c])
    }

    #[test]
    fn the_step_follows_the_table_of_the_original() {
        // (status, mark 0, mark 1, mark 2, mark 3)
        for (status, out) in [
            (0, [2, 1, 0, 0]),
            (1, [3, 1, 1, 1]),
            (2, [2, 3, 2, 2]),
            (3, [3, 3, 3, 3]),
            (4, [2, 1, 0, 4]),
            (5, [5, 5, 5, 5]),
        ] {
            for (mark, expected) in out.into_iter().enumerate() {
                let mark = i32::try_from(mark).expect("a small mark");
                assert_eq!(worst_changed(status, mark), expected, "status {status}, mark {mark}");
            }
        }
        // A negative mark is a large unsigned value: no change of the status 0.
        assert_eq!(worst_changed(0, -1), 0);
        assert_eq!(
            [reset_mark(0, true), reset_mark(1, true), reset_mark(1, false)],
            [2, 1, 2]
        );
    }

    #[test]
    fn new_nodes_have_no_mark_and_give_the_status_0() {
        let (mut s, _) = system();
        let main = s.main;
        s.partitions[main].changed_status = 4;
        assert_eq!(s.calculate_changed_status(main), 0);
        assert_eq!(s.partitions[main].changed_status, 0);
        // `initialise` keeps the marks.
        s.initialise_nodes(main, false);
        assert_eq!(s.calculate_changed_status(main), 0);
    }

    #[test]
    fn the_worst_status_comes_from_all_lists() {
        let (mut s, [g1, g2, c]) = system();
        let main = s.main;
        let r = s.partitions[main].radii.expect("a radius list");
        let r = nodes_of(&s.r_nodes, &s.r_lists, r)[0];
        s.g_nodes[g1].changed = 1;
        assert_eq!(s.calculate_changed_status(main), 1);
        s.r_nodes[r].changed = 0;
        assert_eq!(s.calculate_changed_status(main), 3);
        // A node of the resolved list also counts.
        s.g_nodes[g1].changed = NO_CHANGE;
        let resolved = s.partitions[main].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, g2, Some(resolved), None);
        s.g_nodes[g2].changed = 1;
        assert_eq!(s.calculate_changed_status(main), 3);
        // `reset_changed(true)` clears only the mark 0.
        s.reset_changed(main, true);
        assert_eq!((s.r_nodes[r].changed, s.g_nodes[g2].changed), (NO_CHANGE, 1));
        assert_eq!(s.calculate_changed_status(main), 1);
        s.g_nodes[c].changed = 0;
        s.reset_changed(main, false);
        assert_eq!((s.g_nodes[c].changed, s.g_nodes[g2].changed), (NO_CHANGE, NO_CHANGE));
    }

    #[test]
    fn reset_incremental_things_clears_the_marks_only_with_its_argument() {
        let (mut s, [g1, _, _]) = system();
        let main = s.main;
        let resolved = s.partitions[main].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, g1, Some(resolved), None);
        s.g_nodes[g1].flags = 0x3;
        s.g_nodes[g1].changed = 1;
        s.partitions[main].changed_status = 1;
        s.reset_incremental_things(main, false);
        assert_eq!((s.g_nodes[g1].flags, s.g_nodes[g1].changed), (0x2, 1));
        assert_eq!(s.partitions[main].changed_status, 1);
        s.reset_incremental_things(main, true);
        assert_eq!(
            (s.g_nodes[g1].changed, s.partitions[main].changed_status),
            (NO_CHANGE, 0)
        );
    }
}
