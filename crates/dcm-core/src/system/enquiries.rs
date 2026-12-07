//! The status queries of the public nodes and of the system (task X.1, part s): the singular lists, the evaluated
//! state, the measured values, the winding angles, the satisfied statuses, and the under-defined statuses. Also the
//! freeze of a geometry and the erase of all nodes.
//!
//! Each query of this module sends no callback, unless its documentation tells differently. A part that the port
//! does not have stops with a named panic that gives the address of the original and the task.

use dcm_frustum::app::Application;

use super::e_node::ENode;
use super::nodes::{DNode, FixedState, GNode, RNode};
use super::queries::{Walk, Walked};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

/// `DCM_DOS_SUCCEEDED`: the value of the manager +2508 after a degree of singularity of a satisfied model.
pub const DOS_SUCCEEDED: i32 = 0;

/// `DCM_DOS_UNKNOWN`: the value that the constructor of the manager (0x6a01c0) writes into +2508 (`mov rax,
/// 400000000h` into the qword +2504 at 0x6a0321).
pub const DOS_UNKNOWN: i32 = 4;

/// The status 16 that slot 29 of a g node writes when the freeze releases the node (`mov esi, 10h` at 0x5e637b of
/// `DCM2_g_node::freeze`, 0x5e6240).
const UNKNOWN_STATUS: i32 = 16;

/// The task of the arc length d nodes and the curve length d nodes.
const ARC_LENGTH: &str = "B.3 (the arc length and the curve length d nodes)";

/// Stop with the name, the address, and the task of a part that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The result of a singular list `DCM_list_singular_X_nodes`: the status that the C function returns, and the walk
/// whose count goes into the count argument.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct SingularList {
    /// The `DCM_dos_status` of the last degree of singularity (manager +2508)
    pub status: i32,
    /// The singular nodes: the count and the entries that the original writes. The count is 0 if the status is not
    /// [`DOS_SUCCEEDED`]
    pub walk: Walk,
}

impl<F: Application> System<F> {
    /// The work of the three singular lists (0x6973d0, 0x697460, and 0x6974f0): the count is 0, and if the status
    /// of the manager (+2508) is [`DOS_SUCCEEDED`], each partition adds its singular nodes. `function` is the name of
    /// the C function, and `address` the address of the list of the partition. O(1).
    ///
    /// A singular node has the bit 0x10 of +228. Only `DCM2_subdiagram::set_singular_vs` (0x97cfb0) sets it, for the
    /// singular list of a subdiagram, and only `start_point_singularity_analysis` (0x97ec20) fills that list. The port
    /// stops there (`numeric/resolvable.rs`), thus no node has the bit, and each list is empty.
    fn singular_list(&self, function: &str, address: u32) -> SingularList {
        let _ = (function, address);
        SingularList {
            status: self.dos_status,
            walk: Walk::default(),
        }
    }

    /// `DCM2_idim_sys_manager::list_singular_d_nodes(counts, n, ...)` (0x6973d0): the status of the manager (+2508),
    /// and the d nodes of the dimension list (+104) of each partition with the singular bit (+228 bit 0x10) and with
    /// bit 0x20 of the dimension data flags (+120) clear (`DCM2_idimension_system::list_singular_d_nodes`, 0x97c460).
    /// O(1), because no node of the port has the singular bit (`singular_list`).
    #[must_use]
    pub fn list_singular_d_nodes(&self, n: i32) -> SingularList {
        let _ = n;
        self.singular_list("DCM2_idimension_system::list_singular_d_nodes", 0x97_c460)
    }

    /// `DCM2_idim_sys_manager::list_singular_r_nodes(counts, n, ...)` (0x697460): as
    /// [`Self::list_singular_d_nodes`], for the radius list (+160) of each partition (0x97c650). O(1).
    #[must_use]
    pub fn list_singular_r_nodes(&self, n: i32) -> SingularList {
        let _ = n;
        self.singular_list("DCM2_idimension_system::list_singular_r_nodes", 0x97_c650)
    }

    /// `DCM2_idim_sys_manager::list_singular_e_nodes(counts, n, ...)` (0x6974f0): as
    /// [`Self::list_singular_d_nodes`], for the e node list (+184) of each partition with the singular bit
    /// (0x97c840). O(1).
    #[must_use]
    pub fn list_singular_e_nodes(&self, n: i32) -> SingularList {
        let _ = n;
        self.singular_list("DCM2_idimension_system::list_singular_e_nodes", 0x97_c840)
    }

    /// `DCM2_idim_sys_manager::dcm_is_evaluated()` (0x698120): a `DCM_evaluated_outcome`. The result is 2
    /// (`DCM_EVALUATED_NONE`) if each partition is reset (`is_reset`, 0x2b26b0: the last command +2800 is 0), 0
    /// (`DCM_EVALUATED_FULLY`) if no partition is reset, else 1 (`DCM_EVALUATED_PARTIALLY`). O(p) in the partitions.
    #[must_use]
    pub fn is_evaluated(&self) -> i32 {
        let all = self.partition_list.len();
        let evaluated = (self.partition_list.iter())
            .filter(|&&p| self.partitions[p].last_command != 0)
            .count();
        match evaluated {
            0 => 2,
            k => i32::from(k != all),
        }
    }

    /// `DCM2_idim_sys_manager::measured_value(d, value)` (0x697250): slot 257 of the d node, a
    /// `DCM_measured_status`. The base `DCM2_d_node::external_measured_value` (0x2878f0) gives 0
    /// (`DCM_MEASURED_STATUS_UNSUPPORTED_TYPE`) and writes no value. Only the arc length d node (0x284b80,
    /// [`Self::arc_length_external_measured_value`]) and the curve length d node (0x2f4390) measure. The result is the
    /// status and the value that the original writes, or `None` for no write. O(1), plus the refresh of an arc length.
    ///
    /// # Panics
    ///
    /// For a CURVE_LENGTH (25) d node.
    pub fn measured_value(&mut self, d: Id<DNode>) -> (i32, Option<f64>) {
        match self.d_nodes[d].kind {
            ConstraintKind::ARC_LENGTH => (2, Some(self.arc_length_external_measured_value(d))),
            ConstraintKind::CURVE_LENGTH => not_ported(
                "DCM2_curve_length_d_node::external_measured_value",
                0x2f_4390,
                ARC_LENGTH,
            ),
            _ => (0, None),
        }
    }

    /// `DCM2_idim_sys_manager::enquire_winding_angle(d, angle)` (0x697270): slot 218 (`arc_length_d_node`) of the
    /// d node. The base (0x2876c0) gives null, thus the result is 0 and the original writes no value. Only the arc
    /// length d node (0x287c00) gives itself. O(1).
    ///
    /// For an arc length, the value is `D3U_closest_equivalent_angle` of the measured angle
    /// (`DCM2_arc_length_d_node::measured_angle`, 0x284980, [`Self::arc_length_measured_angle`]) to slot 179
    /// (`winding_angle`, 0x283df0: the double +344, with the manager globals byte +146 clear), with the angular
    /// resolution of the manager globals of the partition (+96). The result is 1.
    #[must_use]
    pub fn enquire_winding_angle(&self, d: Id<DNode>) -> (i32, Option<f64>) {
        if self.d_nodes[d].kind != ConstraintKind::ARC_LENGTH {
            return (0, None);
        }
        let measured = self.arc_length_measured_angle(d);
        let reference = self.arc_lengths[&d].winding_angle;
        let angle = super::arc_length::closest_equivalent_angle(measured, reference, self.globals.resolutions.angular);
        (1, Some(angle))
    }

    /// The test of the resolutions of a satisfied query: `initialise_accuracies(p)` (0x63bce0), then `false` if the
    /// linear accuracy (g2 globals +88) is more than `linear`, if the relative tolerance (manager globals +104) is more
    /// than `linear / size`, or if `linear` is more than `size / 10`. The original then gives 0
    /// (`DCM_SS_INVALID_RESOLUTION`). A NaN compare gives `false` (`comisd` with `ja`), thus a NaN passes. O(n) in the
    /// nodes of the partition.
    ///
    /// The function uses the g2 globals of `p` (partition +2400). The box of `initialise_accuracies` reads the base
    /// point of each line with no cache in the unknown list, thus the callback `line_point` of a part child comes
    /// here, before the callbacks of the refresh (measured in the record of `x1_satisfied`).
    fn satisfied_resolutions(&mut self, p: Id<Partition>, linear: f64, size: f64) -> bool {
        self.use_g2(p);
        self.initialise_accuracies(p);
        self.send_frustum_reads();
        let invalid = self.globals.linear_accuracy > linear
            || self.globals.resolutions.relative > linear / size
            || linear > size / 10.0;
        !invalid
    }

    /// The refresh of a satisfied query: `DCM2_idimension_system::update_cache(e_status != 1, 1, 0, 15, null)` of the
    /// partition (0x6fb150), with the g2 globals of the partition. O(n) in the nodes of the partition.
    fn satisfied_refresh(&mut self, p: Id<Partition>) {
        self.use_g2(p);
        let full = self.partitions[p].e_status != 1;
        self.refresh_partition_with(p, full, 1, 15);
    }

    /// Run `measure` with the linear resolution `linear` and the angular resolution `linear / size` in the manager
    /// globals (+88 and +96), then put the two resolutions back. The result is 3 (`DCM_SS_SATISFIED`) for `true`, else
    /// 1 (`DCM_SS_NOT_SATISFIED`). O(1), plus the measure.
    fn with_resolutions(&mut self, linear: f64, size: f64, measure: impl FnOnce(&Self) -> bool) -> i32 {
        let kept = self.globals.resolutions;
        self.globals.resolutions.linear = linear;
        self.globals.resolutions.angular = linear / size;
        let satisfied = measure(self);
        self.globals.resolutions = kept;
        if satisfied { 3 } else { 1 }
    }

    /// `DCM2_idim_sys_manager::satisfied(d, linear, size)` (0x6faff0): a `DCM_satisfied_status`. Slot 168
    /// (`a_high_level_pgm_d_node`) of each d node of the port gives `false`. Then the partition gets
    /// `initialise_accuracies`, and the result is 0 (`DCM_SS_INVALID_RESOLUTION`) if the linear accuracy is more than
    /// `linear`, if the relative tolerance is more than `linear / size`, or if `linear` is more than `size / 10`. Else
    /// the partition gets the refresh `update_cache(e_status != 1, 1, 0, 15, null)`. Then the manager globals get the
    /// resolutions `linear` and `linear / size` (+88 and +96). `check_pattern` (0x6f7ff0, `System::check_pattern` in
    /// the module `model_satisfied`) gives the status of a PATTERNED d node. For a different d node, or a pattern with
    /// a value of the application, the result is slot 259 ([`Self::d_model_satisfied`]). O(n) in the nodes of the
    /// partition.
    ///
    /// # Panics
    ///
    /// For a circular pattern of a PATTERNED d node (`DCM2_pattern_g_and_ds::cv_circular`, 0x6f7560, task S.3), and
    /// for the panics of the measures of `check_pattern` and of [`Self::d_model_satisfied`].
    pub fn d_satisfied(&mut self, d: Id<DNode>, linear: f64, size: f64) -> i32 {
        let p = self.partition_of_d(d);
        if !self.satisfied_resolutions(p, linear, size) {
            return 0;
        }
        self.satisfied_refresh(p);
        let kept = self.globals.resolutions;
        self.globals.resolutions.linear = linear;
        self.globals.resolutions.angular = linear / size;
        let status = match self.check_pattern(d) {
            Some(status) => status,
            None => self.d_model_satisfied(d),
        };
        self.globals.resolutions = kept;
        self.send_frustum_reads();
        status
    }

    /// `DCM2_idim_sys_manager::satisfied(r, linear, size)` (0x6fb270): a `DCM_satisfied_status`. The resolution test
    /// and the refresh are the same as in [`Self::d_satisfied`]. Then an r node of the types 32 thru 34 (r node +236,
    /// `cmp eax, 2` with `jbe` at 0x6fb3dc) gives 2 (`DCM_SS_UNSUPPORTED_TYPE`). Else slot 107 (`satisfied(1, 0,
    /// false)`, the option has no effect) runs with `linear` and `linear / size` in the manager globals +88 and +96,
    /// and the result is 3 (`DCM_SS_SATISFIED`) or 1 (`DCM_SS_NOT_SATISFIED`). Refer to [`Self::r_node_satisfied`].
    /// O(n) in the nodes of the partition.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::r_node_satisfied`].
    pub fn r_satisfied(&mut self, r: Id<RNode>, linear: f64, size: f64) -> i32 {
        let p = self.partition_of_r(r);
        if !self.satisfied_resolutions(p, linear, size) {
            return 0;
        }
        self.satisfied_refresh(p);
        if (32..=34).contains(&self.r_nodes[r].kind.0) {
            return 2;
        }
        self.with_resolutions(linear, size, |s| s.r_node_satisfied(r))
    }

    /// `DCM2_idim_sys_manager::satisfied(e, linear, size)` (0x6fb480): as [`Self::r_satisfied`] with no test of the
    /// type. Slot 107 of the e node (0x45b5f0) tests only the option 2, thus the option 1 of the call is the option 0
    /// of [`Self::e_node_satisfied`]. O(n) in the nodes of the partition.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::e_node_satisfied`].
    pub fn e_satisfied(&mut self, e: Id<ENode>, linear: f64, size: f64) -> i32 {
        let p = self.partition_of_walked(Walked::E(e));
        if !self.satisfied_resolutions(p, linear, size) {
            return 0;
        }
        self.satisfied_refresh(p);
        self.with_resolutions(linear, size, |s| s.e_node_satisfied(e))
    }

    /// The test of the resolutions of `model_satisfied` (0x6fdd40): [`Self::satisfied_resolutions`] for each
    /// partition in the sequence of the manager list, until one fails. O(n) in the nodes.
    fn model_resolutions(&mut self, linear: f64, size: f64) -> bool {
        (self.partition_list.clone().into_iter()).all(|p| self.satisfied_resolutions(p, linear, size))
    }

    /// `DCM2_idim_sys_manager::model_satisfied(all, linear, size, true)` (0x6fdd40): a `DCM_satisfied_status`. The C
    /// function gives the last argument `true`, thus no frustum output is blocked. O(n) in the nodes.
    ///
    /// 1. Each partition in the sequence of the manager list gets the resolution test of [`Self::d_satisfied`], and
    ///    the result is 0 at the first failure.
    /// 2. A registered profile manager (manager globals +344) gets slot 52 with `true`, option 10275 (`FMS_FAST_QUIT`),
    ///    and the two resolutions. If it answers 1 with option 10275, its status 0 gives 0 and a status other than 3
    ///    gives 1. The answer 0 keeps the status 3.
    /// 3. Each partition gets the refresh of [`Self::d_satisfied`], then [`Self::check_model`]. With option 10275, a
    ///    failure in a partition stops the walk.
    /// 4. `DCM2_model_satisfied_data::ret` ([`Self::output_model_satisfied`]) sends the statuses of the failures and
    ///    gives the status of the library. The result is the first status of the sequence 0, 1, 4, 2, 5 that one of the
    ///    two statuses has, else 3. With option 10275, a result that is not 3 becomes 1.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::check_model`].
    pub fn model_satisfied(&mut self, all: bool, linear: f64, size: f64) -> i32 {
        use super::model_satisfied::{ModelSatisfiedData, SS_NOT_SATISFIED, SS_SATISFIED};
        if !self.model_resolutions(linear, size) {
            return 0;
        }
        let fast_quit = self.globals.options.flag(10_275);
        let mut pgm = SS_SATISFIED;
        if let Some(manager) = self.pgm.manager() {
            let (answered, status) = manager.model_satisfied(true, fast_quit, linear, size);
            if answered {
                pgm = status;
                if fast_quit && pgm == 0 {
                    return 0;
                }
                if fast_quit && pgm != SS_SATISFIED {
                    return SS_NOT_SATISFIED;
                }
            }
        }
        let mut data = ModelSatisfiedData::default();
        for p in self.partition_list.clone() {
            self.satisfied_refresh(p);
            self.check_model(p, all, linear, size, &mut data);
            if fast_quit && data.has_failures() {
                break;
            }
        }
        let library = self.output_model_satisfied(&data);
        // LABEL_30: the worse of the two statuses, in the sequence 0, 1, 4, 2, 5. Option 10275 makes each status
        // that is not 3 the status 1.
        let result = [0, SS_NOT_SATISFIED, 4, 2, 5]
            .into_iter()
            .find(|&k| pgm == k || library == k)
            .unwrap_or(SS_SATISFIED);
        if fast_quit && result != SS_SATISFIED {
            SS_NOT_SATISFIED
        } else {
            result
        }
    }

    /// `DCM2_idim_sys_manager::degree_of_singularity(&degree)` (0x697310): the degree and the `DCM_dos_status`, which
    /// also goes into the manager (+2508). Each partition gets `update_cache(true, 3, 0, 15, null)`. Then
    /// `model_satisfied(true, L, L / A, false)` runs. If it does not give 3, the status is 1
    /// (`DCM_DOS_MODEL_NOT_SATISFIED`) and the degree is 0. O(n) in the nodes.
    ///
    /// The model check is `model_satisfied` with the last argument `false`: the partitions get no second refresh, and
    /// `DCM2_temp_block_frustum_output` (mode 2) blocks the three satisfied status callbacks during the check. Each
    /// partition gets [`Self::check_model`] with `all` true. Then `ret` walks the stacks of the failures, and the
    /// blocker drops each status (`output_model_satisfied_with`). Measured with gdb in 14 CAD models (the seeds 3038,
    /// 2633, 3995, 2085, 594, 5320, 5942, 4367, 3818, 2739, 2204, 3884, 1710, and 841 of the size 30): only the codes
    /// 19 thru 21 come to `block_call` (0x55bed0), and the original sends no callback after the check.
    ///
    /// If the check gives 3, each partition of the manager list gets `set_solving_mode(1)` and
    /// [`Self::degree_of_singularity_after_evaluate`], and the degree is the sum of their results. The status is then
    /// 0 ([`DOS_SUCCEEDED`]).
    ///
    /// # Panics
    ///
    /// Where [`Self::check_model`] or [`Self::degree_of_singularity_after_evaluate`] panics.
    pub fn degree_of_singularity(&mut self) -> (i32, i32) {
        use super::model_satisfied::{ModelSatisfiedData, SS_SATISFIED};
        for p in self.partition_list.clone() {
            self.use_g2(p);
            self.refresh_partition_with(p, true, 3, 15);
        }
        let r = self.globals.resolutions;
        let (linear, size) = (r.linear, r.linear / r.angular);
        if self.model_resolutions(linear, size) {
            let fast_quit = self.globals.options.flag(10_275);
            let mut data = ModelSatisfiedData::default();
            for p in self.partition_list.clone() {
                // Each geometry of the original reads the g2 globals of its own partition (for example the linear
                // accuracy Lg of `NR2_solved_low` in the relax of an equal derivative). In the wide model 18939, the
                // relax of the check of the first of two partitions gives the status 3 in the original (`gdb` at
                // 0x7832b5), and only the Lg of that partition gives this status.
                self.use_g2(p);
                self.check_model(p, true, linear, size, &mut data);
                if fast_quit && data.has_failures() {
                    break;
                }
            }
            if self.output_model_satisfied_with(&data, true) != SS_SATISFIED {
                self.send_frustum_reads();
                self.dos_status = 1;
                return (self.dos_status, 0);
            }
            let mut degree = 0;
            for p in self.partition_list.clone() {
                self.use_g2(p);
                self.set_solving_mode(p, 1);
                degree = i32::wrapping_add(degree, self.degree_of_singularity_after_evaluate(p));
            }
            self.send_frustum_reads();
            self.dos_status = DOS_SUCCEEDED;
            return (self.dos_status, degree);
        }
        self.dos_status = 1;
        (self.dos_status, 0)
    }

    /// `DCM2_idim_sys_manager::freeze(g)` (0x6930c0): freeze a free or fixed geometry, or release a frozen geometry.
    /// O(n) in the nodes of the partition.
    ///
    /// 1. If the node is fixed (+140 is 0), the partition of the node and the partition of each part child go on the
    ///    repartition stack.
    /// 2. `DCM2_idimension_system::freeze` (0x6413c0): `reset(true)` of the partition, then slot 91 of the node,
    ///    `DCM2_g_node::freeze(false)` (0x5e6240). The node keeps its status (slot 97) and its under-defined bits
    ///    (+508) as the old values. A frozen node becomes free and gets the status 16 (slot 29), and a different node
    ///    becomes frozen. Slot 93 (`update_unmovable_status`) changes nothing for a partition list. The under-defined
    ///    bits become 0 and the status is slot 97 again. A node that is not a system node (slot 55) sends `g_status`
    ///    and `new_underdefined_status` on a change.
    /// 3. The re-evaluate checker (+2184) and the dynamic evaluate checker (+2192) go.
    ///
    /// The manager function has no test of the geometry type, as the fix (0x692e70) has. Only `DCM2_t_node` overrides
    /// slot 91 (0xb033c0), and the port makes no t node.
    pub fn freeze(&mut self, g: Id<GNode>) {
        let p = self.partition_of(g);
        if self.g_nodes[g].fixed == FixedState::FIXED {
            self.set_requires_partitioning(p);
            for child in self.g_nodes[g].part_children.clone() {
                let q = self.partition_of(child);
                self.set_requires_partitioning(q);
            }
        }
        self.reset(p, true);
        let before = self.dcm_status(g);
        let node = &mut self.g_nodes[g];
        node.previous_status[1] = before;
        node.previous_underdefined[1] = node.underdefined;
        let release = node.fixed == FixedState::FROZEN;
        node.fixed = if release { FixedState::FREE } else { FixedState::FROZEN };
        if release {
            self.set_g_status(g, UNKNOWN_STATUS);
        }
        let after = self.dcm_status(g);
        let node = &mut self.g_nodes[g];
        node.underdefined = 0;
        node.status = after;
        if !self.system_node(g) {
            let node = &self.g_nodes[g];
            let (old_status, old_under) = (node.previous_status[1], node.previous_underdefined[1]);
            let ag = self.geometries[node.geometry].app;
            self.change_status(old_status, after, ag);
            self.change_underdefined_status(old_under, 0, ag);
            let node = &mut self.g_nodes[g];
            node.previous_status[1] = after;
            node.previous_underdefined[1] = 0;
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `dimension_system::erase_all()` (0x39c890): erase each node with its `erased_node` callback, and keep the
    /// empty system. O(n) in the nodes and the partitions.
    ///
    /// 1. Slot 13 of the manager, `reset(false, false)` (0x689710): [`Self::reset_manager`].
    /// 2. The globals byte +25 becomes 1 during the next step. The original does nothing in a call of
    ///    `DCM_erase_all` from a callback of this step, and the port has no such call.
    /// 3. Slot 2 of the manager, `re_initialise(false)` (0x689a90): `merge_all(null)` (0x6a7540), then
    ///    `DCM2_idimension_system::erase_all` (0x630fb0) of the main partition. Then the stack at the manager +1088
    ///    becomes empty. The port does not keep that stack. The repartition stack (+1128) has no partition after
    ///    `merge_all`, because `safe_delete` takes each partition out of it.
    pub fn erase_all_nodes(&mut self) {
        self.reset_manager(false, false);
        self.merge_all();
        self.erase_all();
    }

    /// `DCM2_idim_sys_manager::underdefined_status(g)` (0x692a10): `DCM2_idimension_system::underdefined_status`
    /// (0x6314d0) gives the under-defined bit set of the node (+508), and 0 for −1. A variable has the same field.
    /// O(1).
    #[must_use]
    pub fn underdefined_status(&self, g: Id<GNode>) -> i32 {
        match self.g_nodes[g].underdefined {
            -1 => 0,
            bits => bits,
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with two points and a distance between them.
    fn system() -> (System<TestApp>, [Id<GNode>; 2], Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let d = s.add_d(AppPtr::from_addr(3), g[0], g[1]).expect("a distance");
        s.app.take_log();
        (s, g, d)
    }

    #[test]
    fn the_singular_lists_give_the_status_of_the_constructor_and_no_node() {
        let (s, _, _) = system();
        for list in [
            s.list_singular_d_nodes(8),
            s.list_singular_r_nodes(8),
            s.list_singular_e_nodes(8),
        ] {
            assert_eq!(list.status, DOS_UNKNOWN);
            assert_eq!(list.walk, Walk::default());
        }
    }

    #[test]
    fn a_singular_list_after_a_degree_of_singularity_gives_no_node() {
        let (mut s, _, _) = system();
        assert_eq!(s.degree_of_singularity(), (DOS_SUCCEEDED, 0));
        let list = s.list_singular_r_nodes(8);
        assert_eq!((list.status, list.walk), (DOS_SUCCEEDED, Walk::default()));
    }

    #[test]
    fn a_reset_system_is_not_evaluated() {
        let (mut s, _, _) = system();
        assert_eq!(s.is_evaluated(), 2);
        let main = s.main;
        s.partitions[main].last_command = 1;
        assert_eq!(s.is_evaluated(), 0);
    }

    #[test]
    fn a_distance_has_no_measured_value_and_no_winding_angle() {
        let (mut s, g, d) = system();
        assert_eq!(s.measured_value(d), (0, None));
        assert_eq!(s.enquire_winding_angle(d), (0, None));
        assert_eq!(s.underdefined_status(g[0]), 0);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_radius_is_satisfied_with_valid_resolutions_only() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([3.0, 5.0], 1.5));
        app.dimensions.insert(2, (DType::Radius, 1.5));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(2), g).expect("a radius");
        let kept = s.globals.resolutions;
        assert_eq!(s.r_satisfied(r, 0.0, 1000.0), 0);
        assert_eq!(s.r_satisfied(r, 1.0e-6, 1.0e-6), 0);
        assert_eq!(s.r_satisfied(r, 1.0e-6, 1000.0), 3);
        assert_eq!(s.globals.resolutions, kept);
        // The refresh of the query reads the value of the application again.
        s.app.dimensions.insert(2, (DType::Radius, 1.7));
        assert_eq!(s.r_satisfied(r, 1.0e-6, 1000.0), 1);
    }

    #[test]
    fn an_equation_is_satisfied_with_valid_resolutions_only() {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        app.equations.insert(5, (0, 1.0));
        app.coefficients.insert(6, 1.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        let v = s.add_vd(AppPtr::from_addr(4), d);
        let e = s.add_e(AppPtr::from_addr(5)).expect("an equation");
        s.add_v_to_e(AppPtr::from_addr(6), e, v);
        assert_eq!(s.e_satisfied(e, 0.0, 1000.0), 0);
        // The residual of 1.0 · 5.0 and the constant 1.0 is not 0.
        assert_eq!(s.e_satisfied(e, 1.0e-6, 1000.0), 1);
        assert_eq!(s.globals.resolutions.linear, 1.0e-8);
    }

    #[test]
    fn a_satisfied_query_with_an_invalid_resolution_gives_0() {
        let (mut s, _, d) = system();
        assert_eq!(s.d_satisfied(d, 0.0, 1000.0), 0);
        assert_eq!(s.model_satisfied(true, 1.0, 1.0), 0);
    }

    #[test]
    fn a_satisfied_query_of_a_d_node_measures_the_distance_after_the_refresh() {
        let (mut s, _, d) = system();
        assert_eq!(s.d_satisfied(d, 1.0e-6, 1000.0), 3);
        assert_eq!(s.model_satisfied(false, 1.0e-6, 1000.0), 3);
        // The refresh of the query reads the value of the application again.
        s.app.dimensions.insert(3, (DType::Distance, 5.5));
        assert_eq!(s.d_satisfied(d, 1.0e-6, 1000.0), 1);
        assert_eq!(s.model_satisfied(true, 1.0e-6, 1000.0), 1);
        assert_eq!(s.globals.resolutions.linear, 1.0e-8);
    }

    #[test]
    fn a_degree_of_singularity_of_a_satisfied_model_succeeds() {
        let (mut s, _, _) = system();
        assert_eq!(s.degree_of_singularity(), (DOS_SUCCEEDED, 0));
        assert_eq!(s.dos_status, DOS_SUCCEEDED);
    }

    #[test]
    fn a_degree_of_singularity_of_a_model_that_is_not_satisfied_sends_no_satisfied_status() {
        let (mut s, _, _) = system();
        s.app.dimensions.insert(3, (DType::Distance, 5.5));
        assert_eq!(s.degree_of_singularity(), (1, 0));
        assert_eq!(s.dos_status, 1);
        let log = s.app.take_log();
        assert!(
            !log.iter().any(|call| call.starts_with("d_satisfied_status")),
            "{log:?}"
        );
        // A query with no blocker sends the status.
        assert_eq!(s.model_satisfied(true, 1.0e-6, 1000.0), 1);
        assert!(s.app.take_log().contains(&"d_satisfied_status(1, 3)".to_owned()));
    }

    #[test]
    fn a_freeze_freezes_a_free_node_and_releases_a_frozen_node() {
        let (mut s, g, _) = system();
        s.freeze(g[0]);
        assert_eq!(s.g_nodes[g[0]].fixed, FixedState::FROZEN);
        assert_eq!(s.g_nodes[g[0]].underdefined, 0);
        s.freeze(g[0]);
        assert_eq!(s.g_nodes[g[0]].fixed, FixedState::FREE);
        s.fix(g[1]);
        s.freeze(g[1]);
        assert_eq!(s.g_nodes[g[1]].fixed, FixedState::FROZEN);
    }

    #[test]
    fn an_erase_of_all_nodes_keeps_an_empty_system() {
        let (mut s, _, _) = system();
        s.erase_all_nodes();
        assert!(s.g_nodes.iter().next().is_none());
        assert!(s.d_nodes.iter().next().is_none());
        assert_eq!(s.app.take_log().len(), 3);
        assert!(s.add_g(AppPtr::from_addr(1)).is_some());
    }

    #[test]
    fn the_underdefined_status_is_the_bit_set_of_the_node() {
        let (mut s, g, _) = system();
        s.g_nodes[g[1]].underdefined = 6;
        assert_eq!(s.underdefined_status(g[1]), 6);
    }
}
