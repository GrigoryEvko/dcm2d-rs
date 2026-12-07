//! The undo of a solve (task K.4): `DCM2_idim_sys_manager::undo_evaluation` (0x69b740) and the partition functions
//! `undo_evaluation` (0x641a40), `undo` (0x641830), and `undo_to_last_step` (0x437c10) (notes section 27.5).
//!
//! A solve writes its movement of a geometry into slot 0, and `reset_for_compute` in the state 4 writes the inverse of
//! the old slot 0 into slot 1. The undo to the initial state inverts the slot of the state 1 (slot 0), and the output
//! in the state 1 then sends the inverse of the full movement. The undo to the previous state writes the inverse of
//! slot 1 into slot 0 and the inverse of slot 0 into slot 1. The output in the state 4 then sends the inverse of the
//! last step. The statuses go back in the same two ways: `toggle_status` and `toggle_to_inter_status`.

use dcm_frustum::app::Application;
use dcm_types::enums::UndoMode;

use super::edit::status_slot;
use super::nodes::{DNode, GNode};
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::ApplyState;
use crate::options::keys;

/// The mask of the type bits of the geometries that `DCM2_g_node_data::invert_transform` (0x5de3c0) and
/// `invert_transform_last_step` (0x5de3f0) do not change (geometry +28).
const NOT_INVERTED: u32 = 0xA70_3800;

/// The mask of `update_cache` in `update_cache_if_required` (0x69a600): all four parts of the refresh.
const FULL_MASK: u32 = 15;

impl ManagerCall {
    /// `undo_evaluation_internal`
    pub const UNDO_EVALUATION: Self = Self(6);
}

impl<F: Application> System<F> {
    /// `DCM_undo_evaluation(ds, mode)`: `dimension_system::undo_evaluation` (0x3aabc0) calls
    /// `DCM2_idim_sys_manager::undo_evaluation(mode, true)` (0x69b740). The virtual `allowed_to_undo` of the base
    /// class is true, thus the manager calls [`Self::undo_evaluation_internal`] with the output. The timer gives no
    /// callback. O(n) in the partitions and the nodes.
    pub fn undo_evaluation(&mut self, mode: UndoMode) {
        self.assert_no_frustum_reads();
        self.pgm_solve_test(crate::pgm::Solve::UndoEvaluation);
        self.undo_evaluation_internal(mode, true);
        self.send_frustum_reads();
    }

    /// `DCM2_idim_sys_manager::undo_evaluation_internal(0, null, mode, output, false)` (0x69b440). O(n) in the
    /// partitions and the nodes.
    ///
    /// 1. The stack: each partition of the list with [`Self::needs_undo`], pushed from the head. Thus the walk is the
    ///    opposite of the list order. With no partition, the function stops here, and the checkers stay.
    /// 2. `update_cache_if_required(stack, 6)` (0x69a600): the refresh with the call 6 and the mask 15, only if option
    ///    1038200 (`FVTK_FRUSTUM_MODE`) is off. The slot `configured` of the manager is the base function.
    /// 3. [`Self::undo_partition`] for each partition, with the g2 globals of the partition and the argument (option
    ///    1038200 != 1).
    /// 4. With `output`: [`Self::output_data`].
    /// 5. The re-evaluate checker (+2184) and the dynamic evaluate checker (+2192) go.
    pub fn undo_evaluation_internal(&mut self, mode: UndoMode, output: bool) {
        self.undo_evaluation_listed(None, mode, output);
    }

    /// `DCM_undo_evaluation_partitions(ds, n, partitions, mode)` (0x39add0): `dimension_system::undo_evaluation_partitions`
    /// (0x3aad90) calls `DCM2_idim_sys_manager::undo_evaluation_partitions(n, partitions, mode, true)` (0x69b7c0), which
    /// calls `undo_evaluation_internal(n, partitions, mode, true, true)` (0x69b440). The timer gives no callback.
    ///
    /// A partition list with at least one node gives the stack of [`Self::active_partitions`] with the undo test, thus
    /// only the partitions of the list that [`Self::needs_undo`] (and the partitions of their part children). An empty
    /// list gives the stack of [`Self::undo_evaluation`]. The list changes only the stack, thus a system with variables
    /// and equations takes the steps of [`Self::undo_evaluation`]. O(n) in the partitions and the nodes.
    pub fn undo_evaluation_partitions(&mut self, partitions: &[Id<GNode>], mode: UndoMode) {
        self.assert_no_frustum_reads();
        self.undo_evaluation_listed(Some(partitions), mode, true);
        self.send_frustum_reads();
    }

    /// `undo_evaluation_internal(n, partitions, mode, output, a5)` (0x69b440), with `partitions` `Some` for `a5`.
    /// Refer to [`Self::undo_evaluation_internal`]. O(n) in the partitions and the nodes.
    fn undo_evaluation_listed(&mut self, partitions: Option<&[Id<GNode>]>, mode: UndoMode, output: bool) {
        let stack: Vec<Id<Partition>> = match partitions {
            Some(listed) if !listed.is_empty() => self.active_partitions(listed, false, mode),
            _ => self
                .partition_list
                .iter()
                .rev()
                .copied()
                .filter(|&p| self.needs_undo(p, mode))
                .collect(),
        };
        if stack.is_empty() {
            return;
        }
        let frustum = self.globals.options.flag(keys::VTK_FRUSTUM_MODE);
        if !frustum {
            self.update_cache(&stack, ManagerCall::UNDO_EVALUATION, FULL_MASK);
        }
        for &p in &stack {
            self.use_g2(p);
            self.undo_partition(p, mode, !frustum);
        }
        if output {
            self.output_data(&stack);
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `DCM2_idimension_system::needs_undo(mode)` (0x636380): `true` for the undo to the initial state, and for the
    /// undo to the previous state only if `e_status` is not 2.
    #[must_use]
    pub fn needs_undo(&self, p: Id<Partition>, mode: UndoMode) -> bool {
        mode != UndoMode::Previous || self.partitions[p].e_status != 2
    }

    /// `DCM2_idimension_system::undo_evaluation(mode, regenerate)` (0x641a40). O(n) in the nodes.
    ///
    /// - To the previous state: [`Self::undo_to_last_step`], the selector (+2820) 1, and the undo position (+2796)
    ///   changes 1 to 2, and 0 or 2 to 1.
    /// - To the initial state: [`Self::undo_to_initial`], the selector 0, and the undo position changes 0 to 1, and
    ///   1 or 2 to 0.
    ///
    /// With `regenerate`, after each mode (also a mode that is not a value of the enum),
    /// `regenerate_all_splines_and_conics(true, true)` (0x636040), and `regenerate_parametrics` on the unknown, the
    /// resolved, and the unresolved list if the global data +20 is not 0 ([`Self::regenerate_parametrics`]). The byte
    /// +2533 is 0 during the regeneration and 1 after it, and the port does not keep the byte: only the dependee solver
    /// of `DCM2_g_node_data::apply_shape_change` (0x5dee00) reads it, and the port has no dependee solver. `gdb`
    /// measured the CAD model of the seed 58: in
    /// `DCM_undo_evaluation`, `regenerate_all_splines_and_conics` gives `DCM_spline_changed` through
    /// `apply_external_shape_change` and `output_changed_spline`. With the last command 4 or 7 (`move_and_evaluate`
    /// and the transform variants) and the option 1000520 (`FM_AND_E_RESHAPE_UNDO`, 0 by default),
    /// `undo_spline_and_conic_shape_changes` (0x62e7a0) runs on the resolved and the unresolved list. Last, the byte
    /// +2785 becomes 0.
    ///
    /// # Panics
    ///
    /// For the stops of the regenerate of a spline and of a parametric curve, and for a spline in the resolved or the
    /// unresolved list of `undo_spline_and_conic_shape_changes` (task B.3).
    pub fn undo_partition(&mut self, p: Id<Partition>, mode: UndoMode, regenerate: bool) {
        match mode {
            UndoMode::Previous => {
                self.undo_to_last_step(p);
                let q = &mut self.partitions[p];
                q.selector = true;
                q.undo_position = match q.undo_position {
                    1 => 2,
                    0 | 2 => 1,
                    other => other,
                };
            }
            UndoMode::Initial => {
                self.undo_to_initial(p);
                let q = &mut self.partitions[p];
                q.selector = false;
                q.undo_position = match q.undo_position {
                    0 => 1,
                    1 | 2 => 0,
                    other => other,
                };
            }
            // A different value of the C enum skips the two undo functions (0x641a40, LABEL_5).
            _ => {}
        }
        if regenerate {
            let _ = self.regenerate_all_splines_and_conics(p, true, true);
            if self.partitions[p].global_data.parametrics != 0 {
                let q = &self.partitions[p];
                for list in [q.unknown, q.resolved, q.unresolved] {
                    self.regenerate_parametrics(list, 0);
                }
            }
        }
        let q = &self.partitions[p];
        if matches!(q.last_command, 4 | 7) && self.globals.options.flag(keys::M_AND_E_RESHAPE_UNDO) {
            for list in [q.resolved, q.unresolved] {
                self.undo_spline_and_conic_shape_changes(list);
            }
        }
        self.partitions[p].solved_statuses_set = false;
    }

    /// `undo_spline_and_conic_shape_changes(list)` (0x62e7a0) of the resolved or the unresolved list, from the head.
    /// O(n) in the list.
    ///
    /// Only a spline (the type 5) that is its own node of slot 62 and is not a system node (slot 55 with 0) acts: with
    /// its spline data (+392), `DCM2_spline_g_node_data::undo_all_spline_data` (0x994a20), then
    /// `DCM2_geometry::zero_transform(true)` and `DCM2_gm_apply_shape_change` in a shape change callout. The conic
    /// branch of the function follows the test of the type 5, thus it never acts. Each other node changes nothing.
    ///
    /// # Panics
    ///
    /// For a spline in the list: the undo of the spline data comes with task B.3.
    fn undo_spline_and_conic_shape_changes(&self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            assert!(
                self.geometry(g).kind != crate::model::kinds::GeometryKind::SPLINE,
                "DCM2_spline_g_node_data::undo_all_spline_data (0x994a20) of undo_spline_and_conic_shape_changes \
                 (0x62e7a0) comes with task B.3"
            );
        }
    }

    /// `DCM2_idimension_system::undo()` (0x641830): the undo to the initial state. O(n) in the nodes.
    ///
    /// 1. The apply-transforms state 1, then [`Self::undo_inversions_to_previous`].
    /// 2. If `e_status` is not 1, 2, or 3: `reset(P, true)` ([`Self::reset`]), [`Self::invert_transforms`] on the
    ///    unknown list only, and [`Self::toggle_status`]. `e_status` does not change.
    /// 3. Else: [`Self::invert_transforms`] on the unknown, the resolved, and the unresolved list, and
    ///    [`Self::toggle_status`]. Then, if `e_status` was 2, `e_status` gets the last `e_status`, the last `e_status`
    ///    becomes 2, the bytes +2805 and +2806 become 1, and the manager byte +1120 becomes 0. Else the last `e_status`
    ///    gets `e_status`, and `e_status` becomes 2.
    ///
    /// In the two cases, [`Self::undo_help_points`] on the dimension list and on the system dimension list comes
    /// after the inverses and before [`Self::toggle_status`] (decompiled lines 28, 29, 46, and 47).
    pub fn undo_to_initial(&mut self, p: Id<Partition>) {
        self.globals.apply_state = ApplyState(1);
        self.undo_inversions_to_previous(p);
        let e_status = self.partitions[p].e_status;
        if !(1..=3).contains(&e_status) {
            self.reset(p, true);
            let unknown = self.partitions[p].unknown;
            self.invert_transforms(unknown);
            assert!(
                !self.has_help_objects(p),
                "the undo of the help points in the first case of DCM2_idimension_system::undo (0x641830, after \
                 reset) is not measured: task K.4"
            );
            self.undo_partition_help_points(p, false);
            self.toggle_status(p);
            return;
        }
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.invert_transforms(list);
        }
        self.undo_partition_help_points(p, false);
        self.toggle_status(p);
        let q = &mut self.partitions[p];
        if e_status == 2 {
            q.e_status = q.last_e_status;
            q.last_e_status = 2;
            q.stale = true;
            q.evaluated = true;
            self.second_jiggle_starts_set = false;
        } else {
            q.last_e_status = e_status;
            q.e_status = 2;
        }
    }

    /// `DCM2_idimension_system::undo_to_last_step()` (0x437c10): the undo to the previous state. O(n) in the nodes.
    ///
    /// The apply-transforms state 4 (`mov esi, 4` at 0x437c12), [`Self::invert_transforms_last_step`] on the unknown,
    /// the resolved, and the unresolved list, [`Self::undo_help_points`] with `last_step` on the dimension list and on
    /// the system dimension list, and [`Self::toggle_to_inter_status`]. Then [`Self::undo_inversions_to_inter`] and
    /// `set_e_status`: 1 if `e_status` is 3, with the bytes +2805 and +2806 = 1 and the manager byte +1120 = 0. Else 3.
    pub fn undo_to_last_step(&mut self, p: Id<Partition>) {
        self.globals.apply_state = ApplyState(4);
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.invert_transforms_last_step(list);
        }
        self.undo_partition_help_points(p, true);
        self.toggle_to_inter_status(p);
        self.undo_inversions_to_inter(p);
        let q = &mut self.partitions[p];
        if q.e_status == 3 {
            q.e_status = 1;
            q.stale = true;
            q.evaluated = true;
            self.second_jiggle_starts_set = false;
        } else {
            q.e_status = 3;
        }
    }

    /// Return `true` if a d node of the dimension list or of the system dimension list of `p` has a help vector or a
    /// help parameter at an end. O(d).
    fn has_help_objects(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        [q.dimensions, q.system_dimensions].into_iter().any(|list| {
            nodes_of(&self.d_nodes, &self.d_lists, list).into_iter().any(|d| {
                let data = &self.d_nodes[d].data;
                data.vectors.iter().any(Option::is_some) || data.parameters.iter().any(Option::is_some)
            })
        })
    }

    /// [`Self::undo_help_points`] on the dimension list (+104) and then on the system dimension list (+144) of `p`.
    /// O(d).
    fn undo_partition_help_points(&mut self, p: Id<Partition>, last_step: bool) {
        let q = &self.partitions[p];
        let (dimensions, system) = (q.dimensions, q.system_dimensions);
        self.undo_help_points(dimensions, last_step);
        self.undo_help_points(system, last_step);
    }

    /// `DCM2_d_node_list::undo_help_points(globals)` (0x72fd40), or with `last_step`
    /// `DCM2_d_node_list::undo_help_points_last_step(globals)` (0x72fdb0), on one list, from the head. O(d).
    ///
    /// Each d node calls slot 199 (`DCM2_d_node::undo_help_points`, 0x3ff090) or slot 200 (0x3ff0b0). Slot 40 gives
    /// the dimension data (only `DCM2_t_d_node` has its own slot 40, and the port has no t node), and
    /// `DCM2_dimension_data::undo` (0x386190) or `undo_to_last_step` (0x3861c0) acts on the end +32 and then on the end
    /// +40: [`crate::model::help_vector::VectorEnd::undo`] or [`crate::model::help_parameter::ParameterEnd::undo`]
    /// (or the `undo_to_last_step` forms) in the apply-transforms state. An end with no help object does not change.
    /// The flag of the list (`DCM2_auto_reset_flag`) has no reader in the base slot.
    ///
    /// Measured: the 13 CAD models of the generator (size 30) that a help vector undo makes agree (the seeds 1981,
    /// 3126, 3702, 5411, 5850, 7773, 9234, 11488, 11556, 14474, 14687, 16345, and 17216) give bit-equal logs after
    /// help vector undos in the state 1 of [`Self::undo_to_initial`] (its second case) and in the state 4 of
    /// [`Self::undo_to_last_step`]. These models have no help parameter.
    ///
    /// An end with a help parameter uses [`crate::model::help_parameter::ParameterEnd::undo`] or
    /// [`crate::model::help_parameter::ParameterEnd::undo_to_last_step`].
    ///
    /// # Panics
    ///
    /// For an end with a help point that is not a help vector or a help parameter (task K.4).
    pub fn undo_help_points(&mut self, list: Id<NodeList<DNode>>, last_step: bool) {
        let state = self.globals.apply_state;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let data = &mut self.d_nodes[d].data;
            for end in 0..2 {
                if let Some(vector) = data.vectors[end].as_mut() {
                    if last_step {
                        vector.undo_to_last_step(state);
                    } else {
                        vector.undo(state);
                    }
                } else if let Some(parameter) = data.parameters[end].as_mut() {
                    if last_step {
                        parameter.undo_to_last_step(state);
                    } else {
                        parameter.undo(state);
                    }
                } else {
                    assert!(
                        !data.help_points[end],
                        "the undo of a help point that is not a help vector or a help parameter in \
                         DCM2_dimension_data::undo (0x386190) comes with task K.4"
                    );
                }
            }
        }
    }

    /// `DCM2_g_node_list::invert_transform()` (0x728b40) on one list, from the head: for each geometry with no type
    /// bit of 0xA703800, `DCM2_geometry::invert_transform` (0x5b1b00) writes the inverse of the slot of the state
    /// (`inverse` with the relative tolerance of the manager globals +104) into that slot. After each node, the
    /// function walks the member list of the node (slot 26) in the same way ([`Self::g_list_tree`]): the members of a
    /// set get their inverse after the set (api 65: the undo to the initial state of a bi-scalable set). O(n) in the
    /// nodes and the members.
    ///
    /// Slot 211 of a variable g node is `DCM2_variable_g_node::invert_transform` (0xb7e1f0): slot 22 of its scalar
    /// freedom ([`crate::model::scalar_freedom::invert_transform`]), with no test of the type bits. The node data of a
    /// spline adds the steps of [`Self::spline_invert_transform`] after the base function, and the node data of a
    /// conic the steps of [`Self::conic_invert_transform`].
    pub fn invert_transforms(&mut self, list: Id<NodeList<GNode>>) {
        for g in self.g_list_tree(list) {
            if self.is_variable_g(g) {
                let state = self.globals.apply_state;
                crate::model::scalar_freedom::invert_transform(self.variable_g_transforms_mut(g).0, state);
                continue;
            }
            self.invert_one_transform(g);
        }
    }

    /// Slot 19 of the node data of the geometry g node `g` (`DCM2_g_node_data::invert_transform`, 0x5de3c0): with no
    /// type bit of 0xA703800, `DCM2_geometry::invert_transform` (0x5b1b00) writes the inverse of the slot of the state
    /// (`inverse` with the relative tolerance of the manager globals +104) into that slot. The node data of a spline
    /// adds the steps of [`Self::spline_invert_transform`], and the node data of a conic the steps of
    /// [`Self::conic_invert_transform`]. O(1), plus the spline or the conic.
    pub fn invert_one_transform(&mut self, g: Id<GNode>) {
        let k = self.globals.apply_state.slot();
        let epsilon = self.globals.resolutions.relative;
        let geometry = self.geometry_mut(g);
        if geometry.type_bit & NOT_INVERTED == 0 {
            let inverse = geometry.slots.slots[k].inverse(epsilon);
            geometry.slots.slots[k].copy_from(&inverse);
        }
        match self.geometry(g).kind {
            crate::model::kinds::GeometryKind::SPLINE => self.spline_invert_transform(g, false),
            crate::model::kinds::GeometryKind::CONIC => self.conic_invert_transform(g, false),
            _ => {}
        }
    }

    /// `DCM2_g_node_list::invert_transform_last_step()` (0x728ed0) on one list, from the head: for each geometry with
    /// no type bit of 0xA703800, `DCM2_geometry::invert_transform_last_step` (0x5b2340). After each node, the function
    /// walks the member list of the node (slot 26) in the same way ([`Self::g_list_tree`]). O(n) in the nodes and the
    /// members.
    ///
    /// The two inverses come first: I0 = inverse(slot 0) and I1 = inverse(slot 1), with the relative tolerance. Then
    /// slot 0 = I1 and slot 1 = I0. If the rigid concatenation (+336) exists, it exchanges its value with its copy
    /// (+344). A copy that does not exist starts as a new identity.
    ///
    /// Slot 212 of a variable g node is `DCM2_variable_g_node::invert_transform_last_step` (0xb7e200): slot 23 of its
    /// scalar freedom ([`crate::model::scalar_freedom::invert_transform_last_step`]). The node data of a spline adds
    /// the steps of [`Self::spline_invert_transform`] after the base function, and the node data of a conic the steps
    /// of [`Self::conic_invert_transform`].
    pub fn invert_transforms_last_step(&mut self, list: Id<NodeList<GNode>>) {
        let epsilon = self.globals.resolutions.relative;
        for g in self.g_list_tree(list) {
            if self.is_variable_g(g) {
                let state = self.globals.apply_state;
                crate::model::scalar_freedom::invert_transform_last_step(self.variable_g_transforms_mut(g).0, state);
                continue;
            }
            let geometry = self.geometry_mut(g);
            if geometry.type_bit & NOT_INVERTED == 0 {
                let slots = &mut geometry.slots;
                let i0 = slots.slots[0].inverse(epsilon);
                let i1 = slots.slots[1].inverse(epsilon);
                slots.slots[0].copy_from(&i1);
                slots.slots[1].copy_from(&i0);
                if let Some(rigid) = slots.rigid.as_mut() {
                    let copy = slots
                        .rigid_copy
                        .get_or_insert(crate::model::transform::Transform2d::IDENTITY);
                    let mut old = crate::model::transform::Transform2d::IDENTITY;
                    old.copy_from(rigid);
                    rigid.copy_from(copy);
                    copy.copy_from(&old);
                }
            }
            match self.geometry(g).kind {
                crate::model::kinds::GeometryKind::SPLINE => self.spline_invert_transform(g, true),
                crate::model::kinds::GeometryKind::CONIC => self.conic_invert_transform(g, true),
                _ => {}
            }
        }
    }

    /// `DCM2_idimension_system::toggle_status()` (0x638160): `toggle_status` on the unresolved, the resolved, and the
    /// unknown list (0x72a7d0), on the dimension list and the system dimension list (0x72df90), and on the radius list
    /// and the system radius list (+152) of a radius drag (0x72eda0), and on the e node list
    /// ([`Self::e_list_toggle_status`]). The system equation list and the high-level PGM list are empty in the port.
    /// O(n).
    pub fn toggle_status(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        let (unknown, resolved, unresolved, dimensions, system) =
            (q.unknown, q.resolved, q.unresolved, q.dimensions, q.system_dimensions);
        let (radii, system_radii) = (q.radii, q.system_radii);
        // `DCM2_g_node_list::toggle_status` (0x72a7d0) also walks the member list of a set, after the set.
        for list in [unresolved, resolved, unknown] {
            for g in self.g_list_tree(list) {
                self.g_toggle_status(g, 0);
            }
        }
        for list in [dimensions, system] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_toggle_status(d, 0);
            }
        }
        for radii in [radii, system_radii].into_iter().flatten() {
            let k = status_slot(self.globals.apply_state.0);
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                std::mem::swap(&mut node.s_status[k], &mut node.stored_status[0]);
                std::mem::swap(&mut node.status, &mut node.previous_status[1]);
            }
        }
        self.e_list_toggle_status(p, 0);
    }

    /// `DCM2_idimension_system::undo_inversions_to_previous()` (0x63c860): `DCM2_geometry::undo_inversion_flag_to_previous`
    /// (0x663780) on each geometry of the unknown, the resolved, and the unresolved list. For a circle (the type bits
    /// 0x404), bit 0 and bit 2 of +376 change places. O(n).
    pub fn undo_inversions_to_previous(&mut self, p: Id<Partition>) {
        self.swap_inversion_bits(p, 1);
    }

    /// `DCM2_idimension_system::undo_inversions_to_inter()` (0x63c820): `DCM2_geometry::undo_inversion_flag_to_inter`
    /// (0x663740) on each geometry of the unknown, the resolved, and the unresolved list. For a circle (the type bits
    /// 0x404), bit 1 and bit 2 of +376 change places. O(n).
    pub fn undo_inversions_to_inter(&mut self, p: Id<Partition>) {
        self.swap_inversion_bits(p, 2);
    }

    /// The exchange of the bit `bit` and bit 2 (the mask 4) of +376 of each circle of the three g lists, for
    /// [`Self::undo_inversions_to_previous`] and [`Self::undo_inversions_to_inter`]. O(n).
    fn swap_inversion_bits(&mut self, p: Id<Partition>, bit: u32) {
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let geometry = self.geometry_mut(g);
                if geometry.type_bit & 0x404 == 0 {
                    continue;
                }
                let flags = geometry.inversion_376;
                let mut new = if flags & bit == 0 { flags & !4 } else { flags | 4 };
                new = if flags & 4 == 0 { new & !bit } else { new | bit };
                geometry.inversion_376 = new;
            }
        }
    }

    /// `DCM2_idimension_system::toggle_to_inter_status()` (0x6381e0): `toggle_to_inter_status` on the unresolved, the
    /// resolved, and the unknown list (0x72a860), on the dimension list (0x72dfd0), on the radius list (0x72ede0), and
    /// on the e node list ([`Self::e_list_toggle_status`]). The system dimension list does not get it. O(n).
    pub fn toggle_to_inter_status(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        let (unknown, resolved, unresolved, dimensions, radii) =
            (q.unknown, q.resolved, q.unresolved, q.dimensions, q.radii);
        // `DCM2_g_node_list::toggle_to_inter_status` (0x72a860) also walks the member list of a set, after the set.
        for list in [unresolved, resolved, unknown] {
            for g in self.g_list_tree(list) {
                self.g_toggle_status(g, 1);
            }
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.d_toggle_status(d, 1);
        }
        if let Some(radii) = radii {
            let k = status_slot(self.globals.apply_state.0);
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                std::mem::swap(&mut node.s_status[k], &mut node.stored_status[1]);
                std::mem::swap(&mut node.status, &mut node.previous_status[0]);
            }
        }
        self.e_list_toggle_status(p, 1);
    }

    /// `DCM2_g_node_data::toggle_status()` (0x5de5a0) for `which` 0, and `toggle_to_inter_status()` (0x5de640) for
    /// `which` 1. O(1).
    ///
    /// The internal status of the state (`DCM2_s_node::status`, 0x9d6f90) and the stored status (+84 for 0, +88 for 1)
    /// change places with `set_status` (slot 29), only if they are different. Then, for 0, +496 changes places with
    /// +504, and +508 with +516. For 1, the rotation of the qwords +496 and +508 by 32 bits changes +496 with +500,
    /// and +508 with +512. Then the p nodes of the node toggle their statuses (refer to the body).
    ///
    /// The node data of a spline has its own two slots (`DCM2_spline_g_node_data::toggle_status`, 0x989460, and
    /// `toggle_to_inter_status`, 0x989560): before the base function, each condition of the list +344, from the head,
    /// gets `DCM2_ic_node::toggle_status` (0x6224b0, +204 changes places with +212) for 0, or
    /// `toggle_to_inter_status` (0x6224e0, the rotation of the qword +208 by 32 bits: +208 changes places with +212)
    /// for 1.
    fn g_toggle_status(&mut self, g: Id<GNode>, which: usize) {
        if let Some(spline) = self.geometry_mut(g).spline.as_deref_mut() {
            for c in &mut spline.conditions {
                std::mem::swap(&mut c.previous_statuses[which], &mut c.solve_status);
            }
        }
        let k = status_slot(self.globals.apply_state.0);
        let node = &mut self.g_nodes[g];
        if node.s_status[k] != node.stored_status[which] {
            std::mem::swap(&mut node.s_status[k], &mut node.stored_status[which]);
        }
        let previous = 1 - which;
        std::mem::swap(&mut node.status, &mut node.previous_status[previous]);
        std::mem::swap(&mut node.underdefined, &mut node.previous_underdefined[previous]);
        // Each p node of the list +184, from the head: `DCM2_p_node::toggle_status` (0x8533a0) for 0, and
        // `toggle_to_inter_status` (0x8533e0) for 1. The internal status of the state and the stored status (+84 or
        // +88) change places only if they are different. Then the rotation by 32 bits of the qword +252 (for 0) or
        // +256 (for 1): the status +256 changes places with +252 or with +260.
        for p in self.p_nodes_of_g(g) {
            let node = &mut self.p_nodes.nodes[p];
            if node.s_status[k] != node.stored_status[which] {
                std::mem::swap(&mut node.s_status[k], &mut node.stored_status[which]);
            }
            std::mem::swap(&mut node.status, &mut node.previous_status[which]);
        }
    }

    /// `DCM2_v_node::toggle_status()` (0xb860b0) for `which` 0, and `toggle_to_inter_status()` (0xb86100) for `which`
    /// 1, on a d node. O(1).
    ///
    /// The internal status of the state and the stored status (+84 for 0, +88 for 1) change places. Then, for 0, +216
    /// changes places with +224. For 1, +216 changes places with +220.
    fn d_toggle_status(&mut self, d: Id<DNode>, which: usize) {
        let k = status_slot(self.globals.apply_state.0);
        let node = &mut self.d_nodes[d];
        std::mem::swap(&mut node.s_status[k], &mut node.stored_status[which]);
        std::mem::swap(&mut node.status, &mut node.previous_status[1 - which]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::transform::Transform2d;
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, SolvingMode};

    /// Two points with a distance 5 and the fixed point 1, after one `re_evaluate`.
    fn solved() -> (System<TestApp>, [Id<GNode>; 2], Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 0.0]));
        app.dimensions.insert(101, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(101), g1, g2).expect("a distance");
        s.fix(g1);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        (s, [g1, g2], d)
    }

    #[test]
    fn needs_undo_skips_an_undone_partition_only_for_the_previous_state() {
        let (mut s, [g1, _], _) = solved();
        let p = s.partition_of(g1);
        assert!(s.needs_undo(p, UndoMode::Previous));
        s.partitions[p].e_status = 2;
        assert!(!s.needs_undo(p, UndoMode::Previous));
        assert!(s.needs_undo(p, UndoMode::Initial));
    }

    #[test]
    fn two_undos_to_the_initial_state_exchange_the_statuses_two_times() {
        let (mut s, [_, g2], d) = solved();
        let p = s.partition_of(g2);
        let (status, d_status) = (s.g_nodes[g2].status, s.d_nodes[d].status);
        s.undo_evaluation(UndoMode::Initial);
        let q = &s.partitions[p];
        assert_eq!(
            (q.e_status, q.last_e_status, q.selector, q.undo_position),
            (2, 1, false, 0)
        );
        // The public statuses go back to the statuses before the solve.
        assert_eq!((s.g_nodes[g2].status, s.g_nodes[g2].previous_status[1]), (0, status));
        assert_eq!((s.d_nodes[d].status, s.d_nodes[d].previous_status[1]), (0, d_status));
        let log = s.app.take_log();
        assert!(log.iter().any(|line| line.starts_with("transform(")), "{log:?}");
        // The second undo puts the solve back and marks the statuses stale.
        s.undo_evaluation(UndoMode::Initial);
        let q = &s.partitions[p];
        assert_eq!((q.e_status, q.last_e_status, q.stale, q.undo_position), (1, 2, true, 1));
        assert_eq!(s.g_nodes[g2].status, status);
    }

    #[test]
    fn the_undo_to_the_previous_state_exchanges_the_intermediate_statuses() {
        let (mut s, [_, g2], _) = solved();
        let p = s.partition_of(g2);
        s.g_nodes[g2].previous_status[0] = 7;
        s.g_nodes[g2].stored_status[1] = 3;
        let status = s.g_nodes[g2].status;
        s.undo_evaluation(UndoMode::Previous);
        let q = &s.partitions[p];
        assert_eq!((q.e_status, q.selector, q.undo_position), (3, true, 2));
        assert_eq!((s.g_nodes[g2].status, s.g_nodes[g2].previous_status[0]), (7, status));
        // The state 4 selects the status slot 0.
        assert_eq!(s.g_nodes[g2].s_status[0], 3);
        // A second undo to the previous state gives `e_status` 1 and the stale bytes.
        s.undo_evaluation(UndoMode::Previous);
        let q = &s.partitions[p];
        assert_eq!((q.e_status, q.stale, q.undo_position), (1, true, 1));
    }

    #[test]
    fn an_undo_with_no_partition_to_undo_keeps_the_checker() {
        let (mut s, _, _) = solved();
        // The empty main partition is also in the list.
        for p in s.partition_list.clone() {
            s.partitions[p].e_status = 2;
        }
        s.re_evaluate_checker = Some(super::super::manager::ReEvaluateChecker::new(
            &[],
            true,
            SolvingMode::StandardSolve,
        ));
        s.undo_evaluation(UndoMode::Previous);
        assert!(s.re_evaluate_checker.is_some());
        assert!(s.app.take_log().is_empty());
        s.undo_evaluation(UndoMode::Initial);
        assert!(s.re_evaluate_checker.is_none());
    }

    #[test]
    fn the_inverse_of_the_last_step_exchanges_the_two_slots() {
        let (mut s, [_, g2], _) = solved();
        let p = s.partition_of(g2);
        let mut a = Transform2d::IDENTITY;
        a.set_translation(Vec2::new(1.0, 2.0));
        let mut b = Transform2d::IDENTITY;
        b.set_translation(Vec2::new(-3.0, 0.5));
        let slots = &mut s.geometry_mut(g2).slots;
        (slots.slots[0], slots.slots[1]) = (a, b);
        slots.rigid = Some(a);
        let unknown_or_resolved = [s.partitions[p].resolved, s.partitions[p].unknown];
        for list in unknown_or_resolved {
            s.invert_transforms_last_step(list);
        }
        let slots = &s.geometry(g2).slots;
        assert_eq!(slots.slots[0].translation(), Vec2::new(3.0, -0.5));
        assert_eq!(slots.slots[1].translation(), Vec2::new(-1.0, -2.0));
        // The rigid concatenation goes to the copy, and the new copy (an identity) goes to +336.
        assert_eq!((slots.rigid, slots.rigid_copy), (Some(Transform2d::IDENTITY), Some(a)));
        // The inverse of the slot of the state 1 is slot 0.
        s.globals.apply_state = ApplyState(1);
        let resolved = s.partitions[p].resolved;
        s.invert_transforms(resolved);
        assert_eq!(s.geometry(g2).slots.slots[0].translation(), Vec2::new(-3.0, 0.5));
    }

    #[test]
    fn the_d_toggle_always_exchanges_and_the_g_toggle_keeps_an_equal_status() {
        let (mut s, [_, g2], d) = solved();
        s.globals.apply_state = ApplyState(1);
        s.d_nodes[d].s_status = [11; 3];
        s.d_nodes[d].stored_status = [1, 4];
        s.d_toggle_status(d, 0);
        assert_eq!((s.d_nodes[d].s_status[0], s.d_nodes[d].stored_status), (1, [11, 4]));
        s.g_nodes[g2].s_status = [5; 3];
        s.g_nodes[g2].stored_status = [5, 9];
        s.g_nodes[g2].underdefined = 16;
        s.g_nodes[g2].previous_underdefined = [-1, 0];
        s.g_toggle_status(g2, 0);
        assert_eq!(s.g_nodes[g2].stored_status, [5, 9]);
        assert_eq!(
            (s.g_nodes[g2].underdefined, s.g_nodes[g2].previous_underdefined),
            (0, [-1, 16])
        );
    }

    /// The point 1 and the circle 3 in a new system.
    fn point_and_circle() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([0.0, 0.0], 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        (s, g1, c)
    }

    #[test]
    fn the_inversion_undos_exchange_the_bits_of_a_circle_only() {
        let (mut s, g1, c) = point_and_circle();
        let p = s.partition_of(c);
        assert_eq!(p, s.partition_of(g1));
        let bits = |s: &mut System<TestApp>, g: Id<GNode>, value: u32| s.geometry_mut(g).inversion_376 = value;
        bits(&mut s, c, 0b001);
        bits(&mut s, g1, 0b001);
        s.undo_inversions_to_previous(p);
        assert_eq!(s.geometry(c).inversion_376, 0b100);
        s.undo_inversions_to_previous(p);
        assert_eq!(s.geometry(c).inversion_376, 0b001);
        bits(&mut s, c, 0b110);
        s.undo_inversions_to_inter(p);
        assert_eq!(s.geometry(c).inversion_376, 0b110);
        bits(&mut s, c, 0b1010);
        s.undo_inversions_to_inter(p);
        assert_eq!(s.geometry(c).inversion_376, 0b1100);
        // A point keeps its bits.
        assert_eq!(s.geometry(g1).inversion_376, 0b001);
    }

    #[test]
    fn toggle_status_also_exchanges_the_statuses_of_the_system_radius_list() {
        let (mut s, _, c) = point_and_circle();
        let r = s.set_drag_radius(c, 2).expect("an r node");
        let p = s.partition_of(c);
        s.globals.apply_state = ApplyState(1);
        s.r_nodes[r].s_status = [11; 3];
        s.r_nodes[r].stored_status = [1, 4];
        s.toggle_status(p);
        assert_eq!((s.r_nodes[r].s_status[0], s.r_nodes[r].stored_status), (1, [11, 4]));
    }
}
