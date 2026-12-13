//! The interface `DCM2_profile_itf_impl` as the profile manager calls it during its solves: the trait [`Interface`],
//! which the system implements.
//!
//! Each method is one slot of the interface (refer to [`super::SLOTS`]) and gives the status of the slot: 0 for
//! success and 2 for a failure (`2 * (ok ^ 1)`). A slot with no port is [`Interface::slot_without_port`], which stops
//! with the name and the address of the slot. The trait is object safe: the profile manager gets `&mut dyn Interface`
//! and does not know the type of the application of the system.

use dcm_frustum::app::Application;
use dcm_types::enums::EvaluationType;
use dcm_types::ffi;

use super::{not_ported, slot_not_ported};
use crate::model::arena::Id;
use crate::system::nodes::GNode;
use crate::system::refresh::ManagerCall;
use crate::system::{Partition, System};

/// The option 17701 (`FV77_CP_VECTORS`): the slots 48 and 49 do no work while it is on (the default).
const OPTION_CP_VECTORS: i32 = 17_701;

/// The interface as the solves of the profile manager call it.
pub trait Interface {
    /// Slot 41 `inform_dcm_of_pgm_compute_start(type, &evaluation)` (0x80f980): the status and the
    /// `DCM_evaluation_type` of the output.
    fn inform_dcm_of_pgm_compute_start(&mut self, kind: i32) -> (u8, i32);

    /// Slot 106 `set_pgm_main_solving_loop_flag(flag)` (0x80e4b0): the manager globals byte +371.
    fn set_pgm_main_solving_loop_flag(&mut self, flag: bool);

    /// The slots 53 thru 56 `cache_drag_positions(…)` (refer to [`super::drag_cache`]): the status of the slot.
    fn cache_drag_positions(
        &mut self,
        form: super::drag_cache::DragForm,
        drags: &[super::drag_cache::DragInput],
        option: i32,
        kind: i32,
    ) -> u8;

    /// Slot 71 `internal_transform_and_evaluate(mode, &evaluation, &result, a5, a6, iteration)` (0x8107e0): the
    /// status (always 0), the `DCM_evaluation_type`, and the `DCM_dragging_result`.
    fn internal_transform_and_evaluate(&mut self, mode: i32, a5: bool, a6: bool, iteration: i32) -> (u8, i32, i32);

    /// Slot 91 `update_moved_internal_parametrics(n, gs, mats)` (0x810f50): the status of the slot. `matrices` has an
    /// entry for each node, `None` for a null array.
    fn update_moved_internal_parametrics(&mut self, nodes: &[Id<GNode>], matrices: &[Option<[[f64; 3]; 3]>]) -> u8;

    /// Slot 92 `apply_move_transforms(n, gs, mats, values1, values2)` (0x810fc0): the status of the slot. `values1` and
    /// `values2` tell if the two arrays of values are not null.
    fn apply_move_transforms(
        &mut self,
        nodes: &[Id<GNode>],
        matrices: Option<&[[[f64; 3]; 3]]>,
        values1: bool,
        values2: bool,
    ) -> u8;

    /// Slot 72 `internal_move_and_evaluate(mode, a2, &evaluation, a5, a6, iteration)` (0x810860): the status (always
    /// 0) and the `DCM_evaluation_type` of the output.
    fn internal_move_and_evaluate(&mut self, mode: i32, args: super::move_evaluate::InternalMove) -> (u8, i32);

    /// Slot 46 `update_geometry_cache(type)` (0x80faf0).
    fn update_geometry_cache(&mut self, kind: i32) -> u8;

    /// Slot 47 `update_loop_parametric_cache(type)` (0x80fb50).
    fn update_loop_parametric_cache(&mut self, kind: i32) -> u8;

    /// Slot 48 `all_splines_update(type)` (0x80fbb0).
    fn all_splines_update(&mut self, kind: i32) -> u8;

    /// Slot 49 `all_conics_update()` (0x8144f0).
    fn all_conics_update(&mut self) -> u8;

    /// Slot 50 `update_dimension_cache(type)` (0x80fc50).
    fn update_dimension_cache(&mut self, kind: i32) -> u8;

    /// Slot 52 `update_equation_cache(type)` (0x80fcb0).
    fn update_equation_cache(&mut self, kind: i32) -> u8;

    /// Slot 51 `cache_geometry_positions(a1, a2)` (0x80fd10).
    fn cache_geometry_positions(&mut self, a1: bool, a2: bool) -> u8;

    /// Slot 61 `set_starting_positions(type, mode, a3)` (0x810340): `mode` is a `DCM_undo_mode`.
    fn set_starting_positions_with_mode(&mut self, kind: i32, mode: i32, a3: bool) -> u8;

    /// Slot 62 `set_starting_positions(type, a3)` (0x8103b0).
    fn set_starting_positions(&mut self, kind: i32, a3: bool) -> u8;

    /// Slot 73 `are_external_constraints_satisfied(&satisfied, type)` (0x8108e0): the status (always 0) and the
    /// satisfied flag of the output.
    fn are_external_constraints_satisfied(&mut self, kind: i32) -> (u8, bool);

    /// Slot 74 `check_constraints_satisfied(type)` (0x810940): the status is always 0.
    fn check_constraints_satisfied(&mut self, kind: i32) -> u8;

    /// A slot with two flags and a status: 78 `update_geom_transforms_from_internal_cache(a1, a2)` (0x810a90) and 79
    /// `update_hp_transforms_from_internal_cache(a1, a2)` (0x810af0).
    ///
    /// # Panics
    ///
    /// For another slot, with the text of [`super::slot_stop_text`].
    fn cache_transforms_slot(&mut self, index: usize, a1: bool, a2: bool) -> u8;

    /// A slot with no argument and a status: 58 `fix_inverted_roots` (0x810020), 59 `output_inversions` (0x8102f0), 67
    /// `reset_geometry_transforms` (0x810560), 68 `reset_output_statuses`
    /// (0x8105e0), 69 `ensure_dcm_internal_bonds` (0x810660), 75 `set_not_solved_cache_flags` (0x8109a0), 76
    /// `toggle_status_caches` (0x8109f0), 77 `update_node_undo_statuses_from_internal_cache` (0x810a40), 81
    /// `set_statuses` (0x810bb0), 82 `correct_for_failing_bonds` (0x810c00), 63 `correct_for_undo_to_initial`
    /// (0x810410), 64 `store_cached_non_regenerated_parametric_fvalues` (0x810460), 65
    /// `position_non_regenerated_parametrics_from_cached_fvalues` (0x8104b0), 83 `output_statuses_to_application`
    /// (0x810c50), 84 `output_transforms_to_application` (0x810ca0), 85 `regenerate_parametrics_and_splines`
    /// (0x810cf0), 86 `regenerate_loop_parametrics` (0x810d80), 87 `update_copy_parametrics` (0x810e50), 88
    /// `restore_variable_dimensions` (0x810ed0), 89 `activate_lock_bonds` (0x810e10), 90 `clean_up_lock_bonds`
    /// (0x810e30), 100
    /// `propagate_false_undo_for_dynamic_statuses` (0x811320), 109 `store_temporary_node_statuses` (0x811480), 110
    /// `restore_temporary_node_statuses` (0x8114d0), 112 `dynamically_update_roots` (0x811590), 114
    /// `set_all_bond_roots` (0x811640), and 118 `convert_overdefined_to_not_consistent` (0x8117a0).
    ///
    /// # Panics
    ///
    /// For another slot, with the text of [`super::slot_stop_text`].
    fn plain_slot(&mut self, index: usize) -> u8;

    /// Slot 120 `propagate_not_changed_for_everything(a1, a2)` (0x811870).
    fn propagate_not_changed_for_everything(&mut self, a1: bool, a2: bool) -> u8;

    /// A slot with one integer argument: 42 `inform_dcm_of_pgm_change_output(flag)` (0x80e690), 43
    /// `inform_dcm_of_pgm_compute_end(type)` (0x80f9e0), 66 `update_geometry_positions_and_transforms(flag)`
    /// (0x810500), 96 `tidy_up(flag)` (0x811180), 102 `set_apply_transforms(state)` (0x8113d0, no result), and 104
    /// `set_last_evaluation_type(type)` (0x80eae0, no result). The result is the status of the slot.
    ///
    /// # Panics
    ///
    /// For another slot, with the text of [`super::slot_stop_text`].
    fn int_slot(&mut self, index: usize, arg: i32) -> u8;

    /// Slot 101 `apply_transforms()` (0x811370): the apply state of the main partition, or 0 if it is not 1 thru 13.
    fn apply_transforms(&mut self) -> u8;

    /// Slot 70 `internal_evaluate(n, gs, mode, …, &evaluation, …)` (0x8106e0): the status (always 0) and the
    /// `DCM_evaluation_type` of the output. `mode` is the `DCM2_PGM_solving_mode` (0 or 1).
    fn internal_evaluate(
        &mut self,
        nodes: &[Id<crate::system::nodes::GNode>],
        mode: i32,
        args: super::evaluate::InternalEvaluate,
    ) -> (u8, i32);

    /// Slot 94 `needs_undo(mode, &needs)` (0x8110d0): the status (always 0) and the flag of the output. `mode` is a
    /// `DCM_undo_mode` value.
    ///
    /// # Panics
    ///
    /// For a mode that is not a `DCM_undo_mode` value.
    fn needs_undo(&mut self, mode: i32) -> (u8, bool);

    /// Slot 95 `internal_undo(mode)` (0x811130): the status is always 0. `mode` is a `DCM_undo_mode` value.
    ///
    /// # Panics
    ///
    /// For a mode that is not a `DCM_undo_mode` value.
    fn internal_undo(&mut self, mode: i32) -> u8;

    /// Slot 205 `transmit_tag(node)` (0x813580): `DCM2_debug_xmit::get_tag_of_node(node, true)` (0x33bcf0) of the
    /// transmit in progress (manager +2216). The result is the tag of the node in the tag list (+64 of the writer), or
    /// 0 for a node with no tag.
    ///
    /// Only `xmit_gnodes` (0x348be0, `set_tag`) adds tags, after slot 110 of the profile manager, which is the only
    /// caller in the sessions: thus the list is empty there, and the result is 0 for each node.
    fn transmit_tag(&mut self) -> i32 {
        0
    }

    /// Slot 206 `geometry_data_transmit_tag(node)` (0x8135e0): the tag of [`Self::transmit_tag`] minus 1, thus −1.
    fn geometry_data_transmit_tag(&mut self) -> i32 {
        self.transmit_tag() - 1
    }

    /// Slot 207 `replace_transmit_tag(node, tag)` (0x813640): `DCM2_debug_xmit::replace_tag_of_node` (0x33bd20) gives
    /// `false` for a node that is not in the tag list, thus the status 2 (refer to [`Self::transmit_tag`] for the
    /// empty list).
    fn replace_transmit_tag(&mut self, _tag: i32) -> u8 {
        2
    }

    /// A slot that the solves of the profile manager call, and that has no port.
    ///
    /// # Panics
    ///
    /// Always, with the text of [`super::slot_stop_text`].
    fn slot_without_port(&mut self, index: usize) -> ! {
        slot_not_ported(index)
    }
}

/// Return the status of a slot that makes it from a `bool`: `2 * (ok ^ 1)`.
const fn status(ok: bool) -> u8 {
    if ok { 0 } else { 2 }
}

/// Return the manager call of a `DCM2_evaluate_type` (`CSWTCH_1648` at 0xba3170 for the types 2 thru 7, else 0).
pub(crate) const fn manager_call(kind: i32) -> ManagerCall {
    ManagerCall(match kind {
        2 | 3 => 1,
        4 => 2,
        5 => 4,
        6 => 3,
        7 => 6,
        _ => 0,
    })
}

/// A d node argument of a slot of the interface: a high-level PGM d node or a d node of a partition.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DArg {
    /// A high-level PGM d node
    Loop(Id<super::loops::HighLevelD>),
    /// A d node of a partition
    D(Id<crate::system::nodes::DNode>),
}

impl<F: Application> System<F> {
    /// Slot 131 `d_identify(d)` (0x80e890): the type word +236 of `d`, or 0 for a null node. O(1).
    #[must_use]
    pub fn pgm_d_identify(&self, d: Option<DArg>) -> i32 {
        match d {
            None => 0,
            Some(DArg::Loop(h)) => self.pgm.nodes[h].kind.type_word(),
            Some(DArg::D(d)) => self.d_nodes[d].kind.0,
        }
    }

    /// Slot 132 `d_external_status(d)` (0x80e8e0): the public status +216 of `d`, or 0 for a null node. O(1).
    #[must_use]
    pub fn pgm_d_external_status(&self, d: Option<DArg>) -> i32 {
        match d {
            None => 0,
            Some(DArg::Loop(h)) => self.pgm.nodes[h].status,
            Some(DArg::D(d)) => self.d_nodes[d].status,
        }
    }

    /// Slot 16 `get_loop_d_value(d, &value)` (0x80f0c0) of the loop node `h`: `DCM2_idimension_system::
    /// get_loop_d_value` (0x829f40) asks the application frustum (slot 27, `dimension_value`) with the frustum pointer
    /// (+320, `app_pointer`), then `DCM2_idim_sys_manager::get_loop_d_value` deletes the two checkers. O(1).
    pub fn pgm_get_loop_d_value(&mut self, h: Id<super::loops::HighLevelD>) -> f64 {
        let value = self.app.dimension_value(self.pgm.nodes[h].frustum);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        value
    }

    /// Slot 133 `get_worst_internal_d_external_status(d)` (0x813e70): for a loop node (slot 121) with a hub (+384),
    /// the worst (`DCM2_worse_d_node_status`) of 11 (`D_SOLVED`) and the public status of the d node of each bond of
    /// the hub (`DCM2_v_node::dcm_status`), from the head. Else 0 (`D_UNKNOWN`), also for a hub with no bond. O(b).
    #[must_use]
    pub fn pgm_get_worst_internal_d_external_status(&self, d: Option<DArg>) -> i32 {
        let Some(DArg::Loop(h)) = d else {
            return 0;
        };
        let Some(hub) = self.pgm.nodes[h].hub else {
            return 0;
        };
        let bonds = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[hub].bonds);
        if bonds.is_empty() {
            return 0;
        }
        bonds.into_iter().fold(11, |worst, b| {
            crate::system::statuses::worse_d_node_status(worst, self.d_dcm_status(self.bonds[b].d_node))
        })
    }

    /// `DCM2_idim_sys_manager::on_pgm_compute_start(type, &evaluation)` (0x81d540). O(n) in the nodes.
    ///
    /// The manager globals byte +370 becomes 1, then `partition()` (with an active PGM: the merge of all partitions)
    /// and the stack of the partitions. With no full evaluation (the same tests as
    /// [`Self::pgm_full_evaluation_required`]), the result is `DCM_FULLY_INCREMENTAL_EVAL` with no other change. Else
    /// the solve: the reset of
    /// the manager (slot 13, `reset(true, true)` 0x689710: the two checkers go, and each partition of the list gets
    /// `reset(true, false, true, true)`), the evaluation type `DCM_FULL_EVAL`, `set_status_slots_from_current`
    /// (0x81d3e0) and `erase_second_order_flip_nodes` (0x634900) on each partition. `check_all_flags_released` gives no
    /// change.
    fn on_pgm_compute_start(&mut self, kind: i32) -> EvaluationType {
        self.pgm.in_compute = true;
        self.partition();
        if !self.pgm_full_evaluation_required(kind) {
            return EvaluationType::FullyIncrementalEval;
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        for p in self.partition_list.clone() {
            self.reset_with(p, true, false, true, true);
        }
        for p in self.partition_list.clone() {
            self.set_status_slots_from_current(p);
        }
        for p in self.partition_list.clone() {
            self.erase_second_order_flip_nodes(p);
        }
        EvaluationType::FullEval
    }

    /// `DCM2_idimension_system::set_status_slots_from_current()` (0x81d3e0): the virtual
    /// `set_status_slots_from_current` (slot 32) of each s node of the lists of the partition, the high-level list
    /// (+2392) last. O(n) in the nodes.
    ///
    /// Each class first copies its public status into its previous statuses, then calls
    /// `DCM2_s_node::set_status_slots_from_current` (0x9d6530): the internal status of the slot of the apply state goes
    /// into the three slots and into the two stored statuses.
    ///
    /// - A g node (`DCM2_g_node`, 0x5fadf0, also a variable, an equal size, a t node, and a hub): the status (+496)
    ///   into +500 and +504, and the under-defined bits (+508) into +512 and +516.
    /// - A v node (`DCM2_v_node`, 0xb865b0: a d node, an r node, an e node, and a high-level d node): the status (+216)
    ///   into +220 and +224.
    /// - A p node (0x857070): the status (+256) into +252 and +260.
    ///
    /// `gdb` in the pgm seed 567: `inform_dcm_of_pgm_compute_start(4)` after a `DCM_evaluate` (the last command 1)
    /// writes the status 11 of a solved point into +500. Thus the next `DCM_undo_evaluation(DCM_UNDO_TO_INITIAL)` keeps
    /// the status 11 and sends no `g_status` for the point.
    ///
    /// The function reads no node, thus the sequence of the lists does not change the result. The port changes each
    /// node of the partition `p`.
    fn set_status_slots_from_current(&mut self, p: Id<Partition>) {
        self.use_g2(p);
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        let g_nodes: Vec<_> = self.g_nodes.iter().map(|(g, _)| g).collect();
        for g in g_nodes {
            if self.partition_of(g) != p {
                continue;
            }
            let node = &mut self.g_nodes[g];
            node.previous_status = [node.status; 2];
            node.previous_underdefined = [node.underdefined; 2];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let d_nodes: Vec<_> = self.d_nodes.iter().map(|(d, _)| d).collect();
        for d in d_nodes {
            if self.partition_of_d(d) != p {
                continue;
            }
            let node = &mut self.d_nodes[d];
            node.previous_status = [node.status; 2];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let single = self.partition_list.len() == 1;
        if !single && (self.r_nodes.iter().next().is_some() || self.e_nodes.iter().next().is_some()) {
            not_ported(
                "set_status_slots_from_current of the r nodes and the e nodes of two or more partitions",
                0x81_d3e0,
            );
        }
        let r_nodes: Vec<_> = self.r_nodes.iter().map(|(r, _)| r).collect();
        for r in r_nodes {
            let node = &mut self.r_nodes[r];
            node.previous_status = [node.status; 2];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let e_nodes: Vec<_> = self.e_nodes.iter().map(|(e, _)| e).collect();
        for e in e_nodes {
            let node = &mut self.e_nodes[e];
            node.previous_status = [node.status; 2];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let p_nodes: Vec<_> = self.p_nodes.nodes.iter().map(|(n, _)| n).collect();
        if !single && !p_nodes.is_empty() {
            not_ported(
                "set_status_slots_from_current of the p nodes of two or more partitions",
                0x81_d3e0,
            );
        }
        for n in p_nodes {
            let node = &mut self.p_nodes.nodes[n];
            node.previous_status = [node.status; 2];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        // The high-level list (+2392) of the main partition.
        if p == self.main {
            for h in self.pgm.order.clone() {
                let node = &mut self.pgm.nodes[h];
                node.previous_status = [node.status; 2];
                node.s_status = [node.s_status[k]; 3];
                node.stored_status = [node.s_status[k]; 2];
            }
        }
    }

    /// `DCM2_idimension_system::erase_second_order_flip_nodes()` (0x634900): the f nodes of the list +208 with the
    /// byte +52 go. Only `mark_second_order_flip_nodes` (0x6348d0) of a PGM compute sets the byte, and it has no port.
    /// O(f) in the f nodes.
    ///
    /// # Panics
    ///
    /// For an f node with the byte +52.
    fn erase_second_order_flip_nodes(&mut self, p: Id<Partition>) {
        if self.partitions[p].flips.iter().any(|&f| self.f_nodes[f].second_order) {
            not_ported("erase_second_order_flip_nodes with a second order f node", 0x63_4900);
        }
    }

    /// `DCM2_idim_sys_manager::cache_geometry_positions(a1, a2)` (0x8218e0). The result is `true`. O(n) in the nodes.
    ///
    /// Outside an internal evaluate of the PGM (manager globals byte +24 is 0): with `a1`, each partition of the stack
    /// gets `splines_and_conics_inter_eq_current(true)` (0x63c6a0) and `splines_and_conics_previous_eq_current(true,
    /// true)` (0x63c620). Then the stack form (0x821610): the evaluation object of the main partition (+3280) is null in
    /// the port. With `a2` false the manager makes a new nodes info cache (+2464), and with `a1` new geometry and help
    /// point positions caches (manager globals +352 and +360). Then each partition of the stack gets
    /// `DCM2_idimension_system::cache_geometry_positions(gpc, hpc, true)` (0x821400): `initialise_for_resolve(false)`
    /// (0x6382d0) on the resolved list, the unknown list, and the unresolved list, and `initialise_help_point_transforms`
    /// on the dimension lists, then the copies of the positions into the caches, and `cache_node_statuses` (0x815280).
    /// The caches (refer to [`super::positions`]): the old caches go (their destructors clear the links of the
    /// geometries and of the help objects), and each partition of the stack gets the entries of its geometries
    /// ([`Self::cache_geometry_positions_of`]) and of its help objects ([`Self::cache_help_point_positions_of`]).
    ///
    /// # Panics
    ///
    /// For the other paths: `a2` true, or `a1` false (the stores of the positions into existing caches,
    /// `store_from_fvalues`), an internal evaluate (the byte +24), and the stops of the entries.
    fn cache_geometry_positions_of_manager(&mut self, a1: bool, a2: bool) -> bool {
        if !a1 || a2 {
            not_ported(
                "DCM2_idim_sys_manager::cache_geometry_positions other than (true, false)",
                0x82_1610,
            );
        }
        if self.pgm.internal_evaluate {
            not_ported(
                "DCM2_idim_sys_manager::cache_geometry_positions in an internal evaluate (manager globals byte +24)",
                0x82_18e0,
            );
        }
        let stack = self.stack_partitions();
        for &p in &stack {
            self.use_g2(p);
            self.drag_splines_inter_eq_current(p);
            self.splines_and_conics_previous_eq_current(p);
        }
        if let Some(old) = self.pgm.positions.take() {
            self.drop_positions_caches(&old);
        }
        let mut caches = super::positions::Caches::default();
        let mut info = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for &p in &stack {
            self.use_g2(p);
            let partition = &self.partitions[p];
            let lists = [partition.resolved, partition.unknown, partition.unresolved];
            for list in lists {
                self.initialise_for_resolve(list, false);
            }
            self.initialise_help_point_transforms(p);
            self.cache_geometry_positions_of(p, &mut caches);
            self.cache_help_point_positions_of(p, &mut caches);
            self.cache_node_statuses(p, &mut seen, &mut info);
        }
        self.pgm.positions = Some(caches);
        self.pgm.info_cache = Some(info);
        true
    }

    /// `DCM2_idim_sys_manager::set_starting_positions(type, mode, a3)` (0x824a60, slot 61) with `Some(mode)`, and
    /// `set_starting_positions(type, a3)` (0x824d70, slot 62) with `None` (the mode of each entry from its object).
    /// The result is `true` for success. O(n) in the nodes.
    ///
    /// With no caches, slot 61 calls `initialise_for_resolve(false)` on the unknown, the resolved, and the unresolved
    /// list of the main partition, and the two slots give the manager globals byte +24. Else, in the scope of a
    /// `DCM2_internal_evaluate_manager` (the byte +33):
    ///
    /// 1. The geometry entries ([`Self::set_geometry_starting_positions`]).
    /// 2. On each partition of the list: `update_spline_internal_geometries_from_splines(true)` (0x824720) on the
    ///    resolved, the unknown, and the unresolved list, then `update_copy_geometry_transforms_from_originals(false)`
    ///    (0x8209f0) on the same lists.
    /// 3. The help point entries ([`Self::set_help_starting_positions`]).
    /// 4. With `a3`, `initialise_pattern_values` on the lists of each partition, which acts only on a pattern.
    /// 5. On each partition from the second of the ring: `regenerate_some_parametrics(2)` (0x635f70) and
    ///    `regenerate_all_splines_and_conics(false, false)`.
    /// 6. With `DCM_JOU_OPT_ON` and `DCM_JOU_OPT_XMIT`, `xmit_into_journal` with the section of `CSWTCH_1904` (the
    ///    types 2 thru 6 give 2, 2, 6, 6, and 4, the other types 0).
    ///
    /// # Panics
    ///
    /// For a spline with control g nodes or interpolation conditions (its internal geometries), a copy geometry, a pattern with `a3`, a regenerated parametric, and the
    /// stops of the entries.
    fn set_starting_positions_of_manager(&mut self, kind: i32, mode: Option<i32>, a3: bool) -> bool {
        let Some(mut caches) = self.pgm.positions.take() else {
            if mode.is_some() {
                let main = self.main;
                self.use_g2(main);
                let partition = &self.partitions[main];
                let lists = [partition.unknown, partition.resolved, partition.unresolved];
                for list in lists {
                    self.initialise_for_resolve(list, false);
                }
            }
            return self.pgm.internal_evaluate;
        };
        let saved = std::mem::replace(&mut self.pgm.in_pgm_internal_evaluate, true);
        let mut ok = self.set_geometry_starting_positions(&mut caches, mode);
        let partitions = self.partition_list.clone();
        self.update_internals_and_copies(&partitions);
        ok &= self.set_help_starting_positions(&caches, mode);
        if a3 {
            let patterns = partitions.iter().any(|&p| {
                let partition = &self.partitions[p];
                [
                    Some(partition.unknown),
                    partition.plan.level_1_list,
                    Some(partition.resolved),
                    Some(partition.unresolved),
                ]
                .into_iter()
                .flatten()
                .flat_map(|list| self.g_list_tree(list))
                .any(|g| matches!(self.geometry(g).kind.0, 16 | 17))
            });
            if patterns {
                not_ported(
                    "initialise_pattern_values of a pattern in set_starting_positions",
                    0x82_4a60,
                );
            }
        }
        self.pgm.positions = Some(caches);
        ok &= self.regenerate_ring(false);
        if self.app.journaller().options().0 & 3 == 3 {
            let section = match kind {
                2 | 3 => crate::journal_xmit::XmitSection::StartReEval,
                4 | 5 => crate::journal_xmit::XmitSection::StartDynEval,
                6 => crate::journal_xmit::XmitSection::StartMoveEval,
                _ => crate::journal_xmit::XmitSection::StartEval,
            };
            self.xmit_into_journal(section);
        }
        self.pgm.in_pgm_internal_evaluate = saved;
        ok
    }

    /// `DCM2_idim_sys_manager::update_cache(stack, call, type, mask)` (0x69a3a0) for the PGM: the refresh of the
    /// stack of the partitions with the update type `update_type` (refer to `update_cache_ok` in the module
    /// `refresh`), and the frustum reads of the refresh. O(n) in the nodes.
    fn pgm_update_cache(&mut self, kind: i32, update_type: u32, mask: u32) {
        let stack = self.stack_partitions();
        let old = std::mem::replace(&mut self.pgm.update_type, update_type);
        self.update_cache(&stack, manager_call(kind), mask);
        self.pgm.update_type = old;
        self.send_frustum_reads();
    }
}

impl<F: Application> Interface for System<F> {
    fn inform_dcm_of_pgm_compute_start(&mut self, kind: i32) -> (u8, i32) {
        let evaluation = self.on_pgm_compute_start(kind);
        self.send_frustum_reads();
        (status(true), ffi::DCM_evaluation_type::from(evaluation).0)
    }

    fn cache_drag_positions(
        &mut self,
        form: super::drag_cache::DragForm,
        drags: &[super::drag_cache::DragInput],
        option: i32,
        kind: i32,
    ) -> u8 {
        let ok = self.pgm_cache_drag_positions(form, drags, option, kind);
        self.send_frustum_reads();
        status(ok)
    }

    fn internal_transform_and_evaluate(&mut self, mode: i32, a5: bool, a6: bool, iteration: i32) -> (u8, i32, i32) {
        let (evaluation, result) = self.pgm_internal_transform_and_evaluate(mode, a5, a6, iteration);
        self.send_frustum_reads();
        (0, evaluation, result as i32)
    }

    fn update_moved_internal_parametrics(&mut self, nodes: &[Id<GNode>], matrices: &[Option<[[f64; 3]; 3]>]) -> u8 {
        let ok = System::update_moved_internal_parametrics(self, nodes, matrices);
        self.send_frustum_reads();
        status(ok)
    }

    fn apply_move_transforms(
        &mut self,
        nodes: &[Id<GNode>],
        matrices: Option<&[[[f64; 3]; 3]]>,
        values1: bool,
        values2: bool,
    ) -> u8 {
        let ok = self.pgm_apply_move_transforms(nodes, matrices, values1, values2);
        self.send_frustum_reads();
        status(ok)
    }

    fn internal_move_and_evaluate(&mut self, mode: i32, args: super::move_evaluate::InternalMove) -> (u8, i32) {
        let evaluation = self.pgm_internal_move_and_evaluate(mode, args);
        self.send_frustum_reads();
        (0, evaluation)
    }

    fn set_pgm_main_solving_loop_flag(&mut self, flag: bool) {
        self.pgm.main_solving_loop = flag;
    }

    /// `DCM2_idim_sys_manager::update_geometry_cache_for_PGM(type, 2)` (0x818000): the manager globals byte +372 is 1
    /// during the refresh of the geometries (the mask 1) with the update type 2.
    fn update_geometry_cache(&mut self, kind: i32) -> u8 {
        self.pgm.geometry_update = true;
        self.pgm_update_cache(kind, 2, 1);
        self.pgm.geometry_update = false;
        status(true)
    }

    /// `update_geometry_cache_for_PGM(type, 1)` (0x818000): the update type 1 refreshes only the loop parametrics.
    fn update_loop_parametric_cache(&mut self, kind: i32) -> u8 {
        self.pgm.geometry_update = true;
        self.pgm_update_cache(kind, 1, 1);
        self.pgm.geometry_update = false;
        status(true)
    }

    /// With the option 17701 on, the status 0 and no work. Else `DCM2_idim_sys_manager::all_splines_update` (0x823150).
    fn all_splines_update(&mut self, _kind: i32) -> u8 {
        if self.globals.options.get(OPTION_CP_VECTORS) != 0 {
            return 0;
        }
        not_ported(
            "DCM2_idim_sys_manager::all_splines_update with the option 17701 off",
            0x82_3150,
        )
    }

    /// With the option 17701 on, the status 0 and no work. Else `DCM2_idim_sys_manager::all_conics_update` (0x8232e0).
    fn all_conics_update(&mut self) -> u8 {
        if self.globals.options.get(OPTION_CP_VECTORS) != 0 {
            return 0;
        }
        not_ported(
            "DCM2_idim_sys_manager::all_conics_update with the option 17701 off",
            0x82_32e0,
        )
    }

    /// `DCM2_idim_sys_manager::update_dimension_cache_for_PGM(type)` (0x8180c0): the refresh with the mask 2.
    fn update_dimension_cache(&mut self, kind: i32) -> u8 {
        self.pgm_update_cache(kind, 0, 2);
        status(true)
    }

    /// `DCM2_idim_sys_manager::update_equation_cache_for_PGM(type)` (0x818170): the refresh with the mask 8.
    fn update_equation_cache(&mut self, kind: i32) -> u8 {
        self.pgm_update_cache(kind, 0, 8);
        status(true)
    }

    fn cache_geometry_positions(&mut self, a1: bool, a2: bool) -> u8 {
        status(self.cache_geometry_positions_of_manager(a1, a2))
    }

    fn set_starting_positions_with_mode(&mut self, kind: i32, mode: i32, a3: bool) -> u8 {
        status(self.set_starting_positions_of_manager(kind, Some(mode), a3))
    }

    fn set_starting_positions(&mut self, kind: i32, a3: bool) -> u8 {
        status(self.set_starting_positions_of_manager(kind, None, a3))
    }

    /// The `DCM2_app_ptr_handler` of the slot keeps the application pointer of the manager, which the port does not
    /// change. The manager function always gives 1, thus the status is 0.
    fn are_external_constraints_satisfied(&mut self, kind: i32) -> (u8, bool) {
        (0, self.external_constraints_satisfied(kind))
    }

    fn check_constraints_satisfied(&mut self, kind: i32) -> u8 {
        self.check_constraints_satisfied_of_manager(kind);
        0
    }

    fn cache_transforms_slot(&mut self, index: usize, a1: bool, a2: bool) -> u8 {
        let ok = match index {
            78 => self.update_geom_transforms_from_internal_cache(a1, a2),
            79 => self.update_hp_transforms_from_internal_cache(a1, a2),
            _ => slot_not_ported(index),
        };
        status(ok)
    }

    fn plain_slot(&mut self, index: usize) -> u8 {
        let ok = match index {
            58 => {
                self.fix_inverted_roots_of_manager();
                true
            }
            59 => {
                self.output_inversions_of_manager();
                true
            }
            67 => self.reset_geometry_transforms(),
            68 => self.reset_output_statuses(),
            69 => self.ensure_dcm_internal_bonds(),
            75 => self.set_not_solved_cache_flags(),
            76 => self.toggle_status_caches(),
            77 => self.update_node_undo_statuses_from_internal_cache(),
            81 => self.set_statuses_of_manager(),
            82 => self.correct_for_failing_bonds(),
            85 => self.regenerate_parametrics_and_splines(),
            86 => self.regenerate_loop_parametrics(),
            87 => self.update_copy_parametrics_of_manager(),
            88 => self.restore_variable_dimensions_of_manager(),
            89 => self.activate_lock_bonds(),
            112 => self.dynamically_update_roots(),
            109 => self.store_temporary_node_statuses(),
            110 => self.restore_temporary_node_statuses(),
            114 => self.set_all_bond_roots(),
            63 => self.correct_for_undo_to_initial(),
            64 | 65 => self.non_regenerated_parametrics_slot(index),
            83 => self.output_statuses_to_application(),
            84 => self.output_transforms_to_application(),
            90 => self.clean_up_lock_bonds(),
            100 => self.propagate_false_undo_for_dynamic_statuses(),
            118 => self.convert_overdefined_to_not_consistent(),
            224 => {
                self.pgm_reset_drag_and_move_arrays();
                true
            }
            _ => slot_not_ported(index),
        };
        status(ok)
    }

    fn propagate_not_changed_for_everything(&mut self, a1: bool, a2: bool) -> u8 {
        status(self.propagate_not_changed_for_everything_of_manager(a1, a2))
    }

    fn int_slot(&mut self, index: usize, arg: i32) -> u8 {
        let ok = match index {
            42 => {
                self.pgm.change_output = arg != 0;
                true
            }
            43 => self.on_pgm_compute_end(arg),
            66 => self.update_geometry_positions_and_transforms_of_manager(arg != 0),
            96 => self.pgm_tidy_up(arg != 0),
            102 => {
                self.set_apply_transforms_of_manager(arg);
                true
            }
            104 => {
                // The manager +1124 gets the `DCM_evaluation_type` of the argument.
                self.last_result = dcm_types::enums::EvaluationType::try_from(ffi::DCM_evaluation_type(arg))
                    .unwrap_or_else(|_| {
                        not_ported(
                            "set_last_evaluation_type with a value that is not an evaluation type",
                            0x80_eae0,
                        )
                    });
                true
            }
            _ => slot_not_ported(index),
        };
        status(ok)
    }

    fn apply_transforms(&mut self) -> u8 {
        u8::try_from(self.apply_transforms_of_manager()).unwrap_or(0)
    }

    fn internal_evaluate(
        &mut self,
        nodes: &[Id<crate::system::nodes::GNode>],
        mode: i32,
        args: super::evaluate::InternalEvaluate,
    ) -> (u8, i32) {
        let evaluation = self.pgm_internal_evaluate(nodes, mode, args);
        self.send_frustum_reads();
        (0, evaluation)
    }

    fn needs_undo(&mut self, mode: i32) -> (u8, bool) {
        (0, self.pgm_needs_undo(undo_mode(mode, 0x81_10d0)))
    }

    fn internal_undo(&mut self, mode: i32) -> u8 {
        self.pgm_internal_undo(undo_mode(mode, 0x81_1130));
        0
    }
}

/// Return the `DCM_undo_mode` of the integer `mode` of the slot at `address`.
///
/// # Panics
///
/// For a value that is not a `DCM_undo_mode` value: the generator gives only the two modes.
fn undo_mode(mode: i32, address: u32) -> dcm_types::enums::UndoMode {
    dcm_types::enums::UndoMode::try_from(ffi::DCM_undo_mode(mode))
        .unwrap_or_else(|_| not_ported(&format!("the undo mode {mode}, which is not a DCM_undo_mode"), address))
}

#[cfg(test)]
mod tests {
    use crate::pgm::hub::tests::loop_system;
    use crate::system::test_app::Shape;

    /// `gdb` in the pgm seed 567: `DCM2_g_node::set_status_slots_from_current` (0x5fadf0) of
    /// `inform_dcm_of_pgm_compute_start(4)` writes the status 11 of a solved point into +500 (and +504), where the
    /// first `DCM_evaluate` left 0. The v node override (0xb865b0) copies the status of a d node in the same way.
    #[test]
    fn the_status_slots_from_current_copy_the_public_statuses_into_the_previous_statuses() {
        let shapes = [Shape::Circle([0.0, 0.0], 2.0), Shape::Point([2.0, 0.0])];
        let (mut s, g, _) = loop_system(&shapes, &[(0, 1)], (None, 0, None));
        let p = s.main;
        let node = &mut s.g_nodes[g[1]];
        (
            node.status,
            node.previous_status,
            node.underdefined,
            node.previous_underdefined,
        ) = (11, [0, 0], 0, [-1, -1]);
        node.s_status = [12, 16, 16];
        let d = s
            .d_nodes
            .iter()
            .map(|(d, _)| d)
            .next()
            .expect("the loop system has a d node");
        (s.d_nodes[d].status, s.d_nodes[d].previous_status) = (11, [0, 0]);
        s.set_status_slots_from_current(p);
        let node = &s.g_nodes[g[1]];
        assert_eq!((node.previous_status, node.previous_underdefined), ([11, 11], [0, 0]));
        assert_eq!((node.s_status, node.stored_status), ([12; 3], [12; 2]));
        assert_eq!(s.d_nodes[d].previous_status, [11, 11]);
    }
}
