//! Slot 71 of the interface: `DCM2_profile_itf_impl::internal_transform_and_evaluate` (0x8107e0), the drag of the
//! PGM with the drag positions cache ([`super::drag_cache`]).
//!
//! # The original
//!
//! The interface calls `DCM2_idim_sys_manager::internal_transform_and_evaluate` (0x827660), which reads the dragged
//! g nodes, their transforms (`drag_transform`), their radii, and their drag types from the cache, divides them by
//! partition (`DCM2_partition_dragged`, 0x6ab260), and drags each partition with
//! `DCM2_idimension_system::internal_transform_and_evaluate(true, …)` (0x65c9a0). The partition drag is the drag of
//! the library (`drag`, 0x438850) with the steps of the PGM: `internal_prepare_for_drag` (0x65c250),
//! `set_bond_chiralities`, the incremental compute in the apply state 1 or 4, `pgm_dragged_geometry_result` (0x818660),
//! and `internal_tidy_up` (0x65c760).
//!
//! # The port
//!
//! The steps of the library drag that the two drags share are the functions of `system::drag_plan` and
//! `system::drag_compute`. The partition object +3280 of the original is null in the port, thus its slots do not
//! occur.
//!
//! # Open differences (task C.1qe)
//!
//! - A partition with a geometry of the PGM frustum stops (`pgm_drag_partition`): in the pgm seed 1581 the
//!   original sends slot 31 of the profile manager for the point `app#15` of the interface in the slot 84 after the
//!   drag, and the port does not.
//! - The pgm seeds 2195 and 3595 (before the stop above): the order of the PGM points in the bias walk of
//!   `initialise_nodes` differs (`pgm.63`). `gdb` in 2195: before `order_dcm` of `internal_prepare_for_drag` the
//!   point `app#57` keeps its value (214.5, 13.8) and identity transforms in the original. In the port the library
//!   `DCM_re_evaluate(1)` before the drag (with the PGM inactive, slot 5 answers 0) moves it to (135.50, 7.25) with no
//!   callback. Thus the cause is in the library re-evaluate of a partition with a point of the PGM interface.
//! - The line `IS PNODE 1` of the debug transmit after the drag (task C.1qj): the p node status writer (0x33a2d0)
//!   writes no line for the statuses 6 to 8 with option 10060 not 0. Refer to `write_p_status` of the writer.
//! - The journal command numbers (seeds 489, 2975, 4981, 2685) and the `NODE_HANDLE` numbers (1393, 2823, 4992) of
//!   a later file: refer to the module `move_evaluate`.

use dcm_frustum::app::Application;
use dcm_types::enums::DraggingResult;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::drag::{Drag, DynamicEvaluateChecker};
use crate::system::drag_plan::{DragArrays, G_DRAG_IDENTITY};
use crate::system::drag_radius::dragging_radius;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The `DCM_dragging_option` `DCM_DRAG_SPECIFIC`: `pgm_dragged_geometry_result` (0x818660) then tests the transforms.
const DRAG_SPECIFIC: i32 = 1;

/// The `DCM2_evaluate_type` 5: the partition drag gets the undo mode `DCM_UNDO_TO_PREVIOUS` (the command 5).
const UNDO_PREVIOUS_TYPE: i32 = 5;

/// The internal status of a resolved node (11).
const RESOLVED: i32 = 11;

/// One dragged g node of slot 71: the entry of the drag positions cache.
#[derive(Clone, Copy, PartialEq, Debug)]
struct CacheDrag {
    /// The g node (`drag_gnode`)
    g: Id<GNode>,
    /// The transform (`drag_transform`)
    transform: Transform2d,
    /// The radius (`drag_radius`)
    radius: f64,
    /// The drag type (`drag_type`)
    kind: i32,
}

/// The arguments of the partition drag after the drags: the option, the mode, and the bytes of the cache and of the
/// slot.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct PartitionDrag {
    /// The `DCM_dragging_option` of the cache
    option: i32,
    /// The `DCM2_solving_mode`
    mode: i32,
    /// The argument a10: the byte "one transform" of the cache
    one_transform: bool,
    /// The argument a11: the `DCM2_evaluate_type` of the cache is 5
    undo_previous: bool,
    /// The argument a12: the fourth argument of the slot
    chiralities: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::internal_transform_and_evaluate(mode, &result, a3, a4, iteration)` (0x827660) of slot
    /// 71. The result is the evaluation type (manager +1124) and the `DCM_dragging_result`. O(n) in the partitions and
    /// the drags, plus the solves.
    ///
    /// 1. The solve iteration (+2224) gets `iteration`, and the steps run in the scope of a
    ///    `DCM2_internal_evaluate_manager(globals, true)` (the manager globals byte +33).
    /// 2. `reset_checkers_excluding(1)`: the re-evaluate checker goes. The dragging result becomes `DCM_DRAG_FAILED`,
    ///    and the evaluation type 3.
    /// 3. An abort or no drag positions cache gives these results.
    /// 4. The drags of the cache, `partition()`, and the dynamic evaluate checker of the cache
    ///    (`DCM2_dynamic_evaluate_checker(cache, mode)`, 0x6a25d0): a checker that agrees (`verify_state`, 0x6a2720:
    ///    the count, the option, the mode, the nodes, and their creation numbers) stays, else a new one replaces it.
    ///    Its count goes up by 1.
    /// 5. The manager byte +56 is 0 with drags. The stack: `stack_partitions` for the counts 1 and 2, else the
    ///    partitions of the drags (`DCM2_partition_dragged`).
    /// 6. Each partition of the stack that is not empty gets the partition drag (`pgm_drag_partition`) with its drags. A
    ///    partition with the dragging result `DCM_DRAG_FAILED` makes the result `DCM_DRAG_FAILED`, else it is
    ///    `DCM_DRAG_SUCCEEDED`.
    /// 7. With no abort, the evaluation type is 0 if no partition used its plan again, 2 if each did, and 1 for some.
    ///    The byte +56 gets its old value.
    ///
    /// # Panics
    ///
    /// For a null entry of the cache (after a failed `add_drag_links`), with the manager words +2240 (the changed
    /// statuses of `DCM_changed_d`), and for the stops of the partition drags.
    pub fn pgm_internal_transform_and_evaluate(
        &mut self,
        mode: i32,
        chiralities: bool,
        a4: bool,
        iteration: i32,
    ) -> (i32, DraggingResult) {
        self.solve_iteration = iteration;
        let saved = self.pgm.in_pgm_internal_evaluate;
        self.pgm.in_pgm_internal_evaluate = self.pgm.positions.is_some();
        let result = self.pgm_transform_and_evaluate_steps(mode, chiralities, a4);
        self.pgm.in_pgm_internal_evaluate = saved;
        result
    }

    /// The steps of [`Self::pgm_internal_transform_and_evaluate`] in the scope of the internal evaluate manager.
    fn pgm_transform_and_evaluate_steps(&mut self, mode: i32, chiralities: bool, a4: bool) -> (i32, DraggingResult) {
        self.re_evaluate_checker = None;
        self.last_result = dcm_types::enums::EvaluationType::EvalAborted;
        if self.user_abort(false) {
            return (self.last_result as i32, DraggingResult::Failed);
        }
        let Some(cache) = self.pgm.drag.clone() else {
            return (self.last_result as i32, DraggingResult::Failed);
        };
        let n = cache.positions.len();
        let mut drags = Vec::with_capacity(n);
        for i in 0..n {
            let Some(g) = cache.drag_gnode(i) else {
                not_ported(
                    "internal_transform_and_evaluate with a null entry of the drag positions cache",
                    0x82_7660,
                );
            };
            let (transform, _) = self.drag_cache_transform(i);
            drags.push(CacheDrag {
                g,
                transform,
                radius: cache.drag_radius(i),
                kind: cache.drag_type(i),
            });
        }
        self.partition();
        let configuration = DynamicEvaluateChecker {
            count: 0,
            nodes: drags.iter().map(|d| d.g).collect(),
            creation_numbers: drags.iter().map(|d| self.geometry(d.g).creation_number).collect(),
            transformations: drags.iter().map(|d| d.kind).collect(),
            option: cache.option,
            mode,
        };
        let checker = match self.dynamic_checker.take() {
            Some(c)
                if c.nodes == configuration.nodes
                    && c.creation_numbers == configuration.creation_numbers
                    && c.option == configuration.option
                    && c.mode == mode =>
            {
                c
            }
            _ => configuration,
        };
        let count = checker.count + 1;
        self.dynamic_checker = Some(DynamicEvaluateChecker { count, ..checker });
        if self.manager_changed != [0, 0] {
            not_ported(
                "internal_transform_and_evaluate with the changed statuses of the manager (+2240, partition_changed)",
                0x82_7660,
            );
        }
        let byte_56 = self.depths_from_driving;
        if n != 0 {
            self.depths_from_driving = false;
        }
        let stack = if count <= 2 {
            self.stack_partitions()
        } else {
            let as_drags: Vec<Drag> = drags.iter().map(|d| library_drag(d, 0)).collect();
            self.dragged_partitions(&as_drags)
        };
        let args = PartitionDrag {
            option: cache.option,
            mode,
            one_transform: cache.one_transform,
            undo_previous: cache.kind == UNDO_PREVIOUS_TYPE,
            chiralities,
        };
        if a4 {
            not_ported(
                "the partition drag of internal_transform_and_evaluate with the argument a13 (slot 64 of the null \
                 partition object +3280)",
                0x65_c9a0,
            );
        }
        let (mut reused, mut counted) = (0, 0);
        let mut outcome = DraggingResult::Succeeded;
        for p in stack {
            if self.is_empty_partition(p) {
                continue;
            }
            self.use_g2(p);
            let own = self.partition_cache_drags(p, &drags);
            let (incremental, result) = self.pgm_drag_partition(p, &own, args);
            counted += 1;
            if incremental {
                reused += 1;
            }
            if result == DraggingResult::Failed {
                outcome = DraggingResult::Failed;
            }
        }
        if !self.user_abort(false) {
            self.last_result = match reused {
                0 => dcm_types::enums::EvaluationType::FullEval,
                r if counted <= r => dcm_types::enums::EvaluationType::FullyIncrementalEval,
                _ => dcm_types::enums::EvaluationType::PartiallyIncrementalEval,
            };
        }
        self.depths_from_driving = byte_56;
        (self.last_result as i32, outcome)
    }

    /// The drags of the partition `p` that `DCM2_partition_dragged` (0x6ab260) gives: each drag of a node in `p`, and
    /// a copy for each part child of a dragged node in `p`, in the order of the drags (refer to
    /// `System::partition_drags`). O(n·k) in the drags and their part children.
    fn partition_cache_drags(&self, p: Id<Partition>, drags: &[CacheDrag]) -> Vec<CacheDrag> {
        let mut out = Vec::new();
        for d in drags {
            if self.partition_of(d.g) == p {
                out.push(*d);
            }
            for &child in &self.g_nodes[d.g].part_children {
                if self.partition_of(child) == p {
                    out.push(CacheDrag { g: child, ..*d });
                }
            }
        }
        out
    }

    /// `DCM2_idimension_system::internal_transform_and_evaluate(true, n, gs, ts, radii, types, &result, option,
    /// mode, a10, a11, a12, false, null)` (0x65c9a0) of the partition `p`. The result is `true` if the partition used
    /// the plan of its last drag, and the dragging result. O(n²) in the nodes, as the plan, plus the computes.
    ///
    /// 1. The last status 1 (+2820). The drag state check: a state that does not agree (with the types as the
    ///    dragging transformations, a10 as the byte +48, and a11 as the undo mode) is saved, and the last command
    ///    becomes 0. `set_solving_mode`, the byte +2592 = a10, and the result `DCM_DRAG_FAILED`.
    /// 2. [`Self::pgm_internal_prepare_for_drag`] with the command 5 for a11, else 3.
    /// 3. With `e_status` (a drag after a drag): `set_bond_chiralities(a12)`, and with an incremental status that is
    ///    not 1, the result `true` and `set_incrementals(true)`. Else the resolve with the dragged nodes and the
    ///    jiggle, the statuses of the dimension list and the system dimension list from the present state, the abort
    ///    test (an abort gives `reset_drag` on each drag, `clean_up_abort`, and `false`),
    ///    `set_bond_chiralities(a12)`, `initialise_for_resolve(false)`, and with an incremental status that is not 1
    ///    `set_incrementals(true)`. The result of this path is the result of the abort test, `false`.
    /// 4. `any_overdefined(true)` gives `set_all_compute_results(2)`, which has no reader here.
    /// 5. The apply state 4 for a11, else 1, `reset_for_compute_for_drag(true)` (a failure gives `clean_up_abort` and `false`),
    ///    `activate_transient_bonds`, `regenerate_if_parametric` on each drag from the last, and
    ///    `set_starting_positions_for_non_regenerated_parametrics(a11)` (a failure gives `clean_up_abort`).
    /// 6. Without a12, slot 108 (`set_drag_transform(type, T, r, true)`) of each dragged node from the last with the
    ///    status 11 or that cannot move (slot 94). Then `passify_transient_bonds` and `compute_incrementally` (a
    ///    failure gives `false`).
    /// 7. A complete compute (+2813) with the incremental status 3 gives the status 0. The dragging result is
    ///    [`Self::pgm_dragged_geometry_result`], then [`Self::pgm_drag_tidy_up`], whose output `true` gives
    ///    `DCM_DRAG_FAILED`. The abort test, and with the result `true`, `set_fully_incremental`.
    ///
    /// # Panics
    ///
    /// For a parametric curve in the drags (`regenerate_if_parametric`, task B.3), for a12 false (slot 108 of the
    /// dragged nodes in the PGM), and for the stops of the steps.
    fn pgm_drag_partition(
        &mut self,
        p: Id<Partition>,
        drags: &[CacheDrag],
        args: PartitionDrag,
    ) -> (bool, DraggingResult) {
        const FAILED: (bool, DraggingResult) = (false, DraggingResult::Failed);
        let q = &self.partitions[p];
        let pgm_geometry = [q.unknown, q.resolved, q.unresolved]
            .into_iter()
            .flat_map(|list| self.g_list_tree(list))
            .any(|g| self.geometry(g).pgm.frustum);
        if pgm_geometry {
            // An open difference: in the pgm seed 1581 the original sends slot 31 of the profile manager (the
            // transform of the PGM frustum) for the point `app#15` of the interface in the slot 84 after this drag,
            // and the port does not (53 sessions of the pgm profile end with this difference).
            not_ported(
                "the partition drag of internal_transform_and_evaluate with a geometry of the PGM frustum (the \
                 transform of the PGM point after the drag differs)",
                0x65_c9a0,
            );
        }
        self.partitions[p].selector = true;
        let as_drags: Vec<Drag> = drags.iter().map(|d| library_drag(d, d.kind)).collect();
        if !self.verify_drag_state(
            p,
            &as_drags,
            args.option,
            args.mode,
            args.one_transform,
            args.undo_previous,
        ) {
            self.save_drag_state(
                p,
                &as_drags,
                args.option,
                args.mode,
                args.one_transform,
                args.undo_previous,
            );
            self.partitions[p].last_command = 0;
        }
        self.set_solving_mode(p, args.mode);
        self.partitions[p].drag_a8 = args.one_transform;
        let command = if args.undo_previous { 5 } else { 3 };
        self.pgm_internal_prepare_for_drag(p, drags, command);
        let result;
        if self.partitions[p].e_status == 0 {
            let nodes: Vec<Id<GNode>> = drags.iter().map(|d| d.g).collect();
            self.resolve_geometries_with(p, &nodes, true);
            let k = crate::system::edit::status_slot(self.globals.apply_state.0);
            let q = &self.partitions[p];
            for list in [q.dimensions, q.system_dimensions] {
                for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                    let node = &mut self.d_nodes[d];
                    node.s_status = [node.s_status[k]; 3];
                    node.stored_status = [node.s_status[k]; 2];
                }
            }
            result = self.user_abort(false);
            if result {
                let arrays = self.partitions[p].drag_arrays.clone();
                for (&g, &kind) in arrays.nodes.iter().zip(&arrays.types) {
                    self.reset_drag(g, kind);
                }
                self.clean_up_abort(p);
                return FAILED;
            }
            self.set_bond_chiralities(p, args.chiralities);
            self.initialise_for_resolve_partition(p);
            if self.partitions[p].incremental_status != 1 {
                self.set_incrementals(p, true);
            }
        } else {
            result = true;
            self.set_bond_chiralities(p, args.chiralities);
            if self.partitions[p].incremental_status != 1 {
                self.set_incrementals(p, true);
            }
        }
        // `any_overdefined(true)` gives `set_all_compute_results(2)`: the compute results have no reader here (refer
        // to the internal evaluate).
        let _ = self.any_overdefined_internal(p);
        // The decompiled text gives the state 1. The disassembly enters the call (0x65ccc5) with the state 1
        // (0x65ccc0) or 4 (0x65ce70) by the test of a11 (`test bl, bl` at 0x65ccb8 and 0x65cfe5, with `ebx` = a11 from
        // 0x65c9f9), as `drag` (0x438850) does with its undo mode.
        let state = if args.undo_previous { 4 } else { 1 };
        self.set_apply_transforms(p, ApplyState(state));
        if !self.reset_for_compute_for_drag(p, true) {
            self.clean_up_abort(p);
            return FAILED;
        }
        let resolved = self.partitions[p].resolved;
        self.activate_transient_bonds_of_list(resolved);
        for d in drags.iter().rev() {
            assert!(
                !(4..=6).contains(&self.geometry(d.g).kind.0),
                "regenerate_if_parametric (0x7966c0) comes with task B.3"
            );
        }
        if !self.set_starting_positions_for_non_regenerated_parametrics(p, args.undo_previous) {
            self.clean_up_abort(p);
            return FAILED;
        }
        if !args.chiralities {
            for d in drags.iter().rev() {
                if self.s_status(d.g) == RESOLVED || self.unmovable(d.g) {
                    not_ported(
                        "set_drag_transform (slot 108) of a dragged node in the partition drag of the PGM with a12 \
                         false",
                        0x65_c9a0,
                    );
                }
            }
        }
        self.passify_transient_bonds_of_list(resolved);
        if !self.compute_incrementally(p) {
            return FAILED;
        }
        if self.partitions[p].compute_complete && self.partitions[p].incremental_status == 3 {
            self.set_incremental_status(p, 0);
        }
        let mut outcome = self.pgm_dragged_geometry_result(p, drags.len(), args.option);
        if self.pgm_drag_tidy_up(p) {
            outcome = DraggingResult::Failed;
        }
        let _ = self.user_abort(false);
        if result {
            self.set_fully_incremental(p);
        }
        (result, outcome)
    }

    /// `DCM2_idimension_system::internal_prepare_for_drag(n, gs, types, ts, radii, command, a7, &last)` (0x65c250) of
    /// the partition `p`. O(n log n) in the nodes, as `order_dcm`.
    ///
    /// 1. The byte +2785 = 0 and `enable_parametric_cacheing`.
    /// 2. A reset partition (the last command 0): `set_executing(command)`, `reset(false, false, true, false)`, and
    ///    with an empty unknown list the end. Else the apply state 1, `order_dcm` with `drag_list_order` (option
    ///    10160), and `initialise_nodes(true)`.
    /// 3. Else by `e_status`: 3 gives `toggle_to_inter_status`, the "inter" curves of the splines, and `e_status` 1.
    ///    1 gives `inter_eq_current` and the "inter" curves. 2 gives `toggle_status`, the exchange of the curves
    ///    "previous" and "inter" with the reload of "previous", then `toggle_to_inter_status` for the last `e_status`
    ///    3, else `inter_eq_current`, and `e_status` 1.
    /// 4. `set_executing(command)`, `reset_drag_and_move_arrays(true)`, and the drag arrays: for each drag, the node,
    ///    the type, the identity transform, and the value 0. A node that is not fixed by a lock gets the transform of
    ///    the drag, and with a radius, offset (5), or scale (6) drag type the radius. A transform that is the identity
    ///    to the relative resolution and the linear accuracy gives the node the bit 0x100 of +488. With `e_status` 0,
    ///    `init_drag` with the type (the type 8 of a member of a set of a type other than 7 becomes 0).
    /// 5. `replace_offsets`.
    fn pgm_internal_prepare_for_drag(&mut self, p: Id<Partition>, drags: &[CacheDrag], command: i32) {
        self.partitions[p].solved_statuses_set = false;
        let q = &self.partitions[p];
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        for list in [unknown, resolved, unresolved] {
            self.enable_cacheing(list);
        }
        if self.partitions[p].last_command == 0 {
            self.partitions[p].last_command = command;
            self.reset_with(p, false, false, true, false);
            if self.g_lists[self.partitions[p].unknown].is_empty() {
                return;
            }
            self.set_apply_transforms(p, ApplyState(1));
            // `drag_list_order` (0x68ba00): option 10160 (`FORDER_DRAG`).
            if self.globals.options.flag(10160) {
                self.order_dcm(p);
            }
            self.initialise_nodes(p, true);
        } else {
            match self.partitions[p].e_status {
                3 => {
                    self.toggle_to_inter_status(p);
                    self.drag_splines_inter_eq_current(p);
                    self.partitions[p].e_status = 1;
                }
                1 => {
                    self.inter_eq_current(p);
                    self.drag_splines_inter_eq_current(p);
                }
                2 => {
                    self.toggle_status(p);
                    self.drag_splines_after_undo(p);
                    if self.partitions[p].last_e_status == 3 {
                        self.toggle_to_inter_status(p);
                    } else {
                        self.inter_eq_current(p);
                    }
                    self.partitions[p].e_status = 1;
                }
                _ => {}
            }
        }
        self.partitions[p].last_command = command;
        self.reset_drag_and_move_arrays(p);
        let (epsilon, accuracy) = (self.globals.resolutions.relative, self.globals.linear_accuracy);
        let mut arrays = DragArrays::default();
        for d in drags {
            let g = d.g;
            let mut t = Transform2d::IDENTITY;
            t.set_identity();
            let mut value = 0.0;
            if !self.fixing_by_lock(g) {
                t.copy_from(&d.transform);
                if dragging_radius(d.kind) || matches!(d.kind, 5 | 6) {
                    value = d.radius;
                }
            }
            if t.am_i_identity(epsilon, accuracy) {
                self.g_nodes[g].flags |= G_DRAG_IDENTITY;
            }
            if self.partitions[p].e_status == 0 {
                let data_kind = match self.my_set(g) {
                    Some(set) if d.kind == 8 => {
                        if self.geometry(set).kind.0 == 7 {
                            8
                        } else {
                            0
                        }
                    }
                    _ => d.kind,
                };
                self.init_drag(g, data_kind);
            }
            arrays.nodes.push(g);
            arrays.types.push(d.kind);
            arrays.transforms.push(t);
            arrays.values.push(value);
        }
        self.partitions[p].drag_arrays = arrays;
        self.replace_offsets(p);
    }

    /// `DCM2_idimension_system::pgm_dragged_geometry_result(n, option, a3, a4)` (0x818660) of the partition `p` with
    /// the drag arrays: `DCM_DRAG_FAILED` if a dragged node failed its drag (`drag_failed`, 0x431580, with its type),
    /// else `DCM_DRAG_SUCCEEDED`. With no drag the result is 0 (`DCM_DRAG_SUCCEEDED`). O(n) in the drags.
    ///
    /// # Panics
    ///
    /// For the option `DCM_DRAG_SPECIFIC`, which also tests the transforms and the radii of the drags.
    fn pgm_dragged_geometry_result(&self, p: Id<Partition>, n: usize, option: i32) -> DraggingResult {
        if option == DRAG_SPECIFIC {
            not_ported(
                "pgm_dragged_geometry_result with DCM_DRAG_SPECIFIC (the transforms and the radii of the drags)",
                0x81_8660,
            );
        }
        let arrays = &self.partitions[p].drag_arrays;
        for i in 0..n.min(arrays.nodes.len()) {
            if self.drag_failed(arrays.nodes[i], arrays.types[i]) {
                return DraggingResult::Failed;
            }
        }
        DraggingResult::Succeeded
    }

    /// `DCM2_idimension_system::internal_tidy_up(&out, false, false, null)` (0x65c760) of the partition `p`: the path
    /// of the PGM drag. The result is the output `out`: `true` if `post_solve_satisfied` failed first. O(n).
    ///
    /// `process_statuses(0, true, false, false)`, `fix_inverted_roots`, then `post_solve_satisfied`. A failure gives
    /// `process_statuses(1, false, false, false)` and `post_solve_satisfied` again, and a second failure
    /// `process_statuses(2, false, false, false)`. Then `process_lock_statuses`, `DCM2_output_inversions` on the
    /// resolved list, `DCM2_dynamic_root_update` on the dimension, the system dimension, and the auto-dimension list,
    /// `update_help_points` on the dimension and the system dimension list, `mark_angle_underdefined`, the last
    /// `e_status` from `e_status`, `e_status` 1, the cache status 3, `disable_parametric_cacheing`,
    /// `switch_off_temp_t_nodes`, the unambiguous decision watermark 0, and the undo position 1.
    ///
    /// # Panics
    ///
    /// For the stops of `process_statuses` and of the inversions of a solved circle.
    fn pgm_drag_tidy_up(&mut self, p: Id<Partition>) -> bool {
        self.process_statuses_with(p, 0, true, false, false);
        self.fix_inverted_roots(p);
        let failed = if self.post_solve_satisfied(p) {
            false
        } else {
            self.process_statuses_with(p, 1, false, false, false);
            if !self.post_solve_satisfied(p) {
                self.process_statuses_with(p, 2, false, false, false);
            }
            true
        };
        self.process_lock_statuses(p);
        self.output_inversions_of(p);
        let q = &self.partitions[p];
        for list in [q.dimensions, q.system_dimensions, q.auto_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_dynamic_root_update(d);
            }
        }
        self.update_help_points(p);
        self.mark_angle_underdefined(p);
        let partition = &mut self.partitions[p];
        partition.last_e_status = partition.e_status;
        partition.e_status = 1;
        if self.globals.cache_status != 3 {
            self.globals.cache_status = 3;
        }
        self.disable_parametric_cacheing(p);
        self.switch_off_temp_t_nodes();
        let partition = &mut self.partitions[p];
        partition.unambiguous_watermark = false;
        partition.undo_position = 1;
        failed
    }
}

/// The library form of a drag of the cache for the drag state check and the dragged partitions: the node, the value
/// (the radius), and `transformation` (the drag type for the drag state check). The matrix has no reader there.
fn library_drag(d: &CacheDrag, transformation: i32) -> Drag {
    Drag {
        node: d.g,
        matrix: [[0.0; 3]; 3],
        value: d.radius,
        transformation,
    }
}
