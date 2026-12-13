//! Slot 70 of the interface: `DCM2_profile_itf_impl::internal_evaluate` (0x8106e0), the solve of the partitions
//! for the evaluate script of the profile manager.
//!
//! The interface calls `DCM2_idim_sys_manager::internal_evaluate` (0x826f10), which solves each partition that
//! changed with `DCM2_idimension_system::internal_evaluate(true, …)` (0x65d330). The partition solve is the
//! `evaluate` of the library (0x64f570) with three differences: `internal_prepare` (0x65d140) keeps the plan of the
//! last solve (the last command 1, 2, or 6), the starting positions of the parametric curves that are not
//! regenerated come from the geometry positions cache, and `internal_tidy_up` (0x65c760) replaces `tidy_up`.
//!
//! The partition object +3280 of the original is null in the port, thus its slots do not occur.

use dcm_frustum::app::Application;
use dcm_types::enums::{EvaluationType, SolvingMode};

use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::ApplyState;
use crate::system::edit::status_slot;
use crate::system::manager::ReEvaluateChecker;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The key of option 1038100 (`FX2D_BEHAVIOUR`): with it on, the interface sets option 10440 to 0 during the call.
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// The arguments of slot 70 after the node list and the solving mode, in the order of the interface.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct InternalEvaluate {
    /// The fifth argument: keep the normal positions of the help points during the solve (the manager argument a4,
    /// and the partition argument a5, which also selects the jiggled compute)
    pub help_points: bool,
    /// The sixth argument (the manager argument a5, the partition argument a6: the undo mode of the starting
    /// positions)
    pub undo_mode: bool,
    /// The eighth argument (the manager argument a6, the partition argument a7: the argument of
    /// `set_bond_chiralities`)
    pub chiralities: bool,
    /// The ninth argument (the manager argument a7, the partition argument a8: no step handlers)
    pub no_step_handlers: bool,
    /// The tenth argument: the PGM solve iteration (`set_pgm_solve_iteration`, 0x6937b0)
    pub iteration: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_profile_itf_impl::internal_evaluate(n, gs, mode, …, &evaluation, …)` (0x8106e0) and
    /// `DCM2_idim_sys_manager::internal_evaluate` (0x826f10): the result is the `DCM_evaluation_type` of the output.
    /// O(n) in the partitions and the listed nodes, plus the solves.
    ///
    /// 1. The solve iteration (manager +2224) gets the argument, and the steps run in the scope of a
    ///    `DCM2_internal_evaluate_manager(globals, true)` (the manager globals byte +33).
    /// 2. With `help_points`, each entry of the help point positions cache keeps the normal position of its help
    ///    object (`store_normal_help_point_positions`, 0x619510).
    /// 3. `reset_checkers_excluding(0)`: the dynamic evaluate checker goes. The result (+1124) becomes 3.
    /// 4. `partition()`, then the re-evaluate checker: a checker with other arguments is replaced, and its count
    ///    goes up by 1. Then `update_changed` (0x68be70): the byte +1121 is 1 if a partition has a changed status of
    ///    1, 2, or 3.
    /// 5. The stack: each partition of the list, from the head, except a partition with a count of more than 2, the
    ///    byte +1121, and no change since its last solve (it counts as a success). The listed nodes of the partitions
    ///    of the stack go to the solves (`DCM2_partition`, 0x6a9e20). With a listed node, the manager byte +56 is 0
    ///    during the solves.
    /// 6. [`Self::pgm_internal_evaluate_partition`] on each partition of the stack, in its g2 globals.
    /// 7. With no abort: `e_status` 0 of the last partition gives 4 (`DCM_NOT_EVAL`). Else 0 with no success, 2 if
    ///    each partition succeeded, and 1 for some.
    /// 8. With `help_points`, each help object goes back to its normal position
    ///    (`transform_help_points_to_normal_positions`, 0x619590).
    ///
    /// # Panics
    ///
    /// With option 1038100 on (`DCM2_temp_set_option` of option 10440), for a solving mode that is not a
    /// `DCM_solving_mode`, and for the stops of the partition solve.
    pub(crate) fn pgm_internal_evaluate(&mut self, nodes: &[Id<GNode>], mode: i32, args: InternalEvaluate) -> i32 {
        if self.globals.options.flag(X2D_BEHAVIOUR) {
            not_ported(
                "DCM2_temp_set_option of option 10440 in internal_evaluate with option 1038100 on",
                0x81_06e0,
            );
        }
        let Ok(solving) = SolvingMode::try_from(dcm_types::ffi::DCM_solving_mode(mode)) else {
            not_ported(&format!("internal_evaluate with the solving mode {mode}"), 0x82_6f10);
        };
        self.solve_iteration = args.iteration;
        let saved = self.pgm.in_pgm_internal_evaluate;
        self.pgm.in_pgm_internal_evaluate = self.pgm.positions.is_some();
        if args.help_points {
            self.store_normal_help_point_positions();
        }
        self.dynamic_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        self.partition();
        let checker = match self.re_evaluate_checker.take() {
            Some(c) if c.verify_state(nodes, false, solving) => c,
            _ => ReEvaluateChecker::new(nodes, false, solving),
        };
        let count = checker.count + 1;
        self.re_evaluate_checker = Some(ReEvaluateChecker { count, ..checker });
        self.changes_marked = self
            .partition_list
            .iter()
            .any(|&p| matches!(self.partitions[p].changed_status, 1..=3));
        let mut skipped = 0;
        let mut stack = Vec::with_capacity(self.partition_list.len());
        for &p in &self.partition_list {
            let q = &self.partitions[p];
            let unchanged = q.e_status == 1
                && q.last_e_status == 1
                && q.changed_status == 0
                && q.changed_status_copy == 0
                && q.flips.is_empty();
            if count > 2 && self.changes_marked && unchanged {
                skipped += 1;
            } else {
                stack.push(p);
            }
        }
        let kept: Vec<Id<GNode>> = nodes
            .iter()
            .copied()
            .filter(|&g| stack.contains(&self.partition_of(g)))
            .collect();
        let lists = self.listed_by_partition(&stack, &kept);
        let byte_56 = self.depths_from_driving;
        if !kept.is_empty() {
            self.depths_from_driving = false;
        }
        let mut successes = skipped;
        for (&p, list) in stack.iter().zip(&lists) {
            self.use_g2(p);
            if self.pgm_internal_evaluate_partition(p, list, mode, args) {
                successes += 1;
            }
        }
        let total = skipped + stack.len();
        // The last partition of the loops: the last solved partition, or the tail of the list, where the walk of the
        // original starts and stops.
        let last = stack.last().or_else(|| self.partition_list.last()).copied();
        if !self.user_abort(false) {
            self.last_result = match last.map(|p| self.partitions[p].e_status) {
                Some(0) | None => EvaluationType::NotEval,
                _ if successes == 0 => EvaluationType::FullEval,
                _ if total <= successes => EvaluationType::FullyIncrementalEval,
                _ => EvaluationType::PartiallyIncrementalEval,
            };
        }
        if args.help_points {
            self.transform_help_points_to_normal_positions();
        }
        self.depths_from_driving = byte_56;
        self.pgm.in_pgm_internal_evaluate = saved;
        self.last_result as i32
    }

    /// `DCM2_idimension_system::internal_evaluate(true, n, list, mode, …)` (0x65d330) of the partition `p` with the
    /// listed nodes `list`. The result is `true` if the partition used the plan of its last solve. O(n log n) in the
    /// nodes, as the resolve.
    ///
    /// 1. `set_solving_mode`, the byte +2436 = 1, the changed flag of the deduce object, `calculate_changed_status`,
    ///    the copy of the changed status (+2780), and the last status 1 (+2820).
    /// 2. [`Self::pgm_internal_prepare`]. An abort gives `false` after `clean_up_abort`.
    /// 3. A full prepare (the last command 1): `ask_pgm_to_set_pgm_redundant_nodes` (`true`), then
    ///    `resolve_geometries(n, list, 0, false, false)`. The result is then `false`.
    /// 4. Without `help_points`: `set_bond_chiralities(chiralities)` (0x822620, `Self::set_bond_chiralities`). The
    ///    result `false` gives `clean_up_abort` and the result of the prepare. The mock of the oracle answers 0 to
    ///    slot 18 of the profile manager, thus the result is `false` unless the function returns before its walks.
    /// 5. After a resolve: `process_soft_references(n, list)`, and without the manager globals byte +24,
    ///    `initialise_for_resolve(false)` of the partition.
    /// 6. With an over-defined node (`any_overdefined(true)`), `set_all_compute_results(2)`: the port does not keep
    ///    the compute results, because only `compute_result` of `internal_tidy_up` reads them, with an argument that
    ///    the internal evaluate does not give.
    /// 7. The compute in the apply state 4 + `help_points` (with "use best code", the state 4 + `help_points` −
    ///    3 without `undo_mode`): `reset_for_compute(true)`, `initialise_step_handlers(true)` unless
    ///    `no_step_handlers`, `set_starting_positions_for_non_regenerated_parametrics(undo_mode)`, with `help_points`
    ///    `jiggle_nodes`, and `compute_resolved(help_points, false, false)`. A failed step gives `clean_up_abort`.
    /// 8. Without `help_points`: `position_soft_references`.
    /// 9. [`Self::pgm_internal_tidy_up`], the bytes +2805 = 0 and +2806 = 1, `reset_changed_status(true, false)`, and
    ///    for the result `true`, `set_fully_incremental`.
    ///
    /// # Panics
    ///
    /// Without `help_points`, when `set_bond_chiralities` gives `true` (the compute in the apply state 4 with no
    /// jiggle, `position_soft_references`, and `internal_tidy_up` with `a5` false have no port), for the manager
    /// globals byte +24, and for the stops of the steps.
    fn pgm_internal_evaluate_partition(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        mode: i32,
        args: InternalEvaluate,
    ) -> bool {
        self.set_solving_mode(p, mode);
        self.partitions[p].compute_statuses = true;
        self.partitions[p].deduce.changed = true;
        self.calculate_changed_status(p);
        let partition = &mut self.partitions[p];
        partition.changed_status_copy = partition.changed_status;
        partition.selector = true;
        let Some(mut result) = self.pgm_internal_prepare(p, args.undo_mode) else {
            self.clean_up_abort(p);
            return false;
        };
        let mut resolved = false;
        if self.partitions[p].last_command == 1 {
            resolved = self.resolve_geometries_listed(p, list);
            if !resolved {
                self.clean_up_abort(p);
                return false;
            }
            result = false;
        }
        if !args.help_points {
            if !self.set_bond_chiralities(p, args.chiralities) {
                self.clean_up_abort(p);
                return result;
            }
            not_ported(
                "DCM2_idimension_system::internal_evaluate without the help point argument after set_bond_chiralities \
                 with the result true (the compute in the apply state 4 with no jiggle, position_soft_references, and \
                 internal_tidy_up with a5 false)",
                0x65_d330,
            );
        }
        if resolved {
            if !self.process_soft_references(p, list) {
                self.clean_up_abort(p);
                return result;
            }
            if self.pgm.internal_evaluate {
                not_ported(
                    "DCM2_idimension_system::internal_evaluate with the manager globals byte +24",
                    0x65_d330,
                );
            }
            self.initialise_for_resolve_partition(p);
        }
        // `any_overdefined(true)` with the partition object +3280 null: `set_all_compute_results(2)` has no reader on
        // this path.
        let _ = self.any_overdefined_internal(p);
        let state = if self.globals.use_best_code {
            if args.undo_mode { 5 } else { 2 }
        } else {
            5
        };
        let saved_state = self.globals.apply_state;
        self.globals.apply_state = ApplyState(state);
        let computed = self.reset_for_compute(p, true)
            && (args.no_step_handlers || self.initialise_step_handlers(p, true))
            && self.set_starting_positions_for_non_regenerated_parametrics(p, args.undo_mode)
            && {
                self.jiggle_resolved_list(p, 1.0);
                self.jiggle_unresolved_list(p, 1.0);
                self.dynamic_root_update_lists(p);
                self.compute_resolved(p, true, false, false)
            };
        if !computed {
            self.clean_up_abort(p);
            self.globals.apply_state = saved_state;
            return result;
        }
        self.globals.apply_state = saved_state;
        self.pgm_internal_tidy_up(p);
        let partition = &mut self.partitions[p];
        partition.stale = false;
        partition.evaluated = true;
        self.reset_changed_status(p, true, false);
        if result {
            self.set_fully_incremental(p);
        }
        result
    }

    /// `DCM2_idimension_system::internal_prepare(&last, undo_mode)` (0x65d140) of the partition `p`. The result is
    /// `None` after a user abort, else the result of the incremental path. O(n log n) in the nodes, as `order_dcm`.
    ///
    /// After the byte +2785 = 0 and the abort test, `enable_parametric_cacheing` on the unknown, the resolved, and the
    /// unresolved list. The incremental path (the last command 1, 2, or 6): for `e_status` 2, `toggle_status` and
    /// `undo_spline_and_conic_control_points(false)`. Then `inter_eq_current`,
    /// `splines_and_conics_inter_eq_current(false)` (only with a spline or a conic in the global data), and
    /// `update_inversion_inter_caches`. Then `re_initialise(false)` on the resolved, the unknown, and the unresolved
    /// list in the apply state 0, `e_status` 1, and the last command 6. The result is `true` (v3, the test of the
    /// last command) for each `e_status`.
    ///
    /// The out-parameter of the original (the last status 1 for `e_status` 1) has no reader: `internal_evaluate`
    /// (0x65d330) keeps the return value v15, and not the out-parameter v28. Measured in the `pgm` seed 2163: a
    /// partition with `e_status` 2 counts as a success, and the evaluation type of slot 70 is 2.
    ///
    /// The full path: `reset(false, false, false, false)`, the last command 1, the apply state 1,
    /// `reset_inversion_caches`, `order_dcm` with the manager globals byte +244, and `initialise_nodes(true)`. The
    /// result is `false` there: the original returns 1, and `internal_evaluate` writes 0 after the resolve. The
    /// `undo_mode` argument has no reader.
    fn pgm_internal_prepare(&mut self, p: Id<Partition>, _undo_mode: bool) -> Option<bool> {
        self.partitions[p].solved_statuses_set = false;
        if self.user_abort(false) {
            return None;
        }
        let q = &self.partitions[p];
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        for list in [unknown, resolved, unresolved] {
            self.enable_cacheing(list);
        }
        if !matches!(self.partitions[p].last_command, 1 | 2 | 6) {
            self.reset(p, false);
            self.partitions[p].last_command = 1;
            self.globals.apply_state = ApplyState(1);
            self.reset_inversion_caches(p);
            if self.globals.order_in_prepare {
                self.order_dcm(p);
            }
            self.initialise_nodes(p, true);
            return Some(false);
        }
        for list in [unresolved, resolved, unknown] {
            self.check_incremental_splines(list);
        }
        let e_status = self.partitions[p].e_status;
        if e_status == 2 {
            self.toggle_status(p);
            self.splines_undo_control_points(unresolved);
            self.splines_undo_control_points(resolved);
        }
        self.inter_eq_current(p);
        let counts = &self.partitions[p].global_data;
        if counts.splines != 0 || counts.conics != 0 {
            for list in [unknown, resolved, unresolved] {
                self.splines_inter_eq_current(list);
            }
        }
        self.update_inversion_inter_caches(p);
        let state = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        // `DCM2_g_node_list::re_initialise(false)` (0x726190) also walks the member list of a set, after the set.
        for list in [resolved, unknown, unresolved] {
            for g in self.g_list_tree(list) {
                self.update_geometry_object(g);
                self.re_initialise(g);
            }
        }
        self.globals.apply_state = state;
        let partition = &mut self.partitions[p];
        partition.e_status = 1;
        partition.last_command = 6;
        Some(true)
    }

    /// `DCM2_idimension_system::initialise_for_resolve(false)` (0x6382d0): `initialise_for_resolve(false)` on the
    /// resolved, the unknown, and the unresolved list, then `initialise_help_point_transforms` on the dimension and
    /// the system dimension list. O(n).
    pub(super) fn initialise_for_resolve_partition(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        let lists = [q.resolved, q.unknown, q.unresolved];
        for list in lists {
            self.initialise_for_resolve(list, false);
        }
        self.initialise_help_point_transforms(p);
    }

    /// `DCM2_idimension_system::any_overdefined(true)` (0x535800): a d node of the dimension list, an r node of the
    /// radius list, or an e node of the equation list has the internal status 1, 2, or 3 (`DCM2_s_node::status` in
    /// the present apply state), or the unresolved list is not empty. O(n).
    pub(super) fn any_overdefined_internal(&self, p: Id<Partition>) -> bool {
        let k = status_slot(self.globals.apply_state.0);
        let over = |s: &[i32; 3]| matches!(s[k], 1..=3);
        let q = &self.partitions[p];
        nodes_of(&self.d_nodes, &self.d_lists, q.dimensions)
            .into_iter()
            .any(|d| over(&self.d_nodes[d].s_status))
            || !self.g_lists[q.unresolved].is_empty()
            || q.radii.is_some_and(|radii| {
                nodes_of(&self.r_nodes, &self.r_lists, radii)
                    .into_iter()
                    .any(|r| over(&self.r_nodes[r].s_status))
            })
            || q.equations.is_some_and(|equations| {
                nodes_of(&self.e_nodes, &self.e_lists, equations)
                    .into_iter()
                    .any(|e| over(&self.e_nodes[e].s_status))
            })
    }

    /// `DCM2_idimension_system::set_starting_positions_for_non_regenerated_parametrics(mode)` (0x820b30): the list
    /// function (0x820170) on the resolved, the unknown, the unresolved, the level-1, and the unresolvable list, then
    /// `update_copy_geometry_transforms_from_originals(true)` on the resolved, the unknown, and the unresolved list.
    /// The result is `true` if each step succeeds. O(n).
    ///
    /// The list function first asks slot 20 of the profile manager. Then each parametric curve (the types 4 thru 6)
    /// that is not a regenerated parametric acts with its entry of the geometry positions cache: with no entry, the
    /// result of the list is `false`. The original does not read the results of the five list walks.
    ///
    /// # Panics
    ///
    /// For the stops of the list function ([`Self::starting_positions_of_list`]), and for a copy geometry (slot 360
    /// of `update_copy_geometry_transforms_from_originals`).
    pub(super) fn set_starting_positions_for_non_regenerated_parametrics(
        &mut self,
        p: Id<Partition>,
        _undo_mode: bool,
    ) -> bool {
        let q = &self.partitions[p];
        let lists = [
            Some(q.resolved),
            Some(q.unknown),
            Some(q.unresolved),
            q.plan.level_1_list,
            q.plan.unresolvable,
        ];
        for list in lists.into_iter().flatten() {
            self.starting_positions_of_list(list);
        }
        // `update_copy_geometry_transforms_from_originals(true)` (0x8209f0) acts only on a geometry of the type 4:
        // `update_type_class_data_after_pgm` (0xb39810) is empty, and a copy gets slot 360.
        let q = &self.partitions[p];
        for list in [q.resolved, q.unknown, q.unresolved] {
            for g in self.g_list_tree(list) {
                let geometry = self.geometry(g);
                if geometry.type_bit & 0x0A70_3800 == 0
                    && geometry.kind == GeometryKind::PARAMETRIC
                    && geometry.original.is_some()
                {
                    not_ported(
                        "update_copy_geometry_transforms_from_originals of a copy geometry (slot 360) in \
                         set_starting_positions_for_non_regenerated_parametrics",
                        0x82_0b30,
                    );
                }
            }
        }
        true
    }

    /// `DCM2_g_node_list::set_starting_positions_for_non_regenerated_parametrics(mode, globals)` (0x820170) on the
    /// list `list`. O(n).
    ///
    /// The function first asks slot 20 of the profile manager (the answer v19). Then for each node from the head: the
    /// function on the member list of a set (slot 26), the function on the g node list (+16) of the dependee solver of
    /// the node (+368), and then the node itself. A set of the application (the types 7 thru 10) walks its member
    /// list.
    ///
    /// A parametric curve (the types 4 thru 6) that is not a regenerated parametric acts only with an entry of the
    /// geometry positions cache (+384), and only if its geometry is its own original (slot 1416): a copy geometry with
    /// a copy entry does not act. With no entry, the result of the walk is
    /// `false`, which the caller (0x820b30) does not read. With the answer 1, slot 4 of the entry (+32,
    /// `set_starting_position`) acts. With another answer, only the type 4 acts
    /// (`DCM2_parametric_position_cache::place_geometry_in_cached_fvalue_position`): a spline and a conic do not
    /// change. The mock of the profile manager answers 0.
    ///
    /// # Panics
    ///
    /// For a resolved set (the type 23, its member list), and for a parametric curve with an entry and the answer 1
    /// or the type 4.
    fn starting_positions_of_list(&self, list: Id<NodeList<GNode>>) {
        let answer = self.pgm.shared_manager().map_or(0, |manager| manager.iteration_query());
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.g_nodes[g].set.is_some() {
                not_ported(
                    "set_starting_positions_for_non_regenerated_parametrics of the member list of a resolved set",
                    0x82_0170,
                );
            }
            if self.g_nodes[g].app_set.is_some() {
                self.starting_positions_of_list(self.set_members_list(g));
            }
            if let Some(solver) = self.g_nodes[g].dependee_solver {
                self.starting_positions_of_list(self.dependee_solvers[solver].nodes);
            }
            let kind = self.geometry(g).kind;
            let parametric = matches!(
                kind,
                GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
            );
            if !parametric
                || self.a_regenerated_parametric(g, false)
                || self.geometry(g).position_cache.is_none()
                || self.geometry(g).original.is_some()
            {
                continue;
            }
            if answer == 1 {
                not_ported(
                    "set_starting_position (slot 4) of the cache entry of a parametric curve that is not regenerated, \
                     with the answer 1 of slot 20",
                    0x82_0170,
                );
            }
            if kind == GeometryKind::PARAMETRIC {
                not_ported(
                    "place_geometry_in_cached_fvalue_position of a parametric curve of the application in \
                     set_starting_positions_for_non_regenerated_parametrics",
                    0x82_0170,
                );
            }
        }
    }

    /// `DCM2_idimension_system::internal_tidy_up(null, true, false, null)` (0x65c760) of the partition `p`: the path
    /// of the internal evaluate (the jiggled compute, `a2` = `true`, `a3` = `false`). O(n).
    ///
    /// `fix_inverted_roots`, `process_lock_statuses`, and `reset_inverted_statuses` on the resolved list (a circle
    /// that is just inverted to the inter state reverts its inversion flag). Then `DCM2_dynamic_root_update` on the
    /// dimension, the system dimension, and the auto-dimension list, `update_help_points` on the dimension and the
    /// system dimension list, `mark_angle_underdefined`, the last `e_status` (+2792) from `e_status`, `e_status` 1,
    /// the cache status 3, `disable_parametric_cacheing`, `switch_off_temp_t_nodes` (no effect without the manager
    /// globals byte +17), the unambiguous decision watermark 0, and the undo position 1.
    fn pgm_internal_tidy_up(&mut self, p: Id<Partition>) {
        self.fix_inverted_roots(p);
        self.process_lock_statuses(p);
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            let geometry = self.geometry_mut(g);
            if matches!(geometry.kind.0, 2 | 12) && geometry.just_inverted(true) {
                geometry.revert_inversion_flag();
            }
        }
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
    }
}
