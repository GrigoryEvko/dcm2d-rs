//! Slot 72 of the interface: `DCM2_profile_itf_impl::internal_move_and_evaluate` (0x810860), the move of the PGM
//! with the drag positions cache ([`super::drag_cache`]).
//!
//! # The original
//!
//! The interface calls `DCM2_idim_sys_manager::internal_move_and_evaluate` (0x819890). With a drag positions cache,
//! the manager reads the dragged g nodes, their transforms (`drag_transform`), their radii, and their drag types from
//! the cache. Each partition of `stack_partitions` that is not empty gets new model changes
//! (`DCM2_move_and_evaluate_model_changes`, the constructor 0x6f67d0) with the entries of its own g nodes, and the
//! move `DCM2_idimension_system::internal_move_and_evaluate(true, changes, …)` (0x65dc10). The partition move is the
//! `move_and_evaluate` of the library (0x701cb0) with the steps of the PGM: `internal_prepare_for_move_and_evaluate`
//! (0x65d7c0), `set_bond_chiralities`, and the compute in the apply state 4 from the initial positions.
//!
//! # The port
//!
//! The model changes are the [`ModelChanges`] of the library move (partition +2664), and the steps that the two
//! moves share are the functions of `system::move_evaluate`. The partition object +3280 of the original is null in
//! the port, thus its slots do not occur.
//!
//! # Open differences (tasks C.1qe and C.1qj)
//!
//! The pgm sessions after this move that do not agree:
//!
//! - Seed 3162: the debug transmit at the start of the next `DCM_re_evaluate` (journal command 3407) has the control
//!   point (170.7470102253405, 15.99408306183026) of the spline `app#44` in the original and (170.75, 16) in the
//!   port. The transmit at the end has (170.75, 16) in both.
//!   The same in the seed 1830 (the transmit of slot 204). `gdb` in 1830 (task C.1qj, breaks on `write_spline`,
//!   `DCM2_spline::set_current_control_point_positions` 0x8266a0, and `store_computed` 0x5dd350): `write_spline`
//!   reads the point list +224 (data pointer +384) of the "computed" copy +3528, which is not the control point
//!   array of its curve (+184, 24 bytes for each point). `set_current_control_point_positions` writes that list with
//!   `spline_control_point(i, false, true)`, the control points with the transform of the present state (here the
//!   state 1, many calls before the transmit), and `set_cp(point, i)` builds no curve. The port keeps one curve for
//!   the copy ([`crate::system::spline::SplineGeometry::computed`]) and writes no list, thus its transmit writes the
//!   control points with no transform. A port needs the list +224 of the three copies beside their curves.
//! - Seed 1048: the transforms of the output of a later `DCM_re_evaluate` differ in the last bits (about 1e-14).
//! - Seed 3577: one more call of slot 20 of the profile manager in a later internal evaluate (slot 70), as in the
//!   seed 1187. `gdb` in 1187 (task C.1qj): slot 20 comes one time for each walk of
//!   `set_starting_positions_for_non_regenerated_parametrics` (0x820170), also for each member list of a set (slot
//!   208) and each g node list of a dependee solver. In the third internal evaluate the resolved list of the original
//!   has 25 nodes with two resolved sets (type 23) and one set of the type 10. The resolved list of the port has 27
//!   nodes with three resolved sets and two sets of the type 10, thus one more member list walk. The dependee solvers
//!   agree (the first `copy_graph` of each round fails, 3 of 4 hubs have a solver). Thus the cause is in the resolve
//!   of the partition before this internal evaluate.
//! - The journal command numbers of a later journal file (the seeds 489, 561, 2300, 2975, 4981, 2685): each call of
//!   the maths frustum (`form_nr_svd`, `solve_general_linear`) takes a journal line number. `gdb` in 4981 (task
//!   C.1qj): the `DCM_move_and_evaluate` takes two more numbers in the original. Its 32nd `solve_numerically` is a
//!   Newton loop that fails (the residual stays at 1.847), with an ill-conditioned 7 × 8 J (steps of 1e4 and more):
//!   11 iterations in the original, 9 in the port. The first J that differs is the first J of the 8th
//!   `solve_numerically` (each J and r before agree in all bits, also of the pre-solves): r agrees, J(1, 0) and J(0, 1)
//!   differ by 1 ULP (`bfd051a75a63ff75` in the original, `…74` in the port), and the entries of the columns 6 and 7
//!   in the last 16 bits. Thus a derivative of the rows differs in its last bits after the 7th loop.
//! - The `NODE_HANDLE` numbers (the seeds 1035, 1143, 1393, 2010, 2823, 4992): fixed in task C.1qj. `gdb` in 3628
//!   (a break on `DCM2_io_handled::DCM2_io_handled`, 0x663950): each internal evaluate of the original takes 88
//!   more handles, the copies and the COINCIDENT d nodes of a second `initialise` of the dependee solver of each hub.
//!   Refer to `initialise_dependee_solvers` of the module `dependee_solver`.
//! - The other seeds of the debug transmit (592, 947, 2725, 3100, 3933): the line `IS PNODE 1`, fixed in task C.1qj.

use dcm_frustum::app::Application;
use dcm_types::enums::EvaluationType;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::move_evaluate::{BEING_MOVED, G_MOVED, ModelChanges, SHAPE_CHANGE};
use crate::system::nodes::GNode;
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

use super::positions::Position;

/// The type bits of `DCM2_geometry::internal_freedom_accuracy` (0x5bb5b0) that give the linear accuracy of the g2
/// globals (+88): the types 2, 3, 12, 16, 18 thru 21, and 25.
const LINEAR_ACCURACY_TYPES: u64 = 0x23D_100C;

/// The bit 7 of the g node flag word +488, which the constructor of the model changes clears for a shape change.
const G_SHAPE: u32 = 0x80;

/// One dragged g node of slot 72: the entry of the drag positions cache.
#[derive(Clone, Copy, PartialEq, Debug)]
struct CacheMove {
    /// The g node (`drag_gnode`)
    g: Id<GNode>,
    /// The transform (`drag_transform`)
    transform: Transform2d,
    /// The result of `drag_transform`: the entry has a transform
    has_transform: bool,
    /// The radius (`drag_radius`)
    radius: f64,
    /// The second radius (`drag_radius2`, slot 4 of the entry): 0 for each class of entry with a port
    radius_2: f64,
}

/// The arguments of slot 72 after the solving mode, in the order of the manager.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct InternalMove {
    /// The argument a2 of the manager (the second argument of the slot): keep the normal positions of the help
    /// points, and the partition argument a4 (the move of the help points)
    pub help_points: bool,
    /// The argument a3 of the manager (the fourth argument of the slot): the argument of `set_bond_chiralities`
    pub chiralities: bool,
    /// The argument a4 of the manager (the fifth argument of the slot): slot 8 of the partition object +3280
    pub a4: bool,
    /// The PGM solve iteration (`set_pgm_solve_iteration`, 0x6937b0)
    pub iteration: i32,
}

impl<F: Application> System<F> {
    /// Slot 72 `internal_move_and_evaluate(mode, help_points, &evaluation, a5, a6, iteration)` (0x810860):
    /// `DCM2_idim_sys_manager::internal_move_and_evaluate` (0x819890). The result is the `DCM_evaluation_type` of the
    /// output. O(n) in the partitions and the entries of the cache, plus the solves.
    ///
    /// 1. The solve iteration (+2224) gets the argument, and the steps run in the scope of a
    ///    `DCM2_internal_evaluate_manager(globals, true)` (the manager globals byte +33).
    /// 2. The manager deletes its two checkers and writes 3 into the last evaluation type (+1124). An abort
    ///    (`DCM2_user_abort`) or no drag positions cache (+2456) gives this result.
    /// 3. With `help_points`, each entry of the help point positions cache keeps the normal position of its help
    ///    object.
    /// 4. The entries of the cache: the g node, the transform and the result of `drag_transform`, `drag_radius`,
    ///    `drag_radius2`, and `drag_type` (no reader).
    /// 5. `partition()`, then each partition of `stack_partitions` that is not empty gets the model changes
    ///    (`pgm_move_model_changes`) and the move (`pgm_move_partition`). The manager does not read
    ///    the results of the moves.
    /// 6. With `help_points`, each help object goes back to its normal position. With no abort, the evaluation type
    ///    is 0.
    ///
    /// The nodes with the move transform of slot 92 (`apply_move_transforms`, the bit 26 of +488) keep it: the tail of
    /// 0x819890 with no drag positions cache changes no node. The undo statuses after the move (the pgm seeds 567,
    /// 2743, and 2968) come from `inform_dcm_of_pgm_compute_start(4)` before this slot: refer to
    /// `set_status_slots_from_current` of the module `interface`.
    ///
    /// Two open differences after the move (task C.1pz): in the pgm seed 1187, the internal evaluate (slot 70) of the
    /// `DCM_re_evaluate` after the move of `ptr#31` calls slot 20 of the profile manager 10 times in the port and 9
    /// times in the original (one more iteration of the solve). In the seed 561, the journal file that opens after
    /// the move has the first line number 31042 in the port and 30997 in the original (45 more journal lines before
    /// it), with the same callbacks.
    ///
    /// # Panics
    ///
    /// For a null entry of the cache (after a failed `add_drag_links`: the original calls slot 224 of a null g node),
    /// and for the stops of the steps.
    pub fn pgm_internal_move_and_evaluate(&mut self, mode: i32, args: InternalMove) -> i32 {
        self.solve_iteration = args.iteration;
        let saved = self.pgm.in_pgm_internal_evaluate;
        self.pgm.in_pgm_internal_evaluate = self.pgm.positions.is_some();
        let result = self.pgm_move_steps(mode, args);
        self.pgm.in_pgm_internal_evaluate = saved;
        result
    }

    /// The steps of [`Self::pgm_internal_move_and_evaluate`] in the scope of the internal evaluate manager.
    fn pgm_move_steps(&mut self, mode: i32, args: InternalMove) -> i32 {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(false) {
            return self.last_result as i32;
        }
        let Some(cache) = self.pgm.drag.clone() else {
            return self.last_result as i32;
        };
        if args.help_points {
            self.store_normal_help_point_positions();
        }
        let n = cache.positions.len();
        let mut moves = Vec::with_capacity(n);
        for i in 0..n {
            let Some(g) = cache.drag_gnode(i) else {
                not_ported(
                    "internal_move_and_evaluate with a null entry of the drag positions cache",
                    0x81_9890,
                );
            };
            let (transform, has_transform) = self.drag_cache_transform(i);
            moves.push(CacheMove {
                g,
                transform,
                has_transform,
                radius: cache.drag_radius(i),
                radius_2: 0.0,
            });
        }
        self.partition();
        for p in self.stack_partitions() {
            if self.is_empty_partition(p) {
                continue;
            }
            self.use_g2(p);
            let changes = self.pgm_move_model_changes(p, &moves);
            let _ = self.pgm_move_partition(p, changes, mode, args);
        }
        if args.help_points {
            self.transform_help_points_to_normal_positions();
        }
        if !self.user_abort(false) {
            self.last_result = EvaluationType::FullEval;
        }
        self.last_result as i32
    }

    /// `DCM2_move_and_evaluate_model_changes(p, n, gs, ts, flags, radii, radii2)` (0x6f67d0): the model changes of
    /// the partition `p` with the entries of the cache whose g node is in `p` (slot 224 of the g node), in the order
    /// of the cache. O(n) in the entries.
    ///
    /// For each such entry k:
    ///
    /// 1. With a transform (the result of `drag_transform`): the transform k, and `set_g_comp(k)`
    ///    ([`Self::set_g_comp`]).
    /// 2. Else a parametric curve (the types 4 thru 6) gets the shape change: the bit 7 of +488 cleared, and the flags
    ///    [`SHAPE_CHANGE`].
    /// 3. With the bit 2 of the component mask of the g node (`g_comp`), a radius r ≥ −0.5 gives the difference d of
    ///    r and the initial radius of the entry of the positions caches (a circle +208). With |d| more than
    ///    `internal_freedom_accuracy(0)`, the flag 2 and the offset 1 of the transform k = d.
    /// 4. With the bit 4, the same with the second radius, the initial minor radius (+256), the flag 4, and the
    ///    offset 2.
    ///
    /// # Panics
    ///
    /// For a parametric curve with no transform (the drag positions cache of such a curve has no port), for a g node
    /// with no entry of the positions caches (the original reads a null pointer), for the radii of a g node that is
    /// not a circle, and where [`Self::set_g_comp`] panics.
    fn pgm_move_model_changes(&mut self, p: Id<Partition>, moves: &[CacheMove]) -> ModelChanges {
        let own: Vec<&CacheMove> = moves.iter().filter(|m| self.partition_of(m.g) == p).collect();
        let n = own.len();
        let mut changes = ModelChanges {
            nodes: own.iter().map(|m| m.g).collect(),
            transforms: vec![Transform2d::IDENTITY; n],
            flags: vec![0; n],
        };
        let accuracy = self.globals.linear_accuracy;
        for (k, m) in own.iter().enumerate() {
            let g = m.g;
            let kind = self.geometry(g).kind;
            if m.has_transform {
                changes.transforms[k].copy_from(&m.transform);
                self.set_g_comp(&mut changes, k);
            } else if (4..=6).contains(&kind.0) {
                self.g_nodes[g].flags &= !G_SHAPE;
                changes.flags[k] |= SHAPE_CHANGE;
                not_ported(
                    "the shape change of a parametric curve in DCM2_move_and_evaluate_model_changes of the PGM",
                    0x6f_67d0,
                );
            }
            let comp = GComp::of_kind(kind).0;
            if comp & 6 == 0 {
                continue;
            }
            if !matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE) {
                not_ported(
                    &format!(
                        "the radii of the geometry type {} in DCM2_move_and_evaluate_model_changes of the PGM",
                        kind.0
                    ),
                    0x6f_67d0,
                );
            }
            let initial = self.initial_radius(g);
            if comp & 2 != 0 && m.radius >= -0.5 {
                let d = m.radius - initial;
                if d.abs() > freedom_accuracy(kind, accuracy) {
                    changes.flags[k] |= 2;
                    changes.transforms[k].offset_1 = d;
                }
            }
            // A circle has no bit 4 (the component mask 514), and its second radius is 0.
            debug_assert!(comp & 4 == 0 && m.radius_2 == 0.0);
        }
        changes
    }

    /// The initial radius of the entry of the positions caches of the circle `g` (+208 of
    /// `DCM2_circle_position_cache`). O(1).
    ///
    /// # Panics
    ///
    /// For a g node with no entry, or with an entry that is not a circle entry.
    fn initial_radius(&self, g: Id<GNode>) -> f64 {
        let entry = self
            .geometry(g)
            .position_cache
            .and_then(|n| self.pgm.positions.as_ref()?.geometry.get(n as usize));
        match entry.map(|e| e.initial_position) {
            Some(Position::Circle(_, radius)) => radius,
            _ => not_ported(
                "DCM2_move_and_evaluate_model_changes of the PGM for a circle with no circle entry of the positions \
                 caches",
                0x6f_67d0,
            ),
        }
    }

    /// `DCM2_idimension_system::internal_move_and_evaluate(true, changes, mode, help_points, chiralities, a4, null,
    /// false)` (0x65dc10) of the partition `p`. The result is 2 for a failure, else 1 (no caller reads it). O(n log n)
    /// in the nodes, as `order_dcm`, plus the resolve.
    ///
    /// 1. `set_solving_mode` and the changed flag of the deduce object.
    /// 2. [`Self::pgm_prepare_for_move`].
    /// 3. `ask_pgm_to_set_pgm_redundant_nodes` (0x81c930) gives `true`. With the last command 4,
    ///    `resolve_geometries(n, nodes, 0, false, false)` with the nodes of the model changes (a failure gives
    ///    `clean_up_abort` and 2).
    /// 4. `process_soft_references(n, nodes)` (a failure gives `clean_up_abort` and 2).
    /// 5. `set_bond_chiralities(chiralities)`: the result `false` gives `clean_up_abort` and 2. The mock of the oracle
    ///    answers 0 to slot 18 of the profile manager, thus the result is `false` unless the function returns before
    ///    its walks.
    ///
    /// # Panics
    ///
    /// With `help_points` or `a4` (the move of the help points and slot 8 of the partition object +3280), and when
    /// `set_bond_chiralities` gives `true`: the compute in the apply state 4 with `apply_move_transforms` in the
    /// scope of the manager globals byte +33 (`pgm_transform_geometry_from_initial`) has no port.
    fn pgm_move_partition(&mut self, p: Id<Partition>, changes: ModelChanges, mode: i32, args: InternalMove) -> i32 {
        if args.help_points || args.a4 {
            not_ported(
                "internal_move_and_evaluate of a partition with the help point argument or a6 (the last command 7, \
                 slot 8 of the partition object +3280)",
                0x65_dc10,
            );
        }
        self.set_solving_mode(p, mode);
        self.partitions[p].deduce.changed = true;
        self.pgm_prepare_for_move(p, changes);
        let nodes = self.partitions[p]
            .model_changes
            .as_ref()
            .map(|c| c.nodes.clone())
            .unwrap_or_default();
        if self.partitions[p].last_command == 4 && !self.resolve_geometries_listed(p, &nodes) {
            self.clean_up_abort(p);
            return 2;
        }
        if !self.process_soft_references(p, &nodes) || !self.set_bond_chiralities(p, args.chiralities) {
            self.clean_up_abort(p);
            return 2;
        }
        not_ported(
            "internal_move_and_evaluate of a partition after set_bond_chiralities with the result true (the compute \
             in the apply state 4, apply_move_transforms with pgm_transform_geometry_from_initial)",
            0x65_dc10,
        );
    }

    /// `DCM2_idimension_system::internal_prepare_for_move_and_evaluate(changes, true, false)` (0x65d7c0) of the
    /// partition `p`. O(n log n) in the nodes, as `order_dcm`.
    ///
    /// 1. The byte +2785 = 0, `reset_drag_and_move_arrays(true)`, the model changes into +2664, and
    ///    `enable_parametric_cacheing`.
    /// 2. With the partition object +3280 null: `reset(false, false, false, false)`, the last command 4, the apply
    ///    state 1, `order_dcm` with the manager globals byte +19 ("use best code"), `reset_inversion_caches`,
    ///    `reset_move_transforms(null)`, and `initialise_nodes(true)`.
    /// 3. The entries with the flags [`SHAPE_CHANGE`] (no entry here: refer to [`Self::pgm_move_model_changes`]).
    /// 4. `reset_move_transforms(null)` again. Then each node of the model changes gets the bit 5 of +488, and a node
    ///    with flags that are not 0 gets `set_being_moved(true)`.
    fn pgm_prepare_for_move(&mut self, p: Id<Partition>, changes: ModelChanges) {
        self.partitions[p].solved_statuses_set = false;
        self.reset_drag_and_move_arrays(p);
        self.partitions[p].model_changes = Some(changes);
        let q = &self.partitions[p];
        for list in [q.resolved, q.unresolved, q.unknown] {
            self.enable_cacheing(list);
        }
        self.reset_with(p, false, false, false, false);
        self.partitions[p].last_command = 4;
        self.set_apply_transforms(p, ApplyState(1));
        if self.globals.use_best_code {
            self.order_dcm(p);
        }
        self.reset_inversion_caches(p);
        let _ = self.reset_move_transforms(p);
        self.initialise_nodes(p, true);
        let _ = self.reset_move_transforms(p);
        let changes = self.partitions[p].model_changes.clone().unwrap_or_default();
        for (&g, &flags) in changes.nodes.iter().zip(&changes.flags) {
            self.g_nodes[g].flags |= G_MOVED;
            if flags != 0 {
                self.geometry_mut(g).flags_372 |= BEING_MOVED;
            }
        }
    }
}

/// `DCM2_geometry::internal_freedom_accuracy(i)` (0x5bb5b0) of the geometry type `kind`: the linear accuracy of the
/// g2 globals (+88) for the types of [`LINEAR_ACCURACY_TYPES`], else 0. The types 7 and 17 read the manager globals
/// +104, which no caller here reaches. O(1).
fn freedom_accuracy(kind: GeometryKind, linear_accuracy: f64) -> f64 {
    match u32::try_from(kind.0) {
        Ok(k) if k <= 25 && (LINEAR_ACCURACY_TYPES >> k) & 1 != 0 => linear_accuracy,
        _ => 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_accuracy_of_a_circle_is_the_linear_accuracy() {
        assert_eq!(freedom_accuracy(GeometryKind::CIRCLE, 1.0e-6), 1.0e-6);
        assert_eq!(freedom_accuracy(GeometryKind(12), 1.0e-6), 1.0e-6);
        assert_eq!(freedom_accuracy(GeometryKind::POINT, 1.0e-6), 0.0);
        assert_eq!(freedom_accuracy(GeometryKind(26), 1.0e-6), 0.0);
        assert_eq!(freedom_accuracy(GeometryKind(-1), 1.0e-6), 0.0);
    }
}
