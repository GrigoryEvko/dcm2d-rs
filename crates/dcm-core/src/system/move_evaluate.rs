//! The move of a CAD sketcher (task T.4): `DCM_move_and_evaluate`, `DCM2_idim_sys_manager::move_and_evaluate`
//! (0x69df50), and the partition entry `DCM2_idimension_system::move_and_evaluate` (0x701cb0).
//!
//! The manager gives each moved node its move transform. The partition solve is the evaluate sequence with the move
//! form of `prepare` (0x6fee30). That form keeps the move transforms of the listed nodes in a
//! `DCM2_move_and_evaluate_model_changes` (partition +2664, [`ModelChanges`]), and `apply_move_transforms` (0x701400)
//! writes them into the geometries after each `reset_for_compute`. The soft references of the moved nodes are in
//! `soft_reference`.

use dcm_frustum::app::Application;
use dcm_types::enums::{MAndEOutcome, SolvingMode};

use super::manager::Move;
use super::nodes::GNode;
use super::{Partition, System};
use crate::construct::geometry::ViewContext;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::model::view::{ApplyState, TransformSlots};
use crate::options::keys;
use crate::system::refresh::ManagerCall;

/// The flags (+48) of an entry of the model changes for a parametric shape change (286): `apply_move_transforms`
/// gives such a node its shape change, and no move transform.
pub const SHAPE_CHANGE: u32 = 0x11E;
/// Bit 5 of the g node flag word +488: the node is moved (`DCM2_mande_setup::execute` and `set_from` set it, the
/// cleaner clears it).
pub const G_MOVED: u32 = 0x20;
/// Bit 26 of the g node flag word +488: `set_move_transform` (0x5f4280) set the move transform of the node.
pub const G_MOVE_TRANSFORM: u32 = 0x400_0000;
/// Bit 2 of the g node flag word +492: the node has a change of the model changes.
pub const G_CHANGED: u32 = 4;
/// Bit 4 of the geometry dword +372: `DCM2_geometry::set_being_moved` (0x5b43e0).
pub const BEING_MOVED: u32 = 0x10;
/// The type bits of the nodes that are not a plain geometry (the sets and the other nodes).
const NOT_GEOMETRY_BITS: u32 = 0xA70_3800;
/// The directed geometry types of `DCM2_g_node::directed` (0x591320): the bit set 0x3D007A.
const DIRECTED_TYPES: u32 = 0x3D_007A;
/// `FM_AND_E_LIST_ORDERING`: the move form of `prepare` calls `order_dcm`. The default is on.
const M_AND_E_LIST_ORDERING: i32 = 10500;
/// The manager call of the refresh of `move_and_evaluate`: `update_cache_if_required(0)`.
const MOVE_CALL: ManagerCall = ManagerCall(0);
/// The mask of the refresh: all four parts.
const FULL_MASK: u32 = 15;

/// `DCM2_move_and_evaluate_model_changes` (56 bytes, constructor 0x6f5f10, the base `DCM2_model_changes` 0x6f5c30):
/// the moved nodes of a partition with their move transforms and the flags of their changes.
///
/// The constructor makes the three arrays with the count (+24): null nodes (+32), identity transforms (+40), and the
/// flags 0 (+48). `set_from` (0x6f6020) fills them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModelChanges {
    /// The moved g nodes (+32)
    pub nodes: Vec<Id<GNode>>,
    /// The move transform of each node (+40, 56 bytes each). Offset 1 holds a change of the radius, and offset 2 a
    /// change of the minor radius of an ellipse.
    pub transforms: Vec<Transform2d>,
    /// The flags of each node (+48): 1 a directed node that does not only translate, 2 a radius change, 4 a minor
    /// radius change, [`SHAPE_CHANGE`], and the rigid component mask of a node that moves
    pub flags: Vec<u32>,
}

/// The arrays of one partition of `DCM2_partition_moved` (0x6a9fa0): the listed nodes of the partition and their
/// entries. A `None` array is a null array of the original.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartitionMoves {
    /// The listed nodes and their part children (`n_gnode` and `gnode`)
    pub nodes: Vec<Id<GNode>>,
    /// The matrices (`matrix`): null for a null array or a null entry
    pub matrices: Option<Vec<Option<[[f64; 3]; 3]>>>,
    /// The first values (`radius1`)
    pub values1: Option<Vec<f64>>,
    /// The second values (`radius2`)
    pub values2: Option<Vec<f64>>,
}

/// Panic for a path of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::move_and_evaluate(n, gns, mats, values1, values2, mode)` (0x69df50). Refer to
    /// [`Self::move_and_evaluate`]. O(n) in the partitions and the moves, plus the solves.
    ///
    /// 1. `invalid_m_and_e_input_data` ([`Self::invalid_move_input`]) gives the outcome 2 (`DCM_M_AND_E_FAILED`) with
    ///    no other step. The temporary option 10440 of option 1038100 has no port, as in `dynamic_evaluate`.
    /// 2. The two checkers go, and the last result (+1124) becomes 3. The solve statuses give no callback. The abort
    ///    test with a reset gives the outcome 3.
    /// 3. `update_moved_internal_parametrics` ([`Self::update_moved_internal_parametrics`]): a `false` result gives
    ///    the outcome 2. Then the abort test with a reset, the solve iteration (+2224) 1, `partition()`, and the abort
    ///    test with no reset. An abort gives the outcome 3.
    /// 4. `DCM2_partition_moved` ([`Self::partition_moves`]), `DCM2_mande_setup::execute`
    ///    ([`Self::mande_setup`]), and `update_cache_if_required(0)`: the refresh with the call 0 on the stack of
    ///    `stack_partitions`. With at least one move, the manager byte +56 is 0 during the solves.
    /// 5. Each partition from the head of the list: [`Self::move_and_evaluate_partition`], then the abort test with
    ///    no reset. An abort gives the outcome 3 with no output. The outcomes combine: the start value is 1, 3 wins,
    ///    then 2, and 0 replaces 1.
    /// 6. The output of the stack of `stack_partitions`, and the last result 0.
    /// 7. The cleaner of `DCM2_mande_cleanup` ([`Self::mande_cleanup`]) runs after the step 3 in each path.
    ///
    /// # Panics
    ///
    /// Where the partition solve panics.
    pub fn move_and_evaluate_manager(&mut self, moves: &[Move], mode: SolvingMode) -> MAndEOutcome {
        let nodes: Vec<Id<GNode>> = moves.iter().map(|m| m.node).collect();
        if self.invalid_move_input(&nodes) {
            return MAndEOutcome::Failed;
        }
        self.open_master_statuses();
        let outcome = self.move_and_evaluate_window(moves, &nodes, mode);
        self.close_master_statuses();
        outcome
    }

    /// The steps of [`Self::move_and_evaluate_manager`] between the unlock of the master solve statuses and their
    /// lock.
    fn move_and_evaluate_window(&mut self, moves: &[Move], nodes: &[Id<GNode>], mode: SolvingMode) -> MAndEOutcome {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = dcm_types::enums::EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return MAndEOutcome::Aborted;
        }
        let outcome = self.move_and_evaluate_body(moves, nodes, mode);
        self.mande_cleanup(nodes);
        outcome
    }

    /// The steps 3 thru 6 of [`Self::move_and_evaluate_manager`], before the cleaner.
    fn move_and_evaluate_body(&mut self, moves: &[Move], nodes: &[Id<GNode>], mode: SolvingMode) -> MAndEOutcome {
        let matrices: Vec<Option<[[f64; 3]; 3]>> = moves.iter().map(|m| m.matrix).collect();
        if !self.update_moved_internal_parametrics(nodes, &matrices) {
            return MAndEOutcome::Failed;
        }
        if self.user_abort(true) {
            return MAndEOutcome::Aborted;
        }
        self.solve_iteration = 1;
        self.partition();
        if self.user_abort(false) {
            return MAndEOutcome::Aborted;
        }
        let order = self.partition_list.clone();
        let split = self.partition_moves(&order, moves);
        // `DCM2_unlock_ids_list_solve_statuses` (0x63cf20, 0x63cf70) on the partition list, until the output, also
        // after an abort.
        self.unlock_partition_statuses(&order);
        let outcome = self.move_and_evaluate_list(&order, &split, moves, nodes, mode);
        let list = self.partition_list.clone();
        self.lock_partition_statuses(&list);
        outcome
    }

    /// The steps of [`Self::move_and_evaluate_body`] on the partition list `order`: the setup, the refresh, the
    /// solves, and the output. `split` holds the moves of each partition.
    fn move_and_evaluate_list(
        &mut self,
        order: &[Id<Partition>],
        split: &[PartitionMoves],
        moves: &[Move],
        nodes: &[Id<GNode>],
        mode: SolvingMode,
    ) -> MAndEOutcome {
        self.mande_setup(nodes);
        let stack = self.stack_partitions();
        self.update_cache(&stack, MOVE_CALL, FULL_MASK);
        if self.journalling_xmits() {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartMoveEval);
        }
        let byte_56 = self.depths_from_driving;
        if !moves.is_empty() {
            self.depths_from_driving = false;
        }
        // The solve of the e nodes starts here, as in `evaluate` and `re_evaluate`: an implicitly rigid e node has no
        // port (task B.2). Measured with `gdb` in the api seed 888: an e node with no term and the constant 0 has the
        // status `D_SOLVED` (11) in `post_solve_satisfied` (0x63b640) of the move in the original, and the port gave
        // `D_OVER_DEFINED` (3), thus the outcome `DCM_M_AND_E_FAILED` in place of `DCM_M_AND_E_SOLVED_EXACTLY`.
        self.stop_at_equation_solve();
        let mut outcome = MAndEOutcome::SolvedExactly;
        for (&p, data) in order.iter().zip(split) {
            let result = self.move_and_evaluate_partition(p, data, mode as i32);
            if self.user_abort(false) {
                self.depths_from_driving = byte_56;
                return MAndEOutcome::Aborted;
            }
            outcome = match (result, outcome) {
                (MAndEOutcome::Aborted, _) | (MAndEOutcome::Failed, MAndEOutcome::Aborted) => MAndEOutcome::Aborted,
                (MAndEOutcome::Failed, _) => MAndEOutcome::Failed,
                (MAndEOutcome::Solved, MAndEOutcome::SolvedExactly) => MAndEOutcome::Solved,
                (_, other) => other,
            };
        }
        if self.journalling_xmits() {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndMoveEval);
        }
        let stack = self.stack_partitions();
        self.output_data(&stack);
        self.last_result = dcm_types::enums::EvaluationType::FullEval;
        self.depths_from_driving = byte_56;
        outcome
    }

    /// `DCM2_idim_sys_manager::invalid_m_and_e_input_data(n, gns)` (0x693540): `true` for an equal distance size
    /// (slot 270, `equal_dist`), a pattern reference node (the types 16 and 17), or a relative transform node (the
    /// type 26). The first such node, from the start of `nodes`, sends the debug message of its kind (slot 114 of the
    /// frustum wrapper, `integration_debug_message` with `DCM_DEBUG_MESSAGE_INVALID_ARGUMENT`, measured in the `wide`
    /// model of the seed 12669, size 30). O(n).
    #[must_use]
    pub fn invalid_move_input(&self, nodes: &[Id<GNode>]) -> bool {
        let reason = nodes.iter().find_map(|&g| {
            if self.g_nodes[g].equal_size.is_some() {
                Some(c"move and evaluate does not support changes to DCM_DISTANCE_SIZE g_nodes")
            } else {
                match self.geometry(g).kind.0 {
                    16 | 17 => Some(c"move and evaluate does not support changes to pattern reference nodes"),
                    26 => Some(c"move and evaluate does not support changes to relative transform nodes"),
                    _ => None,
                }
            }
        });
        let Some(reason) = reason else {
            return false;
        };
        self.app.integration_debug_message(
            self.ds_app,
            dcm_types::enums::DebugMessageType::InvalidArgument,
            c"invalid input data",
            reason,
        );
        true
    }

    /// `DCM2_idim_sys_manager::update_moved_internal_parametrics(n, gns, mats)` (0x6931b0). The result is `true`
    /// with no conic. O(n) in the moves, plus the split children.
    ///
    /// 1. Each moved point (the type 0) with a matrix: a transform from the matrix with E (manager globals +104) and
    ///    no tolerance, the apply-transforms state 1 of its partition, and [`Self::set_move_transform`]. The point
    ///    goes onto a stack.
    /// 2. Each spline or conic (the types 5 and 6) with no matrix gets its updates (task B.3).
    /// 3. Each point of the stack, from the top: slot 241 (`reset_geometry_transform(false)`).
    ///
    /// # Panics
    ///
    /// For a moved spline or conic with no matrix (task B.3).
    pub fn update_moved_internal_parametrics(
        &mut self,
        nodes: &[Id<GNode>],
        matrices: &[Option<[[f64; 3]; 3]>],
    ) -> bool {
        let epsilon = self.globals.resolutions.relative;
        let mut stack = Vec::new();
        for (&g, matrix) in nodes.iter().zip(matrices) {
            let Some(m) = matrix else { continue };
            if self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            // The constructor (0xb169f0) normalises (c, s) with E, and it has no test of the rigidity.
            let mut t = Transform2d::IDENTITY;
            t.set_transform(Some(m), f64::INFINITY, epsilon, None, None, None);
            let p = self.partition_of(g);
            self.use_g2(p);
            self.globals.apply_state = ApplyState(1);
            self.set_move_transform(g, &t);
            stack.push(g);
        }
        for (&g, matrix) in nodes.iter().zip(matrices) {
            if matches!(self.geometry(g).kind.0, 5 | 6) && matrix.is_none() {
                not_ported(
                    "the spline and conic updates of update_moved_internal_parametrics",
                    0x69_31b0,
                    "B.3",
                );
            }
        }
        while let Some(g) = stack.pop() {
            if self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
                self.reset_transform(g, false);
            }
        }
        true
    }

    /// `DCM2_g_node::set_move_transform(T, null)` (0x5f4280): the slot of the present state of the geometry of `g`
    /// becomes T (`DCM2_geometry::set_transform_for_drag(T, true)`, 0x5b66c0, with the manager globals byte +33
    /// clear), and `g` gets the bit 26 of +488. Then each split child (`DCM2_g_node::child`), with the same steps. O(c)
    /// in the split children.
    pub fn set_move_transform(&mut self, g: Id<GNode>, t: &Transform2d) {
        self.set_move_transform_flagged(g, t, None);
    }

    /// `DCM2_g_node::set_move_transform(T, flagged)` (0x5f4280): the steps of [`Self::set_move_transform`], but with a
    /// flag object `flagged` only a node with its flag gets T and the bit 26. The walk goes to all the split children
    /// also through a node with no flag. O(c·f) in the split children and the flagged nodes.
    pub fn set_move_transform_flagged(&mut self, g: Id<GNode>, t: &Transform2d, flagged: Option<&[Id<GNode>]>) {
        if flagged.is_none_or(|f| f.contains(&g)) {
            let k = self.globals.apply_state.slot();
            self.geometry_mut(g).slots.slots[k] = *t;
            self.g_nodes[g].flags |= G_MOVE_TRANSFORM;
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            self.set_move_transform_flagged(child, t, flagged);
        }
    }

    /// `DCM2_mande_setup::execute(n, gns)` (0x700370): each moved node of a plain geometry (no type bit of 0xA703800)
    /// gets the bit 5 of +488 and `set_being_moved(true)` (bit 4 of the geometry dword +372). O(n).
    pub fn mande_setup(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            self.g_nodes[g].flags |= G_MOVED;
            self.geometry_mut(g).flags_372 |= BEING_MOVED;
        }
    }

    /// `DCM2_mande_gnode_array_cleaner::clean_up` (0x7027a0), which the destructor of `DCM2_mande_cleanup` (0x700510)
    /// calls: each moved node and each of its part children loses the bit 5 of +488 and gets
    /// `set_being_moved(false)` if it has the bit. O(n) in the moves and their part children.
    ///
    /// # Panics
    ///
    /// For a spline or a conic: slot 62 of the spline or conic data (task B.3).
    pub fn mande_cleanup(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let mut all = vec![g];
            all.extend(self.g_nodes[g].part_children.iter().copied());
            for x in all {
                if self.g_nodes[x].flags & G_MOVED != 0 {
                    self.g_nodes[x].flags &= !G_MOVED;
                    self.geometry_mut(x).flags_372 &= !BEING_MOVED;
                }
                if matches!(self.geometry(x).kind.0, 5 | 6) {
                    not_ported(
                        "slot 62 of the spline or conic data in DCM2_mande_cleanup",
                        0x70_27a0,
                        "B.3",
                    );
                }
            }
        }
    }

    /// `DCM2_partition_moved(n, gns, mats, values1, values2, list, flags)` (0x6a9fa0) and its accessors (0x6aa650 thru
    /// 0x6aa6d0): the arrays of each partition of `order`. O(n) in the moves and their part children, times the
    /// partitions.
    ///
    /// Each listed node and then each of its part children go to the arrays of their own partition, in the list order.
    /// A part child takes the entries of its listed node (`copy`, 0x6a2960). The first value of a node that is not a
    /// circle (the types 2 and 12) or an ellipse (3) becomes −1, and the second value of a node that is not an ellipse.
    /// The type is the type of the listed node. A partition with no listed node gets no node and null arrays.
    #[must_use]
    pub fn partition_moves(&self, order: &[Id<Partition>], moves: &[Move]) -> Vec<PartitionMoves> {
        let has_matrices = moves.iter().any(|m| m.matrix.is_some());
        let has_values1 = moves.first().is_some_and(|m| m.value1.is_some());
        let has_values2 = moves.first().is_some_and(|m| m.value2.is_some());
        order
            .iter()
            .map(|&p| {
                let mut data = PartitionMoves::default();
                let (mut matrices, mut values1, mut values2) = (Vec::new(), Vec::new(), Vec::new());
                for m in moves {
                    let kind = self.geometry(m.node).kind.0;
                    let mut all = vec![m.node];
                    all.extend(self.g_nodes[m.node].part_children.iter().copied());
                    for x in all {
                        if self.partition_of(x) != p {
                            continue;
                        }
                        data.nodes.push(x);
                        matrices.push(m.matrix);
                        values1.push(if matches!(kind, 2 | 3 | 12) {
                            m.value1.unwrap_or(-1.0)
                        } else {
                            -1.0
                        });
                        values2.push(if kind == 3 { m.value2.unwrap_or(-1.0) } else { -1.0 });
                    }
                }
                if !data.nodes.is_empty() {
                    data.matrices = has_matrices.then_some(matrices);
                    data.values1 = has_values1.then_some(values1);
                    data.values2 = has_values2.then_some(values2);
                }
                data
            })
            .collect()
    }

    /// `DCM2_idimension_system::move_and_evaluate(n, gns, mats, values1, values2, mode)` (0x701cb0): the solve of one
    /// partition. The result is the outcome. O(n log n) in the nodes, plus the solve.
    ///
    /// 1. `set_solving_mode`, the byte +2436 (compute the statuses) 1, `set_freedom_comps_valid(false)` (+3272, no
    ///    reader), and `DCM2_failing_statuses_at_compute_time`: the byte +2786 is 1 if option 17703 is 0. The
    ///    destructor writes 1 into +2786 at the end.
    /// 2. The two paths of option 17703: [`Self::prepare_move`], `resolve_geometries(n, list, 0, false, false)`,
    ///    `process_soft_references(n, list)`, `process_chirality_changes`, `apply_parametric_shape_changes`, then:
    ///    - 1 (the post mode): the state 1, `reset_for_compute(false)`, [`Self::apply_move_transforms`],
    ///      `compute_resolved(false, false, true)`, `compute_jiggled_from_solved(false)`, and
    ///      `set_failing_statuses_post_evaluate`.
    ///    - Else: the state 2, `reset_for_compute(false)`, `apply_move_transforms`, `jiggle_nodes`,
    ///      `compute_resolved(true, false, true)`, `check_constraints_satisfied(1, false, +2813)`, the state 1,
    ///      `reset_for_compute(false)`, `apply_move_transforms`, and `compute_resolved(false, false, true)`.
    /// 3. `check_constraints_satisfied(2)`, `set_solved_statuses`, `position_soft_references(0, null, true)`, and
    ///    `tidy_up(null, 0, &outcome)` ([`Self::tidy_up_with_outcome`]). Then the abort test with no reset.
    /// 4. A failed step: `clean_up_abort` and the outcome 2.
    ///
    /// # Panics
    ///
    /// Where the steps panic.
    pub fn move_and_evaluate_partition(&mut self, p: Id<Partition>, data: &PartitionMoves, mode: i32) -> MAndEOutcome {
        self.use_g2(p);
        self.set_solving_mode(p, mode);
        self.partitions[p].compute_statuses = true;
        // The changed flag of the deduce object (+2712, its +64).
        self.partitions[p].deduce.changed = true;
        let post = self.globals.options.get(keys::STATUSES_MODE);
        self.partitions[p].jiggle_mode = post == 0;
        let solved = self.move_steps(p, data, post == 1);
        let outcome = match solved {
            Some(outcome) => {
                self.user_abort(false);
                outcome
            }
            None => {
                self.clean_up_abort(p);
                MAndEOutcome::Failed
            }
        };
        self.partitions[p].jiggle_mode = true;
        outcome
    }

    /// The steps 2 and 3 of [`Self::move_and_evaluate_partition`]. The result is `None` after a failed step.
    fn move_steps(&mut self, p: Id<Partition>, data: &PartitionMoves, post: bool) -> Option<MAndEOutcome> {
        let list = &data.nodes;
        let ok = self.prepare_move(p, data)
            && self.resolve_geometries_listed(p, list)
            && self.process_soft_references(p, list)
            && self.process_chirality_changes(p)
            && self.apply_parametric_shape_changes(p);
        if !ok {
            return None;
        }
        let computed = if post {
            self.globals.apply_state = ApplyState(1);
            self.reset_for_compute(p, false)
                && self.apply_move_transforms(p)
                && self.compute_resolved(p, false, false, true)
                && self.compute_jiggled_from_solved(p, false)
                && self.set_failing_statuses_post_evaluate(p)
        } else {
            self.globals.apply_state = ApplyState(2);
            if !(self.reset_for_compute(p, false) && self.apply_move_transforms(p)) {
                return None;
            }
            self.jiggle_resolved_list(p, 1.0);
            self.jiggle_unresolved_list(p, 1.0);
            self.dynamic_root_update_lists(p);
            if !self.compute_resolved(p, true, false, true) {
                return None;
            }
            let complete = self.partitions[p].compute_complete;
            self.check_constraints_satisfied(p, 1, false, complete);
            self.globals.apply_state = ApplyState(1);
            self.reset_for_compute(p, false)
                && self.apply_move_transforms(p)
                && self.compute_resolved(p, false, false, true)
        };
        if !computed {
            return None;
        }
        self.check_constraints_satisfied(p, 2, false, false);
        if !(self.set_solved_statuses(p) && self.position_soft_references(p)) {
            return None;
        }
        Some(self.tidy_up_with_outcome(p))
    }

    /// The move form of `DCM2_idimension_system::prepare(n, gns, mats, values1, values2)` (0x6fee30). The result is
    /// `true`. O(n log n), as `order_dcm`.
    ///
    /// The byte +2785 becomes 0, `enable_parametric_cacheing` (the resolved, the unresolved, and the unresolvable list;
    /// only a spline acts), `reset(false, false, false, false)`, `set_executing(4)` (the last command 4), the state 1,
    /// `order_dcm` if option 10500 (`FM_AND_E_LIST_ORDERING`) is on, `reset_inversion_caches`,
    /// `initialise_nodes(false)`, the byte +2538 0, and the new model changes with `set_from`
    /// ([`Self::model_changes_from`]).
    pub fn prepare_move(&mut self, p: Id<Partition>, data: &PartitionMoves) -> bool {
        self.partitions[p].solved_statuses_set = false;
        let q = &self.partitions[p];
        for l in [q.resolved, q.unresolved, q.unknown] {
            self.enable_cacheing(l);
        }
        self.reset_with(p, false, false, false, false);
        self.partitions[p].last_command = 4;
        self.globals.apply_state = ApplyState(1);
        if self.globals.options.flag(M_AND_E_LIST_ORDERING) {
            self.order_dcm(p);
        }
        self.reset_inversion_caches(p);
        self.initialise_nodes(p, false);
        self.partitions[p].move_inexact = false;
        let changes = self.model_changes_from(data);
        self.partitions[p].model_changes = Some(changes);
        true
    }

    /// `DCM2_move_and_evaluate_model_changes::set_from(gns, mats, values1, values2)` (0x6f6020) on new model changes
    /// with the count of the nodes. O(n) in the moves.
    ///
    /// For each node: the bit 5 of +488, `set_being_moved(true)`, and the bit 2 of +492 cleared. Then:
    ///
    /// 1. A circle (the types 2 and 12) with the first values: `valid_radius` of its first value. An ellipse (3): its
    ///    first value is more than the linear resolution L (manager globals +88), and its second value too.
    /// 2. A matrix: `set_transform(m, A, E)` into the transform of the node, then `set_g_comp`
    ///    ([`Self::set_g_comp`]).
    /// 3. A valid first value of a node whose component mask (`g_comp`) has the bit 2: offset 1 becomes the value
    ///    minus the radius (`internal_freedom(0, true)`), and a difference of more than the linear accuracy (g2 +88)
    ///    gives the flag 2. A valid second value with the bit 4: offset 2 and the flag 4.
    /// 4. A parametric (the type 4), a spline (5), or a conic (6) with no matrix gets the shape change (task B.3).
    /// 5. A node with flags that are not 0 and not [`SHAPE_CHANGE`] gets the bit 2 of +492.
    ///
    /// # Panics
    ///
    /// For the shape changes of the types 4 to 6, for the internal freedoms of an ellipse (task B.3), and where
    /// [`Self::set_g_comp`] panics.
    pub fn model_changes_from(&mut self, data: &PartitionMoves) -> ModelChanges {
        let n = data.nodes.len();
        let mut changes = ModelChanges {
            nodes: data.nodes.clone(),
            transforms: vec![Transform2d::IDENTITY; n],
            flags: vec![0; n],
        };
        let r = self.globals.resolutions;
        let accuracy = self.globals.linear_accuracy;
        for (i, &g) in data.nodes.iter().enumerate() {
            self.g_nodes[g].flags |= G_MOVED;
            self.geometry_mut(g).flags_372 |= BEING_MOVED;
            let kind = self.geometry(g).kind.0;
            let value1 = data.values1.as_ref().map(|v| v[i]);
            let value2 = data.values2.as_ref().map(|v| v[i]);
            let (radius_valid, minor_valid) = match (kind, value1) {
                (2 | 12, Some(v)) => (self.move_valid_radius(g, v), false),
                (3, _) => (
                    value1.is_some_and(|v| v > r.linear),
                    value2.is_some_and(|v| v > r.linear),
                ),
                _ => (false, false),
            };
            self.g_nodes[g].flags_492 &= !G_CHANGED;
            let matrix = data.matrices.as_ref().and_then(|m| m[i]);
            // A matrix that is not rigid to A gives no `set_g_comp`, and `set_from` gives `false`, which `prepare`
            // does not read.
            if let Some(m) = matrix
                && changes.transforms[i].set_transform(Some(&m), r.angular, r.relative, None, None, None)
            {
                self.set_g_comp(&mut changes, i);
            }
            let comp = super::type_classes::GComp::of_kind(self.geometry(g).kind).0;
            if radius_valid && comp & 2 != 0 {
                let v = value1.expect("a valid radius has a first value");
                let delta = v - self.move_internal_freedom(g, 0);
                changes.transforms[i].offset_1 = delta;
                if delta.abs() > accuracy {
                    changes.flags[i] |= 2;
                }
            }
            if minor_valid && comp & 4 != 0 {
                let v = value2.expect("a valid minor radius has a second value");
                let delta = v - self.move_internal_freedom(g, 1);
                changes.transforms[i].offset_2 = delta;
                if delta.abs() > accuracy {
                    changes.flags[i] |= 4;
                }
            }
            if matches!(kind, 4..=6) && matrix.is_none() {
                not_ported("the shape change of a parametric in set_from", 0x6f_6020, "B.3");
            }
            if changes.flags[i] != 0 && changes.flags[i] != SHAPE_CHANGE {
                self.g_nodes[g].flags_492 |= G_CHANGED;
            }
        }
        changes
    }

    /// `DCM2_g_misc::valid_radius(geometry, r)` (0x5d5a20): `true` if L ≤ r (L the linear resolution of the manager
    /// globals +88, `jbe` with the unordered case), `false` if −L > r, else `allow_zero_radius` (slot 59). O(1).
    fn move_valid_radius(&self, g: Id<GNode>, r: f64) -> bool {
        let linear = self.globals.resolutions.linear;
        if crate::branch::jbe(linear, r) {
            return true;
        }
        if -linear > r {
            return false;
        }
        self.allow_zero_radius(g)
    }

    /// `DCM2_geometry::internal_freedom(i, true)` (0x5bbe80) of a circle: the radius with the transform. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a circle (task B.3).
    fn move_internal_freedom(&self, g: Id<GNode>, i: usize) -> f64 {
        let kind = self.geometry(g).kind.0;
        if !(matches!(kind, 2 | 12) && i == 0) {
            not_ported("DCM2_geometry::internal_freedom of set_from", 0x5b_be80, "B.3");
        }
        let view = self.bond_globals().view;
        self.bond_geometry(g).radius(&view)
    }

    /// `DCM2_move_and_evaluate_model_changes::set_g_comp(i)` (0x6f5f30). O(1).
    ///
    /// 1. A directed node (`DCM2_g_node::directed`, 0x591320: the bit set 0x3D007A of the type) whose transform is not
    ///    a translation to A (`am_i_translation_only`) gets the flag 1.
    /// 2. With `propagate_transforms` (0x638720: the manager globals byte +241 clear and the mode 1 thru 3): a
    ///    transform that is not the identity (`DCM2_transform_2d::identity`, 0xb19d10, which is `am_i_identity(A, L)`)
    ///    gives the flags of `g_comp_rigid` without the bit 0.
    ///
    /// 3. Else (the other modes): a transform that `rigid_transform_is_within_symmetry`
    ///    ([`Self::rigid_transform_is_within_symmetry`]) accepts gives no flag, and each other transform gives the
    ///    same flags.
    ///
    /// # Panics
    ///
    /// Where [`Self::rigid_transform_is_within_symmetry`] panics.
    pub fn set_g_comp(&mut self, changes: &mut ModelChanges, i: usize) {
        let g = changes.nodes[i];
        let kind = self.geometry(g).kind;
        let r = self.globals.resolutions;
        let t = changes.transforms[i];
        let directed = u32::try_from(kind.0).is_ok_and(|k| k <= 21 && (DIRECTED_TYPES >> k) & 1 != 0);
        if directed && !t.am_i_translation_only(r.angular) {
            changes.flags[i] |= 1;
        }
        let p = self.partition_of(g);
        let propagate = (1..=3).contains(&self.partitions[p].mode);
        let within = if propagate {
            t.am_i_identity(r.angular, r.linear)
        } else {
            self.rigid_transform_is_within_symmetry(g, &t)
        };
        if within {
            return;
        }
        changes.flags[i] |= super::type_classes::GComp::of_kind(kind).rigid().0 & !1;
    }

    /// `DCM2_g_node::rigid_transform_is_within_symmetry(T)` (0x592190): a copy of the geometry (`DCM2_copy_geometry`)
    /// gets T (`apply_transform(T, false)`) in the state of the g2 globals (the state 1 if it is 0,
    /// `DCM2_apply_transforms`), and `DCM2_geometry::equivalent(copy, c, geometry, c)` with c = `g_comp_rigid` decides.
    /// O(1).
    ///
    /// For the component 512 (a point or a circle), the result is L > length(p − q) of the two positions (slot 169,
    /// `value(true)`). For the full component of the type (`DCM2_g_component(type)`, 1025 for a line), and for a
    /// component more than 512 of the full component that is not 519, 4353, 8193, or 16385 (513 for an ellipse), the
    /// result is `DCM2_geometry::identical(copy, geometry, L, A, false)` ([`crate::construct::identical::identical`]).
    ///
    /// # Panics
    ///
    /// For the other components (for example 1 and 1024): `DCM2_geometry::equivalent` (0x5cab40 and 0x5c46d0) of
    /// these components comes with task K.5. For the panics of [`crate::construct::identical::identical`].
    pub fn rigid_transform_is_within_symmetry(&self, g: Id<GNode>, t: &Transform2d) -> bool {
        let kind = self.geometry(g).kind;
        let comp = super::type_classes::GComp::of_kind(kind).rigid();
        let full = super::type_classes::equivalent::full_component(kind);
        // `LABEL_5` of 0x5cab40: the full component gives `identical` at once. Another component of the full
        // component goes to `DCM2_geometry::equivalent(c, other)` (0x5c46d0), where a component more than 512 that
        // is not 519, 4353, 8193, or 16385 also gives `identical` (for example 513, an ellipse).
        let to_identical = !matches!(comp.0, 1 | 512 | 1024)
            && (comp == full
                || (comp.0 > 512 && comp.0 & full.0 == comp.0 && !matches!(comp.0, 519 | 4353 | 8193 | 16385)));
        if comp.0 != 512 && !to_identical {
            not_ported(
                &format!(
                    "DCM2_geometry::equivalent of the component {} in rigid_transform_is_within_symmetry",
                    comp.0
                ),
                0x59_2190,
                "K.5",
            );
        }
        let mut view = self.bond_globals().view;
        if view.state.0 == 0 {
            view.state = ApplyState(1);
        }
        let r = &self.globals.resolutions;
        if matches!(kind.0, 7..=10) {
            // A set has no cached value: `identical` (0x5c35e0) of the types 7 to 10 is `same_transform(copy,
            // geometry, L, A)` (0x5c1070).
            let slots = self.geometry(g).slots;
            let mut copy = slots;
            copy.apply(view.state, t, false, view.angular, view.epsilon, view.renorm);
            return self.same_transform(&copy, &slots, &view);
        }
        let geometry = self.bond_geometry(g);
        let mut copy = geometry;
        copy.copy = true;
        copy.apply_transform(t, &view);
        if comp.0 != 512 {
            return crate::construct::identical::identical(&copy, &geometry, r.linear, r.angular, false, &view);
        }
        let (p, q) = (copy.value(&view), geometry.value(&view));
        r.linear > (p - q).length()
    }

    /// `DCM2_geometry::same_transform(a, b, L, A)` (0x5c1070), the `identical` (0x5c35e0) of two sets (the types 7 to
    /// 10), with the transform slots of the two geometries. O(1).
    ///
    /// T1 and T2 are the transforms of `a` and `b` in the state of `view`. T2 becomes `inverse(T2, E)`, then `T1 ∘ T2`
    /// (`apply` with A and E). The result is `am_i_identity(T2, A, L)`.
    fn same_transform(&self, a: &TransformSlots, b: &TransformSlots, view: &ViewContext) -> bool {
        let r = &self.globals.resolutions;
        let t1 = a.read(view.state, view.angular, view.epsilon);
        let mut t2 = b.read(view.state, view.angular, view.epsilon).inverse(r.relative);
        t1.compose_onto(&mut t2, r.angular, r.relative, false);
        t2.am_i_identity(r.angular, r.linear)
    }

    /// `true` if `DCM2_temp_move_transforms::apply_to(g)` (0x6ff650) of a type class with the byte +2537 clear changes
    /// `g`: the last command of its partition is 4 or 7, `g` has the bit 26 of +488 (`set_move_transform`), and it is
    /// not a shape change of the model changes (`is_change_shape`). Else `apply_to` does nothing. O(n) in the moves.
    #[must_use]
    pub fn temp_move_transform_applies(&self, p: Id<Partition>, g: Id<GNode>) -> bool {
        let q = &self.partitions[p];
        let shape = q.model_changes.as_ref().is_some_and(|c| {
            c.nodes
                .iter()
                .position(|&x| x == g)
                .is_some_and(|i| c.flags[i] == SHAPE_CHANGE)
        });
        matches!(q.last_command, 4 | 7)
            && !q.move_transforms_applied
            && self.g_nodes[g].flags & G_MOVE_TRANSFORM != 0
            && !shape
    }

    /// `DCM2_idimension_system::apply_parametric_shape_changes()` (0x6ff150): each entry of the model changes with the
    /// flags [`SHAPE_CHANGE`] and the bit 7 of +488 gets slot 295 (`apply_shape_change`). The result is `true`. O(n).
    ///
    /// # Panics
    ///
    /// For such an entry (task B.3).
    pub fn apply_parametric_shape_changes(&mut self, p: Id<Partition>) -> bool {
        if let Some(changes) = &self.partitions[p].model_changes {
            for (i, &g) in changes.nodes.iter().enumerate() {
                if changes.flags[i] == SHAPE_CHANGE && self.g_nodes[g].flags & 0x80 != 0 {
                    not_ported("apply_shape_change in apply_parametric_shape_changes", 0x6f_f150, "B.3");
                }
            }
        }
        true
    }

    /// `DCM2_idimension_system::apply_move_transforms(null)` (0x701400). The result is `true` for the last commands 4
    /// and 7, else `false` with no change. O(n·m) in the moves and the circular pattern nodes.
    ///
    /// 1. With the PATTERNED count of the global data (+80), the circular pattern nodes (the type 17) of the resolved
    ///    list with no bit 5 of +488 go onto a stack (`stack_patterns`, 0x6fece0).
    /// 2. For each entry of the model changes: the flags [`SHAPE_CHANGE`] give the shape change (task B.3). Else
    ///    [`Self::set_move_transform`] with the transform of the entry, the stack of the dependent parametrics
    ///    (`stack_dependent_parametrics`, 0x6fe810), the transfer of a spline or a conic (task B.3), and for a line each
    ///    active PARALLEL bond to an
    ///    `angle_only` partner (slot 113), which gets `set_move_transform` too. A clone g node is not in the port. Each
    ///    pattern node of the stack (from the top) with the moved node as its reference gets `set_move_transform`
    ///    with the transform with its offsets 0.
    /// 3. The regenerates of the stack, from the top: `apply_shape_change(false, 0, true, false)` (slot 21 of the node
    ///    data, 0x99b250), and `DCM2_dynamic_root_update_non_regenerated` on the dimension
    ///    list, the system dimension list, and the auto-dimension list. The byte +2537 becomes 1.
    ///
    /// # Panics
    ///
    /// For a shape change or a moved spline or conic (task B.3), and for the stops of `stack_dependent_parametrics`
    /// and `apply_shape_change`.
    pub fn apply_move_transforms(&mut self, p: Id<Partition>) -> bool {
        self.apply_move_transforms_flagged(p, None)
    }

    /// `DCM2_idimension_system::apply_move_transforms(flagged)` (0x701400). With `None`, this is
    /// [`Self::apply_move_transforms`]. With a flag object, only the entries of the model changes whose node has the
    /// flag go on, and each `set_move_transform` gets the flag object ([`Self::set_move_transform_flagged`]): a node
    /// with no flag (a line partner, a pattern node, or a split child) gets no transform. The stack of the dependent
    /// parametrics, the regenerates, the dynamic roots, and the byte +2537 do not read the flag. O(n·m) in the moves
    /// and the circular pattern nodes, times the flagged nodes.
    ///
    /// # Panics
    ///
    /// Where [`Self::apply_move_transforms`] panics, for a flagged entry.
    pub fn apply_move_transforms_flagged(&mut self, p: Id<Partition>, flagged: Option<&[Id<GNode>]>) -> bool {
        if !matches!(self.partitions[p].last_command, 4 | 7) {
            return false;
        }
        let patterns: Vec<Id<GNode>> = if self.partitions[p].global_data.patterned != 0 {
            let resolved = self.partitions[p].resolved;
            let mut stack: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, resolved)
                .into_iter()
                .filter(|&g| self.geometry(g).kind.0 == 17 && self.g_nodes[g].flags & G_MOVED == 0)
                .collect();
            stack.reverse();
            stack
        } else {
            Vec::new()
        };
        let changes = self.partitions[p].model_changes.clone().unwrap_or_default();
        // v61: the stack of the regenerates.
        let mut regenerates = Vec::new();
        for (i, &g) in changes.nodes.iter().enumerate() {
            if flagged.is_some_and(|f| !f.contains(&g)) {
                continue;
            }
            let t = changes.transforms[i];
            if changes.flags[i] == SHAPE_CHANGE {
                not_ported("the shape change of apply_move_transforms", 0x70_1400, "B.3");
            }
            self.set_move_transform_flagged(g, &t, flagged);
            self.stack_dependent_parametrics(g, &mut regenerates);
            let kind = self.geometry(g).kind.0;
            if matches!(kind, 5 | 6) {
                not_ported(
                    "transfer_move_transform_from_spline_or_conic of apply_move_transforms",
                    0x70_1400,
                    "B.3",
                );
            }
            if kind == 1 {
                for h in self.active_bonds(g) {
                    let d = self.bonds[h].d_node;
                    if self.d_nodes[d].kind != ConstraintKind::PARALLEL {
                        continue;
                    }
                    let partner = self.other_node(h);
                    if self.angle_only(partner) {
                        self.set_move_transform_flagged(partner, &t, flagged);
                    }
                }
            }
            for &x in &patterns {
                if self.g_nodes[x].pattern.as_ref().is_some_and(|data| data.reference == g) {
                    let mut moved = t;
                    moved.offset_1 = 0.0;
                    moved.offset_2 = 0.0;
                    self.set_move_transform_flagged(x, &moved, flagged);
                }
            }
        }
        // The pops of v61 (decompiled lines 220 to 232): slot 295 of the g node is the base `apply_shape_change`, thus
        // slot 21 of the node data with (0, 0, 1, 0). The two stacks of the shape changes (v62 and v64) are empty:
        // the shape changes stop above.
        while let Some(g) = regenerates.pop() {
            let _ = self.apply_shape_change(g, false, 0, true, false);
        }
        self.dynamic_root_update_lists(p);
        self.partitions[p].move_transforms_applied = true;
        true
    }

    /// `DCM2_idimension_system::reset_move_transforms(null)` (0x702120): the opposite of
    /// [`Self::apply_move_transforms`]. The result is `true` for the last commands 4 and 7, else `false` with no
    /// change. O(n·m) in the moves and the circular pattern nodes.
    ///
    /// 1. With the PATTERNED count of the global data (+80), the circular pattern nodes of the resolved list with no
    ///    bit 5 of +488 go onto a stack (`stack_patterns`, 0x6fece0).
    /// 2. For each entry of the model changes with no shape change: slot 241 (`reset_geometry_transform(false)`,
    ///    0x591810) of the node, the stack of the dependent parametrics, and for a line each of the active bonds of a
    ///    PARALLEL (the type 4) to an `angle_only` partner (slot 113), which gets slot 241 too. Each pattern node of the
    ///    stack with the node as its reference also gets slot 241. The split children keep their move transforms (the
    ///    function does not call `DCM2_g_node::child`).
    /// 3. The regenerates of the stack, from the top: slot 21 of the node data with (0, 0, 1, 0). The byte +2537
    ///    becomes 0.
    ///
    /// Slot 241 of a node with a type bit of 0xA703800 does nothing. Measured with `gdb` in the CAD seed 10563: in the
    /// `DCM_move_and_evaluate`, each `apply_move_transforms` of `prune_overconstrained` comes before a call of this
    /// function (the return address 0x702249 of `reset_transform`), thus `resolve_more` sees the identity at +56.
    ///
    /// # Panics
    ///
    /// For a shape change or a moved spline or conic (task B.3), and for the stops of `stack_dependent_parametrics`
    /// and `apply_shape_change`.
    pub fn reset_move_transforms(&mut self, p: Id<Partition>) -> bool {
        if !matches!(self.partitions[p].last_command, 4 | 7) {
            return false;
        }
        let patterns: Vec<Id<GNode>> = if self.partitions[p].global_data.patterned != 0 {
            let resolved = self.partitions[p].resolved;
            let mut stack: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, resolved)
                .into_iter()
                .filter(|&g| self.geometry(g).kind.0 == 17 && self.g_nodes[g].flags & G_MOVED == 0)
                .collect();
            stack.reverse();
            stack
        } else {
            Vec::new()
        };
        let reset = |s: &mut Self, g: Id<GNode>| {
            if s.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
                s.reset_transform(g, false);
            }
        };
        let changes = self.partitions[p].model_changes.clone().unwrap_or_default();
        let mut regenerates = Vec::new();
        for (i, &g) in changes.nodes.iter().enumerate() {
            if changes.flags[i] == SHAPE_CHANGE {
                not_ported("the shape change of reset_move_transforms", 0x70_2120, "B.3");
            }
            reset(self, g);
            self.stack_dependent_parametrics(g, &mut regenerates);
            let kind = self.geometry(g).kind.0;
            if matches!(kind, 5 | 6) {
                not_ported(
                    "transfer_move_transform_from_spline_or_conic of reset_move_transforms",
                    0x70_2120,
                    "B.3",
                );
            }
            if kind == 1 {
                for h in self.active_bonds(g) {
                    let d = self.bonds[h].d_node;
                    if self.d_nodes[d].kind != ConstraintKind::PARALLEL {
                        continue;
                    }
                    let partner = self.other_node(h);
                    if self.angle_only(partner) {
                        reset(self, partner);
                    }
                }
            }
            for &x in &patterns {
                if self.g_nodes[x].pattern.as_ref().is_some_and(|data| data.reference == g) {
                    reset(self, x);
                }
            }
        }
        while let Some(g) = regenerates.pop() {
            let _ = self.apply_shape_change(g, false, 0, true, false);
        }
        self.partitions[p].move_transforms_applied = false;
        true
    }

    /// `stack_dependent_parametrics(g, flag)` (0x6fe810): a DEPENDENCE (15) or a type 24 bond of `g`, from the head,
    /// whose dependent node is a regenerated parametric (`a_regenerated_parametric(false)`) for which slot 18 of the
    /// node data (`should_be_regenerated`, [`Self::spline_should_be_regenerated`]) gives `true` goes onto the stack
    /// of the regenerates. The flag of the stack (`DCM2_flagged_nodes_base::push`) pushes each node one time. O(b) in
    /// the bonds of `g`.
    ///
    /// # Panics
    ///
    /// For a dependent parametric that is not a spline (task B.3), and for the stops of
    /// [`Self::spline_should_be_regenerated`].
    fn stack_dependent_parametrics(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            // `DCM2_d_node::dependent` (0x795270): the g node of the first bond.
            let dependent = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if !self.a_regenerated_parametric(dependent, false) {
                continue;
            }
            if self.geometry(dependent).kind.0 != 5 {
                not_ported(
                    "stack_dependent_parametrics of a parametric that is not a spline",
                    0x6f_e810,
                    "B.3",
                );
            }
            if self.spline_should_be_regenerated(dependent) && !stack.contains(&dependent) {
                stack.push(dependent);
            }
        }
    }

    /// `DCM2_spline_g_node_data::should_be_regenerated()` (slot 18, 0x989750) of the spline `g`: `false` for a `RIGID`
    /// spline (slot 24 is the base `rigid`, +36 is 0) and for a fixed g node (+140 is 0). Else
    /// `fixed_offsets` is false (the port has no offset node), and the result is `!relative_has_dependees(g)`
    /// ([`Self::relative_has_dependees`], 0x988c30). O(n) in the split family of the original of `g`.
    fn spline_should_be_regenerated(&self, g: Id<GNode>) -> bool {
        if self.spline(g).rigidity == 0 || self.g_nodes[g].fixed == super::nodes::FixedState::FIXED {
            return false;
        }
        !self.relative_has_dependees(g)
    }

    /// `DCM2_idimension_system::tidy_up(null, 0, &outcome)` (0x6486b0) with the outcome of a move: the outcome starts
    /// as 2, `post_solve_satisfied` writes 0 (`DCM_M_AND_E_SOLVED`) at the start of each call and 2 for a node that
    /// is not solved or not satisfied, and the outcome 0 becomes 1 (`DCM_M_AND_E_SOLVED_EXACTLY`) if
    /// [`Self::solved_exactly`] gives `true`. O(n), as `tidy_up`.
    pub fn tidy_up_with_outcome(&mut self, p: Id<Partition>) -> MAndEOutcome {
        self.post_solve_outcome = Some(MAndEOutcome::Failed);
        self.tidy_up_with_output(p, false);
        self.post_solve_outcome.take().unwrap_or(MAndEOutcome::Failed)
    }

    /// `DCM2_idimension_system::solved_exactly()` (0x700550). O(n) in the moves.
    ///
    /// The result is `false` with the byte +2538. Else each entry of the model changes that is not a shape change and
    /// not a regenerated parametric: a copy of the geometry gets the inverse of its transform and then the move
    /// transform, and it must be identical to the geometry (`DCM2_geometry::identical(geometry, copy, L, A, false)`,
    /// [`crate::construct::identical::identical`]). A line, and a node whose offset base has the alias 3 (an
    /// ellipse), also need the same sense of the direction: `A > d · e` gives `false`. The first entry that is not
    /// identical ends the walk with `false`. A set (the types 7 to 10) has no cached value: its `identical` is
    /// `same_transform` (0x5c1070) of the slots of the geometry and of the copy.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, a circle, an ellipse, or a set (task B.3).
    pub fn solved_exactly(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        if q.move_inexact {
            return false;
        }
        let Some(changes) = &q.model_changes else {
            return true;
        };
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        for (i, &g) in changes.nodes.iter().enumerate() {
            if changes.flags[i] == SHAPE_CHANGE || self.a_regenerated_parametric(g, false) {
                continue;
            }
            let kind = self.geometry(g).kind;
            if matches!(kind.0, 7..=10) {
                // A set: `identical` (0x5c35e0) is `same_transform(geometry, copy, L, A)` (0x5c1070).
                let slots = self.geometry(g).slots;
                let inverse = slots.read(view.state, view.angular, view.epsilon).inverse(r.relative);
                let mut copy = slots;
                copy.apply(view.state, &inverse, false, view.angular, view.epsilon, view.renorm);
                copy.apply(
                    view.state,
                    &changes.transforms[i],
                    false,
                    view.angular,
                    view.epsilon,
                    view.renorm,
                );
                if !self.same_transform(&slots, &copy, &view) {
                    return false;
                }
                continue;
            }
            if !matches!(kind.0, 0..=3 | 12) {
                not_ported("DCM2_geometry::identical of solved_exactly", 0x70_0550, "B.3");
            }
            let geometry = self.bond_geometry(g);
            let inverse = geometry.transform(&view).inverse(r.relative);
            let mut copy = geometry;
            copy.copy = true;
            copy.apply_transform(&inverse, &view);
            copy.apply_transform(&changes.transforms[i], &view);
            if !crate::construct::identical::identical(&geometry, &copy, r.linear, r.angular, false, &view) {
                return false;
            }
            // A line, and a node whose offset base (slot 13 of the node data, the node itself for these types) has
            // the alias 3 (an ellipse), also need the same sense: A > d · e gives `false` (a NaN gives `true`). The
            // direction of the geometry (slot 172) is read first, then the direction of the copy.
            let same_sense = !matches!(kind, GeometryKind::LINE | GeometryKind::ELLIPSE) || {
                let d = geometry.direction(&view);
                let e = copy.direction(&view);
                crate::branch::jbe(r.angular, d.dot(e))
            };
            if !same_sense {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The points 1 and 2 with the DISTANCE 3 (1.0), and the circle 4.
    fn system() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(4, Shape::Circle([5.0, 0.0], 2.0));
        app.dimensions.insert(3, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(4)).expect("a circle");
        s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        (s, [g1, g2, c])
    }

    fn translation(node: Id<GNode>, value: f64) -> Move {
        Move {
            node,
            matrix: Some([[1.0, 0.0, 0.25], [0.0, 1.0, 0.5], [0.0, 0.0, 1.0]]),
            value1: Some(value),
            value2: Some(value),
        }
    }

    #[test]
    fn the_partition_arrays_take_the_values_of_the_circles_only() {
        let (s, [g1, _, c]) = system();
        let moves = [translation(g1, 3.0), translation(c, 3.0)];
        let split = s.partition_moves(&[s.main], &moves);
        assert_eq!(split[0].nodes, vec![g1, c]);
        assert_eq!(split[0].values1, Some(vec![-1.0, 3.0]));
        assert_eq!(split[0].values2, Some(vec![-1.0, -1.0]));
        assert_eq!(split[0].matrices.as_ref().map(Vec::len), Some(2));
    }

    #[test]
    fn set_from_gives_a_moved_point_its_rigid_flags_and_a_circle_its_radius_change() {
        let (mut s, [g1, _, c]) = system();
        let main = s.main;
        s.set_solving_mode(main, 1);
        let moves = [translation(g1, 0.0), translation(c, 3.0)];
        let split = s.partition_moves(&[main], &moves);
        let changes = s.model_changes_from(&split[0]);
        // A point: the rigid component 512. A circle: the rigid component 512 and the radius flag 2.
        assert_eq!(changes.flags, vec![512, 512 | 2]);
        assert_eq!(changes.transforms[0].tx, 0.25);
        assert_eq!(changes.transforms[1].offset_1, 1.0);
        for g in [g1, c] {
            assert!(s.g_nodes[g].flags & G_MOVED != 0);
            assert!(s.g_nodes[g].flags_492 & G_CHANGED != 0);
            assert!(s.geometry(g).flags_372 & BEING_MOVED != 0);
        }
        s.mande_cleanup(&[g1, c]);
        assert!(s.g_nodes[g1].flags & G_MOVED == 0 && s.geometry(c).flags_372 & BEING_MOVED == 0);
    }

    #[test]
    fn a_move_of_a_free_point_solves_and_keeps_no_model_changes() {
        let (mut s, [g1, g2, _]) = system();
        let outcome = s.move_and_evaluate(&[translation(g1, 0.0)], SolvingMode::StandardSolve);
        assert!(
            matches!(outcome, MAndEOutcome::Solved | MAndEOutcome::SolvedExactly),
            "{outcome:?}"
        );
        let p = s.partition_of(g1);
        assert_eq!(s.partition_of(g2), p);
        assert_eq!(s.partitions[p].last_command, 4);
        assert!(s.partitions[p].model_changes.is_none());
        assert!(s.g_nodes[g1].flags & G_MOVED == 0);
        // The free group has no unmovable node: its soft reference has the moved point as its constraint.
        assert!(s.partitions[p].soft_references.iter().all(|sr| sr.node == g1));
        assert_eq!(s.last_result, dcm_types::enums::EvaluationType::FullEval);
    }

    #[test]
    fn a_rotation_about_the_centre_of_a_circle_is_within_its_symmetry() {
        let (mut s, [g1, _, c]) = system();
        s.globals.apply_state = ApplyState(1);
        let mut rotation = Transform2d::IDENTITY;
        rotation.set_rotation_about(d3u::geom::Vec2::new(5.0, 0.0), 1.0, 0.0, 1.0e-12);
        assert!(s.rigid_transform_is_within_symmetry(c, &rotation));
        let mut t = Transform2d::IDENTITY;
        t.tx = 0.25;
        assert!(!s.rigid_transform_is_within_symmetry(g1, &t));
        // In the mode 0 a rotation of the circle gives no flag, and a translation of the point gives 512.
        let main = s.main;
        s.set_solving_mode(main, 0);
        let mut changes = ModelChanges {
            nodes: vec![c, g1],
            transforms: vec![rotation, t],
            flags: vec![0, 0],
        };
        s.set_g_comp(&mut changes, 0);
        s.set_g_comp(&mut changes, 1);
        assert_eq!(changes.flags, vec![0, 512]);
    }

    #[test]
    fn an_invalid_node_gives_the_failed_outcome_with_no_solve() {
        let (mut s, [g1, ..]) = system();
        s.geometry_mut(g1).kind = GeometryKind(26);
        assert_eq!(
            s.move_and_evaluate(&[translation(g1, 0.0)], SolvingMode::StandardSolve),
            MAndEOutcome::Failed
        );
        assert_eq!(s.last_result, dcm_types::enums::EvaluationType::NotEval);
    }
}
