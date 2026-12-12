//! The drag of the previous interface (task T.4): `dimension_system::old_transform_and_evaluate` (0x3a6460,
//! 0x3a6910, 0x3a6e80), the three manager functions `DCM2_idim_sys_manager::old_transform_and_evaluate` (0x69c090,
//! 0x69c5d0, 0x69cb20), and the partition functions `DCM2_idimension_system::old_transform_and_evaluate` (0x439370,
//! 0x439160, 0x438fa0).
//!
//! The five C functions `DCM_old_transform_and_evaluate`, `…_mode`, `…2`, `DCM_old_transform_and_eval2_mode`, and
//! `DCM_old_transform_and_evaluate3` call the C++ methods. Each partition with nodes gets the drag of
//! `dynamic_evaluate` (`drag`, 0x438850) with the command 3: the partition does not undo to its previous state. The
//! first two forms make the drag types from the values (0x439160): the type 8 for a circle with a radius value, else
//! the type 9, which takes the path of the type 0.

use dcm_frustum::app::Application;
use dcm_types::enums::{DraggingResult, EvaluationType, SolvingMode};

use super::drag::Drag;
use super::drag_plan::{DRAG_OLD_GENERAL, DRAG_OLD_RADIUS};
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;

/// The mask of `update_cache` in `update_cache_if_required` (0x69a9f0): all four parts of the refresh.
const FULL_MASK: u32 = 15;

impl ManagerCall {
    /// `old_transform_and_evaluate`: the call of `update_cache_if_required(2)` (0x69a9f0)
    pub const OLD_TRANSFORM: Self = Self(2);
}

/// The form of the old transform: the C++ method, and thus the manager and the partition function of the call.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OldTransformForm {
    /// One transform for all geometries: the method 0x3a6460 (`DCM_old_transform_and_evaluate` and `…_mode`), the
    /// manager 0x69c090, and the partition 0x439370, which gives the drag the byte a8 = 1 and has its own abort test.
    One,
    /// One transform for each geometry: the method 0x3a6910 (`DCM_old_transform_and_evaluate2` and
    /// `DCM_old_transform_and_eval2_mode`), the manager 0x69c5d0, and the partition 0x439160 with a8 = 0.
    Each,
    /// One transform and one dragging transformation for each geometry: the method 0x3a6e80
    /// (`DCM_old_transform_and_evaluate3`), the manager 0x69cb20, and the partition 0x438fa0 with a8 = 0.
    EachWithTypes,
}

impl<F: Application> System<F> {
    /// `dimension_system::old_transform_and_evaluate` (0x3a6460, 0x3a6910, 0x3a6e80) with no PGM (the manager globals
    /// +344 is null): the manager function of `form`. O(n) in the partitions and the drags, plus the solves.
    ///
    /// Each entry of `drags` holds the node, its transform (the one transform of [`OldTransformForm::One`] is in each
    /// entry), its value, and for [`OldTransformForm::EachWithTypes`] its `DCM_dragging_transformation`. `values` is
    /// `false` for a null value array. The result is `true` if each counted partition used its plan again (the
    /// manager dword +1124 is 2), and the dragging result. The frustum reads of the geometries with no cache go out at
    /// the end.
    ///
    /// # Panics
    ///
    /// For a dragged node with part children, and where [`Self::drag`] panics.
    pub fn old_transform_and_evaluate(
        &mut self,
        drags: &[Drag],
        form: OldTransformForm,
        values: bool,
        option: i32,
        mode: SolvingMode,
    ) -> (bool, DraggingResult) {
        self.assert_no_frustum_reads();
        // The three manager functions write their entry function names (0x69c090, 0x69c5d0, 0x69cb20).
        self.set_manager_entry_name(match form {
            OldTransformForm::One => "DCM2 OLD_TRANSFORM_AND_EVALUATE_MODE",
            OldTransformForm::Each => "DCM2 OLD_TRANSFORM_AND_EVALUATE2",
            OldTransformForm::EachWithTypes => "DCM2 OLD_TRANSFORM_AND_EVALUATE3",
        });
        self.open_master_statuses();
        let result = self.old_transform_window(drags, form, values, option, mode as i32);
        self.close_master_statuses();
        if form == OldTransformForm::EachWithTypes && result.is_some() {
            // The decompiled lines 340 thru 350 of 0x69cb20: `fill_from_drag` after the output, with no abort.
            self.fill_achieved_signature(drags);
        }
        self.send_frustum_reads();
        result.unwrap_or((false, DraggingResult::Failed))
    }

    /// The steps of the manager (0x69c090, 0x69c5d0, 0x69cb20) between the unlock of the master solve statuses and
    /// their lock. O(n) in the partitions and the drags, plus the solves.
    ///
    /// 1. The solve signatures are cleared, and the dragging result becomes `DCM_DRAG_FAILED`. The last result
    ///    (+1124) becomes 3. The two checkers stay.
    /// 2. The abort test with a reset, the solve iteration (+2224) 1, `partition()`, and the abort test without a
    ///    reset. An abort gives `false`.
    /// 3. `DCM2_partition_dragged` (0x6ab000) divides the drags by partition, and the partition list gets
    ///    `DCM2_unlock_ids_list_solve_statuses` until the end, also after an abort. With at least one drag, the
    ///    manager byte +56 is 0 until the end.
    /// 4. Only [`OldTransformForm::EachWithTypes`]: each partition with `next_dynamic_evaluate_is_full` gets the last
    ///    command 0 (the decompiled lines 160 thru 220 of 0x69cb20).
    /// 5. `update_cache_if_required(2)`: the refresh with the call 2 and the mask 15 on the stack of
    ///    [`Self::stack_partitions`]. The journal markers 6 and 7 need an open `XMIT` journal. Then the port stops at
    ///    the e nodes that `stop_at_equation_solve` names, as `evaluate` does.
    /// 6. Each partition that is not empty, from the head of the list: [`Self::old_transform_partition`], then the
    ///    abort test without a reset. An abort gives `false` with no output. With the manager byte +32, the main
    ///    partition does not count.
    /// 7. The output of the stack of [`Self::stack_partitions`]. The dragging result is `DCM_DRAG_FAILED` if a
    ///    partition gives it, else `DCM_DRAG_SUCCEEDED`. The last result is 0 if no counted partition used its plan,
    ///    2 if all did, and 1 if some did.
    ///
    /// The result is `None` after an abort.
    fn old_transform_window(
        &mut self,
        drags: &[Drag],
        form: OldTransformForm,
        values: bool,
        option: i32,
        mode: i32,
    ) -> Option<(bool, DraggingResult)> {
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return None;
        }
        self.solve_iteration = 1;
        self.partition();
        if self.user_abort(false) {
            return None;
        }
        let order = self.partition_list.clone();
        let split = self.old_transform_split(&order, drags);
        self.unlock_partition_statuses(&order);
        let byte_56 = self.depths_from_driving;
        if !drags.is_empty() {
            self.depths_from_driving = false;
        }
        let result = self.old_transform_list(&order, &split, form, values, option, mode);
        self.depths_from_driving = byte_56;
        let list = self.partition_list.clone();
        self.lock_partition_statuses(&list);
        result
    }

    /// `DCM2_partition_dragged` (0x6ab000): the drags of each partition of `order`, in the order of `drags`. O(n·k) in
    /// the drags and the partitions.
    ///
    /// # Panics
    ///
    /// For a dragged node with part children: the constructor adds the part children to the arrays with
    /// `DCM2_partition_dragged::copy` (0x6a2c60), which has no port.
    fn old_transform_split(&self, order: &[Id<Partition>], drags: &[Drag]) -> Vec<Vec<Drag>> {
        for drag in drags {
            assert!(
                self.g_nodes[drag.node].part_children.is_empty(),
                "the part children of a dragged node in DCM2_partition_dragged (0x6ab000, copy 0x6a2c60) of \
                 old_transform_and_evaluate come with task T.4"
            );
        }
        order
            .iter()
            .map(|&p| {
                drags
                    .iter()
                    .filter(|drag| self.partition_of(drag.node) == p)
                    .copied()
                    .collect()
            })
            .collect()
    }

    /// Steps 4 thru 7 of [`Self::old_transform_window`] on the partition list `order`, with the drags `split` of each
    /// partition. The result is `None` after an abort.
    fn old_transform_list(
        &mut self,
        order: &[Id<Partition>],
        split: &[Vec<Drag>],
        form: OldTransformForm,
        values: bool,
        option: i32,
        mode: i32,
    ) -> Option<(bool, DraggingResult)> {
        if form == OldTransformForm::EachWithTypes {
            for (&p, drags) in order.iter().zip(split) {
                if self.next_dynamic_evaluate_is_full(p, drags, option, mode) {
                    self.partitions[p].last_command = 0;
                }
            }
        }
        let output = self.stack_partitions();
        self.update_cache(&output, ManagerCall::OLD_TRANSFORM, FULL_MASK);
        // The transmit sections `start_dyn_eval` and `end_dyn_eval` of the journal, with the test of `old_re_evaluate`
        // (0x69c090, 0x69c5d0, 0x69cb20).
        let sections = self.re_evaluate_xmits(false);
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartDynEval);
        }
        // The rigid e nodes and the inequalities of the solve have no port (task B.2), as in `evaluate`.
        self.stop_at_equation_solve();
        let (mut reused, mut counted, mut failed) = (0, 0, false);
        for (&p, drags) in order.iter().zip(split) {
            if self.partition_is_empty(p) {
                continue;
            }
            self.use_g2(p);
            let solved = match form {
                OldTransformForm::EachWithTypes => self.old_transform_partition(p, drags, option, mode, false),
                OldTransformForm::One | OldTransformForm::Each => {
                    let one = form == OldTransformForm::One;
                    // 0x439370 has its own abort test before the call of 0x439160.
                    if one && self.user_abort(false) {
                        None
                    } else {
                        let typed = self.old_transform_types(drags, values);
                        self.old_transform_partition(p, &typed, option, mode, one)
                    }
                }
            };
            if self.user_abort(false) {
                return None;
            }
            let (incremental, result) = solved.expect("the partition drag gives a result when there is no abort");
            // With the manager byte +32 (`partitioned`), the main partition does not count.
            if !self.partitioned || p != self.main {
                counted += 1;
                reused += usize::from(incremental);
            }
            failed |= result == DraggingResult::Failed;
        }
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndDynEval);
        }
        self.output_data(&output);
        let outcome = if failed {
            DraggingResult::Failed
        } else {
            DraggingResult::Succeeded
        };
        self.last_result = match reused {
            0 => EvaluationType::FullEval,
            r if counted <= r => EvaluationType::FullyIncrementalEval,
            _ => EvaluationType::PartiallyIncrementalEval,
        };
        Some((self.last_result == EvaluationType::FullyIncrementalEval, outcome))
    }

    /// The drag types of `DCM2_idimension_system::old_transform_and_evaluate(…, a8)` (0x439160): each drag gets the
    /// type 9. A circle (the geometry types 2 and 12) with a value more than the linear resolution (manager globals
    /// +88) gets the type 8 with a transform, else the type 2 (`DCM_DT_RADIUS`). The port has a transform for each
    /// drag. With no value array (`values` is `false`), each drag keeps the type 9. A NaN value is not more than the
    /// resolution. O(n) in the drags.
    #[must_use]
    pub fn old_transform_types(&self, drags: &[Drag], values: bool) -> Vec<Drag> {
        let linear = self.globals.resolutions.linear;
        drags
            .iter()
            .map(|drag| {
                let circle = matches!(self.geometry(drag.node).kind.0, 2 | 12);
                let transformation = if values && circle && drag.value > linear {
                    DRAG_OLD_RADIUS
                } else {
                    DRAG_OLD_GENERAL
                };
                Drag {
                    transformation,
                    ..*drag
                }
            })
            .collect()
    }

    /// `DCM2_idimension_system::old_transform_and_evaluate(n, nodes, matrices, values, transformations, option,
    /// &result, mode, a9, false, false)` (0x438fa0): the drag of one partition. The result is `None` after a user
    /// abort, else the result of [`Self::drag`]. O(n) in the drags, plus the solve.
    ///
    /// The abort test without a reset comes first. Then the drag state check of the partition with the byte +48 a9
    /// and no undo: if it does not agree, the partition saves the new state (the command 3), and a last command that
    /// is not 0 becomes 0. Then `set_solving_mode` and `drag(…, a9, false, false)`.
    pub fn old_transform_partition(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
        a9: bool,
    ) -> Option<(bool, DraggingResult)> {
        if self.user_abort(false) {
            return None;
        }
        if !self.verify_drag_state(p, drags, option, mode, a9, false) {
            self.save_drag_state(p, drags, option, mode, a9, false);
            self.partitions[p].last_command = 0;
        }
        self.set_solving_mode(p, mode);
        Some(self.drag(p, drags, option, a9, false, false))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Circle([1.0, 0.0], 0.5));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        (s, [g1, g2])
    }

    fn translation(node: Id<GNode>, value: f64) -> Drag {
        Drag {
            node,
            matrix: [[1.0, 0.0, 1.0], [0.0, 1.0, 0.5], [0.0, 0.0, 1.0]],
            value,
            transformation: 0,
        }
    }

    #[test]
    fn only_a_circle_with_a_radius_value_gets_the_type_8() {
        let (s, [point, circle]) = system();
        let drags = [
            translation(point, 2.0),
            translation(circle, 2.0),
            translation(circle, 0.0),
        ];
        let types: Vec<i32> = s
            .old_transform_types(&drags, true)
            .iter()
            .map(|d| d.transformation)
            .collect();
        assert_eq!(types, vec![9, 8, 9]);
        let types: Vec<i32> = s
            .old_transform_types(&drags, false)
            .iter()
            .map(|d| d.transformation)
            .collect();
        assert_eq!(types, vec![9, 9, 9]);
        let nan = [translation(circle, f64::NAN)];
        assert_eq!(s.old_transform_types(&nan, true)[0].transformation, 9);
    }

    #[test]
    fn the_old_transform_saves_the_drag_command_3_with_the_byte_of_the_form() {
        let (mut s, [point, _]) = system();
        let drags = [translation(point, 0.0)];
        let (fully, outcome) =
            s.old_transform_and_evaluate(&drags, OldTransformForm::One, true, 0, SolvingMode::StandardSolve);
        assert!(!fully);
        assert_eq!(outcome, DraggingResult::Succeeded);
        let p = s.partition_of(point);
        let state = &s.partitions[p].drag_state;
        assert_eq!((state.command, state.byte_48, state.undo_previous), (3, true, false));
        assert_eq!(state.transformations, vec![9]);
        assert_eq!(s.partitions[p].last_command, 3);
        assert!(s.partitions[p].drag_a8);
        assert_eq!(s.last_result, EvaluationType::FullEval);
        // The checkers stay, and the byte +56 is restored.
        assert!(s.depths_from_driving);
    }

    #[test]
    fn an_abort_before_the_old_transform_gives_the_failed_result() {
        let (mut s, [point, _]) = system();
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        let drags = [translation(point, 0.0)];
        let result = s.old_transform_and_evaluate(&drags, OldTransformForm::Each, true, 0, SolvingMode::StandardSolve);
        assert_eq!(result, (false, DraggingResult::Failed));
        assert_eq!(s.last_result, EvaluationType::EvalAborted);
    }
}
