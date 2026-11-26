//! The drag (task K.5): `DCM_dynamic_evaluateg`, `DCM2_idim_sys_manager::dynamic_evaluate` (0x69dda0) and
//! `dynamic_evaluate_internal` (0x69d330), and the partition entry `DCM2_idimension_system::dynamic_evaluate`
//! (0x4394e0) with `drag` (0x438850) (notes section 72).
//!
//! The manager splits the drags by partition, refreshes the caches with the call 4, and solves each partition. COMSOL
//! calls `reset(0)` before each drag, thus each partition starts with `e_status` 0 and takes the first-call path of
//! `drag`: a new plan with the dragged geometries, a full compute, and an incremental compute.
//!
//! The port has the manager frame, the checkers, and the partition entry. The solve of a partition
//! (`prepare_drag` and the steps after it) stops with the name of task K.5.

use dcm_frustum::app::Application;
use dcm_types::enums::{DraggingResult, EvaluationType, SolvingMode};

use super::nodes::GNode;
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;

/// The mask of `update_cache` in `dynamic_evaluate_internal`: all four parts of the refresh.
const FULL_MASK: u32 = 15;

impl ManagerCall {
    /// `dynamic_evaluate_internal`
    pub const DYNAMIC_EVALUATE: Self = Self(4);
}

/// One dragged geometry of `DCM_dynamic_evaluateg`: the element of the four input arrays.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Drag {
    /// The g node
    pub node: Id<GNode>,
    /// The 3×3 transform in row order
    pub matrix: [[f64; 3]; 3],
    /// The value of the drag, for example the radius of a radius drag
    pub value: f64,
    /// The `DCM_dragging_transformation` value
    pub transformation: i32,
}

/// `DCM2_dynamic_evaluate_checker` (48 bytes, constructor 0x6a2480): the configuration of the last drag.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct DynamicEvaluateChecker {
    /// The count of the calls with the same configuration (+8). The constructor writes 0.
    pub count: i32,
    /// The dragged g nodes (+12 the count, +16 the array)
    pub nodes: Vec<Id<GNode>>,
    /// The creation number of each node (+40): slot 22 of the g node (0x5e5290)
    pub creation_numbers: Vec<i32>,
    /// The `DCM_dragging_transformation` of each node (+24)
    pub transformations: Vec<i32>,
    /// The `DCM_dragging_option` (+32)
    pub option: i32,
    /// The solving mode (+36)
    pub mode: i32,
}

/// `DCM2_drag_state_check` (partition +2600, `save_state` 0x9cd700): the configuration of the last drag of a
/// partition. The constructor (0x9cd680) saves no node.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct DragStateCheck {
    /// The dragged g nodes (+8 the count, +16 the array)
    pub nodes: Vec<Id<GNode>>,
    /// The creation number of each node (+24)
    pub creation_numbers: Vec<i32>,
    /// The `DCM_dragging_transformation` of each node (+32)
    pub transformations: Vec<i32>,
    /// The `DCM_dragging_option` (+40)
    pub option: i32,
    /// The solving mode (+44)
    pub mode: i32,
    /// The byte +48: the argument a8 of `drag`, which `dynamic_evaluate` gives as `false`
    pub byte_48: bool,
    /// The byte +49: the undo mode of the drag (`e_status` is not 2)
    pub undo_previous: bool,
    /// The dword +4: the command 5 if [`Self::undo_previous`], else 3
    pub command: i32,
}

impl<F: Application> System<F> {
    /// `DCM_dynamic_evaluateg(ds, n, nodes, matrices, values, transformations, &result, option, mode)`:
    /// `dimension_system::dynamic_evaluate` (0x3a7540) calls `DCM2_idim_sys_manager::dynamic_evaluate` (0x69dda0)
    /// with no PGM.
    ///
    /// The manager clears the solve signatures, sets the solve iteration (+2224) to 1, and calls
    /// [`Self::dynamic_evaluate_internal`]. With option 1038100 on, option 10440 is 0 during the call. The port has no
    /// change of the options for option 1038100, as `re_evaluate`. The timer and the signatures give no callback.
    ///
    /// The result is the evaluation type (0 if no partition used its plan again) and the dragging result of the
    /// output argument.
    pub fn dynamic_evaluate(
        &mut self,
        drags: &[Drag],
        option: i32,
        mode: SolvingMode,
    ) -> (EvaluationType, DraggingResult) {
        self.solve_iteration = 1;
        self.dynamic_evaluate_internal(drags, option, mode as i32)
    }

    /// `dynamic_evaluate_internal(0, null, n, nodes, matrices, values, transformations, &result, option, mode, false)`
    /// (0x69d330). O(n) in the partitions and the drags, plus the solves.
    ///
    /// 1. `reset_checkers_excluding(1)`: the re-evaluate checker goes. The dragging result becomes
    ///    `DCM_DRAG_FAILED`, and the last result (+1124) 3 (`DCM_EVAL_ABORTED`).
    /// 2. The abort test with a reset, `partition()`, and the abort test without a reset. An abort gives the last
    ///    result.
    /// 3. If the qword at manager +2240 is not 0, the manager calculates the changed status of each partition and
    ///    writes the worst one into the dword +2240. Interpretation, not measured: +2240 holds the change marks of
    ///    `changed()` (task K.4), thus it is 0 in the port. No search for the stores to +2240 was done.
    /// 4. The checker: [`DynamicEvaluateChecker`] with the same configuration counts the call again. A different
    ///    configuration makes a new checker. If the object at manager +2200 is not null, its counter increases, and
    ///    the counter goes to `reset_changed_status` at the end. That object is not read, and the port does not
    ///    keep it.
    /// 5. `DCM2_partition_dragged` divides the drags by partition. The stack is all partitions (the walk is the
    ///    opposite of the list order) for the first two calls with one configuration.
    /// 6. For each partition of the stack: if `next_dynamic_evaluate_is_full`, the last command becomes 0.
    /// 7. The refresh with the call 4 and the mask 15. The slot `configured` of the manager is the base function.
    /// 8. For each partition: [`Self::dynamic_evaluate_partition`], then the abort test without a reset. An abort
    ///    gives the last result 3 with no output. The journal markers 6 and 7 need an open `XMIT` journal.
    /// 9. The output of the stack. The dragging result is `DCM_DRAG_FAILED` if a partition gives it, else
    ///    `DCM_DRAG_SUCCEEDED`. The last result is 0 if no partition gives a result that is not 0, 2 if all do, and 1
    ///    if some do. The change marks of step 3 are not reset.
    ///
    /// # Panics
    ///
    /// From the third call with one configuration: the stack of the listed partitions of `DCM2_partition_dragged`
    /// (0x6ab000) is not in the port. COMSOL calls `reset(0)`, which deletes the checker, before each drag.
    pub fn dynamic_evaluate_internal(
        &mut self,
        drags: &[Drag],
        option: i32,
        mode: i32,
    ) -> (EvaluationType, DraggingResult) {
        self.re_evaluate_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return (self.last_result, DraggingResult::Failed);
        }
        self.partition();
        if self.user_abort(false) {
            return (self.last_result, DraggingResult::Failed);
        }
        let configuration = self.drag_configuration(drags, option, mode);
        let checker = match self.dynamic_checker.take() {
            Some(c) if c.verify_state(&configuration) => c,
            _ => configuration,
        };
        let count = checker.count + 1;
        self.dynamic_checker = Some(DynamicEvaluateChecker { count, ..checker });
        assert!(
            count <= 2,
            "the third drag with one configuration (the listed partitions of DCM2_partition_dragged, 0x6ab000) comes \
             with task K.5"
        );
        let stack = self.stack_partitions();
        let split: Vec<Vec<Drag>> = stack
            .iter()
            .map(|&p| {
                drags
                    .iter()
                    .filter(|drag| self.partition_of(drag.node) == p)
                    .copied()
                    .collect()
            })
            .collect();
        for (&p, drags) in stack.iter().zip(&split) {
            if self.next_dynamic_evaluate_is_full(p, drags, option, mode) {
                self.partitions[p].last_command = 0;
            }
        }
        self.update_cache(&stack, ManagerCall::DYNAMIC_EVALUATE, FULL_MASK);
        let (mut reused, mut counted, mut failed) = (0, 0, false);
        for (&p, drags) in stack.iter().zip(&split) {
            self.use_g2(p);
            let solved = self.dynamic_evaluate_partition(p, drags, option, mode);
            if self.user_abort(false) {
                return (self.last_result, DraggingResult::Failed);
            }
            let (incremental, result) = solved.expect("the partition solve gives a result when there is no abort");
            // The manager byte +32 is 0 for the slice: each partition of the stack counts.
            counted += 1;
            if incremental {
                reused += 1;
            }
            failed |= result == DraggingResult::Failed;
        }
        self.output_data(&stack);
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
        (self.last_result, outcome)
    }

    /// The configuration of a drag as a new [`DynamicEvaluateChecker`] with the count 0 (0x6a2480). O(n) in the drags.
    fn drag_configuration(&self, drags: &[Drag], option: i32, mode: i32) -> DynamicEvaluateChecker {
        DynamicEvaluateChecker {
            count: 0,
            nodes: drags.iter().map(|drag| drag.node).collect(),
            creation_numbers: drags
                .iter()
                .map(|drag| self.geometry(drag.node).creation_number)
                .collect(),
            transformations: drags.iter().map(|drag| drag.transformation).collect(),
            option,
            mode,
        }
    }

    /// `DCM2_idimension_system::next_dynamic_evaluate_is_full(n, nodes, transformations, option, mode)` (0x435c20):
    /// `true` if `e_status` is 0, else the negation of [`Self::verify_drag_state`] with the byte 0 and the undo mode
    /// (`e_status` is not 2). O(n) in the drags.
    #[must_use]
    pub fn next_dynamic_evaluate_is_full(&self, p: Id<Partition>, drags: &[Drag], option: i32, mode: i32) -> bool {
        let e_status = self.partitions[p].e_status;
        e_status == 0 || !self.verify_drag_state(p, drags, option, mode, false, e_status != 2)
    }

    /// `DCM2_drag_state_check::verify_state(command, e_status, n, nodes, transformations, option, mode, a8, a9)`
    /// (0x9cd870) with the last command and `e_status` of the partition. O(n) in the drags.
    ///
    /// `true` only if the mode, the option, and the byte +48 are the saved values, the last command is 3 or 5,
    /// `e_status` is 1, 2, or 3, the count is the saved count, and each node, transformation, and creation number is
    /// the saved one. The argument a9 is not read.
    #[must_use]
    pub fn verify_drag_state(
        &self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
        byte_48: bool,
        undo_previous: bool,
    ) -> bool {
        let _ = undo_previous;
        let q = &self.partitions[p];
        let saved = &q.drag_state;
        saved.mode == mode
            && saved.option == option
            && saved.byte_48 == byte_48
            && ((q.last_command - 3) & !2) == 0
            && (1..=3).contains(&q.e_status)
            && saved.nodes.len() == drags.len()
            && drags.iter().enumerate().all(|(i, drag)| {
                saved.nodes[i] == drag.node
                    && saved.transformations[i] == drag.transformation
                    && saved.creation_numbers[i] == self.geometry(drag.node).creation_number
            })
    }

    /// `DCM2_drag_state_check::save_state(n, nodes, transformations, option, mode, a6, a7)` (0x9cd700): the option, the
    /// mode, the two bytes, the command 5 if `a7` else 3, and a copy of the arrays. O(n) in the drags.
    pub fn save_drag_state(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
        byte_48: bool,
        undo_previous: bool,
    ) {
        let creation_numbers = drags
            .iter()
            .map(|drag| self.geometry(drag.node).creation_number)
            .collect();
        self.partitions[p].drag_state = DragStateCheck {
            nodes: drags.iter().map(|drag| drag.node).collect(),
            creation_numbers,
            transformations: drags.iter().map(|drag| drag.transformation).collect(),
            option,
            mode,
            byte_48,
            undo_previous,
            command: if undo_previous { 5 } else { 3 },
        };
    }

    /// `DCM2_idimension_system::dynamic_evaluate(n, nodes, matrices, values, transformations, &result, option, mode)`
    /// (0x4394e0): the drag of one partition. The result is `None` after a user abort, else the result of
    /// [`Self::drag`]. O(n) in the drags, plus the solve.
    ///
    /// The abort test without a reset comes first. Then the drag state check of the partition: if it does not agree,
    /// the partition saves the new state, and a last command that is not 0 becomes 0. Then `set_solving_mode` and
    /// `drag(…, false, e_status != 2, true)`.
    pub fn dynamic_evaluate_partition(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
    ) -> Option<(bool, DraggingResult)> {
        let undo_previous = self.partitions[p].e_status != 2;
        if self.user_abort(false) {
            return None;
        }
        if !self.verify_drag_state(p, drags, option, mode, false, undo_previous) {
            self.save_drag_state(p, drags, option, mode, false, undo_previous);
            self.partitions[p].last_command = 0;
        }
        self.set_solving_mode(p, mode);
        Some(self.drag(p, drags, option, undo_previous))
    }

    /// `DCM2_idimension_system::drag(n, nodes, matrices, values, transformations, option, &result, false,
    /// undo_previous, true)` (0x438850). The result is `true` if the partition used its plan again, and the dragging
    /// result.
    ///
    /// The byte +2436 (compute the statuses) becomes 0, and the byte +2592 becomes the argument a8 (`false`). Then the
    /// validation: slot 270 (`equal_dist`) of a g node of the slice is the base function, which the original does
    /// not call. A pattern reference node (the types 16 and 17) or a relative transform node (the type 26) sends a
    /// debug message and gives `DCM_DRAG_FAILED`. The slice has none of these types.
    ///
    /// # Panics
    ///
    /// For a refused geometry type, and at `prepare_drag` (0x436530): the drag solve comes with task K.5.
    pub fn drag(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        undo_previous: bool,
    ) -> (bool, DraggingResult) {
        let _ = (option, undo_previous);
        self.partitions[p].compute_statuses = false;
        for drag in drags {
            let kind = self.geometry(drag.node).kind.0;
            assert!(
                !matches!(kind, 16 | 17 | 26),
                "the refused drag of the geometry type {kind} (0x438850) is not in the port"
            );
        }
        panic!("prepare_drag (0x436530) and the drag solve of a partition come with task K.5")
    }
}

impl DynamicEvaluateChecker {
    /// `verify_state(n, nodes, transformations, option, mode)` (0x6a2670): `true` if the count of the nodes, the
    /// option, the mode, and each node, creation number, and transformation agree with `other`. O(n) in the drags.
    #[must_use]
    pub fn verify_state(&self, other: &Self) -> bool {
        self.nodes.len() == other.nodes.len()
            && self.option == other.option
            && self.mode == other.mode
            && self.nodes == other.nodes
            && self.creation_numbers == other.creation_numbers
            && self.transformations == other.transformations
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        (s, [g1, g2])
    }

    fn translation(node: Id<GNode>) -> Drag {
        Drag {
            node,
            matrix: [[1.0, 0.0, 1.0], [0.0, 1.0, 0.5], [0.0, 0.0, 1.0]],
            value: 0.0,
            transformation: 0,
        }
    }

    #[test]
    fn the_checker_compares_the_nodes_the_types_and_the_option() {
        let (s, [g1, g2]) = system();
        let a = s.drag_configuration(&[translation(g1)], 0, 1);
        assert!(a.verify_state(&s.drag_configuration(&[translation(g1)], 0, 1)));
        assert!(!a.verify_state(&s.drag_configuration(&[translation(g2)], 0, 1)));
        assert!(!a.verify_state(&s.drag_configuration(&[translation(g1)], 1, 1)));
        let mut other = translation(g1);
        other.transformation = 1;
        assert!(!a.verify_state(&s.drag_configuration(&[other], 0, 1)));
    }

    #[test]
    fn the_drag_state_needs_a_drag_command_and_a_solved_partition() {
        let (mut s, [g1, _]) = system();
        let main = s.main;
        let drags = [translation(g1)];
        // A new partition has `e_status` 0: the next drag is full.
        assert!(s.next_dynamic_evaluate_is_full(main, &drags, 0, 1));
        s.save_drag_state(main, &drags, 0, 1, false, true);
        assert_eq!(s.partitions[main].drag_state.command, 5);
        s.partitions[main].e_status = 1;
        assert!(!s.verify_drag_state(main, &drags, 0, 1, false, true));
        s.partitions[main].last_command = 5;
        assert!(s.verify_drag_state(main, &drags, 0, 1, false, true));
        assert!(!s.next_dynamic_evaluate_is_full(main, &drags, 0, 1));
        assert!(!s.verify_drag_state(main, &drags, 0, 4, false, true));
        s.partitions[main].e_status = 5;
        assert!(s.next_dynamic_evaluate_is_full(main, &drags, 0, 1));
    }

    #[test]
    fn an_abort_before_the_drag_gives_the_failed_result() {
        let (mut s, [g1, _]) = system();
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        let (result, outcome) = s.dynamic_evaluate(&[translation(g1)], 0, SolvingMode::StandardSolve);
        assert_eq!((result, outcome), (EvaluationType::EvalAborted, DraggingResult::Failed));
        assert_eq!(s.solve_iteration, 1);
        assert!(s.dynamic_checker.is_none());
    }

    #[test]
    fn the_first_drag_makes_a_checker_and_deletes_the_re_evaluate_checker_before_the_solve_stops() {
        let (mut s, [g1, _]) = system();
        s.re_evaluate_checker = Some(super::super::manager::ReEvaluateChecker::new(
            &[],
            true,
            SolvingMode::StandardSolve,
        ));
        let drags = [translation(g1)];
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.dynamic_evaluate(&drags, 0, SolvingMode::StandardSolve)
        }));
        assert!(stop.is_err());
        assert!(s.re_evaluate_checker.is_none());
        assert_eq!(s.dynamic_checker.as_ref().map(|c| c.count), Some(1));
        // The full next drag writes the last command 0. The first partition of the walk saves its drag state (the
        // command 5) before the stop.
        let p = s.partition_of(g1);
        assert_eq!(s.partitions[p].last_command, 0);
        let first = s.stack_partitions()[0];
        assert_eq!(s.partitions[first].drag_state.command, 5);
    }

    #[test]
    #[should_panic(expected = "task K.5")]
    fn the_third_drag_with_one_configuration_stops() {
        let (mut s, [g1, _]) = system();
        let mut checker = s.drag_configuration(&[translation(g1)], 0, 1);
        checker.count = 2;
        s.dynamic_checker = Some(checker);
        s.dynamic_evaluate(&[translation(g1)], 0, SolvingMode::StandardSolve);
    }

    #[test]
    #[should_panic(expected = "task K.5")]
    fn the_drag_of_a_partition_stops_at_prepare_drag() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        s.drag(p, &[translation(g1)], 0, true);
    }
}
