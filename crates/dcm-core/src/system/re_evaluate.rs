//! The partition solve of `re_evaluate`: `DCM2_idimension_system::re_evaluate_compute` (0x64f940, notes section
//! 26.1) and its state check.
//!
//! The function has two paths. Path A makes a new plan, and path B uses the plan of the last solve again. Path B
//! occurs only if the mode is the saved mode and the last command is 1, 2, or 6. `re_evaluate_internal` writes the
//! last command 0 when that is not true. Thus the first `re_evaluate` and each `re_evaluate` after a reset take path
//! A. Path B comes with task K.4.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::statuses::ComputeBranches;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The result of `DCM2_state_check::verify_state`: the state agrees with the saved state.
pub const STATE_SAME: i32 = 0;
/// The result of `DCM2_state_check::verify_state`: the mode is not the saved mode.
pub const STATE_MODE_CHANGED: i32 = 1;
/// The result of `DCM2_state_check::verify_state`: the listed nodes are not the saved nodes.
pub const STATE_NODES_CHANGED: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_state_check::verify_state(mode, n, list)` (0x9cd920) on the state check of a partition (+2440). O(n) in
    /// the nodes, with a hash set in place of the node flags of the original.
    ///
    /// The result is [`STATE_MODE_CHANGED`] if the mode is not the saved mode, [`STATE_NODES_CHANGED`] if the count
    /// is not the saved count or a listed node is not a saved node, and [`STATE_SAME`] if not.
    #[must_use]
    pub fn verify_state(&self, p: Id<Partition>, mode: i32, list: &[Id<GNode>]) -> i32 {
        let (saved_mode, saved) = self.partitions[p]
            .state_check
            .as_ref()
            .map_or((1, &[][..]), |(m, nodes)| (*m, nodes.as_slice()));
        if saved_mode != mode {
            return STATE_MODE_CHANGED;
        }
        if saved.len() != list.len() {
            return STATE_NODES_CHANGED;
        }
        let saved: HashSet<Id<GNode>> = saved.iter().copied().collect();
        if list.iter().all(|g| saved.contains(g)) {
            STATE_SAME
        } else {
            STATE_NODES_CHANGED
        }
    }

    /// `DCM2_idimension_system::verify_re_evaluate_state(n, list, mode)` (0x6417a0). O(n) in the nodes.
    ///
    /// A changed mode resets the partition (`reset(P, true)`: the plan, the last command, and the state check nodes
    /// go), and then saves the new state. Changed nodes with option 10190 (`FMANAGE_CHANGING_SOFT_REFS`) on reset the
    /// transforms of the resolved list, and then save the state. Changed nodes with the option off save nothing.
    ///
    /// # Panics
    ///
    /// For changed nodes with option 10190 on: `DCM2_g_node_list::reset_transforms` (0x728a00) comes with task K.4.
    /// COMSOL gives no node list, thus the count is always the saved count 0.
    pub fn verify_re_evaluate_state(&mut self, p: Id<Partition>, list: &[Id<GNode>], mode: i32) {
        match self.verify_state(p, mode, list) {
            STATE_MODE_CHANGED => {
                self.reset(p, true);
                self.save_state(p, mode, list);
            }
            STATE_NODES_CHANGED if self.globals.options.flag(keys::MANAGE_CHANGING_SOFT_REFS) => {
                panic!("reset_transforms for a changed node list of re_evaluate comes with task K.4")
            }
            _ => {}
        }
    }

    /// `DCM2_idimension_system::re_evaluate_compute(n, list, flag, mode, undo_mode)` (0x64f940, notes section 26.1).
    /// The result is `true` if the partition used its plan again (path B). O(n log n) in the nodes, as `prepare`, plus
    /// the plan and the compute.
    ///
    /// 1. The reuse decision: the mode is the mode of the state check, and the last command is 1, 2, or 6. The code
    ///    reads it before the state check.
    /// 2. [`Self::verify_re_evaluate_state`], [`Self::set_solving_mode`], and the byte +2436 = `flag`.
    /// 3. If the changed status is 4, [`Self::calculate_changed_status`]. Then the copy +2780 gets the changed
    ///    status. The byte +64 of the object at +2712 = 1 has no reader in the port.
    /// 4. [`Self::enable_cacheing`] on the unknown, the resolved, and the unresolved list.
    /// 5. [`Self::prepare`] with the command 6 if `undo_mode` is true (`DCM_UNDO_TO_PREVIOUS`), else 2. If `prepare`
    ///    gives `false` (a user abort), the result is `false` with no other step.
    /// 6. The byte +2786: with the flag, `value != 1` of option 17703. Without the flag, 1.
    /// 7. Path A: `resolve_geometries`, `process_soft_references` only for listed nodes, `process_chirality_changes`,
    ///    `initialise_for_resolve(false)` on the resolved, the unknown, and the unresolved list (in this order),
    ///    `initialise_help_point_transforms` on the dimension list and the system dimension list (empty in the port),
    ///    and [`Self::compute_and_statuses`] with the flag, the step handlers, the pre-jiggle state 5, and the last
    ///    status 0 of the full path of `prepare`.
    /// 8. The end: the byte +2805 = `!flag`, the byte +2806 = 1, the manager byte +1120 = 0 (no reader in the port),
    ///    `reset_changed_status(true, false)`, and the byte +2786 = 1. Path A gives `false`.
    ///
    /// The state after `prepare` (v30 in the decompiled text) is 4 after `prepare(6)`. After `prepare(2)`, it is 4
    /// if the g2 globals byte +136 is set, else 1. Path A writes it only in the pre-jiggle branch, between the
    /// states 5 and 4, thus path A does not need it. Path A also stops at a failed `check_constraints_satisfied`,
    /// which `evaluate` ignores. That function always gives `true` in the slice.
    ///
    /// # Panics
    ///
    /// For path B (task K.4), and for a failed step: `clean_up_abort` (0x642780) comes with task K.2.
    pub fn re_evaluate_compute(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        flag: bool,
        mode: i32,
        undo_mode: bool,
    ) -> bool {
        let q = &self.partitions[p];
        let saved_mode = q.state_check.as_ref().map_or(1, |(m, _)| *m);
        let reuse = mode == saved_mode && matches!(q.last_command, 1 | 2 | 6);
        self.verify_re_evaluate_state(p, list, mode);
        self.set_solving_mode(p, mode);
        self.partitions[p].compute_statuses = flag;
        if self.partitions[p].changed_status == 4 {
            self.calculate_changed_status(p);
        }
        let q = &mut self.partitions[p];
        q.changed_status_copy = q.changed_status;
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        for l in [unknown, resolved, unresolved] {
            self.enable_cacheing(l);
        }
        if !self.prepare(p, if undo_mode { 6 } else { 2 }, false) {
            return false;
        }
        let post = flag && self.globals.options.get(keys::STATUSES_MODE) == 1;
        self.partitions[p].jiggle_mode = !post;
        assert!(
            !reuse,
            "the reuse of a plan (path B of re_evaluate_compute) comes with task K.4"
        );
        assert!(
            self.re_evaluate_path_a(p, list, flag),
            "clean_up_abort comes with task K.2"
        );
        let q = &mut self.partitions[p];
        q.stale = !flag;
        q.evaluated = true;
        self.reset_changed_status(p, true, false);
        self.partitions[p].jiggle_mode = true;
        false
    }

    /// The steps of path A of `re_evaluate_compute` (0x64f940, the decompiled lines 76 thru 175) from
    /// `resolve_geometries` to `tidy_up`. The result is `false` after a failed step. O(n) in the nodes, plus the plan
    /// and the compute.
    fn re_evaluate_path_a(&mut self, p: Id<Partition>, list: &[Id<GNode>], flag: bool) -> bool {
        self.resolve_geometries(p);
        if !list.is_empty() && !self.process_soft_references(p, list) {
            return false;
        }
        if !self.process_chirality_changes(p) {
            return false;
        }
        let q = &self.partitions[p];
        for l in [q.resolved, q.unknown, q.unresolved] {
            self.initialise_for_resolve(l, false);
        }
        self.initialise_help_point_transforms(p);
        let branches = ComputeBranches {
            flag,
            step_handlers: true,
            pre_jiggle_state: ApplyState(5),
            last: false,
        };
        self.compute_and_statuses(p, branches)
    }
}

#[cfg(test)]
mod tests {
    use std::panic::{AssertUnwindSafe, catch_unwind};

    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.ds_app = AppPtr::from_addr(77);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.app.take_log();
        (s, [g1, g2])
    }

    #[test]
    fn verify_state_compares_the_mode_the_count_and_the_set_of_nodes() {
        let (mut s, [g1, g2]) = system();
        let main = s.main;
        // The constructor saves the mode 1 and no node.
        assert_eq!(s.verify_state(main, 1, &[]), STATE_SAME);
        assert_eq!(s.verify_state(main, 4, &[]), STATE_MODE_CHANGED);
        assert_eq!(s.verify_state(main, 1, &[g1]), STATE_NODES_CHANGED);
        s.save_state(main, 1, &[g1, g2]);
        assert_eq!(s.verify_state(main, 1, &[g2, g1]), STATE_SAME);
        assert_eq!(s.verify_state(main, 1, &[g2, g2]), STATE_SAME);
        s.save_state(main, 1, &[g1, g1]);
        assert_eq!(s.verify_state(main, 1, &[g1, g2]), STATE_NODES_CHANGED);
    }

    #[test]
    fn a_changed_mode_resets_the_partition_and_saves_the_state() {
        let (mut s, [g1, _]) = system();
        let main = s.main;
        s.partitions[main].last_command = 1;
        s.partitions[main].changed_status = 0;
        s.verify_re_evaluate_state(main, &[], 1);
        assert_eq!(s.partitions[main].last_command, 1);
        s.verify_re_evaluate_state(main, &[], 2);
        let q = &s.partitions[main];
        assert_eq!(
            (q.last_command, q.changed_status, q.state_check.clone()),
            (0, 4, Some((2, Vec::new())))
        );
        // Changed nodes with option 10190 off save nothing.
        s.verify_re_evaluate_state(main, &[g1], 2);
        assert_eq!(s.partitions[main].state_check, Some((2, Vec::new())));
    }

    #[test]
    fn path_a_prepares_the_partition_and_stops_at_the_plan() {
        let (mut s, _) = system();
        let main = s.main;
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.partitions[main].changed_status = 4;
        let stopped = catch_unwind(AssertUnwindSafe(|| {
            s.re_evaluate_compute(main, &[], true, 1, true);
        }));
        let text = stopped.expect_err("the plan stops path A");
        let text = text
            .downcast_ref::<&str>()
            .map(|t| (*t).to_owned())
            .or_else(|| text.downcast_ref::<String>().cloned());
        assert!(text.is_some_and(|t| t.contains("L.3")));
        // The abort test of `prepare` is the only callback before the plan.
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
        let q = &s.partitions[main];
        // `calculate_changed_status` gives 0 before `prepare`, and the full path of `prepare` writes 4 again.
        assert_eq!((q.changed_status_copy, q.changed_status), (0, 4));
        assert_eq!((q.last_command, q.mode, q.compute_statuses), (1, 1, true));
        // Option 17703 is 1 by default: the post mode clears +2786.
        assert!(!q.jiggle_mode);
        assert_eq!(s.globals.apply_state, ApplyState(1));
    }

    #[test]
    fn an_abort_in_prepare_stops_re_evaluate_compute() {
        let (mut s, _) = system();
        let main = s.main;
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        s.partitions[main].jiggle_mode = true;
        assert!(!s.re_evaluate_compute(main, &[], false, 1, false));
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
        let q = &s.partitions[main];
        // No `prepare` step and no write of +2786 occur.
        assert_eq!((q.last_command, q.compute_statuses, q.jiggle_mode), (0, false, true));
    }
}
