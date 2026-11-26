//! The evaluation of one partition: `DCM2_idimension_system` in the original library.
//!
//! The manager divides the model into partitions. Each partition is one `DCM2_idimension_system`.
//! `DCM2_idimension_system::evaluate` (0x64f570) runs the stages of one partition in a fixed sequence:
//!
//! 1. Prepare: `prepare` (0x6413f0).
//! 2. Resolve, which makes the plan: `resolve_geometries` (0x64f210). Refer to [`crate::resolve`].
//! 3. Soft references and chirality: `process_soft_references`, `process_chirality_changes`.
//! 4. Initialise: `initialise_for_resolve` on three node lists, `initialise_help_point_transforms`,
//!    and `initialise_step_handlers` (0x635df0).
//! 5. Compute, which executes the plan: `reset_for_compute` (0x638420), then `compute_resolved` (0x64c890).
//!    Refer to [`crate::compute`].
//! 6. Check and statuses: `check_constraints_satisfied` (0x6389b0), `set_solved_statuses` (0xb4ca80).
//! 7. Output: `position_soft_references`, `tidy_up` (0x6486b0), `reset_changed_status`.
//!
//! The option with the code 17703 selects the sequence of the jiggle pass. Refer to [`JiggleOrder`].
//! If a stage fails, the evaluation calls `clean_up_abort` and stops.

/// The pass of the compute stage.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ComputePass {
    /// The pass after the jiggle of the geometries: `compute_resolved(true, false, false)`.
    /// Before this pass, the evaluation calls `DCM2_g2_globals::set_apply_transforms` with the value 5.
    Jiggled,
    /// The usual pass: `compute_resolved(false, false, false)`.
    /// Before this pass, the evaluation calls `DCM2_g2_globals::set_apply_transforms` with the value 4.
    Normal,
}

/// The sequence of the jiggle pass in `DCM2_idimension_system::evaluate` (0x64f570).
///
/// The evaluation reads the option 17703, `FDCM_OPKEY_STATUSES_MODE`, through `D3U_option_table::look`.
/// `DCM2_options::initialise_options` (0x331230) registers it with the default value 1.
///
/// A jiggle uses no random numbers. `DCM2_jiggler` gives a factor `n / d` that increases for each node,
/// with `d = 10`, or `d = 11` for the second jiggler. Thus the jiggle of a node depends on its position in the list.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum JiggleOrder {
    /// The option 17703 is not 1. The evaluation jiggles the geometries and does a jiggled compute
    /// before the normal compute. Thus the jiggle changes the start positions of the solve.
    JiggleFirst,
    /// The option 17703 is 1, the default. The evaluation does the normal compute first. Then
    /// `compute_jiggled_from_solved` (0x64b630) jiggles and computes again (`jiggle_and_recompute`, 0x2db520).
    /// For that compute, it sets a different status of the applied transforms. Then it sets back the
    /// status, and restores the conic and spline positions, the inverted flags, and the variable dimensions.
    /// Interpretation: in this order, the jiggle changes only the statuses, not the output positions.
    FromSolved,
}

impl JiggleOrder {
    /// The default value of the option 17703.
    pub const DEFAULT_OPTION: i32 = 1;

    /// Return the order for a value of the option 17703.
    #[must_use]
    pub const fn from_option(value: i32) -> Self {
        if value == 1 {
            Self::FromSolved
        } else {
            Self::JiggleFirst
        }
    }
}

/// The stages of the evaluation of one partition, as methods of `DCM2_idimension_system`.
///
/// A method that returns `false` stops the evaluation. Then [`evaluate_partition`] calls
/// [`PartitionStages::clean_up_abort`].
pub trait PartitionStages {
    /// Prepare the partition: `DCM2_idimension_system::prepare` (0x6413f0).
    fn prepare(&mut self) -> bool;

    /// Make the plan: `DCM2_idimension_system::resolve_geometries` (0x64f210).
    fn resolve(&mut self) -> bool;

    /// Process the soft references: `DCM2_idimension_system::process_soft_references`.
    fn process_soft_references(&mut self) -> bool;

    /// Process the changes of chirality: `DCM2_idimension_system::process_chirality_changes`.
    fn process_chirality_changes(&mut self) -> bool;

    /// Initialise the node lists, the help points, and the step handlers.
    ///
    /// Only `DCM2_idimension_system::initialise_step_handlers` (0x635df0) can fail in the original.
    fn initialise(&mut self) -> bool;

    /// Reset the nodes before a compute pass: `DCM2_idimension_system::reset_for_compute` (0x638420).
    ///
    /// Before the normal pass, the original also calls `DCM2_g_node_list::apply_to_gd` with the value 1601.
    fn reset_for_compute(&mut self, pass: ComputePass) -> bool;

    /// Jiggle the geometries before the jiggled pass.
    ///
    /// The original calls `jiggle_resolved_list` (0x64be80) and `jiggle_unresolved_list` with the factor 1.0.
    /// Then it applies `DCM2_dynamic_root_update_non_regenerated` to three dimension lists.
    fn jiggle(&mut self);

    /// Execute the plan: `DCM2_idimension_system::compute_resolved` (0x64c890).
    ///
    /// The original returns `false` only if the user aborts. A node that fails to compute
    /// does not stop the evaluation. It only changes the statuses.
    fn compute(&mut self, pass: ComputePass) -> bool;

    /// Find the constraints that the positions satisfy: `check_constraints_satisfied` (0x6389b0).
    ///
    /// The original gives the value 1 after the jiggled pass and 2 after the normal pass.
    fn check_constraints(&mut self, pass: ComputePass);

    /// Jiggle from the solved positions: `compute_jiggled_from_solved` (0x64b630),
    /// then `set_failing_statuses_post_evaluate`.
    fn compute_jiggled_from_solved(&mut self) -> bool;

    /// Set the statuses of the solved nodes: `DCM2_idimension_system::set_solved_statuses` (0xb4ca80).
    fn set_solved_statuses(&mut self) -> bool;

    /// Position the soft references: `DCM2_idimension_system::position_soft_references`.
    fn position_soft_references(&mut self) -> bool;

    /// Tidy up after the solve: `DCM2_idimension_system::tidy_up` (0x6486b0).
    fn tidy_up(&mut self) -> bool;

    /// Complete a satisfactory evaluation: `reset_changed_status`, then a check for a user abort.
    fn finish(&mut self);

    /// Clean up after a failed stage: `DCM2_idimension_system::clean_up_abort`.
    fn clean_up_abort(&mut self);
}

/// Run the stages of one partition in the same sequence as `DCM2_idimension_system::evaluate` (0x64f570).
///
/// Return `true` if all the stages are satisfactory. Return `false` after the call to
/// [`PartitionStages::clean_up_abort`].
pub fn evaluate_partition<S: PartitionStages + ?Sized>(stages: &mut S, order: JiggleOrder) -> bool {
    let completed = run_stages(stages, order);
    if completed {
        stages.finish();
    } else {
        stages.clean_up_abort();
    }
    completed
}

/// Run the stages until one fails. Return `true` if all the stages are satisfactory.
fn run_stages<S: PartitionStages + ?Sized>(s: &mut S, order: JiggleOrder) -> bool {
    let before_compute =
        s.prepare() && s.resolve() && s.process_soft_references() && s.process_chirality_changes() && s.initialise();
    if !before_compute {
        return false;
    }
    if order == JiggleOrder::JiggleFirst {
        if !s.reset_for_compute(ComputePass::Jiggled) {
            return false;
        }
        s.jiggle();
        if !s.compute(ComputePass::Jiggled) {
            return false;
        }
        s.check_constraints(ComputePass::Jiggled);
    }
    if !(s.reset_for_compute(ComputePass::Normal) && s.compute(ComputePass::Normal)) {
        return false;
    }
    if order == JiggleOrder::FromSolved && !s.compute_jiggled_from_solved() {
        return false;
    }
    s.check_constraints(ComputePass::Normal);
    s.set_solved_statuses() && s.position_soft_references() && s.tidy_up()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A partition that records each stage and fails at one named stage.
    struct Recorder {
        calls: Vec<String>,
        fail_at: Option<&'static str>,
    }

    impl Recorder {
        fn new(fail_at: Option<&'static str>) -> Self {
            Self {
                calls: Vec::new(),
                fail_at,
            }
        }

        fn step(&mut self, name: String) -> bool {
            let ok = self.fail_at != Some(name.as_str());
            self.calls.push(name);
            ok
        }
    }

    impl PartitionStages for Recorder {
        fn prepare(&mut self) -> bool {
            self.step("prepare".into())
        }
        fn resolve(&mut self) -> bool {
            self.step("resolve".into())
        }
        fn process_soft_references(&mut self) -> bool {
            self.step("soft".into())
        }
        fn process_chirality_changes(&mut self) -> bool {
            self.step("chirality".into())
        }
        fn initialise(&mut self) -> bool {
            self.step("initialise".into())
        }
        fn reset_for_compute(&mut self, pass: ComputePass) -> bool {
            self.step(format!("reset {pass:?}"))
        }
        fn jiggle(&mut self) {
            self.step("jiggle".into());
        }
        fn compute(&mut self, pass: ComputePass) -> bool {
            self.step(format!("compute {pass:?}"))
        }
        fn check_constraints(&mut self, pass: ComputePass) {
            self.step(format!("check {pass:?}"));
        }
        fn compute_jiggled_from_solved(&mut self) -> bool {
            self.step("from solved".into())
        }
        fn set_solved_statuses(&mut self) -> bool {
            self.step("statuses".into())
        }
        fn position_soft_references(&mut self) -> bool {
            self.step("position".into())
        }
        fn tidy_up(&mut self) -> bool {
            self.step("tidy".into())
        }
        fn finish(&mut self) {
            self.step("finish".into());
        }
        fn clean_up_abort(&mut self) {
            self.step("abort".into());
        }
    }

    const START: [&str; 5] = ["prepare", "resolve", "soft", "chirality", "initialise"];
    const END: [&str; 5] = ["check Normal", "statuses", "position", "tidy", "finish"];

    #[test]
    fn jiggle_first_runs_the_jiggled_pass_before_the_normal_pass() {
        let mut r = Recorder::new(None);
        assert!(evaluate_partition(&mut r, JiggleOrder::from_option(0)));
        let middle = [
            "reset Jiggled",
            "jiggle",
            "compute Jiggled",
            "check Jiggled",
            "reset Normal",
            "compute Normal",
        ];
        let expected: Vec<&str> = START.iter().chain(&middle).chain(&END).copied().collect();
        assert_eq!(r.calls, expected);
    }

    #[test]
    fn from_solved_jiggles_after_the_normal_pass() {
        let mut r = Recorder::new(None);
        assert!(evaluate_partition(&mut r, JiggleOrder::from_option(1)));
        let middle = ["reset Normal", "compute Normal", "from solved"];
        let expected: Vec<&str> = START.iter().chain(&middle).chain(&END).copied().collect();
        assert_eq!(r.calls, expected);
    }

    #[test]
    fn a_failed_stage_stops_the_evaluation_and_cleans_up() {
        let mut r = Recorder::new(Some("resolve"));
        assert!(!evaluate_partition(&mut r, JiggleOrder::FromSolved));
        assert_eq!(r.calls, ["prepare", "resolve", "abort"]);

        let mut r = Recorder::new(Some("compute Jiggled"));
        assert!(!evaluate_partition(&mut r, JiggleOrder::JiggleFirst));
        assert_eq!(r.calls.last().map(String::as_str), Some("abort"));
        assert!(!r.calls.iter().any(|c| c == "compute Normal"));
    }
}
