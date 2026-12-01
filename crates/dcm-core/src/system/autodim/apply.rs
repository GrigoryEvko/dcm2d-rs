//! The application of the candidates: `DCM2_idimension_system::apply_dimensions` (0x2a96a0) and
//! `DCM2_autodim_applier` (0x2a66d0 thru 0x2a9440).
//!
//! The applier takes the candidates from the heap in their order (`cache_candidate_dimensions`). Each candidate in
//! sequence becomes a d node of the auto-dimension list (+2912) of the partition (`add_dimension`), and the partition
//! is evaluated again (`autodim_evaluate`). A candidate that makes the model singular or over-defined goes, and the
//! model is evaluated without it. Each other candidate goes to the callback `automatic_dimension`
//! (`output_dimension`). The application can add the dimension in the callback (`DCM_add_d`): the original then keeps
//! the evaluated state. The port has no call into a system during a callback, thus the candidate always goes and the
//! model is evaluated again.

use std::collections::HashMap;

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;

use super::super::check::NOT_POSSIBLE;
use super::super::delete::g_node_handle;
use super::super::nodes::{GNode, VNode};
use super::super::{Partition, System};
use super::{AutodimRun, Candidate, ModelChecker};
use crate::model::arena::Id;

/// The public status `G_UNDER_DEFINED` (+496 of a g node).
const G_UNDER_DEFINED: i32 = 11;

/// The counts of `DCM2_ad_failed_dimensions` (a `DCM2_hash_table<DCM2_g_node *, int>`, 0x2a86d0 and 0x2a6340): each
/// g node of a rejected candidate gets 1 more. The order of the table has no effect.
type FailedDimensions = HashMap<Id<GNode>, i32>;

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::apply_dimensions(checker, block, degree)` (0x2a96a0): an applier
    /// (`DCM2_autodim_applier`, 0x2a66d0) with the partition, the checker, `block` (+16), the degree of singularity
    /// before the candidates (+20), and the heap (+24). Then `DCM2_autodim_applier::apply` (0x2a9440). The result is
    /// `false` if the application stopped the auto-dimension or a step failed. O(c · n²) for c candidates.
    ///
    /// `apply`:
    ///
    /// 1. The abort test with no reset gives `false`.
    /// 2. An empty heap (+32 is 0): `autodim_evaluate`, and on success the status output of the resolved list
    ///    (`DCM2_g_node_list::output_status(0, false)`).
    /// 3. `cache_candidate_dimensions` (0x2a67e0): the candidates leave the heap in its order.
    /// 4. `apply_all_at_once` (0x2a9070) from the first candidate ([`Self::apply_all_at_once`]). The result 2 gives
    ///    `false`. The result 0 with no candidate after the run gives the abort test.
    /// 5. The abort test, `apply_one_at_a_time` from the position of step 4 (its result has no effect), and the abort
    ///    test: `false` after an abort.
    pub(crate) fn apply_dimensions(
        &mut self,
        run: &mut AutodimRun,
        checker: &mut ModelChecker,
        block: bool,
        degree: i32,
    ) -> bool {
        let _ = block;
        let p = run.p;
        if self.user_abort(false) {
            return false;
        }
        if run.heap.as_ref().is_none_or(super::heap::Heap::is_empty) {
            return self.evaluate_and_output(p);
        }
        let mut candidates = self.cache_candidate_dimensions(run);
        let mut position = 0;
        match self.apply_all_at_once(&candidates, &mut position) {
            2 => return false,
            0 if position == candidates.len() => return !self.user_abort(false),
            _ => {}
        }
        if self.user_abort(false) {
            return false;
        }
        let _ = self.apply_one_at_a_time(run, checker, degree, &mut candidates, &mut position);
        !self.user_abort(false)
    }

    /// `DCM2_autodim_applier::cache_candidate_dimensions()` (0x2a67e0): `DCM2_heap::remove` until the heap is empty.
    /// The stack of the applier (+1056) then holds the candidates with the first removal on top. O(c log c).
    fn cache_candidate_dimensions(&self, run: &mut AutodimRun) -> Vec<Candidate> {
        let heap = run.heap.as_mut().expect("initialise_autodimensioning makes the heap");
        let mut candidates = Vec::with_capacity(heap.len());
        while let Some(candidate) = heap.remove(|a, b| self.dim_heap_sort(a, b)) {
            candidates.push(candidate);
        }
        candidates
    }

    /// `DCM2_autodim_applier::apply_all_at_once(&position)` (0x2a9070): `find_all_at_once_candidates` (0x2a81a0) with
    /// the strategies of `DCM2_autodim_AAO_strategy_manager::setup_strategies` (0x2a7ff0) takes the run of candidates
    /// from `position` that one strategy accepts. A run of one candidate or less gives 1 with no other step: the
    /// candidates go one at a time from `position`. O(1).
    ///
    /// The only strategy is `DCM2_autodim_AAO_single_radii_strategy` (0x2a7f80): its `valid_dim` (0x2a6480) accepts
    /// only a radius (the type 3). A candidate of another type stops the walk at once.
    ///
    /// # Panics
    ///
    /// For a radius at `position`: the strategy of the radii (`verify_part_associated`, 0x2a63b0, and
    /// `DCM2_all_associated::find_associated`) and the application of a run (`add_to_dcm`, 0x2a8ef0) have no port.
    fn apply_all_at_once(&mut self, candidates: &[Candidate], position: &mut usize) -> i32 {
        if candidates.get(*position).is_some_and(|c| c.dimension.kind.0 == 3) {
            panic!(
                "find_all_at_once_candidates (0x2a81a0) of a radius with the single radii strategy comes with task C.1ff \
                 (part c)"
            );
        }
        1
    }

    /// `DCM2_autodim_applier::apply_one_at_a_time(&position)` (0x2a8980). The result is `true` if the walk got to the
    /// end of the candidates with no abort. O(c · n²) for c candidates.
    ///
    /// For each candidate from `position`, after the abort test with no reset:
    ///
    /// 1. `check_for_valid_dimension` ([`Self::check_for_valid_dimension`]): `false` skips the candidate.
    /// 2. If a g node of the candidate is under-defined (public status 11, +496) and the table of the failed
    ///    dimensions has it, the candidate is skipped, unless the byte +2534 of the partition was set after an
    ///    evaluate of the walk.
    /// 3. `add_dimension` ([`Self::add_dimension`]) gives the current auto-dimension v node (+2944), and
    ///    `autodim_evaluate`. A failure erases the v node and gives `false`.
    /// 4. If the degree of singularity (+3088) is more than at the start, or slot 6 of the checker rejects the v node
    ///    ([`Self::reject_dimension`]): if the public status of the v node is not 4 or 11, each under-defined g node
    ///    of the candidate goes into the table. Then `re_initialise`, the erase of the v node, `autodim_evaluate` (a
    ///    failure gives `false`), slot 7 (`post_rejection_check`, no body), and the status output of the resolved
    ///    list. A model that is fully defined, or whose freedoms are exhausted (as in `autodimension`), gives `false`.
    /// 5. Else `output_dimension(candidate, true)` ([`Self::output_dimension`]): `false` gives `false`.
    fn apply_one_at_a_time(
        &mut self,
        run: &mut AutodimRun,
        checker: &mut ModelChecker,
        degree: i32,
        candidates: &mut [Candidate],
        position: &mut usize,
    ) -> bool {
        let p = run.p;
        let mut failed = FailedDimensions::new();
        let mut dependence = false;
        loop {
            let aborted = self.user_abort(false);
            if aborted || *position == candidates.len() {
                return !self.user_abort(false);
            }
            let i = *position;
            if !self.check_for_valid_dimension(p, &candidates[i]) {
                *position += 1;
                continue;
            }
            let (g1, g2) = (candidates[i].g1, candidates[i].g2);
            let under = |s: &Self, g: Id<GNode>| s.g_nodes[g].status == G_UNDER_DEFINED;
            let (u1, u2) = (under(self, g1), g2.is_some_and(|g| under(self, g)));
            let found = |g: Option<Id<GNode>>| g.is_some_and(|g| failed.get(&g).is_some_and(|&n| n > 0));
            if !dependence && ((u1 && found(Some(g1))) || (u2 && found(g2))) {
                *position += 1;
                continue;
            }
            let v = self.add_dimension(p, &candidates[i]);
            run.current = Some(v);
            if !self.autodim_evaluate(p) {
                self.erase_current_autodim(run);
                return false;
            }
            dependence |= self.partitions[p].dependence_unresolvable.get();
            let status = self.public_v_status(v);
            let rejected = self.partitions[p].singularity_degree > degree || self.reject_dimension(checker, p, v);
            if rejected {
                if status != 4 && status != 11 {
                    for g in [Some(g1).filter(|_| u1), g2.filter(|_| u2)].into_iter().flatten() {
                        *failed.entry(g).or_insert(0) += 1;
                    }
                }
                self.re_initialise_partition(p);
                self.erase_current_autodim(run);
                candidates[i].node = None;
                if !self.autodim_evaluate(p) {
                    return false;
                }
                let resolved = self.partitions[p].resolved;
                self.g_list_output_status(resolved, false);
                if self.model_fully_defined(checker, p)
                    || (self.allow_constraint_balance_check(checker, p) && self.balance_exhausted(p))
                {
                    return false;
                }
            } else if !self.output_dimension(run, checker, &candidates[i], true) {
                return false;
            }
            *position += 1;
        }
    }

    /// The public status (+216) of a v node. O(1).
    fn public_v_status(&self, v: VNode) -> i32 {
        match v {
            VNode::D(d) => self.d_nodes[d].status,
            VNode::R(r) => self.r_nodes[r].status,
        }
    }

    /// Slot 6 of the checker, `reject_dimension(v)`. O(n) in the v nodes for the strict checker.
    ///
    /// - The legacy checker (0x2a35b0): the public status of the v node is not 11 (`D_SOLVED`).
    /// - The strict checker (its slot 6 is `reject_dimensions`, 0x2a7570, by identical code folding): the model
    ///   status again from 0, and `true` for the statuses 2 and 3.
    fn reject_dimension(&self, checker: &mut ModelChecker, p: Id<Partition>, v: VNode) -> bool {
        match checker {
            ModelChecker::Legacy(_) => self.public_v_status(v) != 11,
            ModelChecker::Strict(status) => {
                *status = super::ModelStatus(0);
                self.model_status(status, p);
                status.failed()
            }
        }
    }

    /// `DCM2_autodim_applier::check_for_valid_dimension(candidate)` (0x2a6d30): `false` if no g node of the candidate
    /// is under-defined (public status 11). Else `DCM2_idimension_system::check` (0x2dcf90 for two g nodes) of the
    /// dimension of the candidate, and `true` for the results 0 and 1. O(n) plus the check.
    ///
    /// # Panics
    ///
    /// For a candidate with one g node: the check `check_r_node` (0x2db6d0) has no port.
    fn check_for_valid_dimension(&mut self, p: Id<Partition>, candidate: &Candidate) -> bool {
        let under = |g: Id<GNode>| self.g_nodes[g].status == G_UNDER_DEFINED;
        if !under(candidate.g1) && !candidate.g2.is_some_and(under) {
            return false;
        }
        let Some(g2) = candidate.g2 else {
            panic!(
                "check_r_node (0x2db6d0) of a candidate radius of the auto-dimension comes with task C.1ff (part c)"
            );
        };
        let kind = candidate.dimension.kind;
        let check = super::super::check::CheckDimension::Plain(kind);
        let result = self.idim_check_with_value(p, kind, candidate.g1, g2, false, check, candidate.dimension.value);
        !matches!(result, NOT_POSSIBLE | super::super::check::NOT_EVALUATED)
    }

    /// `DCM2_autodim_applier::add_dimension(candidate)` (0x2a8870): a d node of the dimension of the candidate in the
    /// auto-dimension list (+2912) between the two g nodes (the d node constructor 0x405980, then slot 39
    /// `just_constructed`). Then slot 50 (`update_cache(true)`), slot 51 (`initialise(false, true, false)`), and
    /// `DCM2_dimension_data::setup_for_autodim` (0x3844c0), whose cleaner has no state in the port. O(1).
    ///
    /// # Panics
    ///
    /// For a candidate with one g node: the r node of the auto-dimension r list (+2920) has no port.
    fn add_dimension(&mut self, p: Id<Partition>, candidate: &Candidate) -> VNode {
        let Some(g2) = candidate.g2 else {
            panic!("the r node of add_dimension (0x2a8870) of a candidate radius comes with task C.1ff (part c)");
        };
        let list = self.partitions[p].auto_dimensions;
        let dimension = candidate.dimension;
        let d = self.construct_internal_d_node(candidate.g1, g2, dimension.kind, list, Some(dimension.value));
        self.just_constructed(d);
        self.update_d_cache(d, true);
        self.initialise_d_node_with(d, Some(false));
        VNode::D(d)
    }

    /// The erase of the current auto-dimension v node (+2944): `DCM2_dimension_data::cleanup_internal_dimension` of
    /// its data, slot 21 (`erase`), and +2944 = null. O(1).
    fn erase_current_autodim(&mut self, run: &mut AutodimRun) {
        let Some(v) = run.current.take() else {
            return;
        };
        match v {
            VNode::D(d) => {
                self.d_nodes[d].data.internal_source = None;
                self.erase_d_node(d);
            }
            VNode::R(r) => {
                self.r_nodes[r].data.internal_source = None;
                self.erase_r_node(r);
            }
        }
    }

    /// `DCM2_autodim_applier::output_dimension(candidate, check)` (0x2a6e70). O(n²) for the evaluate.
    ///
    /// 1. Slot 4 of the dimension, `output_auto_dimension(g1, g2, G1, G2)` (0x380ba0): the callback
    ///    `automatic_dimension(type, value, g1, g2, ag1, ag2, null, null, 0.0, 0.0)`.
    /// 2. The current v node (+2944) stays if the application did not take it in the callback: then
    ///    `cleanup_internal_dimension`, the erase (slot 21), +2944 = null, and the result of `autodim_evaluate`.
    /// 3. Else (the application added the dimension with `DCM_add_d`, which takes the current v node): the status output
    ///    of the resolved list, slot 48 (`output_status(option 10060, 0)`) of the v node, and with `check` the tests of
    ///    `apply_one_at_a_time` (step 4) give `false` for a fully defined model. The port has no call into a system
    ///    during a callback, thus this path does not occur.
    fn output_dimension(
        &mut self,
        run: &mut AutodimRun,
        checker: &mut ModelChecker,
        candidate: &Candidate,
        check: bool,
    ) -> bool {
        let _ = (checker, check);
        let dimension = candidate.dimension;
        let d_type = DType::try_from(dcm_types::ffi::DCM_d_type(dimension.kind.0))
            .expect("a candidate dimension has a public type");
        let nodes = [Some(candidate.g1), candidate.g2].map(|g| g.map(g_node_handle));
        let apps =
            [Some(candidate.g1), candidate.g2].map(|g| g.map_or(dcm_types::AppPtr::NULL, |g| self.geometry(g).app));
        self.app
            .automatic_dimension(d_type, dimension.value, nodes, apps, [None, None], [0.0, 0.0]);
        assert!(
            run.current.is_some(),
            "the application took the current auto-dimension v node in automatic_dimension (0x2a6e70)"
        );
        self.erase_current_autodim(run);
        self.autodim_evaluate(run.p)
    }

    /// `autodim_evaluate`, then on success `DCM2_g_node_list::output_status(0, false)` of the resolved list (+72).
    /// The result is the result of the evaluate. O(n²) in the nodes.
    fn evaluate_and_output(&mut self, p: Id<Partition>) -> bool {
        if !self.autodim_evaluate(p) {
            return false;
        }
        let resolved = self.partitions[p].resolved;
        self.g_list_output_status(resolved, false);
        true
    }

    /// The end of `clean_up_autodim` (0x2a4120): slot 21 (`erase`) of the head of the auto-dimension d list (+2912)
    /// until it is empty, then of the r list (+2920). O(n) in the nodes.
    pub(crate) fn erase_auto_nodes(&mut self, p: Id<Partition>) {
        let list = self.partitions[p].auto_dimensions;
        while let Some(d) = self.d_lists[list].head() {
            self.erase_d_node(d);
        }
        if let Some(list) = self.partitions[p].auto_radii {
            while let Some(r) = self.r_lists[list].head() {
                self.erase_r_node(r);
            }
        }
    }
}
