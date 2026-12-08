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
        match self.apply_all_at_once(run, checker, degree, &mut candidates, &mut position) {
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

    /// `DCM2_autodim_applier::apply_all_at_once(&position)` (0x2a9070). The result is 0 after a run, 1 for no run or a
    /// rejected run, and 2 after a failed evaluate. O(k · n²) for a run of k candidates.
    ///
    /// 1. [`Self::find_all_at_once_candidates`] from `position`. A run of one candidate or less gives 1, and the
    ///    candidates go one at a time from `position`.
    /// 2. `add_to_dcm` (0x2a8ef0): `add_dimension` of each candidate of the run in sequence; each v node goes onto a
    ///    stack.
    /// 3. If `autodim_evaluate` succeeds, the degree of singularity (+3088) is not more than at the start, and slot 5
    ///    of the checker (`reject_dimensions` of the stack, [`Self::reject_dimensions`]) gives `false`: each candidate
    ///    of the run in sequence becomes the current v node (+2944) and goes to the callback (slot 4 of the
    ///    dimension). The current v node stays, thus its erase and `autodim_evaluate` follow (a failure gives 2). Then
    ///    `position` goes after the run, and the result is 0.
    /// 4. Else each v node of the stack is erased, from its top (`cleanup_internal_dimension` and slot 21), and the
    ///    result is 1 with `position` at its start.
    fn apply_all_at_once(
        &mut self,
        run: &mut AutodimRun,
        checker: &mut ModelChecker,
        degree: i32,
        candidates: &mut [Candidate],
        position: &mut usize,
    ) -> i32 {
        let p = run.p;
        let count = self.find_all_at_once_candidates(candidates, *position);
        if count <= 1 {
            return 1;
        }
        let range = *position..*position + count;
        let mut added = Vec::with_capacity(count);
        for i in range.clone() {
            let v = self.add_dimension(p, &candidates[i]);
            candidates[i].node = Some(v);
            added.push(v);
        }
        let accepted = self.autodim_evaluate(p)
            && self.partitions[p].singularity_degree <= degree
            && !self.reject_dimensions(checker, p, &added);
        if !accepted {
            for v in added.into_iter().rev() {
                run.current = Some(v);
                self.erase_current_autodim(run);
            }
            for i in range {
                candidates[i].node = None;
            }
            return 1;
        }
        for i in range {
            run.current = candidates[i].node;
            self.send_automatic_dimension(&candidates[i], run.current);
            assert!(
                run.current.is_some(),
                "the application took the current auto-dimension v node in automatic_dimension (0x2a9070)"
            );
            self.erase_current_autodim(run);
            candidates[i].node = None;
            if !self.autodim_evaluate(p) {
                *position = candidates.len();
                return 2;
            }
        }
        *position += count;
        0
    }

    /// `DCM2_autodim_applier::find_all_at_once_candidates(position)` (0x2a81a0) with the strategy manager of
    /// `setup_strategies` (0x2a7ff0). The result is the count of the run of candidates from `position`. O(nodes +
    /// bonds) for the walks of the run.
    ///
    /// The only strategy is `DCM2_autodim_AAO_single_radii_strategy` (0x2a7f80). Its `valid_dim` (0x2a6480) accepts a
    /// radius (the type 3) whose circle has no flag of the strategy and is not fixed (+140 is not 0). Then
    /// `find_associated` of the circle flags the nodes that the circle joins (refer to
    /// [`Self::part_associated_walks`]). The run stops at the first candidate that the strategy does not accept.
    fn find_all_at_once_candidates(&mut self, candidates: &[Candidate], position: usize) -> usize {
        let radii: Vec<Id<GNode>> = candidates[position.min(candidates.len())..]
            .iter()
            .take_while(|c| c.dimension.kind.0 == 3)
            .map(|c| c.g1)
            .collect();
        if radii.is_empty() {
            return 0;
        }
        self.part_associated_walks(&radii, |s, g| {
            !s.g_nodes[g].walk && s.g_nodes[g].fixed != super::super::nodes::FixedState::FIXED
        })
    }

    /// Slot 5 of the checker, `reject_dimensions(stack)`. O(n) in the v nodes.
    ///
    /// - The legacy checker (0x2a3720): a v node of the stack with a public status other than 11.
    /// - The strict checker (0x2a7570): the model status again from 0, and `true` for the statuses 2 and 3.
    fn reject_dimensions(&self, checker: &mut ModelChecker, p: Id<Partition>, added: &[VNode]) -> bool {
        match checker {
            ModelChecker::Legacy(_) => added.iter().any(|&v| self.public_v_status(v) != 11),
            ModelChecker::Strict(_) => self.reject_dimension(checker, p, added[0]),
        }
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
    /// is under-defined (public status 11). Else `DCM2_idimension_system::check` of the dimension of the candidate
    /// (0x2dcf90 for two g nodes, 0x2dd6c0 for one), and `true` for the results 0 and 1. O(n) plus the check.
    fn check_for_valid_dimension(&mut self, p: Id<Partition>, candidate: &Candidate) -> bool {
        let under = |g: Id<GNode>| self.g_nodes[g].status == G_UNDER_DEFINED;
        if !under(candidate.g1) && !candidate.g2.is_some_and(under) {
            return false;
        }
        let result = self.check_candidate(p, candidate.dimension, candidate.g1, candidate.g2);
        !matches!(result, NOT_POSSIBLE | super::super::check::NOT_EVALUATED)
    }

    /// `DCM2_autodim_applier::add_dimension(candidate)` (0x2a8870). O(1).
    ///
    /// - Two g nodes: a d node of the dimension of the candidate in the auto-dimension list (+2912) between them (the
    ///   d node constructor 0x405980, then slot 39 `just_constructed`).
    /// - One g node: an r node of the dimension in the auto-dimension r list (+2920, the constructor 0x9401d0), then
    ///   `DCM2_v_node::make_readout` (0xb853f0), which has no body.
    ///
    /// Then slot 50 (`update_cache(true)`), slot 51 (`initialise(false, true, false)`), and
    /// `DCM2_dimension_data::setup_for_autodim` (0x3844c0), whose cleaner has no state in the port.
    fn add_dimension(&mut self, p: Id<Partition>, candidate: &Candidate) -> VNode {
        let dimension = candidate.dimension;
        let Some(g2) = candidate.g2 else {
            let list = match self.partitions[p].auto_radii {
                Some(list) => list,
                None => {
                    let list = self.r_lists.insert(crate::model::list::NodeList::new());
                    self.partitions[p].auto_radii = Some(list);
                    list
                }
            };
            let app = dcm_types::AppPtr::NULL;
            let r = self.insert_r_node(list, app, candidate.g1, dimension.kind, Some(dimension.value));
            self.update_r_cache(r, true);
            // Slot 51 of an r node (`DCM2_r_node::initialise`, 0x943780): the status steps, then `activate(true)`.
            self.initialise_r_node(r);
            self.activate_r_node(r);
            return VNode::R(r);
        };
        let list = self.partitions[p].auto_dimensions;
        let d = self.construct_internal_d_node(candidate.g1, g2, dimension.kind, list, Some(dimension.value));
        // A `DCM2_directed_dimension` gives its type 1 and its vector to slot 9 of the source (`directed_distance`).
        self.d_nodes[d].data.internal_direction = dimension.direction.map(|[x, y]| d3u::geom::Vec2::new(x, y));
        self.set_help_sources(d, dimension.help);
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
        self.send_automatic_dimension(candidate, run.current);
        assert!(
            run.current.is_some(),
            "the application took the current auto-dimension v node in automatic_dimension (0x2a6e70)"
        );
        self.erase_current_autodim(run);
        self.autodim_evaluate(run.p)
    }

    /// Slot 4 of the dimension of a candidate, `DCM2_dimension::output_auto_dimension(g1, g2, G1, G2)` (0x380ba0): the
    /// callback `automatic_dimension(type, value, g1, g2, ag1, ag2, null, null, 0.0, 0.0)`. A radius has a null second
    /// g node and application pointer. O(1).
    ///
    /// A directed dimension has its own slot 4 (`DCM2_directed_dimension::output_auto_dimension`, 0x381720): the
    /// callback `automatic_dir_dimension(1, value, g1, g2, ag1, ag2, vector, null, null, null, null, 0.0, 0.0)`. A help
    /// point dimension (0x380f90) gives the help points of [`AutoDimension::help`] in the place of the two nulls.
    ///
    /// [`AutoDimension::help`]: super::generate::AutoDimension::help
    ///
    /// `current` is the auto-dimension v node of the candidate (+2944). Its d node shares the help vectors of the
    /// dimension (data +136) in the original.
    fn send_automatic_dimension(&self, candidate: &Candidate, current: Option<VNode>) {
        let dimension = candidate.dimension;
        let ends = [Some(candidate.g1), candidate.g2];
        let nodes = ends.map(|g| g.map(g_node_handle));
        let apps = ends.map(|g| g.map_or(dcm_types::AppPtr::NULL, |g| self.geometry(g).app));
        // `set_output_vars_1` and `set_output_vars_2` (0x37f6e0, 0x37f7d0) call slot 3 of the help point
        // (`vector(true)`) at the output, in the present state after the evaluate of the candidate. For a help
        // parameter (0x61c2d0) this is the ellipse with the transform of the state (measured with `gdb` in `api_452_30`:
        // the state 1 moves the point by 16 ULP). For a help vector (0x61afc0) it is the base plus the slot of the
        // state (measured with `gdb` in `api_1648_30`: the base (1, −0.0) and the state 1 give (1, +0.0)).
        let view = self.bond_globals().view;
        let state = self.globals.apply_state;
        let sources = match current {
            Some(VNode::D(d)) => self.d_nodes[d].data.vector_source,
            _ => [None, None],
        };
        let mut help = dimension.help;
        for ((end, g), source) in help.iter_mut().zip(ends).zip(sources) {
            let (Some(end), Some(g)) = (end.as_mut(), g) else {
                continue;
            };
            if let Some(t) = end.parameter {
                let mut source = crate::model::help_parameter::HelpParameter::new(false);
                source.base = t;
                let point = crate::measure::generate_dimensions::GeneratedHelp::Parameter(source)
                    .vector(&self.bond_geometry(g), &view);
                end.point = [point.x, point.y];
            } else if end.point_output {
                let vector = source.map_or_else(
                    || {
                        let mut help = crate::measure::dimension_points::HelpVector::default();
                        help.new_vector(d3u::geom::Vec2::new(end.point[0], end.point[1]));
                        help.vector(state, true)
                    },
                    |s| s.vector(state, true),
                );
                end.point = [vector.x, vector.y];
            }
        }
        let (points, values) = crate::measure::generate_dimensions::HelpEnd::outputs(help);
        if let Some(vector) = dimension.direction {
            let kind = dcm_types::ffi::DCM_directed_type(1);
            let line = (None, dcm_types::AppPtr::NULL);
            self.app
                .automatic_dir_dimension(kind, dimension.value, nodes, apps, Some(vector), line, points, values);
            return;
        }
        let d_type = DType::try_from(dcm_types::ffi::DCM_d_type(dimension.kind.0))
            .expect("a candidate dimension has a public type");
        self.app
            .automatic_dimension(d_type, dimension.value, nodes, apps, points, values);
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
