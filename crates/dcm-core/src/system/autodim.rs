//! The auto-dimension (task C.1ff): `DCM_autodimension`, `DCM_autodimension2`, and `DCM_add_autodimension_mask`.
//!
//! The application adds masks (`DCM_add_autodimension_mask`, refer to [`masks`]), then calls `DCM_autodimension`.
//! The library proposes dimensions for the under-defined geometries of the model, one at a time, and sends each
//! dimension that does not make the model over-defined to the callback `automatic_dimension` (or
//! `automatic_dir_dimension`).
//!
//! The steps of `DCM2_idim_sys_manager::autodimension(block)` (0x698e30, [`System::autodimension`]):
//!
//! 1. The status test of each partition (`autodim_initial_status_ok`, 0x2a4060) and the model status of the
//!    partitions ([`ModelStatus`]).
//! 2. `merge_all` puts all partitions into the main partition. The options of the auto-dimension
//!    (`DCM2_autodim_options`, 0x2a71e0) change the analysis options and can block the singular solves.
//! 3. The refresh of the main partition, and an evaluate (`autodim_evaluate`) if a merge occurred or the singular
//!    block is on.
//! 4. `DCM2_idimension_system::autodimension` (0x2a97d0, [`System::partition_autodimension`]): the model checker, the
//!    candidates ([`generate`]), and their application ([`apply`]).
//!
//! The result is a `DCM_autodim_status`: [`NOT_EVALUATED`], [`ABORTED`], or [`COMPLETED`].

pub mod apply;
pub mod generate;
pub mod heap;
pub mod masks;

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;

use super::nodes::GNode;
use super::singular::SingularBlock;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, move_all, move_to_list, nodes_of};
use crate::options::keys;

pub use generate::{AutoDimension, Candidate};
pub use masks::{Mask, MaskDirection, MaskKind, MaskRequest, Masks};

/// `DCM_AUTODIM_NOT_EVALUATED`: the model is not in a state for the auto-dimension.
pub const NOT_EVALUATED: i32 = 0;
/// `DCM_AUTODIM_ABORTED`: the application stopped the auto-dimension, or a step failed.
pub const ABORTED: i32 = 1;
/// `DCM_AUTODIM_COMPLETED`
pub const COMPLETED: i32 = 2;

/// The key of option 10010 (`FANALYSE_UNSOLVED`).
const ANALYSE_UNSOLVED: i32 = 10_010;
/// The key of option 10020 (`FANALYSE_OVERDEFINED`).
const ANALYSE_OVERDEFINED: i32 = 10_020;

/// The internal status 13 of a g node (`DCM2_s_node::status`): under-defined.
pub(crate) const S_UNDERDEFINED: i32 = 13;

/// The model status of `DCM2_ad_model_status_checker` (0x2a7460): 0 at the start, 1 for no status, 2 for an
/// over-defined v node, 3 for a v node that failed, and 4 for a solved v node. `check` (0x2a7480) of a list:
///
/// - An empty (or null) list gives 1 if the status is 0.
/// - A v node with the status 3 (`D_OVER_DEFINED`) gives 2.
/// - A v node with a status 4 thru 10 gives 3 if the status is 0, 1, or 4.
/// - A v node with the status 11 (`D_SOLVED`) gives 4 if the status is 0 or 1.
///
/// The other statuses (0 thru 2, and 12 or more) do not change the status.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ModelStatus(pub i32);

impl ModelStatus {
    /// `DCM2_ad_model_status_checker::check(DCM2_v_node_list *)` (0x2a7480) on the public statuses (+216) of the v
    /// nodes of one list, from the head. `None` is a null list. O(n) in the nodes.
    fn check_list(&mut self, statuses: Option<Vec<i32>>) {
        let statuses = statuses.unwrap_or_default();
        if statuses.is_empty() {
            if self.0 == 0 {
                self.0 = 1;
            }
            return;
        }
        for status in statuses {
            // The compares are unsigned (`jbe` at 0x2a74ba, `ja` at 0x2a749b).
            let s = u32::from_ne_bytes(status.to_ne_bytes());
            let current = u32::from_ne_bytes(self.0.to_ne_bytes());
            if s <= 10 {
                if s > 3 {
                    if current <= 1 || current == 4 {
                        self.0 = 3;
                    }
                } else if s == 3 {
                    self.0 = 2;
                }
            } else if s == 11 && current <= 1 {
                self.0 = 4;
            }
        }
    }

    /// `true` for the statuses 2 and 3 (an over-defined or a failed v node).
    const fn failed(self) -> bool {
        matches!(self.0, 2 | 3)
    }
}

/// The model checker of the auto-dimension (`DCM2_ad_model_checker_base`), which `create_autodim_checker` (0x2a7df0)
/// makes from the two model statuses of the manager.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ModelChecker {
    /// `DCM2_ad_legacy_model_checker` (vtable 0xd8c708) with the first model status (+16)
    Legacy(ModelStatus),
    /// `DCM2_ad_strict_model_checker` (vtable 0xd8c758): each test computes the model status again (+16)
    Strict(ModelStatus),
}

impl ModelChecker {
    /// `create_autodim_checker(a1, a2)` (0x2a7df0): the strict checker if the two statuses are 1, or the two are 4.
    /// Else the legacy checker with the first status.
    #[must_use]
    pub const fn new(initial: ModelStatus, evaluated: ModelStatus) -> Self {
        if (initial.0 == 1 && evaluated.0 == 1) || (initial.0 == 4 && evaluated.0 == 4) {
            Self::Strict(ModelStatus(0))
        } else {
            Self::Legacy(initial)
        }
    }
}

/// The objects of one auto-dimension of a partition: the fields +2896 (the heap), +2904 (the list of the candidate
/// geometries), and +2944 (the current auto-dimension v node) of the partition.
#[derive(Debug)]
pub struct AutodimRun {
    /// The partition
    pub p: Id<Partition>,
    /// The candidates (`DCM2_heap` at +2896): `initialise_autodimensioning` makes the heap, and `autodim_completed`
    /// or `clean_up_autodim` deletes it. `None` is the null heap.
    pub heap: Option<heap::Heap<Candidate>>,
    /// The candidate geometries (`DCM2_ds_g_node_list` "autodim_list" at +2904), or `None`
    pub list: Option<Id<NodeList<GNode>>>,
    /// The current auto-dimension v node (+2944)
    pub current: Option<super::nodes::VNode>,
}

impl AutodimRun {
    /// The state before `initialise_autodimensioning`: the three fields are null.
    #[must_use]
    pub const fn new(p: Id<Partition>) -> Self {
        Self {
            p,
            heap: None,
            list: None,
            current: None,
        }
    }
}

/// The saved values of `DCM2_autodim_options` (0x2a71e0): the analysis options 10010 (+24) and 10020 (+25), and the
/// singular block (+8).
#[derive(Debug)]
struct AutodimOptions {
    /// Option 10010 before the auto-dimension
    analyse_unsolved: bool,
    /// Option 10020 before the auto-dimension
    analyse_overdefined: bool,
    /// The singular block of `DCM_AUTODIM_BLOCK_SINGULAR`
    block: Option<SingularBlock>,
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idim_sys_manager::autodimension(block)` (0x698e30): the auto-dimension of the model. `block` is the
    /// option `DCM_AUTODIM_BLOCK_SINGULAR` of `DCM_autodimension2` (`DCM2_idim_sys_manager::autodimension(options)`,
    /// 0x6990a0, tests only the second value of the options, 1). The result is a `DCM_autodim_status`. O(n²) in the
    /// nodes for each evaluate.
    ///
    /// 1. The two checkers go, and the last result (+1124) becomes 4 (`DCM_NOT_EVAL`). The abort test with a reset
    ///    gives [`ABORTED`].
    /// 2. Each partition of the manager list, from the head, gets `autodim_initial_status_ok` until one is not ok.
    ///    If all are ok, the model status of the partitions ([`Self::model_status`]) is the first status, else 0.
    /// 3. `merge_all(&merged)`, then the options (`enter_autodim_options`) and the refresh
    ///    `update_cache(true, 3, 0, 15, null)` of the main partition.
    /// 4. If a merge occurred or `block` is set, and the partitions were ok: `autodim_evaluate`, the status output of
    ///    the resolved list (`DCM2_g_node_list::output_status(0, false)`), the last command 1, and the model status of
    ///    the main partition is the second status. Else the second status is 0.
    /// 5. [`Self::partition_autodimension`], then the options go back (`exit_autodim_options`).
    ///
    /// The solve statuses (`DCM2_solve_statuses` and `DCM2_unlock_ids_solve_statuses`) are statistics with no output.
    ///
    /// # Panics
    ///
    /// For the steps that have no port: refer to [`generate`] and [`apply`].
    pub fn autodimension(&mut self, block: bool) -> i32 {
        self.open_master_statuses();
        let result = self.autodimension_window(block);
        self.close_master_statuses();
        result
    }

    /// The steps of [`Self::autodimension`] between the unlock of the master solve statuses and their lock. After
    /// `merge_all`, the main partition gets `DCM2_unlock_ids_solve_statuses` (0x63cea0, 0x63ced0) until the options go
    /// back.
    fn autodimension_window(&mut self, block: bool) -> i32 {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = dcm_types::enums::EvaluationType::NotEval;
        if self.user_abort(true) {
            return ABORTED;
        }
        let mut ok = true;
        for p in self.partition_list.clone() {
            ok = self.autodim_initial_status_ok(p);
            if !ok {
                break;
            }
        }
        let mut initial = ModelStatus(0);
        if ok {
            for p in self.partition_list.clone() {
                self.model_status(&mut initial, p);
            }
        }
        let merged = self.merge_all();
        let main = self.main;
        self.unlock_partition_statuses(&[main]);
        let options = self.enter_autodim_options(block);
        self.use_g2(main);
        self.refresh_partition_with(main, true, 3, 15);
        let mut evaluated = ModelStatus(0);
        if (merged || block) && ok {
            self.autodim_evaluate(main);
            let resolved = self.partitions[main].resolved;
            self.g_list_output_status(resolved, false);
            self.partitions[main].last_command = 1;
            self.model_status(&mut evaluated, main);
        }
        let result = self.partition_autodimension(main, initial, evaluated, block);
        self.exit_autodim_options(options);
        self.lock_partition_statuses(&[main]);
        result
    }

    /// The constructor of `DCM2_autodim_options(main, block)` (0x2a71e0): keep options 10010 (`analyse_unsolved`)
    /// and 10020 (`analyse_overdefined`), give option 10010 the value of option 10030 (`FSOLVE_NON_ALGEBRAIC`) and
    /// option 10020 the value `false`, and with `block` make a `DCM2_temp_set_singular_block(main, true)`. The two
    /// option changes use `set_option_internal(value, false)` (0x688c50): no post-change function. O(1), plus the
    /// reset of a change of option 10030 by the block.
    fn enter_autodim_options(&mut self, block: bool) -> AutodimOptions {
        let options = &mut self.globals.options;
        let saved = AutodimOptions {
            analyse_unsolved: options.flag(ANALYSE_UNSOLVED),
            analyse_overdefined: options.flag(ANALYSE_OVERDEFINED),
            block: None,
        };
        let non_algebraic = options.flag(keys::SOLVE_NON_ALGEBRAIC);
        let _ = options.set_key(ANALYSE_UNSOLVED, i32::from(non_algebraic), || false);
        let _ = options.set_key(ANALYSE_OVERDEFINED, 0, || false);
        AutodimOptions {
            block: block.then(|| self.set_singular_block()),
            ..saved
        }
    }

    /// The destructor of `DCM2_autodim_options` (0x2a73e0): options 10010 and 10020 get their kept values, then the
    /// singular block goes ([`Self::restore_singular_block`]). O(1), plus the reset of a change of option 10030.
    fn exit_autodim_options(&mut self, saved: AutodimOptions) {
        let options = &mut self.globals.options;
        let _ = options.set_key(ANALYSE_UNSOLVED, i32::from(saved.analyse_unsolved), || false);
        let _ = options.set_key(ANALYSE_OVERDEFINED, i32::from(saved.analyse_overdefined), || false);
        if let Some(block) = saved.block {
            self.restore_singular_block(block);
        }
    }

    /// `DCM2_idimension_system::autodimension(a1, a2, block)` (0x2a97d0) of the partition `p` with the two model
    /// statuses of the manager. The result is a `DCM_autodim_status`. O(n²) in the nodes for each evaluate.
    ///
    /// 1. An `e_status` other than 1, or a last command other than 1, 2, or 6, gives [`NOT_EVALUATED`].
    /// 2. The abort test with no reset gives [`ABORTED`].
    /// 3. The model checker of the two statuses ([`ModelChecker::new`]). If the model is fully defined
    ///    ([`Self::model_fully_defined`]), or the balance test is permitted
    ///    ([`Self::allow_constraint_balance_check`]) and the freedoms (+2448) minus the constraints (+2452) are not
    ///    more than the rigid freedoms of the balance info (+2456): `clean_up_autodim` and [`COMPLETED`].
    /// 4. `initialise_autodimensioning`, `generate_dimensions` (with the "autodim_list" +2904), `init_for_apply_loop`,
    ///    and `apply_dimensions` with the degree of singularity (+3088) of the partition. A step that fails gives
    ///    `clean_up_autodim` and [`ABORTED`].
    /// 5. `autodim_completed` and [`COMPLETED`].
    ///
    /// # Panics
    ///
    /// For the steps that have no port: refer to [`generate`] and [`apply`].
    pub fn partition_autodimension(
        &mut self,
        p: Id<Partition>,
        initial: ModelStatus,
        evaluated: ModelStatus,
        block: bool,
    ) -> i32 {
        if !self.autodim_initial_status_ok(p) {
            return NOT_EVALUATED;
        }
        if self.user_abort(false) {
            return ABORTED;
        }
        let mut checker = ModelChecker::new(initial, evaluated);
        let mut run = AutodimRun::new(p);
        if self.model_fully_defined(&mut checker, p)
            || (self.allow_constraint_balance_check(&mut checker, p) && self.balance_exhausted(p))
        {
            self.clean_up_autodim(&mut run);
            return COMPLETED;
        }
        let done = self.initialise_autodimensioning(&mut run)
            && self.generate_dimensions(&mut run)
            && self.init_for_apply_loop(&mut run)
            && {
                let degree = self.partitions[p].singularity_degree;
                self.apply_dimensions(&mut run, &mut checker, block, degree)
            };
        if !done {
            self.clean_up_autodim(&mut run);
            return ABORTED;
        }
        self.autodim_completed(&mut run);
        COMPLETED
    }

    /// `DCM2_idimension_system::autodim_initial_status_ok()` (0x2a4060): `e_status` (+2788) is 1, and the last command
    /// (+2800) is 1, 2, or 6. O(1).
    #[must_use]
    pub fn autodim_initial_status_ok(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        partition.e_status == 1 && matches!(partition.last_command, 1 | 2 | 6)
    }

    /// `DCM2_ad_model_status_checker::check(DCM2_idimension_system *)` (0x2a7510): the check of [`ModelStatus`] on
    /// the lists +104 (dimensions), +160 (radii), +184 (equations), +2912 and +2920 (the auto-dimension d and r
    /// nodes), +144 (system dimensions), +152 (system radii), and +200 (system equations), in this sequence. O(n) in
    /// the v nodes.
    pub fn model_status(&self, status: &mut ModelStatus, p: Id<Partition>) {
        for statuses in self.autodim_v_statuses(p, true) {
            status.check_list(statuses);
        }
    }

    /// The public statuses of the v nodes of the eight lists of [`Self::model_status`] (`checker` true), or of the
    /// lists of `autodim_any_overdefined` (0x2a5960, `checker` false: +104, +160, +184, +144, +152, +200, +2912, and
    /// +2920). `None` is a null list. O(n) in the v nodes.
    fn autodim_v_statuses(&self, p: Id<Partition>, checker: bool) -> Vec<Option<Vec<i32>>> {
        let q = &self.partitions[p];
        let d = |list: Id<NodeList<super::nodes::DNode>>| {
            Some(
                nodes_of(&self.d_nodes, &self.d_lists, list)
                    .into_iter()
                    .map(|d| self.d_nodes[d].status)
                    .collect(),
            )
        };
        let r = |list: Option<Id<NodeList<super::nodes::RNode>>>| {
            list.map(|list| {
                nodes_of(&self.r_nodes, &self.r_lists, list)
                    .into_iter()
                    .map(|r| self.r_nodes[r].status)
                    .collect()
            })
        };
        let e = |list: Option<Id<NodeList<super::e_node::ENode>>>| {
            list.map(|list| {
                nodes_of(&self.e_nodes, &self.e_lists, list)
                    .into_iter()
                    .map(|e| self.e_nodes[e].status)
                    .collect()
            })
        };
        let auto_d = d(q.auto_dimensions);
        let auto_r = r(q.auto_radii);
        if checker {
            vec![
                d(q.dimensions),
                r(q.radii),
                e(q.equations),
                auto_d,
                auto_r,
                d(q.system_dimensions),
                r(q.system_radii),
                e(q.system_equations),
            ]
        } else {
            vec![
                d(q.dimensions),
                r(q.radii),
                e(q.equations),
                d(q.system_dimensions),
                r(q.system_radii),
                e(q.system_equations),
                auto_d,
                auto_r,
            ]
        }
    }

    /// `DCM2_idimension_system::autodim_any_overdefined()` (0x2a5960): a v node with the public status 3
    /// (`D_OVER_DEFINED`) in one of its eight lists. O(n) in the v nodes.
    #[must_use]
    pub fn autodim_any_overdefined(&self, p: Id<Partition>) -> bool {
        self.autodim_v_statuses(p, false)
            .into_iter()
            .flatten()
            .flatten()
            .any(|s| s == 3)
    }

    /// Slot 2 of the checker, `model_fully_defined()`. O(n) in the nodes.
    ///
    /// - The legacy checker (0x2a7af0): each node of the resolved list (+72) of the partition, from the head, with
    ///   no internal status 13 and with no under-defined member ([`Self::any_underdefined`] of its member list).
    /// - The strict checker (0x2a7b70): the model status again from 0; the statuses 2 and 3 give `false`, else the
    ///   test of the legacy checker.
    pub fn model_fully_defined(&self, checker: &mut ModelChecker, p: Id<Partition>) -> bool {
        if let ModelChecker::Strict(status) = checker {
            *status = ModelStatus(0);
            self.model_status(status, p);
            if status.failed() {
                return false;
            }
        }
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if self.s_status(g) == S_UNDERDEFINED {
                return false;
            }
            if let Some(members) = self.g_nodes[g].app_set.as_deref().map(|data| data.members)
                && self.any_underdefined(members)
            {
                return false;
            }
        }
        true
    }

    /// `DCM2_ad_model_checker_base::any_underdefined(list)` (0x2a7710): a node of the list with the internal status
    /// 13, or a node whose member list has one (the original unrolls the recursion to nine levels). O(n) in the nodes
    /// of the tree.
    #[must_use]
    pub fn any_underdefined(&self, list: Id<NodeList<GNode>>) -> bool {
        nodes_of(&self.g_nodes, &self.g_lists, list).into_iter().any(|g| {
            self.s_status(g) == S_UNDERDEFINED
                || self.g_nodes[g]
                    .app_set
                    .as_deref()
                    .is_some_and(|data| self.any_underdefined(data.members))
        })
    }

    /// Slot 4 of the checker, `allow_constraint_balance_check()`. O(n) in the v nodes.
    ///
    /// - The legacy checker (0x2a5b60): `true`, except for the first status 2, which gives `!autodim_any_overdefined`.
    /// - The strict checker (0x2a75f0): the model status again from 0; the statuses 2 and 3 give `false`, else
    ///   `!autodim_any_overdefined`.
    pub fn allow_constraint_balance_check(&self, checker: &mut ModelChecker, p: Id<Partition>) -> bool {
        match checker {
            ModelChecker::Legacy(status) => status.0 != 2 || !self.autodim_any_overdefined(p),
            ModelChecker::Strict(status) => {
                *status = ModelStatus(0);
                self.model_status(status, p);
                !status.failed() && !self.autodim_any_overdefined(p)
            }
        }
    }

    /// The balance test of `autodimension` (0x2a97d0) and of `apply_one_at_a_time`: the freedoms (+2448) minus the
    /// constraints (+2452) of the last `count_constraints` are not more than `DCM2_constraint_balance_info::rigid`
    /// (0x300be0) of the balance info (+2456). O(1), plus the first computation of the rigid freedoms.
    pub fn balance_exhausted(&mut self, p: Id<Partition>) -> bool {
        let [freedoms, constraints] = self.partitions[p].balance_counts;
        let rigid = self.partitions[p].balance_info.rigid();
        freedoms.wrapping_sub(constraints) <= rigid
    }

    /// `DCM2_idimension_system::autodim_re_evaluate()` (0x2a5fa0): a compute of the resolved nodes with no new plan.
    /// The result is `false` if a step fails, and then `clean_up_abort` runs. O(n) in the nodes plus the compute.
    ///
    /// 1. `e_status` 2, the apply state 2, `reset_for_compute(false)`, `jiggle_nodes` (the jiggle of the resolved and
    ///    the unresolved list with 1.0, then the dynamic root update of the d lists), and
    ///    `compute_resolved(true, false, false)`.
    /// 2. The apply state 1, `reset_for_compute(false)`, and `compute_resolved(false, false, false)`.
    /// 3. `splines_and_conics_set_from_previous`, and the zero transforms of the regenerated splines of the resolved
    ///    list, as in the step 9 of [`Self::autodim_evaluate`]. Then the word +2805 = 0.
    fn autodim_re_evaluate(&mut self, p: Id<Partition>) -> bool {
        self.partitions[p].e_status = 2;
        self.set_apply_transforms(p, crate::model::view::ApplyState(2));
        let solved = self.reset_for_compute(p, false)
            && {
                self.jiggle_resolved_list(p, 1.0);
                self.jiggle_unresolved_list(p, 1.0);
                self.dynamic_root_update_lists(p);
                self.compute_resolved(p, true, false, false)
            }
            && {
                self.set_apply_transforms(p, crate::model::view::ApplyState(1));
                self.reset_for_compute(p, false) && self.compute_resolved(p, false, false, false)
            };
        if !solved {
            self.clean_up_abort(p);
            return false;
        }
        self.set_from_previous_and_zero_spline_transforms(p);
        let partition = &mut self.partitions[p];
        partition.stale = false;
        partition.evaluated = false;
        true
    }

    /// `DCM2_idimension_system::initialise_autodimensioning()` (0x2a60c0). The result is `false` after a failed
    /// re-evaluate or an abort. O(n) in the nodes plus the compute.
    ///
    /// 1. The last command 8, a new heap (`DCM2_heap(dim_heap_sort_fn)`) at +2896, the list "autodim_list" at +2904,
    ///    and +2944 = null. The journal of the transmit sections has no port.
    /// 2. The byte +2532 = 0, `splines_and_conics_previous_eq_current(false, true)`, and
    ///    [`Self::autodim_re_evaluate`]. A failure gives `false`.
    /// 3. `re_initialise`, then the unknown list (+56) goes into the resolved list (+72).
    /// 4. The head of the resolved list until it is empty: a variable g node (slot 310) or a node that is not an
    ///    application node (slot 57) goes to the head of the unknown list. A set with no member goes there too. Each
    ///    other node goes to the head of "autodim_list" (slot 20 with no position).
    /// 5. The abort test with no reset.
    fn initialise_autodimensioning(&mut self, run: &mut AutodimRun) -> bool {
        let p = run.p;
        self.partitions[p].last_command = 8;
        run.heap = Some(heap::Heap::default());
        let list = self.g_lists.insert(NodeList::new());
        self.owner.insert(list, p);
        run.list = Some(list);
        run.current = None;
        if self.journalling_xmits() {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartAutoDim);
        }
        self.partitions[p].bias_propagated = false;
        self.splines_and_conics_previous_eq_current(p);
        if !self.autodim_re_evaluate(p) {
            return false;
        }
        self.re_initialise_partition(p);
        let (unknown, resolved) = (self.partitions[p].unknown, self.partitions[p].resolved);
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            unknown,
            Some(resolved),
            |nodes, lists, node, target| {
                move_to_list(nodes, lists, node, target, None);
            },
        );
        while let Some(g) = self.g_lists[resolved].head() {
            let application = !self.is_variable_g(g) && !self.non_application_node(g);
            let candidate = application
                && (self.geometry(g).type_bit & masks::SET_TYPE_BITS == 0
                    || self.g_nodes[g]
                        .app_set
                        .as_deref()
                        .is_some_and(|data| !self.g_lists[data.members].is_empty()));
            let target = if candidate { list } else { unknown };
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
        }
        !self.user_abort(false)
    }

    /// `DCM2_idimension_system::re_initialise()` (0x640d90): `clean_up_nodes`, `e_status` 0, the byte +2428 = 0, and
    /// twelve new dof caches. O(n) in the nodes.
    pub(crate) fn re_initialise_partition(&mut self, p: Id<Partition>) {
        self.clean_up_nodes(p);
        let partition = &mut self.partitions[p];
        partition.e_status = 0;
        partition.balance_valid = false;
        partition.dof_caches = Default::default();
    }

    /// `DCM2_idimension_system::init_for_apply_loop()` (0x2a4090): "autodim_list" goes into the unknown list (each
    /// head to the head, thus the order reverses) and is deleted, then the masks go
    /// ([`Self::delete_autodim_masks`]). The result is `false` after an abort. O(n) in the nodes.
    fn init_for_apply_loop(&mut self, run: &mut AutodimRun) -> bool {
        self.delete_autodim_list(run);
        self.delete_autodim_masks(run.p);
        !self.user_abort(false)
    }

    /// The move of "autodim_list" (+2904) into the unknown list and its delete, as `init_for_apply_loop` and
    /// `clean_up_autodim` do it. O(n) in the nodes.
    fn delete_autodim_list(&mut self, run: &mut AutodimRun) {
        let Some(list) = run.list.take() else {
            return;
        };
        let unknown = self.partitions[run.p].unknown;
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            list,
            Some(unknown),
            |nodes, lists, node, target| {
                move_to_list(nodes, lists, node, target, None);
            },
        );
        self.owner.remove(&list);
        self.g_lists.remove(list);
    }

    /// `DCM2_idimension_system::clean_up_autodim()` (0x2a4120). O(n) in the nodes.
    ///
    /// 1. `reset(true, true, true, false)`.
    /// 2. The heap: each candidate loses its dimension (`erase_internal_dimension` of slot 2), then `kill_remains`
    ///    and the delete of the heap.
    /// 3. "autodim_list" goes into the unknown list and is deleted, and the masks go.
    /// 4. The head of the auto-dimension d list (+2912), then of the r list (+2920), is erased (slot 21) until the
    ///    list is empty.
    fn clean_up_autodim(&mut self, run: &mut AutodimRun) {
        let p = run.p;
        self.reset_with(p, true, true, true, false);
        run.heap = None;
        self.delete_autodim_list(run);
        self.delete_autodim_masks(p);
        self.erase_auto_nodes(p);
    }

    /// `DCM2_idimension_system::autodim_completed()` (0x2a4260): the heap goes. If the last command (+2800) is not 0 and
    /// no current auto-dimension v node (+2944) stays, `e_status` 1 and the last command 1. Then the transmit section
    /// `end_auto_dim` of the journal. O(1), plus the section.
    fn autodim_completed(&mut self, run: &mut AutodimRun) {
        run.heap = None;
        let partition = &mut self.partitions[run.p];
        if partition.last_command != 0 && run.current.is_none() {
            partition.e_status = 1;
            partition.last_command = 1;
        }
        if self.journalling_xmits() {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndAutoDim);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::SolvingMode;

    use super::masks::{ADD_ANGLE, ADG_ALL};
    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points of `points` (application pointers 1, 2, ...).
    fn points(points: &[[f64; 2]]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes
            .extend(points.iter().enumerate().map(|(i, &p)| (i + 1, Shape::Point(p))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = (1..=points.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        (s, g)
    }

    fn angle_mask() -> MaskRequest {
        MaskRequest {
            g_type1: ADG_ALL,
            g_type2: ADG_ALL,
            d_type: ADD_ANGLE,
            option: 0,
            n: 0,
            nodes1: Vec::new(),
            nodes2: Vec::new(),
            vector: None,
            line: None,
        }
    }

    #[test]
    fn a_model_with_no_evaluate_is_not_evaluated_and_keeps_its_masks() {
        let (mut s, _) = points(&[[0.0, 0.0]]);
        s.add_autodimension_mask(&angle_mask());
        assert_eq!(s.autodimension(false), NOT_EVALUATED);
        let main = s.main;
        assert!(!s.partitions[main].autodim_masks.none());
    }

    #[test]
    fn a_fixed_point_is_fully_defined() {
        let (mut s, g) = points(&[[1.0, 2.0]]);
        s.fix(g[0]);
        s.evaluate(SolvingMode::StandardSolve);
        s.add_autodimension_mask(&angle_mask());
        assert_eq!(s.autodimension(false), COMPLETED);
        let main = s.main;
        assert!(s.partitions[main].autodim_masks.none());
        // `clean_up_autodim` resets the partition: the last command and `e_status` become 0.
        assert_eq!((s.partitions[main].e_status, s.partitions[main].last_command), (0, 0));
    }

    #[test]
    fn points_have_no_angle_candidate_and_the_model_is_evaluated_again() {
        let (mut s, g) = points(&[[0.0, 0.0], [3.0, 4.0]]);
        s.evaluate(SolvingMode::StandardSolve);
        s.add_autodimension_mask(&angle_mask());
        assert_eq!(s.autodimension(false), COMPLETED);
        let main = s.main;
        let p = &s.partitions[main];
        assert_eq!((p.e_status, p.last_command), (1, 1));
        // The candidate list went back into the unknown list, and the evaluate of the empty heap resolved the nodes.
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, p.resolved);
        assert!(g.iter().all(|node| resolved.contains(node)));
        assert!(p.autodim_masks.none());
    }

    #[test]
    fn two_free_points_get_their_distance_and_the_candidate_goes() {
        let (mut s, _) = points(&[[0.0, 0.0], [3.0, 4.0]]);
        s.evaluate(SolvingMode::StandardSolve);
        s.app.take_log();
        assert_eq!(s.autodimension(false), COMPLETED);
        let log = s.app.take_log();
        let outputs: Vec<&String> = log
            .iter()
            .filter(|line| line.starts_with("automatic_dimension"))
            .collect();
        assert_eq!(outputs, ["automatic_dimension Distance 5"]);
        let main = s.main;
        assert!(s.d_lists[s.partitions[main].auto_dimensions].is_empty());
        assert_eq!(s.partitions[main].e_status, 1);
    }

    #[test]
    fn the_model_status_counts_an_empty_list_as_no_status() {
        let mut status = ModelStatus(0);
        status.check_list(None);
        assert_eq!(status, ModelStatus(1));
        status.check_list(Some(vec![11]));
        assert_eq!(status, ModelStatus(4));
        status.check_list(Some(vec![5]));
        assert_eq!(status, ModelStatus(3));
        status.check_list(Some(vec![3]));
        assert_eq!(status, ModelStatus(2));
        assert!(status.failed());
        assert_eq!(
            ModelChecker::new(ModelStatus(4), ModelStatus(4)),
            ModelChecker::Strict(ModelStatus(0))
        );
        assert_eq!(
            ModelChecker::new(ModelStatus(4), ModelStatus(1)),
            ModelChecker::Legacy(ModelStatus(4))
        );
    }
}
