//! One dimension system: `DCM2_idim_sys_manager`, its globals, its partitions, and its nodes.
//!
//! The original links its objects with pointers. The port keeps each kind of object in one [`Arena`] and links
//! the objects with ids. The order of each node list is the order of the original, because the lists give
//! the order of the callbacks, of the plan, and of the output.
//!
//! The application callbacks get `&F` only. Thus a callback cannot change the system while the system calls
//! it. The core keeps ids, and not references into an arena, across each callback. The C layer handles a call
//! of the application into the system during a callback.

pub mod accessors;
pub mod arc_length;
pub mod autoconstrain;
pub mod autodim;
pub mod backdoors;
pub mod balance;
pub mod chain;
pub mod changes;
pub mod check;
pub mod check_d_node;
pub mod chirality;
pub mod circle_root;
pub mod compute;
pub mod conic;
pub mod conic_compute;
pub mod conic_process;
mod constrained_to_excited;
pub mod constrained_to_fixed;
mod constraint_implied;
pub mod copy;
mod curve_length;
pub mod curve_length_solver;
pub mod curves;
mod dangling;
pub mod decomposition;
pub mod deduce;
pub mod delete;
pub mod dependee_compute;
pub mod dependee_solver;
pub mod depth;
pub mod depth_propagation;
pub mod derived;
pub mod dimension_edit;
pub mod directed;
pub mod disconnector;
pub mod dof;
pub mod dormant;
pub mod drag;
pub mod drag_circle;
pub mod drag_compute;
pub mod drag_ellipse;
pub mod drag_partner;
pub mod drag_plan;
pub mod drag_radius;
pub mod drag_trans_only;
pub mod dynamic_root;
pub mod e_node;
pub mod edit;
pub mod effective_depth;
pub mod effectively_fixed;
pub mod ellipse;
pub mod enquiries;
pub mod equal_derivative;
pub mod equal_distance;
mod equal_distance_case_12;
mod equal_distance_case_5;
mod equal_distance_case_p9;
mod equal_distance_cases;
mod equal_distance_consistencies;
mod equal_distance_equivalent;
pub mod equal_distance_help;
mod equal_distance_implied;
mod equal_distance_midpoints;
mod equal_distance_parallelogram;
mod equal_distance_quadrilateral;
mod equal_distance_rectangle;
mod equal_distance_rigid_radius;
mod equal_distance_symmetric;
mod equal_distance_zero;
mod equal_merge;
pub mod equal_para;
mod equal_para_compute;
mod equal_para_prune;
mod equal_para_walk;
mod equal_radius_classes;
pub mod equal_size;
mod equally_local_pair;
pub mod equations;
pub mod erase;
pub mod ert_star;
pub mod external_equal;
pub mod failure;
pub mod foa;
pub mod g2;
pub mod graph_rules;
pub mod half_hotdogs;
pub mod help_parameters;
pub mod help_point;
mod identities_implied;
mod implied_by_midstars;
pub mod inequality;
pub mod interface;
pub mod internal_geometry;
pub mod jiggle;
pub mod list_ints;
pub mod local_subdiagram;
pub mod locks;
pub mod manager;
pub mod midpoint;
pub mod midpoint_symmetry;
pub mod model_box;
pub mod model_satisfied;
pub mod move_evaluate;
pub mod move_to_set;
pub mod multi_add;
pub mod newton_1d;
pub mod newton_2d;
pub mod nl_equation;
pub mod no_cache;
pub mod nodes;
pub mod normal;
mod normal_construct;
mod normal_help;
mod normal_rules;
pub mod offset;
mod offset_eqd;
mod offset_implied;
mod offset_rules;
pub mod old_transform;
pub mod order;
pub mod output;
pub mod p_node;
pub mod p_node_implied;
pub mod p_node_rules;
pub mod p_node_solve;
pub mod p_node_status;
pub mod par_or_perp;
pub mod parallel_profiles;
pub mod parametric;
pub mod parametric_shape;
pub mod partition;
pub mod passive_in_set;
pub mod pattern_star;
pub mod patterns;
pub mod period_limits;
pub mod plan;
pub mod pp_alignment;
pub mod pre_process;
pub mod pre_resolve_general;
pub mod prepare;
pub mod priority_offset_cases;
pub mod prune;
mod prune_late_guards;
mod prune_rigid_radii;
pub mod prune_rules;
pub mod queries;
pub mod query;
pub mod radius_edit;
pub mod radius_freedom;
pub mod re_evaluate;
pub mod refresh;
pub mod relative_transform;
pub mod resolve;
mod rigid_freedoms;
mod rigid_hotdogs;
pub mod rigid_radii;
pub mod rigid_star;
pub mod rigid_star_rearrangement;
pub mod rigidity;
pub mod root_combinations;
pub mod satisfied;
mod scalable_prune;
mod scalable_set_resolvable;
mod scalable_set_resolve;
mod set_drag;
mod set_fixed_centre;
pub mod set_node;
mod set_parallels;
mod set_resolvable;
mod set_solve;
mod set_split;
mod set_transform;
mod set_utils;
pub mod sets;
mod single_geometry;
pub mod singular;
pub mod soft_reference;
pub mod solve_statuses;
pub mod spline;
pub mod spline_balance;
pub mod spline_enquiry;
pub mod spline_erase;
pub mod spline_fast;
pub mod spline_interp;
pub mod spline_measure;
pub mod spline_numeric;
pub mod spline_process;
pub mod spline_prune;
pub mod spline_regenerate;
pub mod spline_replace;
pub mod spline_reset;
pub mod spline_resolve;
pub mod spline_satisfied;
pub mod spline_set;
pub mod spline_shape;
pub mod spline_solver;
pub mod spline_status;
pub mod spline_supports;
pub mod split;
pub mod split_line_set;
pub mod split_marker;
pub mod split_off;
pub mod split_one_point;
pub mod split_set;
pub mod split_shaping;
pub mod star;
pub mod statuses;
pub mod symmetric;
pub mod symmetric_pair;
pub mod symmetry_rules;
pub mod t_nodes;
pub mod tasks;
pub mod temp_move_transforms;
#[cfg(test)]
pub(crate) mod test_app;
pub mod transform_enquiry;
pub mod type_classes;
pub mod ud_wd;
mod uds;
pub mod undo;
pub mod undo_dynamic;
pub mod unresolvable_splits;
pub mod update_help_points;
pub mod value_nodes;
pub mod variable_dimension;
pub mod variable_output;
pub mod variable_solve;
pub mod variables;
pub mod versions;
pub mod zero_radii;
pub mod zero_radius_circles;
pub mod zero_tangent_triangle;
pub mod zero_triangles;

use dcm_frustum::app::Application;

use crate::manager::Resolutions;
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::list::NodeList;
use crate::model::view::ApplyState;
use crate::options::Options;
use nodes::{Bond, DNode, GNode, Geometry, RNode, RadiusBond};

/// The values of the manager globals (`DCM2_manager_globals`, 0x5a6ba0) and of the g2 globals that the slice
/// reads. Each field gives its offset.
#[derive(Clone, Debug)]
pub struct Globals {
    /// The resolutions (+88, +96, +104)
    pub resolutions: Resolutions,
    /// The requested pair after a fallback of the resolutions (+112)
    pub requested: Option<(f64, f64)>,
    /// The options (the table at +120)
    pub options: Options,
    /// The counter of the geometry creation numbers (manager +36)
    pub geometry_counter: i32,
    /// The counter of the creation numbers of the d, e, and r nodes (manager +40)
    pub node_counter: i32,
    /// The apply-transforms state (g2 globals +0)
    pub apply_state: ApplyState,
    /// The cache status (g2 globals +108)
    pub cache_status: i32,
    /// The linear accuracy (g2 globals +88): the linear tolerance of the output. The partition constructor writes
    /// `((E·L)·0.2)/A`, and `initialise_accuracies` writes `(m·E)·5.0` with the largest side m of the model box.
    pub linear_accuracy: f64,
    /// The last apply-transforms state of the output (`set_last_apply_transforms`)
    pub last_apply_state: ApplyState,
    /// The sticky abort flag (+264): `DCM2_user_abort` writes the last answer of `abort_dcm`
    pub abort_flag: bool,
    /// The incremental accuracy (g2 globals +96, `set_incremental_accuracy` 0x5a65b0). The partition constructor
    /// writes the linear accuracy, and `initialise_accuracies` writes `(L/A)·E` or the linear accuracy.
    pub incremental_accuracy: f64,
    /// The model box (the `D3U_box2` at g2 globals +16): `initialise_accuracies` fills it.
    pub model_box: prepare::Box2,
    /// The `DCM2_model_box` of option 1038100 (the pointer at g2 globals +72): `prepare_for_resolve` makes it, and
    /// `DCM2_gm_jiggle` reads it. The partition constructor writes null. Refer to [`model_box`].
    pub x2d_model_box: Option<model_box::ModelBox>,
    /// The byte "use best code" (manager globals +19, `set_use_best_code` 0x5a67f0)
    pub use_best_code: bool,
    /// The byte "correct s indices required" (g2 globals +8, `set_correct_s_indices_required` 0x5a6590)
    pub correct_s_indices_required: bool,
    /// The g2 globals byte +104, `solving_for_foa` (0x535d80): the first-order test (`DCM2_test_FO_generation`) sets
    /// it during its evaluate and during the generation of the first-order analysis (refer to [`foa`]). The partition
    /// constructor writes 0.
    pub solving_for_foa: bool,
    /// The byte +244 of the manager globals: the full path of `prepare` calls `order_dcm`. The default is 1.
    pub order_in_prepare: bool,
    /// The size limit of a partition (+256): the g node count of the number rule of `partition()` from the
    /// eleventh partition. The constructor writes 50, and `DCM2_set_max_partition_size` (0x2afeb0) changes it.
    pub max_partition_size: i32,
    /// The byte g2 globals +138: it permits the root writes of `DCM2_dimension_data::set_root` and the root copy
    /// of `DCM2_dynamic_root_update`. The partition constructor writes the dword 0x10000 at g2 +136 (0x63f4b1),
    /// thus the byte +138 is 1.
    pub root_writes: bool,
    /// The g2 globals byte +136: the incremental path of `prepare(2)` (0x6413f0) writes 1 when it changes an
    /// evaluated partition to the undone state (`e_status` 2). `Re_evaluator::execute` (0x6501f0) writes 0 before and
    /// after `re_evaluate_compute`, and the reuse of a plan (task K.4) reads it.
    pub prepare_undone: bool,
    /// The byte +237 of the manager globals: the backdoor `DCM2_set_all_numerical` (0x2aeeb0) writes it. When it is
    /// set, `resolve_more` (0x64a0a0) skips all constructions and gives each unknown node to `seek_numerical`.
    pub all_numerical: bool,
    /// The byte +239 of the manager globals: `subdiagram_decomposition` (0x649990) does the scalable, split, and
    /// reducible steps before the numeric step only if it is set. The defaults at 0xb98680 give 1.
    pub decompose_before_numeric: bool,
    /// The byte +233 of the manager globals: `DCM2_allow_num_occ` (0x2ae320) writes it, and the defaults at 0xb98680
    /// give the value 1. With +374 clear, `resolvable` (0xaca400) stops a subdiagram with more rows than unknowns only
    /// if it is clear.
    pub allow_num_occ: bool,
    /// The byte +232 of the manager globals: the backdoor `DCM2_please_check_constraints` (0x2adff0) writes it, and
    /// the defaults at 0xb98680 give 0. `check_constraints_satisfied` (0x6389b0) tests the constraints only if it is
    /// set.
    pub please_check_constraints: bool,
    /// The two doubles of the manager globals +296 and +304: the constructor writes (1.0, 1.0), and
    /// `DCM2_spline_solver::solve` (0x2cf930) writes s / 2π and s² / 100 for the size s of the control points
    /// ([`spline_solver::SolveOutcome::scale`]). The tangent rows of the spline solver read them (0x2cb300).
    pub spline_scale: [f64; 2],
    /// The byte +251 of the manager globals, the singular mode: `DCM2_temp_set_singular_block` (0x97c1f0) sets it
    /// during `degree_of_singularity_after_evaluate` (0x97c3a0), and the backdoor `DCM2_prevent_low_s_index_resolves`
    /// (0x2b1590) writes it. The constructor writes 0. Refer to `system/singular.rs` for its readers.
    pub singular_mode: bool,
    /// The byte +145 of the manager globals: `open_journal_file` (0x698840) writes the bit `DCM_JOU_OPT_MATHS_FRU_ON`
    /// of the journal options into it. The maths frustum functions write their journal lines only with it (refer to
    /// [`System::stop_at_maths_frustum_lines`]).
    pub maths_journal: bool,
    /// The values that only the backdoors change (refer to [`backdoors`])
    pub backdoor: backdoors::BackdoorGlobals,
    /// The random generator (+312): the constructor gives the seed 1, and `DCM2_seed_randomiser` (0x2adcb0) sets a
    /// different seed
    pub random: d3u::random::Ran,
    /// The handle counter of the s nodes (the dword +40 of the manager globals that the constructor of
    /// `DCM2_s_node`, 0x9d6c40, gives to `DCM2_io_handled`, 0x663950): each new g, d, r, e, or p node takes the value,
    /// and the counter increases by 1. The first g node of a system gets 1, measured in a debug transmit file
    /// (`NODE_HANDLE`). The debug transmit file is the only reader (refer to [`System::node_handles`]).
    pub handle_counter: i32,
}

impl Globals {
    /// Make the globals of a new system with the two values of the constructor.
    #[must_use]
    pub fn new(linear: f64, size: f64) -> Self {
        let resolutions = Resolutions::calculate(linear, size);
        // The partition constructor: ((E·L)·0.2)/A, with E = 10ε, L linear, and A angular (notes section 94.3).
        let linear_accuracy = ((resolutions.relative * resolutions.linear) * 0.2) / resolutions.angular;
        Self {
            resolutions,
            requested: Resolutions::requested(linear, size),
            options: Options::new(),
            geometry_counter: 0,
            node_counter: 0,
            // The partition constructor (0x63ed40) calls `set_apply_transforms(1)` (measured with a watchpoint). The
            // output of the first solve writes the state 0.
            apply_state: ApplyState(1),
            cache_status: 0,
            linear_accuracy,
            last_apply_state: ApplyState(0),
            abort_flag: false,
            incremental_accuracy: linear_accuracy,
            model_box: prepare::Box2::UNSET,
            x2d_model_box: None,
            use_best_code: false,
            correct_s_indices_required: false,
            solving_for_foa: false,
            order_in_prepare: true,
            max_partition_size: 50,
            root_writes: true,
            prepare_undone: false,
            all_numerical: false,
            decompose_before_numeric: true,
            allow_num_occ: true,
            please_check_constraints: false,
            spline_scale: [1.0, 1.0],
            singular_mode: false,
            maths_journal: false,
            backdoor: backdoors::BackdoorGlobals::default(),
            handle_counter: 1,
            random: d3u::random::Ran::new(d3u::random::MANAGER_SEED),
        }
    }
}

/// One partition: `DCM2_idimension_system`. Each field gives its offset.
#[derive(Debug)]
pub struct Partition {
    /// `unknown_list` (+56)
    pub unknown: Id<NodeList<GNode>>,
    /// `resolved_list` (+72): the plan
    pub resolved: Id<NodeList<GNode>>,
    /// `unresolved_list` (+80)
    pub unresolved: Id<NodeList<GNode>>,
    /// `dimension_list` (+104)
    pub dimensions: Id<NodeList<DNode>>,
    /// The last command (+2800). 0 means a reset partition (`is_reset`, 0x2b26b0).
    pub last_command: i32,
    /// `e_status` (+2788)
    pub e_status: i32,
    /// The byte +2428: the constraint balance is valid
    pub balance_valid: bool,
    /// The changed status (+2776): the reset writes 4
    pub changed_status: i32,
    /// The reset lock (byte +3275)
    pub reset_locked: bool,
    /// The byte +2888: the last refresh was full (`set_full_cache_update_done`)
    pub full_update_done: bool,
    /// The last-status selector (+2820): `tidy_up` writes it, and the output reads it
    pub selector: bool,
    /// The last `e_status` (+2792): `tidy_up` writes the old `e_status` here
    pub last_e_status: i32,
    /// The copy of the changed status (+2780)
    pub changed_status_copy: i32,
    /// The byte +2784: `DCM2_partition::partition_changed` (0x6a9730) of a drag wrote the stack entry of this
    /// partition for a changed status that is not 0. The constructor writes 0.
    pub changed_in_drag: bool,
    /// The global data (`DCM2_global_data` at +2400): the counters of `initialise_nodes`
    pub global_data: prepare::GlobalData,
    /// The count of the rigid d nodes of the global data (+128 of `DCM2_global_data`), which the count loops of
    /// `pre_process_constraints` (0x644050) write after `DCM2_global_data::zero`: the argument a3 of
    /// `DCM2_prune_rigid_dimensions` (0x4fad80), which returns at once with 0
    pub rigid_dimensions: i32,
    /// The pairs of parallel classes of the bad data of the global data (+224, `DCM2_baddata`, the two int vectors
    /// +48 and +104): `set_conflicting_par_nos` (0x2b3830) of a conflict in `partition_parallels` adds a pair that is
    /// not in the list, to a maximum of 0x7FFF pairs. `DCM2_baddata::zero` (0x2b3820) empties it in
    /// `DCM2_global_data::zero` and in `prune_equivalent`.
    pub conflicting_par_nos: Vec<(i32, i32)>,
    /// The solving mode m (+2432): `set_solving_mode` writes it. The constructor writes 1.
    pub mode: i32,
    /// The byte +2436: compute the statuses (the `re_evaluate` flag). `evaluate` writes 1.
    pub compute_statuses: bool,
    /// The state check (`DCM2_state_check` at +2440): the mode and the nodes of the last call. The constructor
    /// (0x9cd400) writes the mode 1 and no node. The reset (0x9cd650) removes the nodes and keeps the mode. Thus the
    /// value is always `Some`.
    pub state_check: Option<(i32, Vec<Id<GNode>>)>,
    /// The plan sequence counter (+2524): `initialise_nodes` writes 1
    pub plan_counter: i32,
    /// The byte +2532: `propagate_resolving_bias_data` ran
    pub bias_propagated: bool,
    /// The byte +2535: the unambiguous decision watermark (`set_unambiguous_decision_watermark` 0x27e310)
    pub unambiguous_watermark: bool,
    /// The byte +2539: `set_eqd_resolution_issues` (0x27e320)
    pub eqd_resolution_issues: bool,
    /// The byte +2786: the jiggle mode, `value != 1` of option 17703
    pub jiggle_mode: bool,
    /// `radius_list` (+160). The original makes the list in the constructor. The port makes it at the first
    /// `add_r` of the partition, thus `None` is an empty list.
    pub radii: Option<Id<NodeList<RNode>>>,
    /// The member jiggler (+3232): the constructor (0x63ed40) gives the period 10
    pub jiggler: jiggle::Jiggler,
    /// The second jiggler (+3248): `second_jiggler` (0x634bf0) makes it with the period 11 at its first use
    pub second_jiggler: Option<jiggle::Jiggler>,
    /// The byte +2812: the jiggle uses the second jiggler
    pub second_jiggler_active: bool,
    /// The byte +2813: "compute complete". `compute_resolved` writes it, and `check_constraints_satisfied` reads it.
    pub compute_complete: bool,
    /// The angle step handler (+2768): `initialise_step_handlers(true)` (0x635df0) makes it (refer to
    /// `System::angle_step_handler`). `None` for a handler with no stepper, which has no effect.
    pub angle_handler: Option<compute::steps::AngleStepHandler>,
    /// The byte +2785: `set_solved_statuses` (0xb4ca80) writes 1 at its end
    pub solved_statuses_set: bool,
    /// The byte +2805: the statuses are stale. The check functions then run `jiggle_and_recompute` first. The
    /// constructor (0x63f36b) writes 1, and `evaluate` writes 0. Measured with `gdb` in the API model of seed 1425: a
    /// partition that `DCM_move_and_evaluate` makes and does not solve is stale in the next `DCM_check_directed`.
    pub stale: bool,
    /// The byte +2806: the constructor writes 1, and `evaluate` and `re_evaluate_compute` write 1 at the end of a
    /// solve. The reader is not known.
    pub evaluated: bool,
    /// The dword +2796: `tidy_up` writes 1. The reader is not known.
    pub tidied: bool,
    /// The byte +2804: `check_constraints_satisfied` copies the manager globals byte +232 into it (0 by default)
    pub check_constraints: bool,
    /// The state of the resolve stage: the level-1 list (+64), the unresolvable list (+88), the level-1 heap
    /// (+224) and its hash table (+2832), and the counters of the plan
    pub plan: plan::PlanState,
    /// The byte +2721: the last chance is permitted. The constructor writes 1 (0x63f4c6), and `do_the_compute` writes
    /// 1 at its end, also after an abort. A last chance that fails writes 0. `try_last_chance` runs only when it is
    /// set.
    pub walked: bool,
    /// `system_dimension_list` (+144): the between-fixed d nodes that `partition()` makes in main (notes section
    /// 120.2, step 8), and the other internal d nodes of a resolve (for example the PARALLEL of `split_angular`).
    /// `clean_up_nodes` (0x640850, 0x61e200) erases them, but only in the `reset` of a later call. Thus the list keeps
    /// its nodes after the call returns: the state compare of task X.6 reads them after a public step.
    pub system_dimensions: Id<NodeList<DNode>>,
    /// The g2 globals of the partition (global data +256) while a different partition is active. `None` for the
    /// active partition (refer to [`System::use_g2`]) and for a new partition, which gets the constructor values.
    pub g2: Option<g2::G2Globals>,
    /// The undo position (the dword +2796, `set_undo_position` 0x63b630). `tidy_up` writes 1 (also kept as
    /// [`Self::tidied`]). The undo to the previous state changes 1 to 2, and 0 or 2 to 1. The undo to the initial
    /// state changes 0 to 1, and 1 or 2 to 0. The reader is not known.
    pub undo_position: i32,
    /// The drag state check (+2600): the configuration of the last drag of the partition
    pub drag_state: drag::DragStateCheck,
    /// The drag arrays (+2552 thru +2584): `prepare_drag` (0x436530) makes them
    pub drag_arrays: drag_plan::DragArrays,
    /// The byte +2592: the argument a8 of `drag` (0x438850). `prepare_for_resolve` gives the drag status `2 − byte`.
    pub drag_a8: bool,
    /// The incremental compute status (+2816): `set_incremental_status` (0x659c60) writes it, and
    /// `reset_incremental_things` (0x65a470) writes 0
    pub incremental_status: i32,
    /// The freedoms (+2448) and the constraints (+2452) of the last `count_constraints` (0x64ce10). They are valid
    /// while [`Self::balance_valid`] is set.
    pub balance_counts: [i32; 2],
    /// The `DCM2_constraint_balance_info` of the last `count_constraints` (+2456)
    pub balance_info: balance::BalanceInfo,
    /// `e_node_list` (+184). The original makes the list in the constructor. The port makes it at the first `add_e`
    /// of the partition, thus `None` is an empty list.
    pub equations: Option<Id<NodeList<e_node::ENode>>>,
    /// The f node list (+208): the changes of chirality of `DCM_change_chirality` that the next solve executes
    /// (refer to the module `chirality`). The head is the first entry: the node constructor (0x730330) puts each new
    /// node at the head.
    pub flips: Vec<Id<chirality::FNode>>,
    /// The system radius list (+152): the r nodes that `set_drag_radius` (0x4329a0) makes for a radius drag.
    /// `clean_up_nodes` (0x640850) erases them. The original makes the list in the constructor. The port makes it at
    /// the first radius drag of the partition, thus `None` is an empty list.
    pub system_radii: Option<Id<NodeList<RNode>>>,
    /// The system e node list (+200): the e nodes of the arc length constructions
    /// (`DCM2_arc_length_d_node::create_arc_length_enode`, 0x285fe0). `clean_up_nodes` (0x640850) erases them. The
    /// original makes the list in the constructor. The port makes it at the first use, thus `None` is an empty list.
    pub system_equations: Option<Id<NodeList<e_node::ENode>>>,
    /// The dormant list of the g nodes (+96): `DCM2_set_dormant_state` moves a node here (refer to the module
    /// `dormant`). The original makes the list in the constructor. The port makes it at its first use, thus `None` is
    /// an empty list.
    pub dormant: Option<Id<NodeList<GNode>>>,
    /// `pre_res_dim_list` (+120): `DCM2_do_pre_resolve(d)` (0x861690) moves a d node of the dimension list (+104)
    /// here. `prepare_for_resolve` (0x64eaf0) and `clean_up_nodes` (0x640850) move each node back to +104.
    pub pre_res_dimensions: Id<NodeList<DNode>>,
    /// `pre_res_sys_dim_list` (+128): `DCM2_do_pre_resolve(d)` moves a d node of the system dimension list (+144)
    /// here. `prepare_for_resolve` and `clean_up_nodes` move each node back to +144.
    pub pre_res_system_dimensions: Id<NodeList<DNode>>,
    /// The `DCM2_effectively_fixed` object (+2680) of the last `prune_overconstrained`, or `None` before the first
    /// prune. The constructor (0x63ed40) writes null. Each call of `process` in one prune (also after a start again
    /// of the rules) uses the same object, thus its fixed infos stay from one call to the next.
    pub effectively_fixed: Option<effectively_fixed::EffectivelyFixed>,
    /// The byte +2753: `DCM2_set_compute_in_steps_tidy_up` (0x9d5430) writes 1 during `compute_in_steps_inner`, and
    /// its destructor writes 0 into the bytes +2753 and +2754 ([`Self::try_harder_steps`]). `try_homotopy_solving`
    /// (0x75cc10) reads the two bytes.
    pub compute_in_steps: bool,
    /// The step count (+2756): the constructor (0x63ed40) writes 0. `compute_in_steps_inner` (0x64c450) writes 0 at its
    /// start and adds 1 before each `do_the_compute`, and no function writes 0 at its end. Thus a compute after a
    /// compute in steps reads the count of the last step. `regenerate_during_compute` (0x8fd980) refreshes the help
    /// parameters of a spline only for a count of 1 or less (`cmp` with `jle`).
    pub step_count: i32,
    /// The degree of singularity (+3088): `update_degree_of_singularity` (0x97d050) writes the sum of the singular
    /// counts of the subdiagrams of the plan at the end of each `resolve_geometries`
    pub singularity_degree: i32,
    /// The transform substitutions (+2408), the newest first: `add_transform_substitution` (0x63be40) pushes a split
    /// child, and `clear_transform_substitutions` (0x63c030) deletes the stack. The constructor writes null, and an
    /// empty vector is the null stack. `regenerate_during_compute` (0x8fd980) of a spline adds and clears them.
    pub transform_substitutions: Vec<Id<GNode>>,
    /// The flagged d nodes (+16) of the `DCM2_satisfied_in_parallel_with_dependence` of the running
    /// `prune_overconstrained` (0x644410): `collect_from` (0x8bdd10) makes them at its first push, and `find`
    /// (0x8bdfa0) reads them. `None` is the null object. `prune_overconstrained` starts with `None`
    pub satisfied_in_parallel: Option<Vec<Id<DNode>>>,
    /// The pp alignment handler (+2544) of the running `prune_overconstrained` (0x644410): the prune writes it at its
    /// start (0x644670). `None` before the first prune. The rules borrow it with `System::with_pp_handler`.
    pub(crate) pp_handler: Option<pp_alignment::PpAlignmentHandler>,
    /// The two stacks (+1024 and +2080) of the `DCM2_equal_para_imply` of the running `prune_overconstrained`
    /// (0x644410): each COINCIDENT of `imply_ep_case_1` (0x4698e0) with its internal equal parameter value, in the
    /// sequence of the pushes. `prune_redundant_equal_d_nodes` (0x469840) takes them from the top.
    /// `prune_overconstrained` starts with an empty vector.
    pub equal_para_implied: Vec<(Id<DNode>, Id<DNode>)>,
    /// The model changes of a move (+2664): the move form of `prepare` (0x6fee30) makes them, and
    /// `reset_drag_and_move_arrays` (0x437ef0) deletes them
    pub model_changes: Option<move_evaluate::ModelChanges>,
    /// The depth root seeds (`DCM2_depth_root_seed_list` "depth_roots" at +2640), from the head: the newest seed
    /// first, because the constructor of a seed (`DCM2_node::DCM2_node`, 0x730330) puts it at the head of the list.
    /// `clean_up_nodes` (0x640850) erases them. Refer to [`depth_propagation`].
    pub depth_seeds: Vec<depth_propagation::DepthSeed>,
    /// The byte +2661 of `collect_depth_seeds` (0x6398e0): the mode 5, or the mode 4 with option 1000400 off. The
    /// constructor writes 0.
    pub minimum_move_seeds: bool,
    /// The byte +2537: `apply_move_transforms` (0x701400) writes 1. The type class merge (0x6ff650) reads it.
    pub move_transforms_applied: bool,
    /// The byte +2538: the move form of `prepare` writes 0, and `solved_exactly` (0x700550) gives `false` with it.
    /// The writer of 1 is not known.
    pub move_inexact: bool,
    /// The soft reference list (+216): `process_soft_references` with listed nodes (0x980600) makes the soft
    /// references, and `clean_up_nodes` (0x640850) erases them
    pub soft_references: Vec<soft_reference::SoftReference>,
    /// The auto-reset flag of the computed nodes (+3112): `do_the_compute` (0x64aff0) and `compute_incremental_core`
    /// (0x65a900) make it, give it to each node that they compute (also a node that the incremental walk does not
    /// compute), and delete it at the end. `lc_compute_flagged` (0x671790) also writes it, and
    /// `DCM2_g_node_util::computed_already` (0x603ad0) reads it. `None` out of these two walks.
    pub computed: Option<std::collections::BTreeSet<Id<GNode>>>,
    /// The dword +2808: the start of the second jiggler. `set_second_jiggle_factor_start` (0x2dd450) writes it, and
    /// `jiggle_and_recompute` with `second` gives it to `reset(11, start)` of the second jiggler.
    pub second_jiggle_start: i32,
    /// The caches of the `DCM2_dof_calculator` (+2872): `DCM2_idimension_system::underdefined_dof` (0x642bc0) makes
    /// the calculator at the first call, and event 0 of the event observers (+3096) clears it. `None` is a partition
    /// with no calculator.
    pub dof_calculator: Option<dof::cache::DofCalculator>,
    /// The twelve `DCM2_dof_cache` objects (+3120 thru +3208) of the support searches: `reset` (0x641bd0) makes new
    /// ones if `e_status` is not 0 or `a2` is set
    pub dof_caches: dof::cache::SupportCaches,
    /// The v nodes of the partition with the bit 0x10 of their flag word +228 (the singular bit), in the order of
    /// the first set. Only `DCM2_subdiagram::set_singular_vs` (0x97cfb0) sets the bit. The port keeps the bit here,
    /// and no step of the port clears it.
    pub singular_vs: Vec<crate::numeric::subdiagram::VRecord>,
    /// The byte +3092: `set_singular_vs` writes 1 for each singular v node of the partition
    pub singular_set: bool,
    /// The byte +156 of the global data (+2400): the constructor of each subdiagram (0xabd7d0) writes 1, and
    /// `DCM2_global_data::zero` (0x5a6160) writes 0. `make_distance_handler` (0x9d5a40) reads it. The port writes it
    /// on the partition of the active g2 globals (`note_subdiagram`), also from the functions that only
    /// read the system, thus it is a cell.
    pub subdiagram_made: core::cell::Cell<bool>,
    /// The distance step handler (+2760): `make_distance_handler` (0x9d5a40) in `initialise_step_handlers(true)`.
    /// `None` before the first `initialise_step_handlers` and after `initialise_step_handlers(false)`.
    pub distance_handler: Option<compute::distance_steps::DistanceStepHandlers>,
    /// The byte +2754: `DCM2_try_harder_dist_step_mode::initialise` (0x9d03c0) writes 1, and the destructor of
    /// `DCM2_set_compute_in_steps_tidy_up` (0x9d5440) writes 0 with the byte +2753 ([`Self::compute_in_steps`]).
    /// `try_homotopy_solving` (0x75cc10) lets a homotopy start during the steps if it is set.
    pub try_harder_steps: bool,
    /// The `DCM2_deduce` object (+2712) of the deduce of constraints. The constructor of the partition makes it with
    /// the typed value of option 10300. Refer to [`deduce`].
    pub deduce: deduce::DeduceState,
    /// `auto_dimension_list` (+2912): the d node of the candidate dimension that the auto-dimension tries
    /// (`DCM2_autodim_applier::add_dimension`, 0x2a8870). `clean_up_autodim` (0x2a4120) erases its nodes.
    pub auto_dimensions: Id<NodeList<DNode>>,
    /// The auto-dimension r list (+2920): the r node of a candidate radius. The original makes the list in the
    /// constructor. The port makes it at the first candidate radius, thus `None` is an empty list.
    pub auto_radii: Option<Id<NodeList<RNode>>>,
    /// The two mask tables of the auto-dimension (+2928 and +2936). Refer to [`autodim::masks`].
    pub autodim_masks: autodim::Masks,
    /// The byte +2534: `DCM2_subdiagram::not_resolvable` (0xab9bb0) writes 1 for a dependence of an angled geometry
    /// that it cannot resolve, and `initialise_nodes` (0x640540) writes 0. The solve of a subdiagram reads the system
    /// only through `&self`, thus it is a cell.
    pub dependence_unresolvable: core::cell::Cell<bool>,
    /// The solve statuses of the g2 globals of the partition (g2 +112, `DCM2_idim_sys_solve_statuses`). Refer to
    /// [`solve_statuses`].
    pub solve_statuses: solve_statuses::SolveStatuses,
    /// The fourth argument of `resolve_geometries` (0x64f210) in `autocon_evaluate(flag)` (0x2975e0): it goes through
    /// `prepare_for_resolve` to `prune_overconstrained(flag)` (0x644410), which gives it to `prune_equivalent`. The
    /// other callers give `false`.
    pub autocon_prune: bool,
    /// The `DCM2_ds_data` of the partition (+3256): the second partition of the dependee solvers. Refer to
    /// [`dependee_solver`].
    pub ds: dependee_solver::DsData,
}

/// The counters of the specified alignments in the global data of a partition (`DCM2_global_data`, partition +2400).
/// `set_alignment` (0x3ff6b0) and the alignable pairs add to them. `DCM2_global_data::zero` (0x5a6160) clears them
/// in `initialise_nodes` (0x640540).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct AlignmentCounts {
    /// The pp alignments that the solver must keep (+172)
    pub pp: i32,
    /// The tangent alignments that the solver must keep (+176)
    pub tangent: i32,
    /// The symmetry alignments (+180)
    pub symmetry: i32,
    /// The alignments of the circular patterns (+184)
    pub circular_pattern: i32,
}

impl Partition {
    /// Make an empty partition: the constructor 0x63ed40, with the four g lists and the d list.
    pub(crate) fn new(g_lists: &mut Arena<NodeList<GNode>>, d_lists: &mut Arena<NodeList<DNode>>) -> Self {
        Self {
            unknown: g_lists.insert(NodeList::new()),
            resolved: g_lists.insert(NodeList::new()),
            unresolved: g_lists.insert(NodeList::new()),
            dimensions: d_lists.insert(NodeList::new()),
            last_command: 0,
            e_status: 0,
            balance_valid: false,
            changed_status: 0,
            reset_locked: false,
            full_update_done: false,
            selector: false,
            last_e_status: 0,
            changed_status_copy: 0,
            changed_in_drag: false,
            global_data: prepare::GlobalData::default(),
            rigid_dimensions: 0,
            conflicting_par_nos: Vec::new(),
            mode: 1,
            compute_statuses: false,
            state_check: Some((1, Vec::new())),
            plan_counter: 0,
            bias_propagated: false,
            unambiguous_watermark: false,
            eqd_resolution_issues: false,
            // The constructor (0x63ed40) writes the word 256 at +2785: +2785 is 0 and +2786 is 1.
            jiggle_mode: true,
            radii: None,
            jiggler: jiggle::Jiggler::new(10),
            second_jiggler: None,
            second_jiggler_active: false,
            compute_complete: false,
            angle_handler: None,
            solved_statuses_set: false,
            // The constructor writes the word 0x101 at +2805 (0x63f36b): a new partition is stale until its first
            // solve.
            stale: true,
            evaluated: true,
            tidied: false,
            check_constraints: false,
            plan: plan::PlanState::default(),
            walked: true,
            system_dimensions: d_lists.insert(NodeList::new()),
            g2: None,
            undo_position: 0,
            drag_state: drag::DragStateCheck::default(),
            drag_arrays: drag_plan::DragArrays::default(),
            drag_a8: false,
            incremental_status: 0,
            balance_counts: [0; 2],
            balance_info: balance::BalanceInfo::default(),
            equations: None,
            flips: Vec::new(),
            system_radii: None,
            system_equations: None,
            dormant: None,
            pre_res_dimensions: d_lists.insert(NodeList::new()),
            pre_res_system_dimensions: d_lists.insert(NodeList::new()),
            effectively_fixed: None,
            compute_in_steps: false,
            step_count: 0,
            singularity_degree: 0,
            transform_substitutions: Vec::new(),
            satisfied_in_parallel: None,
            pp_handler: None,
            equal_para_implied: Vec::new(),
            model_changes: None,
            depth_seeds: Vec::new(),
            minimum_move_seeds: false,
            move_transforms_applied: false,
            move_inexact: false,
            soft_references: Vec::new(),
            computed: None,
            second_jiggle_start: 0,
            dof_calculator: None,
            dof_caches: Default::default(),
            singular_vs: Vec::new(),
            singular_set: false,
            subdiagram_made: core::cell::Cell::new(false),
            distance_handler: None,
            try_harder_steps: false,
            deduce: deduce::DeduceState::default(),
            auto_dimensions: d_lists.insert(NodeList::new()),
            auto_radii: None,
            autodim_masks: autodim::Masks::default(),
            dependence_unresolvable: core::cell::Cell::new(false),
            solve_statuses: solve_statuses::SolveStatuses::default(),
            autocon_prune: false,
            ds: dependee_solver::DsData::default(),
        }
    }
}

/// One dimension system with the application `F`.
#[derive(Debug)]
pub struct System<F> {
    /// The globals
    pub globals: Globals,
    /// The geometry nodes
    pub g_nodes: Arena<GNode>,
    /// The geometries (`DCM2_geometry`) of the g nodes. Each g node holds the id of its geometry ([`GNode::geometry`]),
    /// and two g nodes can hold the same id. Use [`Self::geometry`] and [`Self::geometry_mut`] to get a geometry.
    pub geometries: Arena<Geometry>,
    /// The dimension nodes
    pub d_nodes: Arena<DNode>,
    /// The bonds
    pub bonds: Arena<Bond>,
    /// The lists of geometry nodes
    pub g_lists: Arena<NodeList<GNode>>,
    /// The lists of dimension nodes
    pub d_lists: Arena<NodeList<DNode>>,
    /// The bond lists, one for each geometry node
    pub bond_lists: Arena<NodeList<Bond>>,
    /// The partitions
    pub partitions: Arena<Partition>,
    /// The main partition (manager +16)
    pub main: Id<Partition>,
    /// The partition list of the manager (+24), from the head to the tail. The main partition is always in it.
    ///
    /// The original list is circular and doubly linked. A `Vec` is sufficient: the main partition is always the
    /// last entry, `partition()` puts each new partition just before it (an O(1) insert), the walks go in the two
    /// directions, and `main.prev` is the entry before the last. Only `safe_delete` is O(n), and it is rare.
    pub partition_list: Vec<Id<Partition>>,
    /// The application pointer of the dimension system: the argument of `abort_dcm`
    pub ds_app: dcm_types::AppPtr,
    /// The result of the last evaluation (manager +1124)
    pub last_result: dcm_types::enums::EvaluationType,
    /// The re-evaluate checker (manager +2184)
    pub re_evaluate_checker: Option<manager::ReEvaluateChecker>,
    /// Manager byte +1121: a partition has a changed status of 1, 2, or 3 at the start of `re_evaluate`
    pub changes_marked: bool,
    /// The changed status of the manager (the dwords +2240 and +2244): `DCM_changed_d` writes +2240 with the rules of
    /// a partition, and `reset_changed_status` of the manager (0x698960) moves it to +2244. Only the drag
    /// (`dynamic_evaluate_internal`, 0x69d330) reads the two words. Refer to `System::changed_node`.
    pub manager_changed: [i32; 2],
    /// The counter object of the changes at manager +2200 (vtable 0xd96c48, 16 bytes) and its count (+8):
    /// `DCM_changed_d` makes it with the count 0, each drag adds 1 to the count, and `reset_changed_status` of the
    /// manager deletes it when the two words of [`Self::manager_changed`] are 0.
    pub changed_counter: Option<i32>,
    /// The partition shuffle of the manager (+2516 and +2520): `DCM2_set_shuffle_partitions` writes it
    pub partition_shuffle: list_ints::PartitionShuffle,
    /// The PGM interface of the manager (+2448): the 24 bytes of the object that
    /// `DCM2_idim_sys_manager::enquire_dcm_pgm_interface` (0x8179d0) makes at its first call (the address of a virtual
    /// table, the manager, and 0). The C layer writes the words, and the object goes with the system.
    pub pgm_interface: Option<Box<[usize; 3]>>,
    /// The PGM layer: the profile manager of the application (manager globals +344) and the high-level PGM d nodes.
    /// Refer to [`crate::pgm`]
    pub pgm: crate::pgm::Pgm,
    /// The dependee solvers (`DCM2_dependee_solver`, g node +368). Refer to [`dependee_solver`].
    pub dependee_solvers: Arena<dependee_solver::DependeeSolver>,
    /// The rigidity analyser of the application (manager +2480): `DCM2_set_analyse_rigidity` makes it
    pub rigidity: Option<rigidity::RigidityAnalyser>,
    /// The repartition stack (manager +2152): the partitions that `partition()` must divide again. The original
    /// pushes at the top and searches from the top. Never the main partition.
    pub repartition: Vec<Id<Partition>>,
    /// The optimal strategy of the cache optimiser (P +2880): the creation numbers that the current geometry
    /// refresh updated. `None` while the default strategy is active (`DCM2_optimise_cache_updating`, 0xb66550).
    pub cache_optimiser: Option<std::collections::HashSet<i32>>,
    /// The partition of each g node list: the list +16 of the original (`idim_sys`, slot 28)
    pub owner: std::collections::HashMap<Id<NodeList<GNode>>, Id<Partition>>,
    /// The application, in the adapter that writes the journal of its calls (`DCM2_application_frustum`). The adapter
    /// dereferences to the application
    pub app: crate::frustum_adapter::AppFrustum<F>,
    /// The PGM solve iteration (manager +2224, `set_pgm_solve_iteration` 0x6937b0). The constructor writes 0, and
    /// `evaluate_partitions` and `re_evaluate_partitions` write 1 before each solve.
    pub solve_iteration: i32,
    /// The radius nodes
    pub r_nodes: Arena<RNode>,
    /// The f nodes (`DCM2_f_node`) of the f node lists of the partitions ([`Partition::flips`])
    pub f_nodes: Arena<chirality::FNode>,
    /// The lists of radius nodes: the radius list of each partition
    pub r_lists: Arena<NodeList<RNode>>,
    /// The radius bonds
    pub radius_bonds: Arena<RadiusBond>,
    /// The lists of radius bonds, one for each geometry node with an r node
    pub radius_bond_lists: Arena<NodeList<RadiusBond>>,
    /// The partition of each d node list: the list +16 of the original, as for [`Self::owner`]
    pub d_owner: std::collections::HashMap<Id<NodeList<DNode>>, Id<Partition>>,
    /// Manager byte +32: the partitions are active. The constructor (0x6a01c0) writes 1. `partition()` writes 0
    /// when it merges all partitions (manager globals byte +242 is 0, or an active PGM), and 1 again when the two
    /// conditions go (refer to `partition_start` in the module `partition`).
    pub partitioned: bool,
    /// Manager byte +56: the depths of the minimum move mode come from the driving dimensions. The constructor
    /// (0x6a01c0) writes 1. `evaluate_internal` (0x69e5a0) and `re_evaluate_internal` (0x69f3e0) write 0 during a
    /// solve with listed nodes, and then write the old value again.
    pub depths_from_driving: bool,
    /// The partition whose g2 globals are the g2 values of [`Self::globals`] (refer to [`Self::use_g2`]). The
    /// constructor gives the main partition.
    pub g2_owner: Id<Partition>,
    /// The dynamic evaluate checker (manager +2192): the configuration and the count of the last drag. The same calls
    /// as for [`Self::re_evaluate_checker`] delete it, and `re_evaluate` deletes it too.
    pub dynamic_checker: Option<drag::DynamicEvaluateChecker>,
    /// The qword +2368 of the manager (the object at +2696 of a partition). The trial path of
    /// `DCM2_subdiagram::resolvable` (0xaca400) adds the number of rows m of the subdiagram to it.
    pub trial_rows: u64,
    /// The `DCM2_flagged_nodes` object of `Task_distributor<Cache_updater>::execute_in_serial` (0x796ea0): the
    /// parents with part children that the geometry refresh of the current manager call updated. One object serves
    /// all partitions of the call, thus each parent gets one refresh in a call. `None` outside the manager refresh.
    pub flagged_parents: Option<Vec<Id<GNode>>>,
    /// The qword +2360 of the manager: `subdiagram_decomposition` (0x649990) adds 1 before each call of
    /// `DCM2_split_reducible` (0x9c2ea0).
    pub split_reducible_calls: u64,
    /// The equation nodes (task B.2)
    pub e_nodes: Arena<e_node::ENode>,
    /// The lists of equation nodes: the e node list of each partition (+184)
    pub e_lists: Arena<NodeList<e_node::ENode>>,
    /// The public variable of each d node that has one: the cf node at d node +128 (`DCM2_v_node::variable_g`). The
    /// port keeps the link here, thus the d node has no field for it.
    pub dimension_variables: std::collections::HashMap<Id<DNode>, Id<GNode>>,
    /// The variable g node of the internal d node of each chain: the cf node at d node +128. The chain resolve makes
    /// the link ([`System::new_variable_g_node`]), and the erase of the variable removes it.
    pub chain_variables: std::collections::HashMap<Id<DNode>, Id<GNode>>,
    /// The data of each `DCM2_patterned_d_node` (PATTERNED, 16): the pattern node (+312) and the patterned dimension
    /// data. The port keeps the data here, thus the d node has no field for it. Refer to [`patterns`].
    pub patterned: std::collections::HashMap<Id<DNode>, patterns::PatternedD>,
    /// The data of each `DCM2_external_equal_d_node` (EQUAL, 38): the size (+328), the type of the internal d node
    /// (+312), and the internal d node (+320). The port keeps the data here, thus the d node has no field for it.
    /// Refer to [`external_equal`].
    pub external_equal: std::collections::HashMap<Id<DNode>, external_equal::ExternalEqualD>,
    /// The partition of each e node list: the list +16 of the original, as for [`Self::owner`]
    pub e_owner: std::collections::HashMap<Id<NodeList<e_node::ENode>>, Id<Partition>>,
    /// The d nodes of the class `DCM2_minimum_d_node` (the vtable 0xDF5210): slot `is_a_minimum` (0x6f2670) gives
    /// `true` for them. The port keeps the class here, thus the d node has no field for it. An erased node keeps its
    /// id here, but the generation of the arena gives no other node the same id. Refer to [`drag_circle`].
    pub minimum_d_nodes: std::collections::HashSet<Id<DNode>>,
    /// The split children, the markers, and the renormalised d nodes of the split-off steps (task B.5, part g). The
    /// port keeps them here, thus the nodes have no field for them. Refer to [`split_off`].
    pub split_nodes: split_off::SplitNodes,
    /// The data of each `DCM2_patt2d_ext_d_node` (PATTERNED_2D, 26): the 2D pattern node (+312), the star (+320), and
    /// the multipliers of the dimension data. The port keeps the data here, thus the d node has no field for it. Refer
    /// to [`patterns::pattern_2d`].
    pub patterned_2d: std::collections::HashMap<Id<DNode>, patterns::Patterned2dD>,
    /// The data of each `DCM2_equal_relative_transform` (EQUAL_RELATIVE_TRANSFORM, 30): the relative transform node
    /// (+312) and the star (+320). The port keeps the data here, thus the d node has no field for it. Refer to
    /// [`relative_transform`].
    pub equal_relative_transforms: std::collections::HashMap<Id<DNode>, relative_transform::EqualRelativeTransformD>,
    /// The fields of each `DCM2_arc_length_d_node` (ARC_LENGTH, 31) after the fields of the base class. The port keeps
    /// the data here, thus the d node has no field for it. Refer to [`arc_length`].
    pub arc_lengths: std::collections::HashMap<Id<DNode>, arc_length::ArcLengthD>,
    /// The solve object (+312) of each `DCM2_curve_length_d_node` (CURVE_LENGTH, 25) that has one, and the d node
    /// (+528) of each solve object (the module `curve_length`).
    pub curve_length_solve: curve_length::SolveObjects,
    /// The text label of each node that has one (`D3U_text_label` at g node +384 and at v node +152): the bytes
    /// without the zero at the end. The port keeps the labels here, thus the nodes have no field for them. Refer to
    /// [`queries::text_label`]. An erased node keeps its entry until the system ends, and its id is stale.
    pub labels: std::collections::HashMap<queries::Walked, Vec<u8>>,
    /// The text label of each p node that has one (`D3U_text_label` at p node +200), as in [`Self::labels`].
    pub p_labels: std::collections::HashMap<Id<p_node::PNode>, Vec<u8>>,
    /// The p nodes, their lists, and their links to the other nodes (task B.2, part p). Refer to [`p_node`].
    pub p_nodes: p_node::PNodes,
    /// The type classes of all partitions (`DCM2_types_tables` of each global data, notes section 124). Refer to
    /// [`type_classes`].
    pub type_classes: type_classes::TypeClasses,
    /// The status of the last degree of singularity (manager +2508): a `DCM_dos_status`. The constructor (0x6a01c0)
    /// writes 4 (`DCM_DOS_UNKNOWN`), and only `degree_of_singularity` (0x697310) changes it. Refer to
    /// [`enquiries`].
    pub dos_status: i32,
    /// The internal equal radius d nodes (+328 and +336) of each SYMMETRIC (9) d node of two circles: slot 89
    /// (`prepare_for_resolve`, 0x413700) makes them in `system_dimension_list`, and slot 37 (`clean_up`, 0x414e50)
    /// writes null into them. A SYMMETRIC d node with no internal d node has no entry. The port keeps them here, thus
    /// the d node has no field for them. Refer to [`rigid_star`]. A PATTERNED (16) d node of two circles keeps its
    /// internal equal radius d nodes at the same offsets (slot 89, 0x7bda80, and slot 37, 0x7bd940), thus also here.
    /// Refer to [`pattern_star`].
    pub symmetric_equal_radii: std::collections::HashMap<Id<DNode>, [Option<Id<DNode>>; 2]>,
    /// The outcome argument of `post_solve_satisfied(outcome)` (0x63b640) during the `tidy_up` of a move, or `None`
    /// for the null argument of the other callers. Refer to [`System::tidy_up_with_outcome`].
    pub post_solve_outcome: Option<dcm_types::enums::MAndEOutcome>,
    /// The SYMMETRIC (+328) and the COINCIDENT (+336) of each MIDPOINT (14) d node after
    /// `DCM2_midpoint_d_node::replace_star` (0x6e6610). Slot 37 (`clean_up`, 0x6e3640) writes null into them. Refer
    /// to [`midpoint_symmetry`].
    pub midpoint_symmetries: std::collections::HashMap<Id<DNode>, midpoint_symmetry::MidpointSymmetry>,
    /// The MIDPOINT d node (+344) of each SYMMETRIC d node of `replace_star` (0x6e6610). The erase of the MIDPOINT
    /// (0x6e48c0) writes null into it. Refer to [`midpoint_symmetry`].
    pub symmetric_midpoints: std::collections::HashMap<Id<DNode>, Id<DNode>>,
    /// The manager byte +1120: the starts of the second jigglers are set. The check of two geometries
    /// (`DCM2_idim_sys_manager::check`, 0x690530) sets the starts and writes 1. `evaluate`, `re_evaluate_compute`,
    /// `undo`, and `undo_to_last_step` write 0. The constructor (0x6a01c0) writes 0.
    pub second_jiggle_starts_set: bool,
    /// The v nodes with bit 5 (0x20) of their flag word +228: `add_drag_partner` (0x66b6b0) sets it on the r node of
    /// a dragged circle, and `change_drag_partner_bond` (0x66c490) on the d node of the partner bond. No function
    /// clears it. `check_constraints_satisfied` (0x6389b0) does not test such a node. The port keeps the bit here,
    /// thus the v nodes have no field for it.
    pub no_satisfied_check: std::collections::HashSet<nodes::VNode>,
    /// The satisfied cache of the d nodes (the bits 1 and 2 of the v node flag word +232): the result of the first
    /// `satisfied_cached` (slot 126, 0x799550) of the d node. The v node constructor (0xb85ef0) writes 0, and only
    /// `set_satisfied_and_exciting_caches` (slot 125) clears the valid bit 2 again. Refer to the function
    /// `satisfied_cached` of the module [`zero_radii`].
    pub satisfied_cache: std::collections::HashMap<Id<DNode>, bool>,
    /// The set g node of each member list (`DCM2_set_g_node_list`, slot 10 of the list): the owner of the list. A g
    /// node in such a list is a member of the set (`my_set`). Refer to [`set_node`].
    pub set_lists: std::collections::HashMap<Id<NodeList<GNode>>, Id<GNode>>,
    /// The master solve statuses (`DCM2_master_solve_statuses` at manager globals +48). Refer to [`solve_statuses`].
    pub master_statuses: solve_statuses::SolveStatuses,
    /// The transformation achieved signature (manager +2408). Refer to [`solve_statuses::AchievedSignature`].
    pub signature: solve_statuses::AchievedSignature,
    /// The handle of each s node (`DCM2_s_node` +52, from [`Globals::handle_counter`]): the line `NODE_HANDLE` of the
    /// debug transmit file. The port keeps the handles here, thus the node structures have no field for them. The
    /// handle of an erased node stays until a new node gets its id.
    pub node_handles: std::collections::HashMap<dcm_types::handles::AnyNode, i32>,
    /// The flagged nodes +1176 of each live `DCM2_constrained_to_fixed`, from the first object: the kept transform of
    /// each node that `transforming` (0x4d4c20) gets with "use best code" or t nodes. Refer to the module
    /// [`constrained_to_fixed`].
    pub(crate) ctf_saved: Vec<Vec<constrained_to_fixed::CtfSaved>>,
    /// The `DCM2_occ_to_fixed_stacks` of the third loop of `DCM2_prune_rigid_dimensions` (0x4fad80), `None` outside
    /// the loop. Refer to the module `constrained_to_fixed::occ_stacks`.
    pub(crate) ctf_occ: Option<constrained_to_fixed::OccStacks>,
}

impl<F: Application> System<F> {
    /// Make an empty system: `DCM2_idim_sys_manager(ds, app, lin, size)` (0x6a01c0) with the main partition.
    #[must_use]
    pub fn new(app: F, linear: f64, size: f64) -> Self {
        let mut g_lists = Arena::new();
        let mut d_lists = Arena::new();
        let mut partitions = Arena::new();
        let main = partitions.insert(Partition::new(&mut g_lists, &mut d_lists));
        let main_lists = (
            partitions[main].unknown,
            partitions[main].resolved,
            partitions[main].unresolved,
        );
        let main_dimensions = [
            partitions[main].dimensions,
            partitions[main].system_dimensions,
            partitions[main].auto_dimensions,
        ];
        // A system of this thread that stopped with a panic can leave reads in the log of a geometry with no cache.
        let _ = crate::construct::geometry::take_frustum_reads();
        // The same for the writes of the Newton solvers into the solve statuses.
        solve_statuses::discard_pending();
        Self {
            globals: Globals::new(linear, size),
            g_nodes: Arena::new(),
            geometries: Arena::new(),
            d_nodes: Arena::new(),
            bonds: Arena::new(),
            g_lists,
            d_lists,
            bond_lists: Arena::new(),
            owner: [main_lists.0, main_lists.1, main_lists.2]
                .into_iter()
                .map(|l| (l, main))
                .collect(),
            partitions,
            main,
            partition_list: vec![main],
            ds_app: dcm_types::AppPtr::NULL,
            last_result: dcm_types::enums::EvaluationType::NotEval,
            re_evaluate_checker: None,
            changes_marked: false,
            manager_changed: [0, 0],
            changed_counter: None,
            partition_shuffle: list_ints::PartitionShuffle::default(),
            pgm_interface: None,
            pgm: crate::pgm::Pgm::default(),
            dependee_solvers: Arena::default(),
            rigidity: None,
            repartition: Vec::new(),
            cache_optimiser: None,
            app: crate::frustum_adapter::AppFrustum::new(app),
            solve_iteration: 0,
            r_nodes: Arena::new(),
            f_nodes: Arena::new(),
            r_lists: Arena::new(),
            radius_bonds: Arena::new(),
            radius_bond_lists: Arena::new(),
            d_owner: main_dimensions.into_iter().map(|l| (l, main)).collect(),
            partitioned: true,
            depths_from_driving: true,
            g2_owner: main,
            dynamic_checker: None,
            trial_rows: 0,
            flagged_parents: None,
            split_reducible_calls: 0,
            e_nodes: Arena::new(),
            e_lists: Arena::new(),
            dimension_variables: std::collections::HashMap::new(),
            chain_variables: std::collections::HashMap::new(),
            patterned: std::collections::HashMap::new(),
            external_equal: std::collections::HashMap::new(),
            e_owner: std::collections::HashMap::new(),
            minimum_d_nodes: std::collections::HashSet::new(),
            split_nodes: split_off::SplitNodes::default(),
            patterned_2d: std::collections::HashMap::new(),
            equal_relative_transforms: std::collections::HashMap::new(),
            arc_lengths: std::collections::HashMap::new(),
            curve_length_solve: curve_length::SolveObjects::default(),
            labels: std::collections::HashMap::new(),
            p_labels: std::collections::HashMap::new(),
            p_nodes: p_node::PNodes::default(),
            type_classes: type_classes::TypeClasses::default(),
            dos_status: enquiries::DOS_UNKNOWN,
            symmetric_equal_radii: std::collections::HashMap::new(),
            post_solve_outcome: None,
            midpoint_symmetries: std::collections::HashMap::new(),
            symmetric_midpoints: std::collections::HashMap::new(),
            second_jiggle_starts_set: false,
            no_satisfied_check: std::collections::HashSet::new(),
            satisfied_cache: std::collections::HashMap::new(),
            set_lists: std::collections::HashMap::new(),
            master_statuses: solve_statuses::SolveStatuses::default(),
            signature: solve_statuses::AchievedSignature::default(),
            node_handles: std::collections::HashMap::new(),
            ctf_saved: Vec::new(),
            ctf_occ: None,
        }
    }
}

impl<F> System<F> {
    /// Return the geometry of a g node: the `DCM2_geometry` at g node +208. O(1).
    ///
    /// # Panics
    ///
    /// If the id of the g node is stale.
    #[must_use]
    pub fn geometry(&self, g: Id<GNode>) -> &Geometry {
        &self.geometries[self.g_nodes[g].geometry]
    }

    /// Return the geometry of a g node for a change: the `DCM2_geometry` at g node +208. O(1).
    ///
    /// # Panics
    ///
    /// If the id of the g node is stale.
    #[must_use]
    pub fn geometry_mut(&mut self, g: Id<GNode>) -> &mut Geometry {
        &mut self.geometries[self.g_nodes[g].geometry]
    }

    /// Return the cached value that the geometry of a g node reads: [`cached_value_of`] on its geometry. O(k) in the
    /// copies between the geometry and its original.
    ///
    /// # Panics
    ///
    /// If the id of the g node is stale.
    #[must_use]
    pub fn cached_value(&self, g: Id<GNode>) -> Option<GeometryValue> {
        cached_value_of(&self.geometries, self.g_nodes[g].geometry)
    }

    /// Return the result of slot 6 of the geometry of a g node (`internal`). A `DCM2_copy_geometry` gives the
    /// result of its original (0x5b06f0). A different geometry gives the test `+32 == 0`
    /// ([`Geometry::internal_word`]), which is `false` for a geometry of the PGM interface. O(k) in the copies.
    #[must_use]
    pub fn geometry_internal(&self, g: Id<GNode>) -> bool {
        let mut id = self.g_nodes[g].geometry;
        while let Some(original) = self.geometries[id].original {
            id = original;
        }
        self.geometries[id].internal_word()
    }

    /// Return the result of `system(false)` (g node slot 55): `true` for a split child, because
    /// `DCM2_radius_g_node::system` (0x35c7b0) gives 1, and `DCM2_g_node::system` (0x5e4610) gives 1 for a node with a
    /// split child data (+112) (the children of `split_off`). Else slot 6 of the geometry
    /// ([`Self::geometry_internal`]).
    #[must_use]
    pub fn system_node(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].original.is_some() || self.split_nodes.parent.contains_key(&g) || self.geometry_internal(g)
    }

    /// Put a new geometry into the arena, and make a g node that holds it: the full g node constructor (0x5e4ee0)
    /// with a new `DCM2_geometry`. Return the id of the node. The node is in no list. O(1) amortized.
    ///
    /// Each g node with its own geometry comes from this function. The erase of the node frees the geometry (refer
    /// to `erase_all`).
    pub(crate) fn insert_g_node(&mut self, geometry: Geometry, bonds: Id<NodeList<Bond>>) -> Id<GNode> {
        let kind = geometry.kind;
        let id = self.geometries.insert(geometry);
        let g = self.g_nodes.insert(GNode::new(id, kind, bonds));
        self.take_handle(delete::g_handle(g));
        g
    }

    /// Put a new geometry into the arena, and make a temporary g node that holds it with no handle: the port holds a
    /// `DCM2_copy_geometry` of the original (a geometry with no s node, thus no `DCM2_io_handled`) in such a node. The
    /// caller erases the node before it returns. O(1) amortized.
    pub(crate) fn insert_temporary_g_node(&mut self, geometry: Geometry, bonds: Id<NodeList<Bond>>) -> Id<GNode> {
        let kind = geometry.kind;
        let id = self.geometries.insert(geometry);
        self.g_nodes.insert(GNode::new(id, kind, bonds))
    }

    /// Give the new s node `node` the next handle: `DCM2_io_handled::DCM2_io_handled` (0x663950) in the constructor of
    /// `DCM2_s_node` (0x9d6c40). Each constructor of a g, d, r, e, or p node calls it. O(1).
    pub(crate) fn take_handle(&mut self, node: dcm_types::handles::AnyNode) {
        let handle = self.globals.handle_counter;
        self.globals.handle_counter = handle.wrapping_add(1);
        self.node_handles.insert(node, handle);
    }

    /// Take the handle of an object that is a `DCM2_io_handled` but not an s node: the equal handlers of
    /// `DCM2_d_node::make_equal` (0x405250, the constructors 0x46f000, 0x46f120, and 0x470130) and the interpolation
    /// conditions (`DCM2_ic_node`, 0x61fe70). No writer reads their handles, but the next s node gets a later handle.
    /// O(1).
    pub(crate) fn skip_handle(&mut self) {
        self.globals.handle_counter = self.globals.handle_counter.wrapping_add(1);
    }
}

/// Return the cached value that the geometry `id` reads. A `DCM2_copy_geometry` has no cache: its value readers
/// read the original with no transform (0x5b7480, 0x5b8a20, 0x5b7520), thus the result is the cached value of the
/// first geometry in the chain that is not a copy. O(k) in the copies.
///
/// # Panics
///
/// If an id in the chain is stale.
#[must_use]
pub fn cached_value_of(geometries: &Arena<Geometry>, mut id: Id<Geometry>) -> Option<GeometryValue> {
    while let Some(original) = geometries[id].original {
        id = original;
    }
    geometries[id].cached
}

#[cfg(test)]
mod tests {
    use super::*;
    use test_app::TestApp;

    #[test]
    fn a_new_system_has_an_empty_main_partition_and_no_callbacks() {
        let system = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = &system.partitions[system.main];
        assert!(system.g_lists[main.unknown].is_empty());
        assert!(system.d_lists[main.dimensions].is_empty());
        assert_eq!(system.globals.requested, None);
        assert!(system.app.take_log().is_empty());
    }

    #[test]
    fn a_copy_reads_the_value_and_the_internal_flag_of_its_original() {
        use crate::model::kinds::GeometryKind;
        use d3u::geom::Vec2;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let bonds = s.bond_lists.insert(NodeList::new());
        let parent = s.insert_g_node(
            Geometry::new(GeometryKind::CIRCLE, dcm_types::AppPtr::from_addr(7), true),
            bonds,
        );
        s.geometry_mut(parent).slots.slots[2].offset_1 = 0.5;
        let id = s.g_nodes[parent].geometry;
        let copy = Geometry::copy_of(s.geometry(parent), id);
        // `base_copy` copies the slots and the application pointer. The copy has no frustum and no cache.
        assert_eq!(
            (copy.slots.slots[2].offset_1, copy.app, copy.internal),
            (0.5, s.geometry(parent).app, true)
        );
        assert_eq!((copy.cached, copy.original), (None, Some(id)));
        let bonds = s.bond_lists.insert(NodeList::new());
        let child = s.insert_g_node(copy, bonds);
        s.g_nodes[child].original = Some(parent);
        // A refresh of the parent after the split: the child reads the new value.
        let value = GeometryValue::Circle {
            centre: Vec2::new(1.0, 2.0),
            radius: 3.0,
        };
        s.geometry_mut(parent).cached = Some(value);
        assert_eq!(s.cached_value(child), Some(value));
        // Slot 6 of the copy gives the result of the original. Slot 55 of the child is always true.
        assert!(!s.geometry_internal(child));
        assert!(s.system_node(child) && !s.system_node(parent));
    }
}
