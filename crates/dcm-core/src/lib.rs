//! The solver core of the 2D DCM library.
//!
//! # Why one crate
//!
//! The direct call graph of the original has almost no cycle between functions: its largest strongly
//! connected component has 9 functions (measured: Tarjan on `dcu2d_functions.json`, 25,877 functions).
//! But the graph has cycles between classes. If you group the functions by class, one component has
//! 605 classes. After the removal of the 25 largest classes, a component of 144 classes stays.
//! A Rust type keeps its methods in its own crate, thus the core is one crate.
//! A cycle between these modules is permitted. A cycle between crates is not permitted.
//!
//! # The pipeline
//!
//! The modules follow the sequence of an evaluation:
//!
//! 1. [`manager`] divides the model into partitions and runs one command for each partition.
//! 2. [`partition`] runs the stages of one partition in a fixed sequence.
//! 3. [`resolve`] makes the plan: an ordered list of nodes.
//! 4. [`compute`] executes the plan, node by node.
//! 5. [`numeric`] solves the nodes that the plan cannot construct directly.
//!
//! [`model`], [`geometry`], [`features`], and [`frustum_adapter`] give the data and the services of these stages.
//! The direct calls from `resolve_more` (0x64a0a0) reach 1,665 functions, but no `compute` function.
//! The direct calls from `DCM2_subdiagram::compute` reach 1,383 functions, but no resolve function.
//! Virtual calls connect the stages: `DCM2_g_node::compute` is slot 185 of the vtable.

pub mod compute;
pub mod manager;
pub mod partition;

/// The nodes and their data: `g_node`, `d_node`, `r_node`, `e_node`, `v_node`, `p_node`,
/// `h_node`, `f_node`, `t_node*`, `node`, `nodelist`, `set`, `set_util`, `dim_data`, `g_node_data`.
///
/// `DCM2_g_node` has 367 vtable slots. The same class is a geometry of the model and a node of the plan:
/// the resolve stage replaces a solved group of nodes with one new node, for example a `DCM2_resolved_set`.
pub mod model {}

/// The resolve stage: it makes the plan of a partition.
///
/// Units: `strip*`, `prune*`, `dof_*`, `fixed*`, `rigid`, `rig_*`, `equiv_*`, `sym*`, `patt*`, `foa*`,
/// `subdiag*`, `pre_*`, `res_*`, `split*`, `star_dn`, `diamond`, `u_and_r`.
///
/// `DCM2_idimension_system::resolve_geometries` (0x64f210) runs these steps:
///
/// 1. `prepare_for_resolve` (0x64eaf0): `pre_resolve`, `count_constraints`, `replace_2d_patterns`,
///    `prune_overconstrained`, `pre_process_constraints`, `process_simple_dependence_constraints`,
///    the chain finder, and the depths of the nodes.
/// 2. `resolve_more` (0x64a0a0): `resolve_best_level_1`, `subdiagram_decomposition`, and `seek_numerical`.
/// 3. `unfix_and_resolve` (0xb42550, unit `u_and_r`): it releases the artificially fixed nodes and
///    the drag freedoms, and resolves again.
/// 4. `end_of_resolve` (0x637e30) and `update_degree_of_singularity`.
pub mod resolve {}

/// The numerical solvers: `num_*`, `nr_solve`, `mr_*`, `dm_*`, `gm_*`, `sing_*`, `minimise`,
/// `lin_sys`, `step_handler`, `jiggle_misc`, `inc_eval`, `lc_solve`, `sub_solver*`.
///
/// The entry from the plan is `DCM2_numerical_g_node::compute` (0x35ed80), which calls
/// `DCM2_subdiagram::compute(bool, bool, bool, bool)`.
pub mod numeric {}

/// The geometry of each curve type: `circ_*`, `ell_*`, `conic_*`, `para*`, `spline_*`, `offsets`,
/// `trans*`, `arclength`, `curv_len`, `curve_length_solver`.
///
/// The core moves each geometry with `DCM2_transform_2d`: a rotation `(c, s)`, a translation,
/// two offsets of the internal freedoms, and a scale object (`DCM2_scale_trf_base`).
/// The scale object can be the identity, isotropic, or anisotropic.
pub mod geometry {}

/// The features above the solver: `autocon*`, `autodim`, `drag*`, `deduce`, `check`, `underdef`,
/// `unresolv`, `over_rigid`.
pub mod features {}

/// The adapter that calls the application frustum: `frus_app`, `frus_manager`, `frus_maths`.
pub mod frustum_adapter {}
