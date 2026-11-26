//! The solver core of the 2D DCM library.
//!
//! # Why one crate
//!
//! The direct call graph of the original has almost no cycle between functions: its largest strongly
//! connected component has 16 functions. But the graph has cycles between classes. If you group the
//! functions by class, one component has 617 classes. After the removal of the 25 largest classes,
//! a component of 161 classes stays. A Rust type keeps its methods in its own crate, thus the core is one crate.
//! A cycle between these modules is permitted. A cycle between crates is not permitted.
//!
//! Measured with Tarjan on `dcu2d_functions.json`: the direct calls, the tail jumps, and the calls
//! through PLT stubs, 69,655 edges. The virtual calls are not in these numbers.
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
//! The sequence of the stages is not the sequence of the dependencies. The resolve stage uses a part
//! of the numeric module: `seek_numerical` (0x648f90) makes a `DCM2_subdiagram` and calls its
//! `resolvable` and `resolve` functions. But the direct calls from `resolve_more` (0x64a0a0) reach
//! 2,193 functions, and `DCM2_subdiagram::compute` and `solve_numerically` are not in them.
//! The direct calls from `DCM2_subdiagram::compute` reach 1,727 functions, and `resolve_more` is not in them.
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
/// `DCM2_subdiagram::compute(bool, bool, bool, bool)`. The resolve stage makes these nodes in
/// `DCM2_idimension_system::seek_numerical` (0x648f90).
///
/// # The solver
///
/// The solver is Newton-Raphson with limits on the step. No Levenberg-Marquardt and no dogleg method occur.
///
/// - The loop is `DCM2_subdiagram::solve_numerically` (0x75fe60). `DCM2_subdiagram_nr::build` (0xad74a0)
///   selects one of three classes: `DCM2_subdiagram_nr`, `DCM2_subdiagram_nr_simplex` for inequalities,
///   and `DCM2_subdiagram_nr_old_inequalities`.
/// - The linear step solves `J x = -r`. A square system uses LU. A system that is not square uses
///   `x = J^T (J J^T)^-1 (-r)`. If `J` has fewer rows than columns, this is the step with the
///   minimum norm. Refer to `dcm_matrix::select_path`.
/// - `take_valid_step` (0xad2d20) scales the step so that no unknown goes past its limit.
///   `take_step_that_improves_solution` (0xad24b0) halves the step until the sum of the squared residuals decreases.
/// - If the linear solve fails, `degenerate_linear_solve` (0xad6d50) uses a truncated singular value
///   decomposition, a maximum of 7 times.
/// - A node with a minimum value uses `DCM2_subdiagram::minimise` (0x6f3730). The names `form_l2_lhs`
///   and `form_l2_rhs` suggest a Lagrange system (interpretation).
/// - The solving mode (`DCM_MINIMUM_MOVE_SOLVE` and the other modes) has no known reader in the Newton loop.
///   `DCM2_idimension_system::set_solving_mode` (0x635b40) changes the resolve stage and `use_best_code`.
///
/// # The equations
///
/// Each row is a `DCM2_matrix_row`. Slot 38 writes the residual and slot 35 writes the analytic derivatives.
/// The residual is the measured value minus the target. The solver wraps an angle residual into `[-PI, PI]`.
/// A row is solved if `|r| <= tol` (`DCM2_matrix_row::solved`, 0x6cf380). Finite differences occur only in
/// the debug check `check_derivatives` (option 1000530).
///
/// # The unknowns
///
/// Each unknown is an increment of the position of a geometry (`DCM2_gm_canonical_modify`, 0x5c5d90).
/// `DCM2_numeric_g` (0x74d4d0 to 0x74d770) gives the components. A point has `dx, dy`. A line has a normal
/// offset and a rotation. A circle adds a radius to `dx, dy`. An ellipse has `dx, dy`, a rotation, and two radii.
/// Splines, parametric curves, conics, and sets have `dx, dy`, and a rotation. Scalable sets add one or two scales.
/// A rotation unknown is in length units: the angle times `S / (2 PI)`, with the model size `S`.
/// The internal type names of this list are an interpretation, because `DCM2_geometry_type` has only 10 known members.
///
/// # The limits
///
/// - 40 Newton iterations: `DCM2_subdiagram_nr::initialise_internal_data` (0xad66c0) stores the value 40.
///   The read of that value is not verified.
/// - 40 halvings of the step, 5 at iteration 5 (0xad24b0).
/// - The step limit of each unknown is `min(2 S, size)` (0xabd360).
/// - The linear tolerance comes from [`manager::Resolutions`]. Angle rows use the angular tolerance.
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
