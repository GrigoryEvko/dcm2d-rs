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
pub mod measure;
pub mod model;
pub mod partition;

/// The resolve stage: it makes the plan of a partition.
///
/// Units: `strip*`, `prune*`, `dof_*`, `fixed*`, `rigid`, `rig_*`, `equiv_*`, `sym*`, `patt*`, `foa*`,
/// `subdiag*`, `pre_*`, `res_*`, `split*`, `star_dn`, `diamond`, `u_and_r`.
///
/// `DCM2_idimension_system::resolve_geometries` (0x64f210) runs these steps (notes section 29):
///
/// 1. `prepare_for_resolve` (0x64eaf0): `process_simple_dependence_constraints`,
///    `pre_process_constraints`, `pre_resolve`, `replace_2d_patterns`, `prune_overconstrained`,
///    `set_depths`, `count_constraints`, and the chain finder, in this order (notes section 31.2).
/// 2. `resolve_more` (0x64a0a0): the immediate, level-0, level-1, and undesirable nodes, then
///    `subdiagram_decomposition` and `seek_numerical` (notes section 32).
/// 3. `unfix_and_resolve` (0xb42550, unit `u_and_r`): it releases the artificially fixed nodes and
///    the spline freedoms, resolves again, and then handles the dragged nodes.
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
/// - A node with a minimum value uses `DCM2_subdiagram::minimise` (0x6f3730), a Lagrange-Newton method
///   (notes section 69).
/// - The solving mode (`DCM_MINIMUM_MOVE_SOLVE` and the other modes) has no reader in the Newton loop.
///   `DCM2_idimension_system::set_solving_mode` (0x635b40) changes the resolve stage and `use_best_code`,
///   and `use_best_code` changes the angular tolerance (notes section 70.2).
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
/// A rotation unknown is in length units: the angle times `S / (2 PI)`. Here `S` is the bounding-box size
/// of the subdiagram (360 with the default resolutions), not the model size (notes section 61).
///
/// # The limits
///
/// - 40 Newton iterations: `DCM2_subdiagram_nr::initialise_internal_data` (0xad66c0) stores the value 40,
///   and `start_next_step` (0xad1710) compares the counter with it.
/// - 40 halvings of the step, 5 at iteration 5 (0xad24b0).
/// - The step limit of each unknown is `min(2 S', size)` (0xaacd70), with the model size `size`.
/// - Two tolerance levels: the loop aims for 10 epsilon times the size, and a result at the resolutions
///   gives status 2 in place of 3 (notes section 62).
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
