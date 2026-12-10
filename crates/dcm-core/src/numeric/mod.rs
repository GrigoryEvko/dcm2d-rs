//! The numerical solvers: `num_*`, `nr_solve`, `mr_*`, `dm_*`, `gm_*`, `sing_*`, `minimise`,
//! `lin_sys`, `step_handler`, `jiggle_misc`, `inc_eval`, `lc_solve`, `sub_solver*`.
//!
//! The entry from the plan is `DCM2_numerical_g_node::compute` (0x35ed80), which calls
//! `DCM2_subdiagram::compute(bool, bool, bool, bool)`. The resolve stage makes these nodes in
//! `DCM2_idimension_system::seek_numerical` (0x648f90).
//!
//! # The parts of the port
//!
//! - [`params`]: `DCM2_sub_resolvability_parameters`, the seven bytes that `seek_numerical` gives to
//!   `DCM2_subdiagram::resolvable` (0xaca400).
//! - [`scales`]: the size S of a subdiagram (the end of `estimate_size`, 0xac2a30) and the derivative scales.
//! - `seek`: `seek_numerical` and the path of the backdoor `DCM2_set_all_numerical` in `resolve_more`.
//! - [`subdiagram`]: `DCM2_subdiagram` and the collection of its members (`collect_members`, 0xabdff0).
//! - `resolvable`: `DCM2_subdiagram::resolvable` (0xaca400) and its steps.
//! - [`node`]: the plan node `DCM2_numerical_g_node` (0x360200) and `DCM2_subdiagram::resolve` (0x75ea10).
//! - [`part_od`]: the plan node `DCM2_part_od_sub_g_node` (0x3605f0) of a partly over-defined subdiagram.
//! - [`newton`]: the class `DCM2_subdiagram_nr` of the node compute, `initialise_internal_data` (0xad66c0), and
//!   `initialise_accuracies` (0x75cae0).
//! - [`process`]: `DCM2_subdiagram::process_for_resolve` (0xac7e40), the unknowns and the matrix rows.
//! - `solve`: the start of `DCM2_subdiagram::solve_constraints` (0x765850), the tolerances a_lin and a_ang.
//! - [`last_chance`]: `DCM2_last_chance_subdiag` (0x676810) and its `execute` (0x67c830) up to the first
//!   `add_supports`.
//!
//! The oracle scenario `n3_angle_lines_numerical` sets the backdoor. Then the original gives each unknown node to
//! `seek_numerical`, and the test `tests/subdiagram.rs` of `dcm-oracle` reads the subdiagram of the original.
//!
//! # The solver
//!
//! The solver is Newton-Raphson with limits on the step. No Levenberg-Marquardt and no dogleg method occur.
//!
//! - The loop is `DCM2_subdiagram::solve_numerically` (0x75fe60). `DCM2_subdiagram_nr::build` (0xad74a0)
//!   selects one of three classes: `DCM2_subdiagram_nr`, `DCM2_subdiagram_nr_simplex` for inequalities,
//!   and `DCM2_subdiagram_nr_old_inequalities`.
//! - The linear step solves `J x = -r`. A square system uses LU. A system that is not square uses
//!   `x = J^T (J J^T)^-1 (-r)`. If `J` has fewer rows than columns, this is the step with the
//!   minimum norm. Refer to `dcm_matrix::select_path`.
//! - `take_valid_step` (0xad2d20) scales the step so that no unknown goes past its limit.
//!   `take_step_that_improves_solution` (0xad24b0) halves the step until the sum of the squared residuals decreases.
//! - If the linear solve fails, `degenerate_linear_solve` (0xad6d50) uses a truncated singular value
//!   decomposition, a maximum of 7 times.
//! - A node with a minimum value uses `DCM2_subdiagram::minimise` (0x6f3730), a Lagrange-Newton method
//!   (notes section 69).
//! - The solving mode (`DCM_MINIMUM_MOVE_SOLVE` and the other modes) has no reader in the Newton loop.
//!   `DCM2_idimension_system::set_solving_mode` (0x635b40) changes the resolve stage and `use_best_code`,
//!   and `use_best_code` changes the angular tolerance (notes section 70.2).
//!
//! # The equations
//!
//! Each row is a `DCM2_matrix_row`. Slot 38 writes the residual and slot 35 writes the analytic derivatives.
//! The residual is the measured value minus the target. The solver wraps an angle residual into `[-PI, PI]`.
//! A row is solved if `|r| <= tol` (`DCM2_matrix_row::solved`, 0x6cf380). Finite differences occur only in
//! the debug check `check_derivatives` (option 1000530).
//!
//! # The unknowns
//!
//! Each unknown is an increment of the position of a geometry (`DCM2_gm_canonical_modify`, 0x5c5d90).
//! `DCM2_numeric_g` (0x74d4d0 to 0x74d770) gives the components. A point has `dx, dy`. A line has a normal
//! offset and a rotation. A circle adds a radius to `dx, dy`. An ellipse has `dx, dy`, a rotation, and two radii.
//! Splines, parametric curves, conics, and sets have `dx, dy`, and a rotation. Scalable sets add one or two scales.
//! A rotation unknown is in length units: the angle times `S / (2 PI)`. Here `S` is the size of the subdiagram
//! (refer to [`scales::subdiagram_size`]), not the model size.
//!
//! # The limits
//!
//! - 40 Newton iterations: `DCM2_subdiagram_nr::initialise_internal_data` (0xad66c0) stores the value 40,
//!   and `start_next_step` (0xad1710) compares the counter with it.
//! - 40 halvings of the step, 5 at iteration 5 (0xad24b0).
//! - The step limit of each unknown is `min(2 S', size)` (0xaacd70), with the model size `size`.
//! - Two tolerance levels: the loop aims for 10 epsilon times the size, and a result at the resolutions
//!   gives status 2 in place of 3 (notes section 62).

mod allow_fixed;
pub mod cache;
pub mod children;
pub mod components;
pub mod compute;
mod curve_length_relax;
pub mod curve_length_row;
mod dependence_derivative;
pub mod dependence_row;
mod end_tangent;
pub mod equal_curvature_row;
pub mod equal_derivative_row;
pub mod equal_vector_row;
pub mod equivalence;
pub mod fixed_hp;
pub(crate) mod freedoms;
pub mod homotopy;
pub mod identity;
pub mod ie_tracker;
mod inequality_brent;
pub mod inequality_row;
pub mod jiggle;
pub mod jiggled_collection;
pub mod last_chance;
pub mod midstar_row;
pub mod minimise;
pub mod newton;
pub mod node;
mod occurrences;
pub mod old_inequalities;
mod order;
pub mod order_angular;
mod overdefined;
pub mod parameter_bounds;
pub mod parameter_row;
mod parametric_derivative;
pub mod parametric_row;
pub mod params;
pub mod part_od;
pub mod pattern_rows;
pub mod pp_on_l;
pub mod pre_solve;
pub mod process;
mod prune;
mod rank;
mod regenerate;
pub mod regeneration_cache;
mod repeated_constraint;
mod resolvable;
pub mod row_lists;
pub mod scalable_freedoms;
pub mod scale_row;
pub mod scales;
pub mod scaling;
pub mod second_rows;
mod seek;
mod set_derivatives;
mod set_second_derivatives;
mod shared_angles;
pub mod simplex;
pub mod sing_tang_para_row;
pub mod singular_tangent;
pub mod singular_tangent_row;
pub mod singularity;
mod solve;
pub mod subdiagram;
pub mod sufficient_path;
pub mod symmetries;
pub mod symmetry_row;
pub mod trial_step;
mod well_defined;

pub use rank::RowDependence;

pub(crate) use freedoms::angular_freedoms;
