//! The solver core of the 2D DCM library.
//!
//! In the original library, the units of the core call each other in one cycle. The cycle has
//! 161 to 312 units: the number changes with the method that gives each function its unit.
//! The direct call graph gives no layers in the cycle, thus the core is one crate. Its modules
//! keep the unit families of the original.
//! A cycle between these modules is permitted. A cycle between crates is not permitted.
//!
//! Each module lists the unit families of the original library that it will hold.

/// The nodes and their data: `g_node`, `d_node`, `r_node`, `e_node`, `v_node`, `p_node`,
/// `h_node`, `f_node`, `t_node*`, `node`, `nodelist`, `set`, `set_util`, `dim_data`, `g_node_data`.
pub mod model {}

/// The internal dimension system and its caches: `manager`, `man_*`, `idim_sys`, `par_idim_sys`,
/// `globals`, `*_cache`, `update_cache_optimiser`, `model_changes`, `*_observers`.
pub mod manager {}

/// The analysis of the constraint graph: `strip*`, `prune*`, `dof_*`, `fixed*`, `rigid`, `rig_*`,
/// `equiv_*`, `sym*`, `patt*`, `foa*`, `subdiag*`, `pre_*`, `res_*`, `split*`, `star_dn`, `diamond`.
pub mod analysis {}

/// The numerical solvers: `num_*`, `nr_solve`, `mr_*`, `dm_*`, `gm_*`, `sing_*`, `minimise`,
/// `lin_sys`, `step_handler`, `jiggle_misc`, `inc_eval`, `lc_solve`, `sub_solver*`.
pub mod numeric {}

/// The geometry of each curve type: `circ_*`, `ell_*`, `conic_*`, `para*`, `spline_*`, `offsets`,
/// `trans*`, `arclength`, `curv_len`, `curve_length_solver`.
pub mod geometry {}

/// The features above the solver: `autocon*`, `autodim`, `drag*`, `deduce`, `check`, `underdef`,
/// `unresolv`, `over_rigid`.
pub mod features {}

/// The adapter that calls the application frustum: `frus_app`, `frus_manager`, `frus_maths`.
pub mod frustum_adapter {}
