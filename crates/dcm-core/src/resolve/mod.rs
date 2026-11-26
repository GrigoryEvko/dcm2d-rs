//! The resolve stage: it makes the plan of a partition.
//!
//! Units: `strip*`, `prune*`, `dof_*`, `fixed*`, `rigid`, `rig_*`, `equiv_*`, `sym*`, `patt*`, `foa*`,
//! `subdiag*`, `pre_*`, `res_*`, `split*`, `star_dn`, `diamond`, `u_and_r`.
//!
//! `DCM2_idimension_system::resolve_geometries` (0x64f210) runs these steps (notes section 29):
//!
//! 1. `prepare_for_resolve` (0x64eaf0): `process_simple_dependence_constraints`,
//!    `pre_process_constraints`, `pre_resolve`, `replace_2d_patterns`, `prune_overconstrained`,
//!    `set_depths`, `count_constraints`, and the chain finder, in this order (notes section 31.2).
//! 2. `resolve_more` (0x64a0a0): the immediate, level-0, level-1, and undesirable nodes, then
//!    `subdiagram_decomposition` and `seek_numerical` (notes section 32).
//! 3. `unfix_and_resolve` (0xb42550, unit `u_and_r`): it releases the artificially fixed nodes and
//!    the spline freedoms, resolves again, and then handles the dragged nodes.
//! 4. `end_of_resolve` (0x637e30) and `update_degree_of_singularity`.
//!
//! The modules:
//!
//! - [`s_index`]: the s index of a construction
//! - [`bias`]: the resolve bias of a geometry
//! - [`level1`]: the heap object and the order of the level-1 nodes
//! - [`rank`]: the last tie break of that order.

pub mod bias;
pub mod level1;
pub mod order;
pub mod rank;
pub mod s_index;

pub use bias::{BiasKind, ResolveBias};
pub use level1::{Level1Context, Level1Entry, Level1Nodes, level_1_sort_criterion};
pub use s_index::{SIndex, SIndexCase};
