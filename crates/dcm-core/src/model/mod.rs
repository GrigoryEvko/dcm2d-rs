//! The nodes and their data.
//!
//! The original units are `g_node`, `d_node`, `r_node`, `e_node`, `v_node`, `p_node`, `h_node`, `f_node`,
//! `t_node*`, `node`, `nodelist`, `set`, `set_util`, `dim_data`, and `g_node_data`.
//!
//! In the original, `DCM2_g_node` (367 vtable slots) is a geometry of the model and also a node of the
//! plan. Most entries of the plan are the original geometry nodes. The resolve stage makes only a few new
//! plan nodes, for example `DCM2_numerical_g_node` and `DCM2_part_od_sub_g_node` (notes section 87).
//!
//! This module gives the parts that all stages share:
//!
//! - [`arena`]: the storage of the nodes, with ids that detect a stale node
//! - [`list`]: the circular node lists, with the insertion rules of the original
//! - [`heap`]: the binary heap of the original, with its exact sequence of swaps
//! - [`kinds`]: the internal geometry types and constraint types
//! - [`parametric`]: the evaluation cache, the discontinuity map, and the extensions of a parametric curve
//! - [`status`]: the internal node status and the construction status
//! - [`geometry`]: the values of the geometry that the application gives
//! - [`conic`]: the conic curve `DCM2_cc_curve` and its evaluator `DCM2_qc_bezier`
//! - [`transform`]: the internal transform and its scale objects
//! - [`view`]: the five transform slots of a geometry and the apply-transforms state
//! - [`dimension`]: the data of a constraint: its value, sign, roots, and flags
//! - [`scalar_freedom`]: the value and the five transforms of a scalar freedom
//! - [`vector_freedom`]: the same for each component of a vector freedom.
//!
//! The six public node kinds are [`dcm_types::handles::AnyNode`].

pub mod arena;
pub mod conic;
pub mod dimension;
pub mod geometry;
pub mod heap;
pub mod help_parameter;
pub mod help_vector;
pub mod kinds;
pub mod list;
pub mod parametric;
pub mod scalar_freedom;
pub mod spline;
pub mod status;
pub mod transform;
pub mod vector_freedom;
pub mod view;

pub use arena::{Arena, Id};
pub use geometry::GeometryValue;
pub use heap::{Heap, HeapItem};
pub use kinds::{ConstraintKind, GeometryKind};
pub use list::{Linked, Links, NodeList};
pub use status::{NodeStatus, TStatus};
