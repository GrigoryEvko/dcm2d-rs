//! The Rust interface of the 2D DCM library.
//!
//! The original library has the class `dimension_system` with 127 method names (192 symbols in
//! `spec/methods.json`). This crate gives the same operations with typed handles in place of
//! raw node pointers. The project copies the behaviour of one version: 78.3.0, the version that
//! COMSOL 6.4 uses.
//!
//! - [`DimensionSystem`]: the operations that the first solves and COMSOL need
//! - [`Resolution`]: the two values of the constructor
//! - [`handles`]: the typed node handles and the facts about the node model of the original.

mod resolution;
mod system;

pub use dcm_types::UnknownValue;
pub use dcm_types::enums;
pub use dcm_types::handles::{self, AnyNode, DNode, ENode, GNode, PNode, RNode, VNode};
pub use resolution::Resolution;
pub use system::{DimensionSystem, SUPPORTED_BEHAVIOUR_VERSION};
