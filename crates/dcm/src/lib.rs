//! The Rust interface of the 2D DCM library.
//!
//! The original library has the class `dimension_system` with 127 method names (192 symbols in
//! `spec/methods.json`). This crate will give the same operations with typed handles in place of
//! raw node pointers. The project copies the behaviour of one version: 78.3.0, the version that
//! COMSOL 6.4 uses.

pub use dcm_types::UnknownValue;
pub use dcm_types::enums;
pub use dcm_types::handles::{DNode, ENode, GNode, PNode, RNode, VNode};
