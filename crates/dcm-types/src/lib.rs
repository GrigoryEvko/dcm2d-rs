//! The types of the interface of the 2D DCM library.
//!
//! This crate has four parts:
//!
//! - [`ffi`]: the types of the C interface, with the names, sizes, and values of the original library
//! - [`enums`]: Rust enums for the same values, with a conversion that can fail
//! - [`handles`]: the typed identifiers of the nodes in the Rust interface
//! - [`AppPtr`]: the application pointer that the Rust interface and the callbacks share.
//!
//! The command `cargo xtask gen` makes the files in `src/generated` from `spec/*.json`.
//! Do not edit these files. Each item in them tells the source of its type in its documentation.
#![no_std]

use core::fmt;

mod app;
#[path = "generated/enums.rs"]
pub mod enums;
#[path = "generated/ffi.rs"]
pub mod ffi;
pub mod handles;
#[path = "generated/texts.rs"]
pub mod texts;

pub use app::AppPtr;

/// A C value that is not a known member of its enum.
///
/// The members of each enum come from the `enum_to_string` function of the original library.
/// That function can omit members, thus a value from C can be correct but unknown.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct UnknownValue {
    /// The C name of the enum
    pub type_name: &'static str,
    /// The value that has no known member
    pub value: i32,
}

impl fmt::Display for UnknownValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} has no known member with the value {}",
            self.type_name, self.value
        )
    }
}

impl core::error::Error for UnknownValue {}
