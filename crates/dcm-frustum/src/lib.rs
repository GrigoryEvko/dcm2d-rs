//! The application interface: the callbacks that the application supplies.
//!
//! The original library calls the application through a table of 122 function pointers,
//! [`DCM_frustum_functions`]. The application registers the table with
//! `DCM_register_frustum_functions`. If a field is null, the library uses its default
//! function when it has one. [`FIELDS`] tells which fields have a default.
//!
//! Facts about the registration (Linux 78.3.0, measured):
//!
//! - `DCM2_application_frustum::set_default_frustum` (0x550de0) puts a default into each null
//!   field that has one: 69 `default_*` functions for 70 fields (two fields share
//!   `default_half_space`), and `singlethread_run_multiple_tasks` (0x5410e0) for
//!   `run_multiple_tasks`. It returns the number of null fields of the other 51 fields.
//! - `dimension_system::register_frustum_functions` (0x3b16a0) ignores that number. Thus no
//!   field is mandatory at registration. A field is necessary only when the model makes the
//!   library call it.
//! - `enquire_functions` (0x552da0) gives null for a field that holds a default.
//!
//! This crate holds the parts of the frustum below the core: the table, its description, the
//! jobs of the callbacks ([`groups`]), and the Rust traits of the first solve ([`app`]).
//! The adapter that calls the table is in `dcm-core`. That adapter also holds the internal
//! frustum interface of the original (`DCM2_base_frustum`, 133 virtual slots): five of its
//! methods take core types (`DCM2_geometry`, `DCM2_dimension_data`, `DCM2_transform_2d`), and
//! its decorators (output blocker, call checker) change at run time.

pub use dcm_types::ffi::{DCM_frustum_functions, DCM_maths_frustum_functions};

pub mod app;
pub mod automatic;
pub mod groups;

#[path = "generated/fields.rs"]
mod fields;

pub use fields::FIELDS;

/// The strength of the source of a callback type.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Basis {
    /// A mangled C++ name gives the type. The mangled name gives the order of the arguments.
    MangledName,
    /// The decompiler gives the type, and the machine code gives the order of the arguments.
    Decompiler,
}

/// The description of one field of [`DCM_frustum_functions`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Field {
    /// The name of the field, without the `DCM_` prefix
    pub name: &'static str,
    /// The byte offset in the table
    pub offset: usize,
    /// The name of the default function of the library, if it has one
    pub default: Option<&'static str>,
    /// The source of the argument types
    pub params: Basis,
    /// True if only the decompiler gives the return type
    pub weak_return: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fields_agree_with_the_table() {
        assert_eq!(FIELDS.len() * 8, size_of::<DCM_frustum_functions>());
        for (n, field) in FIELDS.iter().enumerate() {
            assert_eq!(field.offset, 8 * n, "field {}", field.name);
        }
        let mut names: Vec<_> = FIELDS.iter().map(|f| f.name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), FIELDS.len());
    }

    #[test]
    fn empty_table_has_no_function() {
        let table = DCM_frustum_functions::default();
        assert!(table.g_identify.is_none());
    }
}
