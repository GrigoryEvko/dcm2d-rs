//! The application interface: the callbacks that the application supplies.
//!
//! The original library calls the application through a table of 122 function pointers,
//! [`DCM_frustum_functions`]. The application registers the table with
//! `DCM_register_frustum_functions`. If a field is null, the library uses its default
//! function when it has one. [`FIELDS`] tells which fields have a default.
//!
//! This crate holds the parts of the frustum below the core: the table and its description.
//! The adapter that calls the table is in `dcm-core`, because the original library has that
//! adapter (`frus_app`, `frus_manager`, `frus_maths`) in its core cycle.

pub use dcm_types::ffi::{DCM_frustum_functions, DCM_maths_frustum_functions};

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
