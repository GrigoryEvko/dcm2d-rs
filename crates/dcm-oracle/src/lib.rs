//! The test oracle: run the original `libdcu2d.so` and record what it does.
//!
//! This crate is for tests only. No crate of the library depends on it. It has these parts:
//!
//! - **The recording application** ([`frustum`], [`model`], [`runner`]): a model of points, lines,
//!   circles, and dimensions, and a callback table that records each callback with its arguments and
//!   results. [`Runner::run`] plays a [`Scenario`] through the C functions of a library and gives a
//!   [`Log`].
//! - **The comparison** ([`compare`]): [`first_difference`] finds the first entry that is different in
//!   two logs, and gives the distance in units in the last place of a `double`.
//! - **The internal functions** ([`internal`]): typed wrappers for local functions of the original,
//!   found through its `.symtab`, for property tests against the crates of this project.
//!
//! [`acquire`] opens the original one time in a process and gives one test at a time access to it.
//! The original uses the Intel runtime libraries (`libimf`, `libsvml`, `libirng`, and `libintlc`). The loader
//! opens them by their full paths, thus `LD_LIBRARY_PATH` is not necessary. Refer to
//! [`LIBRARY_VARIABLE`], [`RUNTIME_VARIABLE`], and [`MATHS_VARIABLE`] for the paths and the options.
//!
//! The runner gets a library only through a [`DcmApi`]. To play a scenario on `libdcm_capi.so`, open it
//! with [`Library::open`], load its table with [`DcmApi::load`], and give the table to [`Runner::new`].
//! [`DcmApi::load_cpp`] makes the table from the C++ methods of `dimension_system` (refer to [`cpp`]).
//! The directory `scenarios` holds the scenario files, and the directory `records` holds their logs on
//! the original.

#![warn(clippy::missing_docs_in_private_items)]

pub mod api;
pub mod calls;
pub mod compare;
pub mod cpp;
pub mod curves;
pub mod elf;
pub mod floors;
pub mod frustum;
pub mod generate;
pub mod internal;
pub mod journal;
pub mod journal_import;
pub mod known;
pub mod known_state;
pub mod lists;
pub mod loader;
pub mod log;
pub mod matrix;
pub mod measure;
pub mod model;
pub mod parametric;
pub mod pgm;
pub mod port;
pub mod probe;
pub mod runner;
pub mod scenario;
pub mod scenario_list;
pub mod spec;
pub mod state;
pub mod transform;

pub use api::DcmApi;
pub use compare::{Difference, first_difference};
pub use internal::Internals;
pub use loader::{
    Error, LIBRARY_VARIABLE, Library, MATHS_VARIABLE, MathsBinding, Oracle, Original, Paths, RUNTIME_VARIABLE, acquire,
};
pub use log::{Entry, F64, Log, Value, ulp_distance};
pub use runner::{Hook, Runner};
pub use scenario::Scenario;
