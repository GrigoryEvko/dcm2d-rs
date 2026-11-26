//! The test oracle: run the original `libdcu2d.so` and record what it does.
//!
//! This crate is for tests only. No crate of the library depends on it.
//!
//! **The recording application** ([`frustum`], [`model`], [`runner`]) is a model of points, lines,
//! circles, and dimensions, and a callback table that records each callback with its arguments and
//! results. [`Runner::run`] plays a [`Scenario`] through the C functions of a library and gives a
//! [`Log`].
//!
//! [`acquire`] opens the original one time in a process and gives one test at a time access to it.
//! It needs the Intel runtime libraries (`libimf`, `libsvml`, `libirng`, and `libintlc`). The loader
//! opens them by their full paths, thus `LD_LIBRARY_PATH` is not necessary. Refer to
//! [`LIBRARY_VARIABLE`], [`RUNTIME_VARIABLE`], and [`MATHS_VARIABLE`] for the paths and the options.
//!
//! The runner gets a library only through a [`DcmApi`]. To play a scenario on `libdcm_capi.so`, open it
//! with [`Library::open`], load its table with [`DcmApi::load`], and give the table to [`Runner::new`].

pub mod api;
pub mod elf;
pub mod frustum;
pub mod loader;
pub mod log;
pub mod model;
pub mod runner;
pub mod scenario;
pub mod spec;

pub use api::DcmApi;
pub use loader::{
    Error, LIBRARY_VARIABLE, Library, MATHS_VARIABLE, MathsBinding, Oracle, Original, Paths, RUNTIME_VARIABLE, acquire,
};
pub use log::{Entry, F64, Log, Value, ulp_distance};
pub use runner::Runner;
pub use scenario::Scenario;
