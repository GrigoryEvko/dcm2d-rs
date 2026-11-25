//! The utility layer of the 2D DCM library.
//!
//! The original library has this layer in the units `ug_*` (plane geometry), `uf_*` (functions of
//! one variable), `uu_*` (journal, files, timers, k-d tree), and `utility_*` (Brent, line search,
//! random numbers). The core calls this layer, and this layer does not call the core.
//!
//! Only names divide `D3U_*` from `DCubed::dcm2::utility`, thus one crate holds the two.
//! The crate has no dependency on the other crates of the workspace.

pub mod geom;
