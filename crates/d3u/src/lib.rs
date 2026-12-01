//! The utility layer of the 2D DCM library.
//!
//! The original library has this layer in the units `ug_*` (plane geometry), `uf_*` (functions of
//! one variable), `uu_*` (journal, files, timers, k-d tree), and `utility_*` (Brent, line search,
//! random numbers). The core calls this layer, and this layer does not call the core.
//!
//! Only names divide `D3U_*` from `DCubed::dcm2::utility` and `DCubed::dcm2::common`, thus one crate
//! holds them. The namespaces hold infrastructure: containers, mutexes, the random number generator,
//! Brent, the line search, and heapsort (measured: the demangled names in `dcu2d_functions.json`).
//! The crate has no dependency on the other crates of the workspace.

pub mod geom;
pub mod journal;
pub mod maths;
pub mod random;
pub mod search;
pub mod sort;
