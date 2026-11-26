//! The solver core of the 2D DCM library.
//!
//! # Why one crate
//!
//! The direct call graph of the original has almost no cycle between functions: its largest strongly
//! connected component has 16 functions. But the graph has cycles between classes. If you group the
//! functions by class, one component has 617 classes. After the removal of the 25 largest classes,
//! a component of 161 classes stays. A Rust type keeps its methods in its own crate, thus the core is one crate.
//! A cycle between these modules is permitted. A cycle between crates is not permitted.
//!
//! Measured with Tarjan on `dcu2d_functions.json`: the direct calls, the tail jumps, and the calls
//! through PLT stubs, 69,655 edges. The virtual calls are not in these numbers.
//!
//! # Exactness
//!
//! The core copies the order of the floating-point operations of the original, and the oracle compares the
//! results bit for bit. Two rules give the limits:
//!
//! - Each branch that a NaN takes is the branch of the original. The disassembly decides: `comisd` with `jbe` or
//!   `jb` is taken for a NaN, thus the code uses [`branch::jbe`] and [`branch::jb`] there.
//! - The sign and the payload of a NaN result are not copied. Rust does not specify them (RFC 3514), and LLVM
//!   changes them, for example when it folds `a + (-b)` into `a - b`. Thus a NaN result of the port is a NaN, but
//!   its bits can differ. The oracle compares all NaN values as equal, unless `DCM_ORACLE_STRICT_NAN=1`.
//!
//! # The pipeline
//!
//! The modules follow the sequence of an evaluation:
//!
//! 1. [`manager`] divides the model into partitions and runs one command for each partition.
//! 2. [`partition`] runs the stages of one partition in a fixed sequence.
//! 3. [`resolve`] makes the plan: an ordered list of nodes.
//! 4. [`compute`] executes the plan, node by node.
//! 5. [`numeric`] solves the nodes that the plan cannot construct directly.
//!
//! [`model`], [`geometry`], [`features`], and [`frustum_adapter`] give the data and the services of these stages.
//! The sequence of the stages is not the sequence of the dependencies. The resolve stage uses a part
//! of the numeric module: `seek_numerical` (0x648f90) makes a `DCM2_subdiagram` and calls its
//! `resolvable` and `resolve` functions. But the direct calls from `resolve_more` (0x64a0a0) reach
//! 2,193 functions, and `DCM2_subdiagram::compute` and `solve_numerically` are not in them.
//! The direct calls from `DCM2_subdiagram::compute` reach 1,727 functions, and `resolve_more` is not in them.
//! Virtual calls connect the stages: `DCM2_g_node::compute` is slot 185 of the vtable.

pub mod branch;
pub mod compute;
pub mod construct;
pub mod manager;
pub mod measure;
pub mod model;
pub mod numeric;
pub mod options;
pub mod partition;
pub mod resolve;
pub mod system;

/// The geometry of each curve type: `circ_*`, `ell_*`, `conic_*`, `para*`, `spline_*`, `offsets`,
/// `trans*`, `arclength`, `curv_len`, `curve_length_solver`.
///
/// The core moves each geometry with `DCM2_transform_2d`: a rotation `(c, s)`, a translation,
/// two offsets of the internal freedoms, and a scale object (`DCM2_scale_trf_base`).
/// The scale object can be the identity, isotropic, or anisotropic.
pub mod geometry {}

/// The features above the solver: `autocon*`, `autodim`, `drag*`, `deduce`, `check`, `underdef`,
/// `unresolv`, `over_rigid`.
pub mod features {}

/// The adapter that calls the application frustum: `frus_app`, `frus_manager`, `frus_maths`.
pub mod frustum_adapter {}
