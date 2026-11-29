//! Curves: B-spline curves, conic curves, and polynomial roots.
//!
//! The original library has this layer in these units (measured: names and addresses in `dcu2d_functions.json`):
//!
//! - `bs_common`: the basis functions of a B-spline, `DCM2_bs2_basis_funcs`, with rational support.
//! - `bs_curve`: `DCM2_bs2_curve`, with `evaluate` (0x2c80b0) and `transform` with a `double [3][3]`.
//!   The library has no knot insertion and no degree elevation. The unit `splinegn` of the core changes knots.
//! - `bs_surface`: no direct call from outside the unit goes to it. The virtual calls are not examined.
//! - `cc_curve`: `DCM2_cc_curve`, a conic as a rational Bezier curve. `evaluate` (0x2d36d0) gives a point
//!   and three derivatives.
//! - `qc_curve`: `DCM2_qc_bezier` and `DCM2_qc_base`. They have no symbol of their unit, thus only the
//!   addresses put them here.
//! - `poly_34`: `DCM2_solve_quadratic` (0x8591b0), `DCM2_solve_cubic` (0x8592f0), and
//!   `DCM2_solve_quartic` (0x859c70).
//!
//! The units `roots` and `base_roots` are not polynomial roots. `DCM2_roots` (0x948240) selects
//! between the alternative solutions of the constraint graph, thus these units are in `dcm-core`.
//!
//! Two functions of `D3U_geom_utils` take curve types: `conics_equal` (0xb5c420) and `splines_equal`
//! (0xb5c1c0). They put a cycle between the units of `d3u` and this crate. This crate must hold them.
//!
//! The C interface sends a spline as `DCM_bs_data` and a conic as `DCM_conic_data`. The journal
//! writers give the byte offsets of their fields, but not the types (`spec/types.json`, status
//! "partial"). Thus the two structures stay opaque in `dcm_types::ffi`.

pub mod poly_34;
