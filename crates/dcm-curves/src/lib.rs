//! Curves: B-spline curves and surfaces, conic curves, and polynomial roots.
//!
//! The original library has this layer in the units `bs_common`, `bs_curve`, `bs_surface`,
//! `cc_curve`, `qc_curve`, `roots`, `poly_34`, `discon_map`, and `spline_callout_descriptor`.
//! The call graph puts six of them in the lower layer. `poly_34` and `qc_curve` have no
//! attributed function, thus only their names put them here.
//!
//! The C interface sends a spline as `DCM_bs_data` and a conic as `DCM_conic_data`.
//! The layouts of these two structures are not recovered yet.
