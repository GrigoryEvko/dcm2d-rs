//! The constructions of the compute stage (notes sections 53 to 56, 102, and 105).
//!
//! A construction moves one geometry so that its bonds hold. The original keeps the data of each bond in a
//! `DCM2_bond_data`, and `DCM2_geometry_solver` selects the root function and the construction from the types and
//! the aliases of the bonds. A root function measures the configuration before the solve and stores a root. A
//! construction writes a transform and gives a [`TStatus`](crate::model::status::TStatus).
//!
//! - [`geometry`]: the geometry of a bond and its transformed reads
//! - [`bond`]: the bond data and its helpers
//! - [`points_lines`]: the root functions and the constructions of points and lines
//! - [`dispatch`]: the geometry solver for one and two bonds, and its tables
//! - [`driver`]: the drivers `compute()`, `compute(T)`, and `root()` of the geometry solver.
//! - [`s_index`]: the s index of the geometry solver and its singular vectors
//! - [`three_ended`]: the roots of one bond with a third end (the symmetries and the midpoint stars)
//! - [`circle_centre`]: the construction of a circle from a centre and one bond (`DCM2_t_c_cp_1d`)
//! - [`minimum`]: the construction of a point with a distance and a minimum distance (`DCM2_t_1d_1mind`)
//! - [`circle_three`]: the roots of a variable circle with three bonds (`variable_circle_root_from_three`)
//! - [`line_curve`]: the root of a line with a parametric partner (`DCM2_r_l_pa`)
//! - [`curve_pair`]: the root of a distance between two parametric curves (`DCM2_r_pa_pa`)
//! - [`line_intersection`]: the intersection of a line and a parametric curve (`DCM2_gm_intersection_point`)
//! - [`parametric`]: the evaluator of a parametric curve of the application, through its evaluation cache
//! - [`copy_parametric`]: the reads of the copy of a curve, through its original and the copy transform
//! - [`pattern_star`]: the constructions of the bonds of a pattern star, also with an angle (`DCM2_t_1gp_1a`)
//! - [`direction_point`]: the parameter of a curve with a given tangent direction (`DCM2_parametric_direction_point`)
//! - [`derivative_points`]: the two parameters of two curves with equal curvatures (`DCM2_parametric_curvature_points`)
//! - [`turning_bounds`]: the turning bounds of a help parameter on a curve (`DCM2_parametric_turning_bounds`)

pub mod bond;
pub mod circle_centre;
pub mod circle_three;
pub mod copy_parametric;
pub mod curve_pair;
pub mod derivative_points;
pub mod direction_point;
pub mod dispatch;
pub mod driver;
pub mod ellipse;
pub mod ellipse_near;
pub mod ellipse_scale;
pub mod geometry;
pub mod identical;
pub mod line_curve;
pub mod line_intersection;
pub mod midstar;
pub mod minimum;
pub mod non_rigid;
pub mod offset;
pub mod parametric;
pub mod parametric_bounds;
pub mod pattern_2d;
pub mod pattern_star;
pub mod points_lines;
pub mod relative_transform;
pub mod s_index;
pub mod scalably_rigid;
pub mod spline_root;
pub mod symmetry_star;
pub mod three_ended;
pub mod turning_bounds;
