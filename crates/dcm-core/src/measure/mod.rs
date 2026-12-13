//! The measure layer: pure functions of the geometry and the constraint data.
//!
//! The original keeps these functions in the units `dimen`, `base_roots`, `dm_deriv`, and `mr_util`, apart
//! from the solver (notes sections 37 to 47). Each function takes geometry values, constraint data, and
//! roots, and gives a decision or a number.
//!
//! - [`allowed`]: the permitted geometries of each constraint type, and the number of equations
//! - [`roots`]: the circle roots, the line roots, and their half spaces
//! - [`residual`]: the targets, the measures, and the residuals of the constraint rows
//! - [`derivative`]: the analytic derivatives of the constraint rows
//! - [`dimension_points`]: the help vectors, the near points, and the dimension points of each pair of ends
//! - [`generate_dimensions`]: the pairs of help points of the dimensions between two geometries
//! - [`correct_points`]: the correction of the dimension points and `DCM2_dm_distance`
//! - [`curvature`]: the curvature, the radius of curvature, and the curvature derivative of a geometry
//! - [`m_1d`]: the one-dimensional measure `DCM2_m_1d` of `DCM2_dm_distance`
//! - [`help_point`]: the help object of a help point: a help vector, a help parameter, or none
//! - [`help_root`]: the measured circle root of a constraint with a help point
//! - [`geometries`]: the distance of a point to a geometry and the midpoint test
//! - [`parametric`]: the derivatives and the residuals of a parametric row.

pub mod allowed;
pub mod correct_points;
pub mod curvature;
pub mod derivative;
pub mod dimension_points;
pub mod generate_dimensions;
pub mod geometries;
pub mod help_point;
pub mod help_root;
pub mod m_1d;
pub mod parametric;
pub mod residual;
pub mod roots;
pub mod turning_point;
