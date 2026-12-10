//! The scenario format: the model, the options, and the sequence of calls, as JSON.
//!
//! An example:
//!
//! ```json
//! {
//!   "name": "two_points",
//!   "geometry": [
//!     { "id": 1, "point": [0.0, 0.0] },
//!     { "id": 2, "point": [3.0, 4.0] }
//!   ],
//!   "dimensions": [
//!     { "id": 3, "type": "DCM_DISTANCE", "value": 10.0, "geometry": [1, 2] }
//!   ],
//!   "steps": [
//!     { "op": "add_all" },
//!     { "op": "fix", "id": 1 },
//!     { "op": "re_evaluate" },
//!     { "op": "snapshot" },
//!     { "op": "constraint_balance" }
//!   ]
//! }
//! ```
//!
//! Each id is a positive integer, and it is unique in the scenario. The id 0 is the dimension
//! system. An enum value is an integer or a member name from `spec/enums.json`.

use std::collections::BTreeMap;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::loader::Error;
use crate::spec;

/// An enum value: an integer, or the name of a member in `spec/enums.json`.
#[derive(Clone, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum EnumValue {
    /// The integer value
    Int(i64),
    /// The member name, for example `"DCM_DISTANCE"`
    Name(String),
}

impl EnumValue {
    /// Return the integer value. For a name, find it in the enum `enum_name`.
    ///
    /// # Errors
    ///
    /// If the enum has no member with the name.
    pub fn resolve(&self, enum_name: &str) -> Result<i64, Error> {
        match self {
            Self::Int(value) => Ok(*value),
            Self::Name(name) => spec::value_of(enum_name, name),
        }
    }

    /// Return the value as a C `int`.
    ///
    /// # Errors
    ///
    /// If the enum has no member with the name, or if the value is not in the range of a C `int`.
    pub fn resolve_int(&self, enum_name: &str) -> Result<i32, Error> {
        let value = self.resolve(enum_name)?;
        i32::try_from(value).map_err(|_| Error::new(format!("the value {value} of {enum_name} is not a C int")))
    }
}

/// The shape and the position of one geometry.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Shape {
    /// A point (x, y)
    Point([f64; 2]),
    /// A line through a point, with a unit direction
    Line {
        /// A point on the line
        point: [f64; 2],
        /// The unit direction
        direction: [f64; 2],
    },
    /// A circle
    Circle {
        /// The center
        center: [f64; 2],
        /// The radius
        radius: f64,
    },
    /// An ellipse (`DCM_ELLIPSE`, 3): `ellipse_center`, `ellipse_direction`, `ellipse_major_radius`, and
    /// `ellipse_minor_radius` give these values
    Ellipse {
        /// The center
        center: [f64; 2],
        /// The direction of the major axis
        direction: [f64; 2],
        /// The major radius
        major_radius: f64,
        /// The minor radius
        minor_radius: f64,
    },
    /// A B-spline (`DCM_SPLINE`, 5). `DCM_add_spline_g` adds it with a `DCM_bs_data` of these values
    Spline(SplineSpec),
    /// A parametric curve (`DCM_PARAMETRIC`, 4) that the callbacks of the application evaluate. `DCM_add_g` adds it
    Parametric(Box<crate::parametric::ParametricSpec>),
    /// An offset curve of a different curve of the scenario. `DCM_add_offset_g` adds it with the g node of the curve
    Offset(crate::parametric::OffsetSpec),
    /// A conic (the internal geometry type 6, which `DCM_g_type` does not name). `DCM_add_conic_g` adds it with a
    /// `DCM_conic_data` of these values
    Conic(ConicSpec),
    /// A set (`DCM_SCALABLE_SET`, `DCM_UNI_SCALABLE_SET`, `DCM_BI_SCALABLE_SET`, or `DCM_SET`). `DCM_add_g` adds it,
    /// and the step `call` of `DCM_move_to_set` puts a geometry into it
    Set(SetSpec),
    /// A size (`DCM_DISTANCE_SIZE`, 11) with its start value, which `size_start_value` gives. `size_transform` changes
    /// it
    Size(f64),
}

/// The data of a set geometry.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SetSpec {
    /// The `DCM_g_type` value that `g_identify` gives, for example `DCM_SCALABLE_SET`
    #[serde(rename = "type")]
    pub kind: EnumValue,
    /// The scale direction that `scale_direction` gives with `DCM_SCALING_DIRECTION_SPECIFIED`. With no direction, the
    /// callback gives the zero vector, as `default_scale_direction` (0x540e20) does
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<[f64; 2]>,
}

impl Shape {
    /// Return the values in this sequence: a point (x, y), a line (point, direction), a circle (center, radius), an
    /// ellipse (center, direction, major radius, minor radius), or the control points of a spline. O(n) in the
    /// control points.
    #[must_use]
    pub fn values(&self) -> Vec<f64> {
        match self {
            Self::Point(p) => p.to_vec(),
            Self::Line { point, direction } => vec![point[0], point[1], direction[0], direction[1]],
            Self::Circle { center, radius } => vec![center[0], center[1], *radius],
            Self::Ellipse {
                center,
                direction,
                major_radius,
                minor_radius,
            } => vec![
                center[0],
                center[1],
                direction[0],
                direction[1],
                *major_radius,
                *minor_radius,
            ],
            Self::Spline(spline) => spline.control_points.as_flattened().to_vec(),
            Self::Parametric(curve) => vec![curve.origin[0], curve.origin[1], curve.direction[0], curve.direction[1]],
            Self::Offset(offset) => vec![offset.distance],
            Self::Conic(conic) => conic.control_points.as_flattened().to_vec(),
            Self::Set(set) => set.direction.map(|d| d.to_vec()).unwrap_or_default(),
            Self::Size(value) => vec![*value],
        }
    }
}

/// The data of a conic: the fields of its `DCM_conic_data` (notes, section 8).
///
/// The runner computes the mask from the fields. Each conic gets TYPE, RIGIDITY, and CP_N (0x15), which
/// `DCM2_idim_sys_manager::add_conic_g` (0x68df80) needs. SHAPE (0x2) comes with `shape`, BEZIER_RHO (0x8) with
/// `rho`, CP_G_NODES (0x20) with `control_nodes`, and CP_VECTORS (0x40) with `control_points`.
///
/// The add accepts only three control points, and only one of the two control fields. A `DCM_CONIC_TYPE_BEZIER` or a
/// `DCM_CONIC_TYPE_FIXED_RHO_BEZIER` needs `rho`. A `DCM_CONIC_TYPE_FIXED_SHAPE_BEZIER` needs `shape`, and also `rho`
/// if the shape is not `DCM_CONIC_SHAPE_PARABOLA`.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConicSpec {
    /// The `DCM_conic_type` value. The default is `DCM_CONIC_TYPE_BEZIER`
    #[serde(rename = "type", default = "bezier_conic")]
    pub kind: EnumValue,
    /// The `DCM_conic_shape` value (SHAPE), for example `DCM_CONIC_SHAPE_ELLIPSE`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<EnumValue>,
    /// The `DCM_conic_rigidity` value. The default is `DCM_CONIC_RIGIDITY_RIGID`
    #[serde(default = "rigid_conic")]
    pub rigidity: EnumValue,
    /// The rho of the rational Bezier form (BEZIER_RHO)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rho: Option<f64>,
    /// The control points as vectors (CP_VECTORS). Give this field or `control_nodes`
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_points: Vec<[f64; 2]>,
    /// The control points as the ids of point geometries (CP_G_NODES). Each point must be in the system before the
    /// conic
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_nodes: Vec<u32>,
}

impl ConicSpec {
    /// Return the number of control points.
    #[must_use]
    pub fn control_count(&self) -> usize {
        self.control_points.len().max(self.control_nodes.len())
    }

    /// Return the `DCM_conic_data_mask` of the data. Refer to [`ConicSpec`].
    #[must_use]
    pub fn mask(&self) -> u32 {
        let mut mask = 0x15;
        for (field, bit) in [
            (self.shape.is_some(), 0x2),
            (self.rho.is_some(), 0x8),
            (!self.control_nodes.is_empty(), 0x20),
            (!self.control_points.is_empty(), 0x40),
        ] {
            if field {
                mask |= bit;
            }
        }
        mask
    }
}

/// The default of [`ConicSpec::kind`].
fn bezier_conic() -> EnumValue {
    EnumValue::Name("DCM_CONIC_TYPE_BEZIER".to_owned())
}

/// The default of [`ConicSpec::rigidity`].
fn rigid_conic() -> EnumValue {
    EnumValue::Name("DCM_CONIC_RIGIDITY_RIGID".to_owned())
}

/// The data of a B-spline: the fields of its `DCM_bs_data`.
///
/// The runner computes the mask from the fields:
///
/// - A spline of control points gets RIGIDITY, PERIODICITY, RATIONALITY, DEGREE, KNOT_VECTOR, and CP_N (0x1c7).
/// - An interpolating spline (with `interpolation`) gets RIGIDITY, PERIODICITY, RATIONALITY, and DEGREE (0x47). It
///   also gets [`INTERPOLATION_MASK`] (0x17e000), as COMSOL gives it for an `InterpolationCurve`. KNOT_VECTOR and
///   CP_N then come only with knots and control points.
/// - CP_G_NODES (0x200) comes with `control_nodes`, CP_VECTORS (0x400) with `control_points`, and CP_WEIGHTS
///   (0x800) with `weights`.
/// - DEPENDENCE (0x8) and PARAMETERISATION (0x20) come with their fields.
///
/// COMSOL gives 0x3c7 or 0xbc7 for a `CubicBezier` (notes, section 123.5).
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SplineSpec {
    /// The `DCM_bs_rigidity` value. The default is `DCM_BS_RIGIDITY_RIGID`
    #[serde(default = "rigid_spline")]
    pub rigidity: EnumValue,
    /// The `DCM_bs_periodicity`: true gives `DCM_BS_PERIODICITY_PER`
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub periodic: bool,
    /// The `DCM_bs_dependence` value (DEPENDENCE), for example `DCM_BS_DEPENDENCE_INTERP`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dependence: Option<EnumValue>,
    /// The `DCM_bs_parameterisation` value (PARAMETERISATION), for example `DCM_BS_PARAMETERISATION_CHORD_LENGTH`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parameterisation: Option<EnumValue>,
    /// The degree
    pub degree: i32,
    /// The knot vector: `cp_n + degree + 1` values for a spline of control points. A periodic spline has the same
    /// count, and its last `degree` control points repeat the first `degree`. An interpolating spline can have no
    /// knots
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub knots: Vec<f64>,
    /// The control points as vectors (CP_VECTORS). Give this field or `control_nodes`
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_points: Vec<[f64; 2]>,
    /// The control points as the ids of point geometries (CP_G_NODES), as COMSOL gives them. Each point must be in
    /// the system before the spline
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_nodes: Vec<u32>,
    /// The weights of a rational spline (CP_WEIGHTS and `DCM_BS_RATIONALITY_RAT`), one for each control point
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub weights: Vec<f64>,
    /// The interpolation conditions of an interpolating spline, in their sequence. `interp_n` is their number
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub interpolation: Vec<InterpolationSpec>,
    /// The end of the period of a periodic interpolating spline: the last of the interp_n + 1 values of
    /// INTERP_PARAMETERS. The original reads interp_n + 1 parameters for a periodic spline (`get_interp_parameters`,
    /// 0x99af00, and `check_data`, 0x989e40). With no value, the runner gives interp_n parameters
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub period_end: Option<f64>,
}

/// The mask bits of an interpolating spline that COMSOL gives: INTERP_N, INTERP_G_NODES, INTERP_V_NODES,
/// INTERP_VECTORS, INTERP_PARAMETERS, INTERP_TYPES, and INTERP_DURATIONS.
pub const INTERPOLATION_MASK: u32 = 0x17_e000;

impl SplineSpec {
    /// Return the number of control points.
    #[must_use]
    pub fn control_count(&self) -> usize {
        self.control_points.len().max(self.control_nodes.len())
    }

    /// Return the values of INTERP_PARAMETERS: the parameter of each condition, then [`Self::period_end`] if the
    /// spline has it. O(n) in the conditions.
    #[must_use]
    pub fn interp_parameters(&self) -> Vec<f64> {
        self.interpolation
            .iter()
            .map(|c| c.parameter)
            .chain(self.period_end)
            .collect()
    }

    /// Return the `DCM_bs_data_mask` of the data. Refer to [`SplineSpec`].
    #[must_use]
    pub fn mask(&self) -> u32 {
        let mut mask = 0x47;
        if self.interpolation.is_empty() {
            mask |= 0x180;
        } else {
            mask |= INTERPOLATION_MASK;
            if !self.knots.is_empty() {
                mask |= 0x80;
            }
            if self.control_count() > 0 {
                mask |= 0x100;
            }
        }
        for (field, bit) in [
            (self.dependence.is_some(), 0x8),
            (self.parameterisation.is_some(), 0x20),
        ] {
            if field {
                mask |= bit;
            }
        }
        if !self.control_nodes.is_empty() {
            mask |= 0x200;
        }
        if !self.control_points.is_empty() {
            mask |= 0x400;
        }
        if !self.weights.is_empty() {
            mask |= 0x800;
        }
        mask
    }
}

/// One interpolation condition of an interpolating spline: one entry of each interpolation array of the
/// `DCM_bs_data`.
///
/// The runner gives two null v nodes for each condition (INTERP_V_NODES), as COMSOL does. The journal of COMSOL
/// shows `2 interp_n` v nodes and `2 interp_n` vector values.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InterpolationSpec {
    /// The id of the point geometry of the condition (INTERP_G_NODES), or `None` for a null g node. The point must
    /// come before the spline in the scenario
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node: Option<u32>,
    /// The vector of the condition (INTERP_VECTORS). COMSOL gives (0, 0)
    #[serde(default)]
    pub vector: [f64; 2],
    /// The parameter of the condition on the spline (INTERP_PARAMETERS)
    pub parameter: f64,
    /// The `DCM_bs_itype` (INTERP_TYPES), for example `DCM_BS_ITYPE_G_COI`
    #[serde(rename = "type")]
    pub kind: EnumValue,
    /// The `DCM_bs_iduration` (INTERP_DURATIONS), for example `DCM_BS_IDURATION_ALWAYS`
    pub duration: EnumValue,
}

/// The default of [`SplineSpec::rigidity`].
fn rigid_spline() -> EnumValue {
    EnumValue::Name("DCM_BS_RIGIDITY_RIGID".to_owned())
}

/// One geometry of the model.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
pub struct GeometrySpec {
    /// The id. The application pointer of the geometry encodes it
    pub id: u32,
    /// The shape and the position
    #[serde(flatten)]
    pub shape: Shape,
    /// The answers of the optional query callbacks for this node, by callback name
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub answers: BTreeMap<String, EnumValue>,
    /// The `double` values of the callbacks for this node, by callback name. For a conic, `conic_update` with one
    /// value answers with `DCM_update_conic` of that rho (BEZIER_RHO)
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub values: BTreeMap<String, Vec<f64>>,
}

/// One dimension or constraint of the model.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DimensionSpec {
    /// The id. The application pointer of the dimension encodes it
    pub id: u32,
    /// The type: a `DCM_d_type` value
    #[serde(rename = "type")]
    pub d_type: EnumValue,
    /// The value that `dimension_value` gives. An angle is in radians
    #[serde(default)]
    pub value: f64,
    /// The ids of the geometries. One geometry gives `DCM_add_r`, two give `DCM_add_d`, three give `DCM_add_d3`, and
    /// four give `DCM_add_d4`. An id can also be a node of [`PatternSpec`]
    pub geometry: Vec<u32>,
    /// The answers of the optional query callbacks for this node, by callback name
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub answers: BTreeMap<String, EnumValue>,
    /// The multipliers of a `DCM_PATTERNED` dimension (one) or of a `DCM_PATTERNED_2D` dimension (two).
    /// `pattern_multiplier` and `pattern_2d_multipliers` give them for the sequence of the first two geometries,
    /// and their negative values for the opposite sequence
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multipliers: Vec<i32>,
    /// The help parameters of the dimension, by the id of its geometry. `dimension_parameter` gives the value of the
    /// geometry. `ellipse_dimension_parameter` gives `DCM_ELLIPSE_PARAMETER_PARAMETER` and the value, or
    /// `DCM_ELLIPSE_PARAMETER_VECTOR` with no value for a geometry that is not in the map, as COMSOL does
    /// (`CGDimension::ellipse_dimension_parameter`, BCH 0x6a480). `dimension_parameter_update` changes the value
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub help_parameters: BTreeMap<u32, f64>,
    /// The two parameters of a dimension on one curve, which `dimension_parameters` gives. The default is (0, 0).
    /// `dimension_parameters_update` changes them
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parameters: Option<[f64; 2]>,
    /// The help points of the dimension, by the id of its geometry, as the map at +0x40 of a `CGDimension` of COMSOL
    /// holds them. `dimension_point` gives `DCM_TRUE` and the point for a geometry in the map, and `DCM_FALSE` for a
    /// different geometry. `dimension_point_update` changes the point of a geometry in the map only, as
    /// `CGDimension::dimension_point_update` (BCH 0x6b8c0) does
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub help_points: BTreeMap<u32, [f64; 2]>,
    /// The direction of a distance with a fixed direction. With it, `directed_distance` writes the direction and gives
    /// `DCM_FIXED_DIRECTION`, as COMSOL does for the displacement of a `Copy`. Without it, the callback gives
    /// `DCM_NOT_DIRECTED`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<[f64; 2]>,
}

/// The kind of a node of [`PatternSpec`], and the function that adds it.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PatternKind {
    /// `DCM_add_pattern(ds, app, g)`: a linear or a circular pattern of one reference geometry
    Pattern,
    /// `DCM_add_pattern_2d(ds, app, g1, g2)`: a 2D pattern of two reference geometries
    #[serde(rename = "pattern_2d")]
    Pattern2d,
    /// `DCM_add_relative_transform(ds, app)`: a relative transform, with no geometry
    RelativeTransform,
    /// `DCM_add_copy_g(ds, app, g)`: a copy of one geometry
    Copy,
}

impl PatternKind {
    /// Return the number of geometries that the add function of this kind gets.
    #[must_use]
    pub const fn geometry_count(self) -> usize {
        match self {
            Self::Pattern | Self::Copy => 1,
            Self::Pattern2d => 2,
            Self::RelativeTransform => 0,
        }
    }
}

/// One pattern node, relative transform node, or copy node of the model. The library gives a g node for each of
/// them. Thus a dimension can refer to its id as a geometry.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PatternSpec {
    /// The id. The application pointer of the node encodes it
    pub id: u32,
    /// The kind of the node
    #[serde(rename = "type")]
    pub kind: PatternKind,
    /// The ids of the geometries: one for a pattern and a copy, two for a 2D pattern, and none for a relative
    /// transform
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub geometry: Vec<u32>,
    /// The values that `pattern_start_value` (one) or `pattern_2d_start_value` (two) give, with the return
    /// `DCM_PATTERN_START_VALUE_SPECIFIED`. Without them, the two callbacks give `DCM_PATTERN_START_VALUE_DEFAULT`
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub start: Vec<f64>,
    /// The 3×3 transform in row order that `relative_transform_transform` or `copy_transform` give. Without it,
    /// `relative_transform_transform` gives `DCM_RELATIVE_TRANSFORM_TRANSFORM_IDENTITY`, and `copy_transform` gives
    /// the identity
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub matrix: Option<[[f64; 3]; 3]>,
    /// The answers of the optional query callbacks for this node, by callback name
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub answers: BTreeMap<String, EnumValue>,
}

/// One variable (a v node) of the model.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VariableSpec {
    /// The id. The application pointer of the variable encodes it
    pub id: u32,
    /// The id of a dimension. Without it, the variable is free (`DCM_add_v`). A dimension on one geometry gives
    /// `DCM_add_vr`, and a dimension on two or more geometries gives `DCM_add_vd`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dimension: Option<u32>,
    /// The value that `variable_start_value` gives. `variable_new_value` changes it
    #[serde(default)]
    pub value: f64,
    /// The answers of the optional query callbacks for this node, by callback name, for example
    /// `variable_dist_start_sign`
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub answers: BTreeMap<String, EnumValue>,
    /// The values that the callbacks with a `double` output write for this node, by callback name. With the value of
    /// `variable_angle_value`, the callback writes it and gives `DCM_VARIABLE_ANGLE_VALUE`
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub values: BTreeMap<String, Vec<f64>>,
}

/// One parameter node (a p node) of the model.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParameterSpec {
    /// The id. The application pointer of the p node encodes it
    pub id: u32,
    /// The id of the dimension of the p node
    pub dimension: u32,
    /// The id of a geometry of the dimension: `DCM_parameter_node(ds, app, g, d)`. Give this field or `end`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry: Option<u32>,
    /// A `DCM_constraint_end` value: `DCM_parameter_node_at_end(ds, app, d, end)`. Give this field or `geometry`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end: Option<EnumValue>,
}

/// One term of an equation: a variable, a geometry, or a p node with a coefficient.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TermSpec {
    /// The id of the term. The application pointer of the term is the pointer of the coefficient
    pub id: u32,
    /// The id of a variable, a geometry, or a p node
    pub node: u32,
    /// The coefficient c of the term in the residual r = k + Σ c·x. `equation_coefficient_value` and
    /// `equation_derivative_value` give it
    #[serde(default)]
    pub coefficient: f64,
    /// `true` gives the term the application pointer of its equation. The journals of COMSOL 6.4 show this: the first
    /// argument of each `DCM_add_v_to_e` is the application pointer of the equation. The preset value `false` gives
    /// the term its own pointer
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub equation_pointer: bool,
}

/// One equation (an e node) of the model, with the residual r = k + Σ c·x.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EquationSpec {
    /// The id. The application pointer of the equation encodes it
    pub id: u32,
    /// The `DCM_e_type` value that `equation_type` gives. The default is `DCM_LINEAR_EQUATION`
    #[serde(rename = "type", default = "linear_equation")]
    pub e_type: EnumValue,
    /// The constant k that `equation_constant_value` gives
    #[serde(default)]
    pub constant: f64,
    /// The terms. A step `add` with the id of a term adds it to the equation
    #[serde(default)]
    pub terms: Vec<TermSpec>,
    /// The values that the callbacks with a `double` output write for this node, by callback name. With the value of
    /// `inequality_minimum` or `inequality_maximum`, the callback writes the bound and gives `DCM_TRUE`. Without it,
    /// the callback writes nothing and gives `DCM_FALSE`
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub values: BTreeMap<String, Vec<f64>>,
}

/// The kind of a loop dimension of the PGM interface, and the slot that adds it.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoopKind {
    /// The length of the loop: `add_loop_length_d` (slot 13)
    Length,
    /// The area of the loop: `add_loop_area_d` (slot 14)
    Area,
    /// The centroid of the loop on a point: `add_loop_centroid_d` (slot 15)
    Centroid,
}

/// One edge of a loop dimension: a curve, its end points, its sense, and the application pointer of its coedge.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeSpec {
    /// The id of the curve: a line, a circle, an ellipse, or a spline
    pub curve: u32,
    /// The id of the start point, or `None` for an edge with no end points (a full circle or a full ellipse)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start: Option<u32>,
    /// The id of the end point, or `None`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end: Option<u32>,
    /// The sense of the edge on its curve. The senses give the sign of the area
    pub sense: bool,
    /// The id that gives the application pointer of the coedge (`pro_coedge *`). No node has this id
    pub coedge: u32,
}

/// One loop dimension of the PGM interface: a length, an area, or a centroid of a closed loop of edges.
///
/// The step `pgm` of the slot 13, 14, or 15 adds the dimension with the application pointer of its id, and the slot
/// 18 (`update_loop_d_gnodes`) gives its edges. The library asks `dimension_value` of the id for the value, as for a
/// dimension. A step `set_value` changes the value.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoopSpec {
    /// The id. The application pointer of the dimension encodes it
    pub id: u32,
    /// The kind of the dimension
    #[serde(rename = "type")]
    pub kind: LoopKind,
    /// The value that `dimension_value` gives: the length or the area. A centroid has the value 0
    #[serde(default)]
    pub value: f64,
    /// The id of the point of a centroid
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centroid: Option<u32>,
    /// The edges, in the sequence of the loop
    pub edges: Vec<EdgeSpec>,
}

/// The default of [`EquationSpec::e_type`].
fn linear_equation() -> EnumValue {
    EnumValue::Name("DCM_LINEAR_EQUATION".to_owned())
}

/// The data of one dragged geometry of a `dynamic_evaluate` step.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Drag {
    /// The id of the geometry
    pub id: u32,
    /// The `DCM_dragging_transformation` value. The default is `DCM_DT_GENERAL`
    #[serde(default = "general_transformation")]
    pub transformation: EnumValue,
    /// The 3×3 transform in row order, as `DCM_transform` gives it
    pub matrix: [[f64; 3]; 3],
    /// The value of the drag, for example the radius of a radius drag
    #[serde(default)]
    pub value: f64,
}

/// The default of [`Drag::transformation`].
fn general_transformation() -> EnumValue {
    EnumValue::Name("DCM_DT_GENERAL".to_owned())
}

/// The default of the dragging option.
fn drag_possible() -> EnumValue {
    EnumValue::Name("DCM_DRAG_POSSIBLE".to_owned())
}

/// The default of the solving mode.
fn standard_solve() -> EnumValue {
    EnumValue::Name("DCM_STANDARD_SOLVE".to_owned())
}

/// The default of the `re_evaluate` flag: 1, the value of COMSOL.
const fn flag_on() -> i32 {
    1
}

/// One step of a scenario: a call of the library, or a change of the model.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
pub enum Step {
    /// Add one node: `DCM_add_g` for a geometry, or `DCM_add_r`, `DCM_add_d`, `DCM_add_d3`, or `DCM_add_d4` for a
    /// dimension. For a variable: `DCM_add_v`, `DCM_add_vd`, or `DCM_add_vr`. For a p node: `DCM_parameter_node` or
    /// `DCM_parameter_node_at_end`. For an equation: `DCM_add_e`. For a term: `DCM_add_v_to_e`,
    /// `DCM_add_g_to_e`, or `DCM_add_p_to_e`, with the application pointer of the term. For a node of
    /// [`PatternSpec`]: `DCM_add_pattern`, `DCM_add_pattern_2d`, `DCM_add_relative_transform`, or `DCM_add_copy_g`.
    Add {
        /// The id of the node
        id: u32,
    },
    /// Add all geometries, then all dimensions, variables, p nodes, equations, and terms, in the sequence of the
    /// scenario.
    AddAll,
    /// `DCM_fix` on a geometry, or `DCM_fix_p` on a p node.
    Fix {
        /// The id of the geometry or the p node
        id: u32,
    },
    /// `DCM_value` on a variable.
    Value {
        /// The id of the variable
        id: u32,
    },
    /// `DCM_erase_g`, `DCM_erase_d`, `DCM_erase_r`, `DCM_erase_v`, `DCM_erase_e`, or `DCM_erase_p`.
    Erase {
        /// The id of the node
        id: u32,
    },
    /// `DCM_set_option` with a `DCM_option` value.
    SetOption {
        /// The option, for example `"DCM_OP_CHAIN_SOLVING_ON"`
        option: EnumValue,
    },
    /// `DCM_set_option2` with a key and a value.
    SetOption2 {
        /// The key, for example 17703
        key: i32,
        /// The value
        value: i32,
    },
    /// `DCM_evaluate`.
    Evaluate,
    /// `DCM_re_evaluate` with a flag. The default flag is 1.
    ReEvaluate {
        /// The flag: 1 computes the statuses
        #[serde(default = "flag_on")]
        flag: i32,
    },
    /// `DCM_reset` with an integer. The default is 0.
    Reset {
        /// The argument of `DCM_reset`
        #[serde(default)]
        n: i32,
    },
    /// `DCM_undo_evaluation` with a `DCM_undo_mode` value.
    UndoEvaluation {
        /// The mode, for example `"DCM_UNDO_TO_PREVIOUS"`
        mode: EnumValue,
    },
    /// `DCM_dynamic_evaluateg`.
    DynamicEvaluate {
        /// The dragged geometries
        drags: Vec<Drag>,
        /// The `DCM_dragging_option`. The default is `DCM_DRAG_POSSIBLE`
        #[serde(default = "drag_possible")]
        option: EnumValue,
        /// The `DCM_solving_mode`. The default is `DCM_STANDARD_SOLVE`
        #[serde(default = "standard_solve")]
        mode: EnumValue,
    },
    /// `DCM_status_g`, `DCM_status_d`, `DCM_status_r`, `DCM_status_v`, `DCM_status_e`, or `DCM_status_p`.
    Status {
        /// The id of the node
        id: u32,
    },
    /// Change the value of a dimension in the model.
    SetValue {
        /// The id of the dimension
        id: u32,
        /// The new value
        value: f64,
    },
    /// Change the shape or the position of a geometry in the model.
    SetShape {
        /// The id of the geometry
        id: u32,
        /// The new shape
        shape: Shape,
    },
    /// Write the geometry of the model into the log.
    Snapshot,
    /// `DCM_constraint_balance(ds, &n1, &n2, &n3)`. The log gives the result and the three counts.
    ConstraintBalance,
    /// `DCM_help_parameter(ds, g, d)`: the help parameter of the dimension `dimension` on the geometry `geometry`.
    HelpParameter {
        /// The id of the geometry
        geometry: u32,
        /// The id of the dimension
        dimension: u32,
    },
    /// `DCM_help_parameters(ds, d, values)`: the two help parameters of the dimension `dimension`.
    HelpParameters {
        /// The id of the dimension
        dimension: u32,
    },
    /// `DCM_spline_evaluator(ds, g, t, n, side, values)`: the point and the first `n` derivatives of a spline at the
    /// parameter t. The log gives the result and `2 (n + 1)` values.
    SplineEvaluator {
        /// The id of the spline
        geometry: u32,
        /// The parameter t
        parameter: f64,
        /// The number n of derivatives, 0 thru 2
        #[serde(default)]
        derivatives: i32,
        /// The `DCM_discontinuity_side`. The default is `DCM_DS_LOWER`, the value of COMSOL
        #[serde(default = "lower_side")]
        side: EnumValue,
    },
    /// `DCM_enquire_spline(ds, g, data)`: the fields of the mask `mask` of the spline `geometry`. The runner gives an
    /// array for each pointer field, each with room for [`crate::curves::ENQUIRY_ROOM`] entries, and a sentinel in each
    /// field. The log gives the result and the values of `crate::curves::EnquiryArrays::values`.
    EnquireSpline {
        /// The id of the geometry
        geometry: u32,
        /// The `DCM_bs_data_mask` of the fields
        mask: u32,
    },
    /// `DCM_application_g_pointer`, `DCM_application_d_pointer`, `DCM_application_r_pointer`,
    /// `DCM_application_v_pointer`, `DCM_application_e_pointer`, or `DCM_application_p_pointer`, by the kind of the
    /// node. The log gives the pointer that the library returns.
    ApplicationPointer {
        /// The id of the node
        id: u32,
    },
    /// `DCM_change_g_pointer` thru `DCM_change_p_pointer`, by the kind of the node, with the application pointer of the
    /// id `app`. The callbacks of the node then get the new pointer. Thus change the pointer back before a step that
    /// can send a callback of the node.
    ChangePointer {
        /// The id of the node
        id: u32,
        /// The id whose application pointer the node gets
        app: u32,
    },
    /// `DCM_last_evaluation_type` without a node, or `DCM_last_evaluation_type_g` thru `DCM_last_evaluation_type_p`
    /// by the kind of the node.
    LastEvaluationType {
        /// The id of the node, or `None` for the system
        #[serde(default, skip_serializing_if = "Option::is_none")]
        id: Option<u32>,
    },
    /// `DCM_get_version(ds, &info)`. The log gives the three values.
    GetVersion,
    /// `DCM_get_behaviour_version(ds, &info)`. The log gives the result and the three values.
    BehaviourVersion,
    /// `DCM_set_behaviour_version(ds, version)`.
    SetBehaviourVersion {
        /// The major, minor, and patch values
        version: [i32; 3],
    },
    /// `DCM_get_all_behaviour_versions(ds, n, buffer)` with a buffer of [`VERSION_BUFFER`] versions, each −1 at the
    /// start. The log gives the result and all values of the buffer.
    AllBehaviourVersions {
        /// The count n: [`VERSION_BUFFER`] or less
        n: i32,
    },
    /// `DCM_option_state(ds, key, &value)`, or `DCM_option_default` if `default` is true. The log gives the result and
    /// the value.
    OptionQuery {
        /// The key of the option
        key: i32,
        /// `true` for `DCM_option_default`
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        default: bool,
    },
    /// `DCM_replace_spline(ds, g, data)`: replace the data of the spline `geometry` with a `DCM_bs_data` of `spline`,
    /// as `CGSpline::createOrUpdateGNode` (BCH 0x87230) does. The log gives the result, a `DCM_bs_status`, and the
    /// second mask of the data as an out value.
    ReplaceSpline {
        /// The id of the spline
        geometry: u32,
        /// The new data
        spline: SplineSpec,
    },
    /// `DCM_update_spline(ds, g, data)`: change the data of the spline `geometry` with a `DCM_bs_data` of `spline`.
    /// The log gives the result, a `DCM_bs_status`, and the second mask of the data as an out value.
    UpdateSpline {
        /// The id of the spline
        geometry: u32,
        /// The new data
        spline: SplineSpec,
    },
    /// `DCM_get_X_of_Y(ds, node, n, nodes, app_ptrs)`, or `DCM_get_X_of_Y(ds, node, nodes, app_ptrs)` for a function
    /// with no count. X is `to`, and the kind of the node `id` gives Y. The two buffers have [`WALK_BUFFER`] entries,
    /// each null at the start. The log gives the result and all entries of the two buffers.
    GetNodes {
        /// The id of the node
        id: u32,
        /// The letter of the kind of the result: `d`, `e`, `g`, `p`, `r`, `s`, or `v`
        to: char,
        /// The count n of a function with a count: [`WALK_BUFFER`] or less. The default is [`WALK_BUFFER`]
        #[serde(default = "walk_buffer")]
        n: i32,
        /// `false` gives a null array of nodes
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        nodes: bool,
        /// `false` gives a null array of application pointers
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        apps: bool,
    },
    /// `DCM_list_X_nodes(n, ds, nodes, app_ptrs)`, or `DCM_list_X_nodes(n, ds, nodes, variables, app_ptrs)` for the d
    /// nodes and the r nodes. The buffers have [`WALK_BUFFER`] entries, each null at the start. The log gives the
    /// result and all entries of the buffers.
    ListNodes {
        /// The letter X of the kind: `d`, `e`, `g`, `p`, `r`, or `v`
        kind: char,
        /// The count n: [`WALK_BUFFER`] or less. The default is [`WALK_BUFFER`]
        #[serde(default = "walk_buffer")]
        n: i32,
        /// `false` gives a null array of nodes
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        nodes: bool,
        /// `false` gives a null array of variables (the d nodes and the r nodes only)
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        variables: bool,
        /// `false` gives a null array of application pointers
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        apps: bool,
    },
    /// `DCM_set_g_label` thru `DCM_set_p_label` by the kind of the node, with a text or a null text. No function of the
    /// API reads a label, thus the log gives only the call.
    SetLabel {
        /// The id of the node
        id: u32,
        /// The text, or `None` for a null text
        #[serde(default, skip_serializing_if = "Option::is_none")]
        text: Option<String>,
    },
    /// `DCM_reset_g` thru `DCM_reset_p` by the kind of the node: the reset of the partition of the node.
    ResetNode {
        /// The id of the node
        id: u32,
    },
    /// `DCM_list_singular_X_nodes(&count, n, ds, nodes, app_ptrs)`. The count starts at [`OUT_SENTINEL`], and the two
    /// buffers have [`WALK_BUFFER`] null entries. The log gives the status, the count, and all entries of the buffers.
    ListSingular {
        /// The letter X of the kind: `d`, `e`, or `r`
        kind: char,
        /// The count n: [`WALK_BUFFER`] or less. The default is [`WALK_BUFFER`]
        #[serde(default = "walk_buffer")]
        n: i32,
        /// `false` gives a null array of nodes
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        nodes: bool,
        /// `false` gives a null array of application pointers
        #[serde(default = "yes", skip_serializing_if = "Clone::clone")]
        apps: bool,
    },
    /// `DCM_is_evaluated(ds)`. The log gives the `DCM_evaluated_outcome`.
    IsEvaluated,
    /// `DCM_measured_value(ds, d, &value)`, or `DCM_enquire_winding_angle(ds, d, &value)` if `winding` is true. The
    /// value starts at [`OUT_SENTINEL`]. The log gives the result and the value.
    MeasuredValue {
        /// The id of the dimension, or `None` for a null node
        #[serde(default, skip_serializing_if = "Option::is_none")]
        id: Option<u32>,
        /// `true` for `DCM_enquire_winding_angle`
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        winding: bool,
    },
    /// `DCM_underdefined_status(ds, g)`. The log gives the bits of the status.
    UnderdefinedStatus {
        /// The id of the geometry or the variable, or `None` for a null node
        #[serde(default, skip_serializing_if = "Option::is_none")]
        id: Option<u32>,
    },
    /// `DCM_d_satisfied`, `DCM_r_satisfied`, or `DCM_e_satisfied(ds, node, linear, size)` by the kind of the node, or
    /// `DCM_model_satisfied(ds, all, linear, size)` with no node. The log gives the `DCM_satisfied_status`.
    Satisfied {
        /// The id of the dimension or the equation, or `None` for the model
        #[serde(default, skip_serializing_if = "Option::is_none")]
        id: Option<u32>,
        /// The linear resolution of the test
        linear: f64,
        /// The size of the model of the test
        size: f64,
        /// The argument `all` of `DCM_model_satisfied`
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        all: bool,
    },
    /// `DCM_degree_of_singularity(ds, &degree)`. The degree starts at [`OUT_SENTINEL`]. The log gives the
    /// `DCM_dos_status` and the degree.
    DegreeOfSingularity,
    /// `DCM_freeze(ds, g)`: freeze the geometry, or release a frozen geometry.
    Freeze {
        /// The id of the geometry
        id: u32,
    },
    /// `DCM_erase_all(ds)`: erase each node. The runner forgets each node, and a step `add` can add a node again.
    EraseAll,
    /// `DCM_journal_by_name(ds, name, options, n)`: open or close the journal of the system. The runner gives each step
    /// a new file in a directory of the run. The log gives the options, n, and the result, but not the file name.
    Journal {
        /// The bits of `DCM_journal_options`. The default is 1 (`DCM_JOU_OPT_ON`)
        #[serde(default = "journal_on")]
        options: u32,
        /// The last argument, which the transmit sections of the journal use. The default is 0
        #[serde(default)]
        n: i32,
    },
    /// `DCM_debug_xmit_opts2(ds, name, n, flush)`: write the debug transmit file of the model. The runner gives each
    /// step a new file in the directory of the journal files. The log gives n, flush, the result, and the callbacks,
    /// but not the file name.
    DebugXmit {
        /// The second argument: the number of sample points of a parametric curve. The default is 10, the value of
        /// `DCM_debug_xmit`
        #[serde(default = "xmit_samples")]
        n: i32,
        /// The third argument: flush the file after each line if it is not 0. The default is 1
        #[serde(default = "xmit_flush")]
        flush: i32,
    },
    /// Change the help point of a dimension on one of its geometries in the model. COMSOL gives the help point of its
    /// feature, which can be different from the point of the last `dimension_point_update` in the last bits.
    SetHelpPoint {
        /// The id of the dimension
        dimension: u32,
        /// The id of the geometry
        geometry: u32,
        /// The new help point
        point: [f64; 2],
    },
    /// Change the constant k of an equation in the model. COMSOL keeps the value of a dimension of a feature (for
    /// example the distance of a chamfer) in the constant of an equation, and a change of the value changes k.
    SetConstant {
        /// The id of the equation
        id: u32,
        /// The new constant
        value: f64,
    },
    /// Change the help parameter of a dimension on one of its geometries in the model. COMSOL gives the help parameter
    /// of its feature, which can be different from the value of the last `dimension_parameter_update` in the last
    /// bits.
    SetHelpParameter {
        /// The id of the dimension
        dimension: u32,
        /// The id of the geometry
        geometry: u32,
        /// The new help parameter
        value: f64,
    },
    /// A C function of [`crate::calls::CALLS`] with the arguments `args`, for the functions with no step kind of their
    /// own. The log gives the inputs, the return value, and the values of the outputs. Refer to [`crate::calls`].
    Call {
        /// The C name of the function, for example `"DCM_enquire_transform"`
        function: String,
        /// One argument for each input of the function, in the sequence of the parameters
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        args: Vec<crate::calls::Arg>,
    },
    /// `DCM_autoconstrain2(ds, options)` with a `DCM_autocon_options` of these fields. The log gives the fields and
    /// the `DCM_autocon_result`. Refer to [`crate::calls`] for the mask bits of `DCM_autoconstrain`.
    Autoconstrain2 {
        /// The `DCM_autocon_version`
        version: EnumValue,
        /// The linear tolerance
        linear: f64,
        /// The angular tolerance
        angular: f64,
        /// The mask of the constraint types
        mask: i32,
        /// The second mask, which the library reads only for `DCM_AUTOCON_VERSION_2`
        mask2: i32,
        /// The six lists of geometry ids. An empty list is a null array
        lists: [Vec<u32>; 6],
        /// The `DCM_solving_mode`
        mode: EnumValue,
        /// The `DCM_autocon_check_movement`
        check: EnumValue,
        /// The linear and the angular tolerance of the movement check
        movement: [f64; 2],
    },
    /// `DCM_enquire_spline(ds, g, data)` or `DCM_enquire_conic(ds, g, data)` in two calls: first the scalar fields,
    /// then the arrays with the sizes that the first call gives. The log gives the status, the bad mask, and the
    /// fields of each call.
    EnquireCurve {
        /// The id of the spline or the conic
        geometry: u32,
        /// `true` for `DCM_enquire_conic`
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        conic: bool,
    },
    /// Make a second system with `DCM_dimension_system` (form 0), `DCM_dimension_system2` (form 2), or
    /// `DCM_dimension_system4` (form 4, with null memory functions), ask for its evaluated state, and delete it. The
    /// log gives `true` for a system that is not null, not the pointer.
    OtherSystem {
        /// The form: 0, 2, or 4
        form: i32,
    },
    /// `DCM_register_thread()`, then `DCM_unregister_thread()`.
    Thread,
    /// `DCM_enquire_frustum_functions(ds, table)`. The log gives the indexes of the fields that are not null, and for
    /// each of them `true` if it is the registered function.
    EnquireFrustum,
    /// `DCM_register_maths_frustum_functions(ds, table)` with a table of the runner, then
    /// `DCM_enquire_maths_frustum_functions(ds, table)`. The library accepts a table with all three LAPACK functions or
    /// with none. The log gives the result and, for each of the four fields of the enquired table, `true` if it is
    /// not null.
    MathsFrustum {
        /// `true` for the table with no function, which the library accepts. `false` for a table with `dgels` only,
        /// which the library rejects. The LAPACK functions of the runner stop the process, thus a step must not give
        /// a table that the library uses
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        empty: bool,
    },
    /// A function of the journal or of the debug transmit file that [`Step::Journal`] and [`Step::DebugXmit`] do not
    /// call: `DCM_journal`, `DCM_journal2`, `DCM_journal_by_ptr`, `DCM_debug_xmit`, or `DCM_debug_xmit_opts`. The
    /// runner gives each file in the directory of the journal files. `DCM_journal` and `DCM_debug_xmit` write a fixed
    /// name in the current directory, thus the runner changes the current directory to that directory for the call.
    /// `DCM_journal_by_ptr` gets a `DCM2_file` of zeros with the options 0, which closes the journal.
    FileOutput {
        /// The C name of the function
        function: String,
        /// The argument n of `DCM_debug_xmit_opts`
        #[serde(default)]
        n: i32,
    },
    /// An exported C++ function of the original that is not a method of `dimension_system`: a backdoor `DCM2_*` of
    /// the system, of a node, or of the manager, by its mangled name in `crate::runner::backdoors::BACKDOORS`. The log
    /// gives the demangled name, the inputs, the result, and the outputs.
    Backdoor {
        /// The mangled name of the function
        function: String,
        /// The arguments after the system or the node, as the row of the function gives them
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        args: Vec<crate::calls::Arg>,
    },
    /// A sequence of calls of the exported methods of one C++ class of the original with no system: the constructors,
    /// the methods, and the destructors on an object of the runner. Refer to `crate::runner::backdoors::CLASSES`.
    CppObject {
        /// The name of the class, for example `random_generator`
        class: String,
        /// The id of the g node of the class `rigidity`
        #[serde(default, skip_serializing_if = "Option::is_none")]
        node: Option<u32>,
    },
    /// Get the PGM interface of the system (`DCM2_idim_sys_manager::enquire_dcm_pgm_interface`), make the profile
    /// manager of the application (refer to [`crate::pgm::mock`]), and register it with the slot 2
    /// `register_profile_manager`. Without `partitioning`, the step then calls the backdoor
    /// `DCM2_disable_partitioning`. Give the step one time, before each step `pgm`.
    PgmSetup {
        /// The answer of the slot 5 of the profile manager: `true` makes the PGM active. Then `dimension_system`
        /// sends its solves to the profile manager, which solves with the PGM interface
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        active: bool,
        /// `false` calls `DCM2_disable_partitioning`. The original crashes in a partitioned solve with an inactive
        /// PGM (`DCM2_g_node::resolvable_as_rim_gnode`, 0x901890)
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        partitioning: bool,
    },
    /// One slot of the PGM interface `DCM2_profile_itf_impl` with the arguments `args`. Refer to [`crate::pgm`] for the
    /// table of the slots and their parameters. The log gives the inputs, the return value, and the outputs.
    Pgm {
        /// The index of the slot in the virtual table of the interface
        slot: usize,
        /// One argument for each input of the slot, in the sequence of the parameters
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        args: Vec<crate::calls::Arg>,
    },
}

/// The default options of [`Step::Journal`]: `DCM_JOU_OPT_ON`.
const fn journal_on() -> u32 {
    1
}

/// The default `n` of [`Step::DebugXmit`]: the value of `DCM_debug_xmit` (0x3b0c20).
const fn xmit_samples() -> i32 {
    10
}

/// The default flush of [`Step::DebugXmit`].
const fn xmit_flush() -> i32 {
    1
}

/// The start value of each output of [`Step::ListSingular`] and [`Step::MeasuredValue`]: a value that the library
/// does not write shows in the log as this value.
pub const OUT_SENTINEL: i32 = -7;

/// The number of entries in each buffer of [`Step::GetNodes`].
pub const WALK_BUFFER: usize = 8;

/// The default count of [`Step::GetNodes`]: [`WALK_BUFFER`].
const fn walk_buffer() -> i32 {
    WALK_BUFFER as i32
}

/// The default `true` of a flag.
const fn yes() -> bool {
    true
}

/// The number of versions in the buffer of [`Step::AllBehaviourVersions`].
pub const VERSION_BUFFER: usize = 4;

/// The default of the side of [`Step::SplineEvaluator`].
fn lower_side() -> EnumValue {
    EnumValue::Name("DCM_DS_LOWER".to_owned())
}

/// The application that the runner simulates: the base set of registered callbacks, and the answers of the callbacks
/// that depend on the application.
#[derive(Clone, Copy, PartialEq, Eq, Default, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    /// The test application: the base set of [`crate::frustum::CALLBACKS`] (the inputs of points, lines, circles, and
    /// dimensions, and all outputs and statuses). Each optional query gives the default of the library
    #[default]
    Oracle,
    /// COMSOL 6.4: the 57 fields of `ClientCGHandler` in [`crate::frustum::COMSOL_CALLBACKS`] and no status field, with
    /// the answers of COMSOL (notes, section 6.6)
    Comsol,
    /// COMSOL 6.4 in batch mode: the 55 fields of `BasicCGHandler::registerFrustum` (BCH 0x3e9b0), the first 55 of
    /// [`crate::frustum::COMSOL_CALLBACKS`]. The batch mode makes no `ClientCGHandler`, thus it registers no transform
    /// bias field (measured in the journals of `comsol batch`). The answers are those of [`Profile::Comsol`]
    ComsolBatch,
}

impl Profile {
    /// Return `true` for the default profile [`Profile::Oracle`].
    #[must_use]
    pub const fn is_oracle(&self) -> bool {
        matches!(self, Self::Oracle)
    }

    /// Return `true` for the two profiles of COMSOL: [`Profile::Comsol`] and [`Profile::ComsolBatch`].
    #[must_use]
    pub const fn is_comsol(&self) -> bool {
        matches!(self, Self::Comsol | Self::ComsolBatch)
    }

    /// Return the answer of the query callback `name` for a node with no answer in the scenario, if the profile does
    /// not use the default of the library.
    ///
    /// `BasicCGHandler::DCM_circle_allow_zero_radius` of COMSOL (BCH 0x46570) always gives 1
    /// (`DCM_ALLOW_ZERO_RADIUS_OFF`). The default of the library (0x540e70) gives 2.
    #[must_use]
    pub fn answer(self, name: &str) -> Option<i32> {
        match (self, name) {
            (Self::Comsol | Self::ComsolBatch, "circle_allow_zero_radius") => Some(1),
            _ => None,
        }
    }
}

/// A scenario: the model, the callbacks, and the steps.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// The name, for the log header
    pub name: String,
    /// What the scenario does
    #[serde(default)]
    pub description: String,
    /// The two values of `DCM_dimension_system3`: the linear resolution and the size. Without them, the
    /// runner calls `DCM_dimension_system1`, which uses the default resolutions
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolutions: Option<[f64; 2]>,
    /// The application that the runner simulates. The default is [`Profile::Oracle`]
    #[serde(default, skip_serializing_if = "Profile::is_oracle")]
    pub profile: Profile,
    /// The callbacks to register in addition to the base set of the profile, by field name. Refer to
    /// [`crate::frustum::CALLBACKS`]
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub callbacks: Vec<String>,
    /// The geometries
    pub geometry: Vec<GeometrySpec>,
    /// The pattern nodes, the relative transform nodes, and the copy nodes. The step `add_all` adds them after the
    /// geometries and before the dimensions
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub patterns: Vec<PatternSpec>,
    /// The dimensions and constraints
    #[serde(default)]
    pub dimensions: Vec<DimensionSpec>,
    /// The variables (v nodes)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub variables: Vec<VariableSpec>,
    /// The p nodes
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parameters: Vec<ParameterSpec>,
    /// The equations (e nodes) and their terms
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub equations: Vec<EquationSpec>,
    /// The loop dimensions of the PGM interface. A step `pgm` adds each of them (refer to [`crate::pgm`])
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub loops: Vec<LoopSpec>,
    /// The steps, in sequence
    pub steps: Vec<Step>,
    /// If `true`, the runner calls the backdoor `DCM2_set_all_numerical(ds, 1)` (0x2aeeb0) after the registration of
    /// the callbacks. Then `resolve_more` gives each unknown node to the numeric solver (`seek_numerical`)
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub all_numerical: bool,
    /// What the callback `run_multiple_tasks` does with the tasks of the library, if the scenario registers it. The
    /// default is [`TaskOrder::Forward`]
    #[serde(default, skip_serializing_if = "TaskOrder::is_forward")]
    pub task_order: TaskOrder,
}

/// What the callback `run_multiple_tasks` of the test application does with a set of tasks.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TaskOrder {
    /// Run each task with `DCM_run_single_task`, from the index 0 to the last index, and give `DCM_F_OUTCOME_OK`
    #[default]
    Forward,
    /// Run each task with `DCM_run_single_task`, from the last index to the index 0, and give `DCM_F_OUTCOME_OK`
    Reverse,
    /// Run no task and give `DCM_F_OUTCOME_NOT_IMPLEMENTED`. Then the library runs the tasks itself
    NotImplemented,
}

impl TaskOrder {
    /// Return `true` for the default [`TaskOrder::Forward`].
    #[must_use]
    pub const fn is_forward(&self) -> bool {
        matches!(self, Self::Forward)
    }
}

impl Scenario {
    /// Read a scenario from JSON text.
    ///
    /// # Errors
    ///
    /// If the text is not a correct scenario.
    pub fn from_json(text: &str) -> Result<Self, Error> {
        serde_json::from_str(text).map_err(|error| Error::new(format!("the scenario is not correct: {error}")))
    }

    /// Return a variant of the scenario that also registers the optional callbacks `names`. The variant gets the
    /// name of the scenario and `suffix`. A name that the scenario registers already does not go into the list.
    /// O(n·m) in the names and the callbacks.
    #[must_use]
    pub fn with_callbacks(&self, suffix: &str, names: &[&str]) -> Self {
        let mut variant = self.clone();
        variant.name = format!("{}{suffix}", self.name);
        for name in names {
            if !variant.registers(name) {
                variant.callbacks.push((*name).to_owned());
            }
        }
        variant
    }

    /// Return `true` if the runner registers the callback `name` for this scenario: a callback of the base set of the
    /// profile, or a callback of the list `callbacks`. O(n) in the callbacks.
    #[must_use]
    pub fn registers(&self, name: &str) -> bool {
        crate::frustum::in_base_set(self.profile, name) || self.callbacks.iter().any(|known| known == name)
    }

    /// Read a scenario from a JSON file.
    ///
    /// # Errors
    ///
    /// If the function cannot read the file, or if the file is not a correct scenario.
    pub fn read(path: &Path) -> Result<Self, Error> {
        let text = std::fs::read_to_string(path)
            .map_err(|error| Error::new(format!("cannot read the scenario {}: {error}", path.display())))?;
        Self::from_json(&text).map_err(|error| Error::new(format!("{}: {error}", path.display())))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_example_of_the_module_is_valid() {
        let text = r#"{
          "name": "two_points",
          "geometry": [
            { "id": 1, "point": [0.0, 0.0] },
            { "id": 2, "line": { "point": [0.0, 0.0], "direction": [1.0, 0.0] } },
            { "id": 3, "circle": { "center": [0.0, 0.0], "radius": 2.0 }, "answers": { "circle_allow_inversion": 1 } }
          ],
          "dimensions": [ { "id": 4, "type": "DCM_DISTANCE", "value": 10.0, "geometry": [1, 2] } ],
          "steps": [
            { "op": "add_all" },
            { "op": "set_option", "option": "DCM_OP_CHAIN_SOLVING_ON" },
            { "op": "re_evaluate" },
            { "op": "undo_evaluation", "mode": "DCM_UNDO_TO_PREVIOUS" },
            { "op": "set_shape", "id": 1, "shape": { "point": [1.0, 2.0] } },
            { "op": "dynamic_evaluate", "drags": [ { "id": 1, "matrix": [[1, 0, 1], [0, 1, 0], [0, 0, 1]] } ] },
            { "op": "constraint_balance" }
          ]
        }"#;
        let scenario = Scenario::from_json(text).unwrap();
        assert_eq!(scenario.geometry[1].shape.values(), vec![0.0, 0.0, 1.0, 0.0]);
        assert_eq!(
            scenario.geometry[2].answers["circle_allow_inversion"],
            EnumValue::Int(1)
        );
        assert_eq!(scenario.steps[2], Step::ReEvaluate { flag: 1 });
        assert_eq!(scenario.steps[6], Step::ConstraintBalance);
        let Step::DynamicEvaluate { drags, option, mode } = &scenario.steps[5] else {
            panic!("the step is not a drag: {:?}", scenario.steps[5]);
        };
        assert_eq!(
            drags[0].transformation.resolve("DCM_dragging_transformation").unwrap(),
            0
        );
        assert_eq!(option.resolve("DCM_dragging_option").unwrap(), 0);
        assert_eq!(mode.resolve("DCM_solving_mode").unwrap(), 1);
        let back = Scenario::from_json(&serde_json::to_string(&scenario).unwrap()).unwrap();
        assert_eq!(back, scenario);
    }

    #[test]
    fn the_comsol_profile_registers_its_base_set_and_the_listed_callbacks() {
        let text = r#"{ "name": "c", "profile": "comsol", "geometry": [], "steps": [] }"#;
        let scenario = Scenario::from_json(text).unwrap();
        assert_eq!(scenario.profile, Profile::Comsol);
        assert!(scenario.registers("g_transform_bias") && !scenario.registers("g_status"));
        let variant = scenario.with_callbacks("_q", &["dd_alignment", "normal_alignment"]);
        assert_eq!(variant.callbacks, ["normal_alignment"]);
        assert_eq!(Profile::Comsol.answer("circle_allow_zero_radius"), Some(1));
        assert_eq!(Profile::Oracle.answer("circle_allow_zero_radius"), None);
        let back = Scenario::from_json(&serde_json::to_string(&scenario).unwrap()).unwrap();
        assert_eq!(back, scenario);
        let plain = Scenario::from_json(r#"{ "name": "o", "geometry": [], "steps": [] }"#).unwrap();
        assert!(!serde_json::to_string(&plain).unwrap().contains("profile"));
    }

    #[test]
    fn the_batch_profile_of_comsol_has_no_bias_field_and_the_answers_of_comsol() {
        let text = r#"{ "name": "b", "profile": "comsol_batch", "geometry": [], "steps": [] }"#;
        let scenario = Scenario::from_json(text).unwrap();
        assert_eq!(scenario.profile, Profile::ComsolBatch);
        assert!(scenario.profile.is_comsol() && Profile::Comsol.is_comsol() && !Profile::Oracle.is_comsol());
        assert!(scenario.registers("dimension_point") && scenario.registers("integration_debug_message"));
        assert!(!scenario.registers("g_transform_bias") && !scenario.registers("v_transform_bias"));
        assert_eq!(Profile::ComsolBatch.answer("circle_allow_zero_radius"), Some(1));
        let back = Scenario::from_json(&serde_json::to_string(&scenario).unwrap()).unwrap();
        assert_eq!(back, scenario);
    }

    #[test]
    fn a_dimension_keeps_its_help_points_by_geometry() {
        let text = r#"{ "name": "h", "geometry": [ { "id": 1, "point": [0.0, 0.0] }, { "id": 2, "point": [1.0, 0.0] } ],
          "dimensions": [ { "id": 3, "type": "DCM_TANGENT", "geometry": [1, 2], "help_points": { "2": [0.5, -1.0] } } ],
          "steps": [] }"#;
        let scenario = Scenario::from_json(text).unwrap();
        assert_eq!(scenario.dimensions[0].help_points[&2], [0.5, -1.0]);
        let text = serde_json::to_string(&scenario).unwrap();
        assert!(text.contains("help_points"));
        assert_eq!(Scenario::from_json(&text).unwrap(), scenario);
    }

    #[test]
    fn the_mask_of_a_spline_agrees_with_the_masks_of_comsol() {
        let bezier = r#"{ "id": 9, "spline": { "rigidity": "DCM_BS_RIGIDITY_FLEXIBLE", "degree": 3,
            "knots": [0, 0, 0, 0, 1, 1, 1, 1], "control_nodes": [1, 2, 3, 4], "weights": [1, 1, 1, 1] } }"#;
        let Shape::Spline(bezier) = serde_json::from_str::<GeometrySpec>(bezier).unwrap().shape else {
            panic!("the geometry is not a spline");
        };
        assert_eq!(bezier.mask(), 0xbc7);
        let condition = r#"{ "node": 1, "parameter": 0.5, "type": "DCM_BS_ITYPE_G_COI",
            "duration": "DCM_BS_IDURATION_ALWAYS" }"#;
        let interp = format!(
            r#"{{ "id": 9, "spline": {{ "rigidity": "DCM_BS_RIGIDITY_FLEXIBLE", "degree": 3,
            "dependence": "DCM_BS_DEPENDENCE_INTERP", "parameterisation": "DCM_BS_PARAMETERISATION_CHORD_LENGTH",
            "interpolation": [ {condition} ] }} }}"#
        );
        let spec: GeometrySpec = serde_json::from_str(&interp).unwrap();
        let Shape::Spline(spline) = &spec.shape else {
            panic!("the geometry is not a spline");
        };
        assert_eq!(spline.mask(), 0x17_e06f);
        assert_eq!(spline.interpolation[0].vector, [0.0, 0.0]);
        assert!(spline.knots.is_empty() && spline.control_count() == 0);
        let text = serde_json::to_string(&spec).unwrap();
        assert!(!text.contains("knots") && text.contains("\"type\":\"DCM_BS_ITYPE_G_COI\""));
        assert_eq!(serde_json::from_str::<GeometrySpec>(&text).unwrap(), spec);
    }

    #[test]
    fn unknown_fields_are_errors() {
        let text = r#"{ "name": "x", "geometry": [], "steps": [ { "op": "fix", "id": 1, "extra": 2 } ] }"#;
        assert!(Scenario::from_json(text).is_err());
        let text = r#"{ "name": "x", "geometry": [], "steps": [], "unknown": 1 }"#;
        assert!(Scenario::from_json(text).is_err());
    }
}
