//! The internal geometry types and constraint types of the original library.
//!
//! The internal enums use the numbers of the public enums `DCM_g_type` and `DCM_d_type`, and add
//! internal values (notes sections 30, 38, and 43). They are transparent integers, because the code of
//! the original compares, stores, and switches on these numbers. A value without a name is permitted.
//!
//! The names come from two sources, in this order:
//!
//! 1. The text of the library: `DCM2_enum_to_string(DCM2_geometry_type)` and
//!    `DCM2_enum_to_string(DCM2_dimension_type)` (in `spec/enums.json`).
//! 2. The public enum, for the values that the internal text function does not name.
//!
//! Some geometry values have no text in the library. Their names come from the class that makes them,
//! and the documentation of each one gives the evidence.

use core::fmt;

/// Declare named constants of an integer newtype, and a table of all of them in value order.
macro_rules! named_values {
    ($ty:ident { $( $(#[$doc:meta])* $name:ident = $value:literal, )* }) => {
        impl $ty {
            $( $(#[$doc])* pub const $name: Self = Self($value); )*

            /// All named values with their names, in value order.
            pub const NAMED: &'static [(Self, &'static str)] = &[ $( (Self::$name, stringify!($name)) ),* ];

            /// Return the name of the value, or `None` if the value has no name. O(number of names).
            #[must_use]
            pub fn name(self) -> Option<&'static str> {
                Self::NAMED.iter().find(|(value, _)| *value == self).map(|(_, name)| *name)
            }
        }

        impl fmt::Display for $ty {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                match self.name() {
                    Some(name) => f.write_str(name),
                    None => write!(f, "{}({})", stringify!($ty), self.0),
                }
            }
        }
    };
}

/// The internal geometry type `DCM2_geometry_type`, at offset 24 of a geometry object.
///
/// The freedoms, the measure class (alias), and the capability bits of each type are in
/// `crate::measure::tables` (task G.1).
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
pub struct GeometryKind(pub i32);

named_values!(GeometryKind {
    /// `DCM_POINT`
    POINT = 0,
    /// `DCM_LINE`
    LINE = 1,
    /// `DCM_CIRCLE`
    CIRCLE = 2,
    /// `DCM_ELLIPSE`. `DCM2_ellipse` derives from `DCM2_parametric` (constructor 0x43e0a0).
    ELLIPSE = 3,
    /// `PARAMETRIC`
    PARAMETRIC = 4,
    /// `SPLINE`
    SPLINE = 5,
    /// A conic. No text in the library: the constructor of `DCM2_conic` (0x306f40) gives this type to
    /// `DCM2_parametric`. The application gives a conic through `DCM_conic_data`.
    CONIC = 6,
    /// `DCM_SCALABLE_SET`
    SCALABLE_SET = 7,
    /// `DCM_UNI_SCALABLE_SET`
    UNI_SCALABLE_SET = 8,
    /// `DCM_BI_SCALABLE_SET`
    BI_SCALABLE_SET = 9,
    /// `DCM_SET`
    SET = 10,
    /// `DISTANCE_SIZE`
    DISTANCE_SIZE = 11,
    /// `FIXED_RADIUS_CIRCLE`
    FIXED_RADIUS_CIRCLE = 12,
    /// `NUMBER`
    NUMBER = 13,
    /// `VECTOR`
    VECTOR = 14,
    /// `STAR_NODE`: a hub of a constraint on three or more geometries
    STAR_NODE = 15,
    /// A linear pattern node. No text in the library: `DCM2_make_pattern_node` (0x7a0020) makes a
    /// `DCM2_linear_pattern` with this type.
    LINEAR_PATTERN = 16,
    /// A circular pattern node. No text in the library: `DCM2_make_pattern_node` (0x7a0020) makes a
    /// `DCM2_circular_pattern` with this type.
    CIRCULAR_PATTERN = 17,
    /// `OFFSET_PARAMETRIC`
    OFFSET_PARAMETRIC = 18,
    /// `OFFSET_ELLIPSE`
    OFFSET_ELLIPSE = 19,
    /// `OFFSET_CONIC`
    OFFSET_CONIC = 20,
    /// `OFFSET_SPLINE`
    OFFSET_SPLINE = 21,
    /// `CHAIN`
    CHAIN = 22,
    /// `NOT_GEOMETRY`
    NOT_GEOMETRY = 23,
    /// `PGM_LOOP_HUB_NODE`
    PGM_LOOP_HUB_NODE = 24,
    /// A 2D pattern node. No text in the library (notes section 38, interpretation from the 2D pattern code).
    PATTERN_2D = 25,
    /// A relative transform node. No text in the library (notes section 30, interpretation).
    RELATIVE_TRANSFORM = 26,
    /// `T_NODE`: a curve parameter node
    T_NODE = 27,
});

/// The internal constraint type `DCM2_dimension_type`, at offset 236 of a dimension node.
///
/// The values 0 to 39 are the values of the public `DCM_d_type`, and their names are the public names
/// without `DCM_`. The values from 40 have the names of the internal text function. Where the internal
/// name of a public value is different, its documentation gives the internal name.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
pub struct ConstraintKind(pub i32);

named_values!(ConstraintKind {
    /// `DCM_DISTANCE`
    DISTANCE = 0,
    /// `DCM_ANGLE`
    ANGLE = 1,
    /// `DCM_CONCENTRIC`
    CONCENTRIC = 2,
    /// `DCM_RADIUS`
    RADIUS = 3,
    /// `DCM_PARALLEL`
    PARALLEL = 4,
    /// `DCM_PERPENDICULAR`
    PERPENDICULAR = 5,
    /// `DCM_COINCIDENT`
    COINCIDENT = 6,
    /// `DCM_TANGENT`
    TANGENT = 7,
    /// `DCM_IDENTICAL`
    IDENTICAL = 8,
    /// `DCM_SYMMETRIC`
    SYMMETRIC = 9,
    /// `DCM_MAJOR_RADIUS`
    MAJOR_RADIUS = 10,
    /// `DCM_MINOR_RADIUS`
    MINOR_RADIUS = 11,
    /// `DCM_EQUAL_RADIUS`
    EQUAL_RADIUS = 12,
    /// `DCM_EQUAL_DISTANCE`
    EQUAL_DISTANCE = 13,
    /// `DCM_MIDPOINT`
    MIDPOINT = 14,
    /// `DCM_DEPENDENCE`
    DEPENDENCE = 15,
    /// `DCM_PATTERNED`
    PATTERNED = 16,
    /// `DCM_EQUAL_PARAMETER`
    EQUAL_PARAMETER = 17,
    /// `DCM_NORMAL`
    NORMAL = 18,
    /// `DCM_EQUAL_DIRECTION`
    EQUAL_DIRECTION = 19,
    /// `DCM_EQUAL_CURVATURE`
    EQUAL_CURVATURE = 20,
    /// `DCM_EQUAL_FIRST_DERIVATIVE`
    EQUAL_FIRST_DERIVATIVE = 21,
    /// `DCM_EQUAL_SECOND_DERIVATIVE`
    EQUAL_SECOND_DERIVATIVE = 22,
    /// `PGM_OFFSET`: internal only, the public enum has no value 23
    PGM_OFFSET = 23,
    /// `DCM_SIMPLE_DEPENDENCE`
    SIMPLE_DEPENDENCE = 24,
    /// `DCM_CURVE_LENGTH`
    CURVE_LENGTH = 25,
    /// `DCM_PATTERNED_2D`. Internal name: `PATT2D_EXT`.
    PATTERNED_2D = 26,
    /// `DCM_PATTERN_VALUE`
    PATTERN_VALUE = 27,
    /// `DCM_PATTERN_2D_VALUE_1`. Internal name: `PATT2D_VALUE_1`.
    PATTERN_2D_VALUE_1 = 28,
    /// `DCM_PATTERN_2D_VALUE_2`. Internal name: `PATT2D_VALUE_2`.
    PATTERN_2D_VALUE_2 = 29,
    /// `DCM_EQUAL_RELATIVE_TRANSFORM`
    EQUAL_RELATIVE_TRANSFORM = 30,
    /// `DCM_ARC_LENGTH`
    ARC_LENGTH = 31,
    /// `DCM_LOCK_WHOLE`
    LOCK_WHOLE = 32,
    /// `DCM_LOCK_CENTRE`
    LOCK_CENTRE = 33,
    /// `DCM_LOCK_DIRECTION`
    LOCK_DIRECTION = 34,
    /// `DCM_CONIC_RHO`
    CONIC_RHO = 35,
    /// `DCM_EQUAL_CURVATURE_DERIVATIVE`
    EQUAL_CURVATURE_DERIVATIVE = 36,
    /// `DCM_CONIC_CIRCULAR`
    CONIC_CIRCULAR = 37,
    /// `DCM_EQUAL`. Internal name: `EQUAL_CONSTRAINT`.
    EQUAL = 38,
    /// `DCM_DISTANCE_SIZE_VALUE`
    DISTANCE_SIZE_VALUE = 39,
    /// `SYMMETRY`
    SYMMETRY = 40,
    /// `AXIS_SYMMETRY`
    AXIS_SYMMETRY = 41,
    /// `DIRECTED_DISTANCE`
    DIRECTED_DISTANCE = 43,
    /// `EQUAL_MAJOR_RADIUS`
    EQUAL_MAJOR_RADIUS = 44,
    /// `EQUAL_MINOR_RADIUS`
    EQUAL_MINOR_RADIUS = 45,
    /// `PARAMETER_VALUE`
    PARAMETER_VALUE = 46,
    /// `MIDSTAR_END`
    MIDSTAR_END = 47,
    /// `MIDSTAR_CEN`
    MIDSTAR_CEN = 48,
    /// `DERIV1_DIR`
    DERIV1_DIR = 49,
    /// `DERIV1_LEN`
    DERIV1_LEN = 50,
    /// `DERIV_CUR`
    DERIV_CUR = 52,
    /// `DERIVATIVE1`
    DERIVATIVE1 = 53,
    /// `DERIVATIVE2`
    DERIVATIVE2 = 54,
    /// `CP_DEPENDENCE`
    CP_DEPENDENCE = 55,
    /// `DERIVATIVE1X`
    DERIVATIVE1X = 56,
    /// `DERIVATIVE1Y`
    DERIVATIVE1Y = 57,
    /// `DERIVATIVE2X`
    DERIVATIVE2X = 58,
    /// `DERIVATIVE2Y`
    DERIVATIVE2Y = 59,
    /// `PGM_LOOP_SPOKE`
    PGM_LOOP_SPOKE = 60,
    /// `SET_SCALE_FACTOR`
    SET_SCALE_FACTOR = 61,
    /// `PATT2D_INT`
    PATT2D_INT = 62,
    /// `PATT2D_EQ_LINK`
    PATT2D_EQ_LINK = 63,
    /// `EQUAL_RELATIVE_TRANSFORM_END`
    EQUAL_RELATIVE_TRANSFORM_END = 64,
    /// `EQUAL_RELATIVE_TRANSFORM_CEN`
    EQUAL_RELATIVE_TRANSFORM_CEN = 65,
    /// `RESOLVING_DEPENDENCE`
    RESOLVING_DEPENDENCE = 66,
    /// `EQUAL_ANGLE`
    EQUAL_ANGLE = 67,
    /// `PGM_LOOP_LENGTH`
    PGM_LOOP_LENGTH = 68,
    /// `PGM_LOOP_AREA`
    PGM_LOOP_AREA = 69,
    /// `PGM_LOOP_CENTROID`
    PGM_LOOP_CENTROID = 70,
    /// `T_VALUE`
    T_VALUE = 71,
    /// `EQUAL_T`
    EQUAL_T = 72,
    /// `TANGENT_DIRECTION`
    TANGENT_DIRECTION = 73,
    /// `TANGENT_MAGNITUDE`
    TANGENT_MAGNITUDE = 74,
    /// `T_CURVATURE`
    T_CURVATURE = 75,
    /// `TANGENT_VEC`
    TANGENT_VEC = 76,
    /// `TANGENT_VEC_DERIVATIVE`
    TANGENT_VEC_DERIVATIVE = 77,
    /// `CONIC_CONSTRAINT`
    CONIC_CONSTRAINT = 78,
    /// `T_CURVATURE_DERIVATIVE`
    T_CURVATURE_DERIVATIVE = 80,
    /// `PGM_CENTROID_SPOKE`
    PGM_CENTROID_SPOKE = 81,
});

#[cfg(test)]
mod tests {
    use super::*;

    /// Return the members `(value, name)` of one enum of `spec/enums.json`.
    fn spec_members(enum_name: &str) -> Vec<(i32, String)> {
        let text = include_str!("../../../../spec/enums.json");
        let enums: serde_json::Value = serde_json::from_str(text).expect("spec/enums.json is valid JSON");
        let record = enums
            .as_array()
            .and_then(|all| all.iter().find(|e| e["name"] == enum_name))
            .unwrap_or_else(|| panic!("spec/enums.json has no enum {enum_name}"));
        record["members"]
            .as_array()
            .expect("the members are an array")
            .iter()
            .map(|m| {
                let value = m["value"]
                    .as_i64()
                    .and_then(|v| i32::try_from(v).ok())
                    .expect("a 32-bit member value");
                (value, m["name"].as_str().expect("a member name").to_owned())
            })
            .collect()
    }

    #[test]
    fn each_internal_geometry_text_has_its_constant() {
        for (value, name) in spec_members("DCM2_geometry_type") {
            assert_eq!(GeometryKind(value).name(), Some(name.as_str()), "value {value}");
        }
    }

    #[test]
    fn each_public_geometry_value_has_its_constant() {
        for (value, name) in spec_members("DCM_g_type") {
            let expected = name.strip_prefix("DCM_").expect("public names start with DCM_");
            assert_eq!(GeometryKind(value).name(), Some(expected), "value {value}");
        }
    }

    #[test]
    fn each_internal_constraint_text_has_its_constant() {
        let public: Vec<(i32, String)> = spec_members("DCM_d_type");
        for (value, name) in spec_members("DCM2_dimension_type") {
            // A public value keeps its public name. Its internal name is in its documentation.
            let expected = public
                .iter()
                .find(|(v, _)| *v == value)
                .map_or(name.clone(), |(_, n)| n.trim_start_matches("DCM_").to_owned());
            assert_eq!(ConstraintKind(value).name(), Some(expected.as_str()), "value {value}");
        }
    }

    #[test]
    fn each_public_constraint_value_has_its_constant() {
        for (value, name) in spec_members("DCM_d_type") {
            let expected = name.strip_prefix("DCM_").expect("public names start with DCM_");
            assert_eq!(ConstraintKind(value).name(), Some(expected), "value {value}");
        }
    }

    #[test]
    fn the_tables_are_in_value_order_without_repeats() {
        assert!(GeometryKind::NAMED.windows(2).all(|w| w[0].0 < w[1].0));
        assert!(ConstraintKind::NAMED.windows(2).all(|w| w[0].0 < w[1].0));
    }

    #[test]
    fn a_value_without_a_name_shows_its_number() {
        assert_eq!(ConstraintKind(42).name(), None);
        assert_eq!(ConstraintKind(42).to_string(), "ConstraintKind(42)");
        assert_eq!(GeometryKind::CONIC.to_string(), "CONIC");
    }
}
