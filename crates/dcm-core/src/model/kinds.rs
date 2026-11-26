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
/// The constructor of `DCM2_geometry_base` (0x5b3850) also stores the type bit of the type at offset 28
/// ([`Self::type_bit`]). The permitted-pair rules test that bit against the masks of
/// `crate::measure::allowed`.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
pub struct GeometryKind(pub i32);

/// The freedoms of each geometry type: `CSWTCH_1486` at 0xb99720, read by `DCM2_gm_degrees_of_freedom`
/// (0x5bf2b0).
const FREEDOMS: [u32; 28] = [
    2, 2, 3, 5, 3, 3, 3, 4, 4, 5, 3, 1, 2, 1, 2, 0, 2, 3, 1, 1, 1, 1, 0, 0, 0, 4, 3, 1,
];

/// The rigid-body freedoms of each geometry type: `CSWTCH_1489` at 0xb996a0, read by
/// `DCM2_gm_rigid_body_freedoms` (0x5bf2d0 and 0x5bf2f0).
const RIGID_BODY_FREEDOMS: [u32; 28] = [
    2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 1, 2, 1, 2, 0, 1, 2, 0, 0, 0, 0, 0, 0, 0, 2, 1, 1,
];

/// The type bit of each geometry type: `CSWTCH_1395` at 0xb997a0, read by `DCM2_type_to_type_bp` (0x5b3830).
///
/// The bit is not `1 << type`: the types 0 to 8 have their own bit, type 9 has bit 26, type 11 has bit 27,
/// and the types 10 and 12 to 27 have the bit `type - 2`.
const TYPE_BITS: [u32; 28] = [
    1 << 0,
    1 << 1,
    1 << 2,
    1 << 3,
    1 << 4,
    1 << 5,
    1 << 6,
    1 << 7,
    1 << 8,
    1 << 26,
    1 << 9,
    1 << 27,
    1 << 10,
    1 << 11,
    1 << 12,
    1 << 13,
    1 << 14,
    1 << 15,
    1 << 16,
    1 << 17,
    1 << 18,
    1 << 19,
    1 << 20,
    1 << 21,
    1 << 22,
    1 << 23,
    1 << 24,
    1 << 25,
];

impl GeometryKind {
    /// Return the position of the type in the tables, or `None` outside 0 to 27 (`T_NODE`).
    ///
    /// The original compares the type as an unsigned value with `T_NODE`, thus a negative type is out of range.
    fn table_index(self) -> Option<usize> {
        usize::try_from(self.0).ok().filter(|&index| index < FREEDOMS.len())
    }

    /// Return the freedoms of the type: `DCM2_gm_degrees_of_freedom` (0x5bf2b0). 0 outside the table.
    #[must_use]
    pub fn freedoms(self) -> u32 {
        self.table_index().map_or(0, |index| FREEDOMS[index])
    }

    /// Return the rigid-body freedoms of the type: `DCM2_gm_rigid_body_freedoms` (0x5bf2f0). 0 outside the table.
    #[must_use]
    pub fn rigid_body_freedoms(self) -> u32 {
        self.table_index().map_or(0, |index| RIGID_BODY_FREEDOMS[index])
    }

    /// Return the type bit of the type: `DCM2_type_to_type_bp` (0x5b3830).
    ///
    /// A type outside the table gives `0x200000`, which is also the bit of [`Self::NOT_GEOMETRY`].
    #[must_use]
    pub fn type_bit(self) -> u32 {
        self.table_index().map_or(0x0020_0000, |index| TYPE_BITS[index])
    }

    /// Return the measure class (alias) of the geometry class that the library makes for this type.
    ///
    /// The alias is virtual slot 3 of a geometry object. `DCM2_point::alias` (0x5b07b0) gives 0, and the
    /// circle, the fixed-radius circle, and the circular pattern use it. `DCM2_line::alias` (0x5b07c0) gives 1.
    /// `DCM2_ellipse::alias` (0x43c320) and `DCM2_parametric::alias` (0x76d270) give 3, and the parametric
    /// curves, splines, conics, and offset curves use the second. `DCM2_linear_pattern::alias` (0x5b0880)
    /// gives 16. The other types use `DCM2_geometry_base::alias` (0x5b03c0), which gives the same values for
    /// these types and the type itself for all other types.
    ///
    /// A copy (`DCM2_copy_geometry`) and a numeric geometry give the alias of the geometry that they hold.
    #[must_use]
    pub const fn class_alias(self) -> Self {
        match self {
            Self::POINT | Self::CIRCLE | Self::FIXED_RADIUS_CIRCLE | Self::CIRCULAR_PATTERN => Self::POINT,
            Self::ELLIPSE
            | Self::PARAMETRIC
            | Self::SPLINE
            | Self::CONIC
            | Self::OFFSET_PARAMETRIC
            | Self::OFFSET_ELLIPSE
            | Self::OFFSET_CONIC
            | Self::OFFSET_SPLINE => Self::ELLIPSE,
            other => other,
        }
    }
}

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

    /// Return the bytes of the original library, or `None` if the file is not present.
    ///
    /// `DCM_ORACLE_LIB` gives the path. The default is the input of the analysis next to this repository.
    fn original_library() -> Option<Vec<u8>> {
        let path = std::env::var_os("DCM_ORACLE_LIB").map_or_else(
            || std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../dcu2d/linux-78.3.0/input/libdcu2d.so"),
            std::path::PathBuf::from,
        );
        match std::fs::read(&path) {
            Ok(bytes) => Some(bytes),
            Err(error) => {
                eprintln!("skip: cannot read the original library {}: {error}", path.display());
                None
            }
        }
    }

    /// Read a table of 28 little-endian `u32` values at an address of the read-only segment.
    ///
    /// The third LOAD segment of the Linux build has the file offset 0xb87000 at the address 0xb87000,
    /// thus the file offset of a table is its address.
    fn table_at(bytes: &[u8], address: usize) -> Vec<u32> {
        bytes[address..address + 112]
            .chunks_exact(4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect()
    }

    #[test]
    fn the_tables_agree_with_the_original_library() {
        let Some(bytes) = original_library() else {
            return;
        };
        assert_eq!(table_at(&bytes, 0xb9_9720), FREEDOMS);
        assert_eq!(table_at(&bytes, 0xb9_96a0), RIGID_BODY_FREEDOMS);
        assert_eq!(table_at(&bytes, 0xb9_97a0), TYPE_BITS);
    }

    #[test]
    fn the_type_bits_are_all_different_and_the_default_is_not_geometry() {
        let mut seen = 0_u32;
        for bit in TYPE_BITS {
            assert_eq!(bit.count_ones(), 1);
            assert_eq!(seen & bit, 0);
            seen |= bit;
        }
        assert_eq!(GeometryKind(-1).type_bit(), GeometryKind::NOT_GEOMETRY.type_bit());
        assert_eq!(GeometryKind(28).freedoms(), 0);
        assert_eq!(GeometryKind(-3).rigid_body_freedoms(), 0);
    }

    #[test]
    fn the_class_aliases_agree_with_the_notes() {
        let expected = [
            (GeometryKind::POINT, 0),
            (GeometryKind::LINE, 1),
            (GeometryKind::CIRCLE, 0),
            (GeometryKind::ELLIPSE, 3),
            (GeometryKind::CONIC, 3),
            (GeometryKind::SET, 10),
            (GeometryKind::FIXED_RADIUS_CIRCLE, 0),
            (GeometryKind::LINEAR_PATTERN, 16),
            (GeometryKind::CIRCULAR_PATTERN, 0),
            (GeometryKind::OFFSET_SPLINE, 3),
            (GeometryKind::PATTERN_2D, 25),
            (GeometryKind::T_NODE, 27),
        ];
        for (kind, alias) in expected {
            assert_eq!(kind.class_alias(), GeometryKind(alias), "{kind}");
        }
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
