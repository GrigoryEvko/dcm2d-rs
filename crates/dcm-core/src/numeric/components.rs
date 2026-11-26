//! The component numbers of a `DCM2_numeric_g` (the type +24 of the geometry of the g node +208), and the owner
//! component of `DCM2_subdiagram::find_dof(record, c)` (0xaa3b90).
//!
//! A numeric g record has one component for each freedom of its node. The original gives each component kind a number
//! that comes from the type of the geometry: the angle (`angle_component`, refer to
//! [`super::process::angle_component`]), the scales, the offsets, and the positions. `find_dof` gives a component
//! with a different owner the component of the owner with the same kind.

use super::process::angle_component;
use crate::model::kinds::GeometryKind;

/// The types of `DCM2_numeric_g::is_a_position_component` (0x74d4d0) with two position components (0 and 1): the
/// bits of 0x43E17FD.
const TWO_POSITION_TYPES: u64 = 0x43E_17FD;

/// `DCM2_numeric_g::scale_1_component()` (0x74d770): 3 for the types 7, 8, and 9, else −1. O(1).
///
/// # Panics
///
/// For the type 5, which asks the set of the node (`DCM2_g_node::my_set`).
#[must_use]
pub fn scale_1_component(kind: GeometryKind) -> i32 {
    assert!(
        kind.0 != 5,
        "scale_1_component (0x74d770) of the type 5 (DCM2_g_node::my_set) is not in the slice"
    );
    if (7..=9).contains(&kind.0) { 3 } else { -1 }
}

/// `DCM2_numeric_g::scale_2_component()` (0x74d810): 4 for the type 9, else −1. O(1).
#[must_use]
pub fn scale_2_component(kind: GeometryKind) -> i32 {
    if kind.0 == 9 { 4 } else { -1 }
}

/// `DCM2_numeric_g::offset_1_component()` (0x74d620): 2 for the types 2, 12, 17, and 25, 3 for the types 3, 7, 8, and
/// 9, 0 for the type 16, 5 for the type 19, else −1. O(1).
///
/// # Panics
///
/// For the types 18, 20, and 21, which ask the offset base of the node (`DCM2_subdiagram::contains` and
/// `g_has_active_dependees`).
#[must_use]
pub fn offset_1_component(kind: GeometryKind) -> i32 {
    match kind.0 {
        2 | 12 | 17 | 25 => 2,
        3 | 7..=9 => 3,
        16 => 0,
        19 => 5,
        18 | 20 | 21 => panic!(
            "offset_1_component (0x74d620) of the type {} (the offset base) is not in the slice",
            kind.0
        ),
        _ => -1,
    }
}

/// `DCM2_numeric_g::offset_2_component()` (0x74d730): 3 for the type 25, 4 for the types 3, 9, and 19, else −1. O(1).
#[must_use]
pub fn offset_2_component(kind: GeometryKind) -> i32 {
    match kind.0 {
        25 => 3,
        9 | 3 | 19 => 4,
        _ => -1,
    }
}

/// `DCM2_numeric_g::is_a_position_component(c)` (0x74d4d0): the components 0 and 1 for the types of 0x43E17FD, the
/// component 0 for a line (type 1), else `false`. O(1).
#[must_use]
pub fn is_a_position_component(kind: GeometryKind, c: i32) -> bool {
    match u32::try_from(kind.0) {
        Ok(t) if t <= 26 && (TWO_POSITION_TYPES >> t) & 1 != 0 => u32::try_from(c).is_ok_and(|c| c <= 1),
        Ok(1) => c == 0,
        _ => false,
    }
}

/// The component of the owner that `DCM2_subdiagram::find_dof(record, c)` (0xaa3b90) reads for the component `c` of
/// a record of the type `kind`, with an owner of the type `owner`. O(1).
///
/// 1. The angle component of the record gives the angle component of the owner.
/// 2. Else the first scale, the second scale, and (for a component that is not a position) the first and the second
///    offset give the same kind of component of the owner.
/// 3. Each other component gives the same number `c`.
///
/// # Panics
///
/// For an angle component that has a different number in the owner: the original then sets the byte +52 of the record
/// and of the records of the list at +32, which is not in the slice. Also for the panics of the component functions.
#[must_use]
pub fn owner_component(kind: GeometryKind, owner: GeometryKind, c: i32) -> i32 {
    if c == angle_component(kind) {
        let v = angle_component(owner);
        assert!(
            v == c,
            "find_dof (0xaa3b90) of the angle component {c} of the type {} with an owner of the type {} (the byte +52) \
             is not in the slice",
            kind.0,
            owner.0
        );
        return v;
    }
    if c == scale_1_component(kind) {
        return scale_1_component(owner);
    }
    if c == scale_2_component(kind) {
        return scale_2_component(owner);
    }
    if !is_a_position_component(kind, c) {
        if c == offset_1_component(kind) {
            return offset_1_component(owner);
        }
        if c == offset_2_component(kind) {
            return offset_2_component(owner);
        }
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_angle_of_a_pattern_is_the_angle_of_its_line() {
        assert_eq!(owner_component(GeometryKind::LINEAR_PATTERN, GeometryKind::LINE, 1), 1);
        assert_eq!(owner_component(GeometryKind::LINE, GeometryKind::LINE, 1), 1);
        assert_eq!(owner_component(GeometryKind::LINE, GeometryKind::LINE, 0), 0);
    }

    #[test]
    fn the_offset_of_a_linear_pattern_is_the_component_0() {
        assert_eq!(offset_1_component(GeometryKind::LINEAR_PATTERN), 0);
        assert!(!is_a_position_component(GeometryKind::LINEAR_PATTERN, 0));
        assert_eq!(owner_component(GeometryKind::LINEAR_PATTERN, GeometryKind(17), 0), 2);
        assert_eq!(owner_component(GeometryKind::LINEAR_PATTERN, GeometryKind::LINE, 0), -1);
    }

    #[test]
    fn the_positions_and_the_scales() {
        assert!(is_a_position_component(GeometryKind(0), 1) && !is_a_position_component(GeometryKind(0), 2));
        assert!(is_a_position_component(GeometryKind::LINE, 0) && !is_a_position_component(GeometryKind::LINE, 1));
        assert_eq!(
            (scale_1_component(GeometryKind(9)), scale_2_component(GeometryKind(9))),
            (3, 4)
        );
        assert_eq!(
            (scale_1_component(GeometryKind(1)), scale_2_component(GeometryKind(1))),
            (-1, -1)
        );
        assert_eq!(offset_2_component(GeometryKind(19)), 4);
        assert_eq!(owner_component(GeometryKind(2), GeometryKind(2), 2), 2);
    }

    #[test]
    #[should_panic(expected = "the byte +52")]
    fn an_angle_with_a_different_number_in_the_owner_stops() {
        let _ = owner_component(GeometryKind::LINE, GeometryKind(2), 1);
    }
}
