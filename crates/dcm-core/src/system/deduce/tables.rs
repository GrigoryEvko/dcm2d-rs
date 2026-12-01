//! The lookup tables of the deduce: `DCM2_deduce_data` (manager globals +2440).
//!
//! `DCM2_deduce_data::init_lookup_tables` (0x34e6d0) fills two byte tables at the first use (the flag +32480):
//!
//! - The row of the possible types (+0, 28 bytes for each of the 40 constraint types): `possible(type, g)` (0x3503d0)
//!   reads the byte `28·type + g`.
//! - The pair table (+1120, 784 bytes for each type): `constrainable_pair(type, g1, g2)` (0x350410) reads the byte
//!   `784·type + 28·g1 + g2 + 1120`.
//!
//! The values depend only on the type, the two geometry types, and their type bits (`DCM2_type_to_type_bp`,
//! 0x5b3830). Thus the port computes each byte when it is read. The original writes the pair row of a geometry type
//! only if the possible byte of that type is set, and each caller reads the pair byte only after a set possible byte.
//! The two functions here give that order of tests.

use crate::model::kinds::GeometryKind;

/// The types of the loop of `init_lookup_tables`: the bits of 0x473F4 (291828) give the types 2, 4, 5, 6, 7, 8, 9, 12,
/// 13, 14, and 18. The row of each other type is zero.
const TABLE_TYPES: u64 = 0x473F4;

/// The type bit of the geometry type `g` (`DCM2_type_to_type_bp`, 0x5b3830). O(1).
fn bit(g: i32) -> u32 {
    GeometryKind(g).type_bit()
}

/// `true` if the geometry type `g` is in 0 to 27, the size of each row. O(1).
fn in_row(g: i32) -> bool {
    (0..28).contains(&g)
}

/// `DCM2_deduce_data::possible(type, g)` (0x3503d0): `true` if the deduce can find a constraint of the type `d_type`
/// on a geometry of the type `g`. O(1).
///
/// | Type | Rule for the type bit b of g |
/// |---|---|
/// | 2 (CONCENTRIC) | g is 0 or 3, or b & 0x404 |
/// | 4, 5 (PARALLEL, PERPENDICULAR) | b & 0xF047F and b & 0xF407A |
/// | 6 (COINCIDENT) | b & 0xF047F |
/// | 7, 18 (TANGENT, NORMAL) | g is 1, or b & 0xF047C |
/// | 8, 9 (IDENTICAL, SYMMETRIC) | b & 0x40F |
/// | 12 (EQUAL_RADIUS) | b & 0x404 |
/// | 13, 14 (EQUAL_DISTANCE, MIDPOINT) | g is 0 or 1 |
#[must_use]
pub fn possible(d_type: i32, g: i32) -> bool {
    if !in_row(g) || !(0..40).contains(&d_type) || TABLE_TYPES >> d_type & 1 == 0 {
        return false;
    }
    let b = bit(g);
    match d_type {
        2 => g == 0 || g == 3 || b & 0x404 != 0,
        4 | 5 => b & 0xF_047F != 0 && b & 0xF_407A != 0,
        6 => b & 0xF_047F != 0,
        7 | 18 => g == 1 || b & 0xF_047C != 0,
        8 | 9 => b & 0x40F != 0,
        12 => b & 0x404 != 0,
        13 | 14 => g <= 1,
        _ => false,
    }
}

/// `DCM2_deduce_data::constrainable_pair(type, g1, g2)` (0x350410): `true` if the deduce can find a constraint of the
/// type `d_type` between a geometry of the type `g1` and a geometry of the type `g2`. The caller reads it only if
/// [`possible`] of `g1` is `true`. O(1).
///
/// With b1 and b2 the type bits of g1 and g2:
///
/// | Type | Rule |
/// |---|---|
/// | 2 | g2 is 0 or 3, or b2 & 0x404 |
/// | 4, 5 | b2 & 0xF047F and b2 & 0xF407A |
/// | 6 | g1 or g2 is 0, g1 is not g2, b1 & 0xF047F, and b2 & 0xF047F |
/// | 7, 18 | b2 & 0xF047C, or g2 is 1 and b1 & 0xF047C |
/// | 8, 9 | g1 is g2, or b1 & 0x404 and b2 & 0x404 |
/// | 12 | b2 & 0x404 |
/// | 13 | g1 and g2 are 0 or 1 |
/// | 14 | g1 is g2 |
#[must_use]
pub fn constrainable_pair(d_type: i32, g1: i32, g2: i32) -> bool {
    if !possible(d_type, g1) || !in_row(g2) {
        return false;
    }
    let (b1, b2) = (bit(g1), bit(g2));
    match d_type {
        2 => g2 == 0 || g2 == 3 || b2 & 0x404 != 0,
        4 | 5 => b2 & 0xF_047F != 0 && b2 & 0xF_407A != 0,
        6 => (g2 == 0 || g1 == 0) && g2 != g1 && b1 & 0xF_047F != 0 && b2 & 0xF_047F != 0,
        7 | 18 => b2 & 0xF_047C != 0 || (g2 == 1 && b1 & 0xF_047C != 0),
        8 | 9 => g2 == g1 || (b1 & 0x404 != 0 && b2 & 0x404 != 0),
        12 => b2 & 0x404 != 0,
        13 => (g1 | g2) <= 1,
        14 => g2 == g1,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_simple_types_give_the_rows_of_the_original() {
        // Point 0, line 1, circle 2.
        assert!(possible(4, 1) && !possible(4, 0) && !possible(4, 2));
        assert!(possible(2, 0) && possible(2, 2) && !possible(2, 1));
        assert!(possible(6, 0) && possible(6, 1) && possible(6, 2));
        assert!(possible(7, 1) && possible(7, 2) && !possible(7, 0));
        assert!(possible(8, 0) && possible(8, 1) && possible(8, 2));
        assert!(possible(12, 2) && !possible(12, 1));
        assert!(possible(13, 0) && possible(13, 1) && !possible(13, 2));
        assert!(!possible(0, 0) && !possible(3, 2) && !possible(40, 0));
    }

    #[test]
    fn the_pairs_follow_the_rules_of_each_type() {
        assert!(constrainable_pair(6, 0, 2) && constrainable_pair(6, 1, 0) && !constrainable_pair(6, 1, 2));
        assert!(!constrainable_pair(6, 0, 0));
        assert!(constrainable_pair(7, 1, 2) && !constrainable_pair(7, 1, 1) && constrainable_pair(7, 2, 1));
        assert!(constrainable_pair(8, 1, 1) && constrainable_pair(8, 2, 12) && !constrainable_pair(8, 0, 1));
        assert!(constrainable_pair(2, 2, 0) && constrainable_pair(2, 0, 2) && !constrainable_pair(2, 2, 1));
        assert!(constrainable_pair(13, 0, 1) && !constrainable_pair(13, 1, 2));
        assert!(constrainable_pair(14, 0, 0) && !constrainable_pair(14, 0, 1));
        // The pair byte of a type that is not possible is not read: the function gives `false`.
        assert!(!constrainable_pair(4, 0, 1));
    }
}
