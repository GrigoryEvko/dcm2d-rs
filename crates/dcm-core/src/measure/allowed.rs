//! The permitted geometries of each constraint type, and the number of equations of a constraint.
//!
//! `add_d` and `add_r` accept a constraint only if `DCM2_dm_allowed` gives `true` (notes section 43).
//! These rules decide which models the library accepts, thus the C interface must give the same answers.
//!
//! The functions read each geometry through [`GeometryFacts`]: its type (offset 24), its type bit
//! (offset 28), its alias (slot 3), and three identities for copies and offset curves.

use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The geometries that have a distance: points, lines, circles, ellipses, curves, conics, fixed-radius
/// circles, and offset curves.
pub const DISTANCE_MASK: u32 = 0x000F_047F;
/// The geometries that have a direction: lines, ellipses, curves, conics, linear patterns, and offset curves.
pub const ANGLE_MASK: u32 = 0x000F_407A;
/// The geometries that have a centre: points, circles, ellipses, and fixed-radius circles.
pub const CONCENTRIC_MASK: u32 = 0x0000_040D;
/// The geometries that have a radius: circles and fixed-radius circles.
pub const RADIUS_MASK: u32 = 0x0000_0404;
/// The geometries that a tangent needs on one side: all distance geometries except points and lines.
pub const TANGENT_MASK: u32 = 0x000F_047C;
/// The offset curves (types 18 to 21).
pub const OFFSET_MASK: u32 = 0x000F_0000;

/// The facts of one geometry that the permitted-pair rules read.
pub trait GeometryFacts {
    /// A value that identifies a geometry object. The original compares addresses.
    type Identity: Eq;

    /// The type at offset 24.
    fn kind(&self) -> GeometryKind;

    /// The alias: virtual slot 3. For a plain geometry this is [`GeometryKind::class_alias`].
    fn alias(&self) -> GeometryKind {
        self.kind().class_alias()
    }

    /// The type bit at offset 28. The constructor sets it from the type.
    fn type_bit(&self) -> u32 {
        self.kind().type_bit()
    }

    /// The identity of the object.
    fn identity(&self) -> Self::Identity;

    /// The original geometry of a copy: `copy_base` (slot 121) of `geometry()` (slot 19). A geometry that is
    /// not a copy gives itself (`DCM2_geometry::copy_base`, 0x5d3c10).
    fn copy_base(&self) -> Self::Identity;

    /// The base curve of an offset curve: `offset_parent` (slot 114) of `geometry()`. A geometry that is not
    /// an offset curve gives itself (`DCM2_geometry::offset_parent`, 0x5da4c0).
    fn offset_parent(&self) -> Self::Identity;

    /// `a_copy_parametric` (slot 123). The base implementation gives `false`.
    fn is_copy_parametric(&self) -> bool {
        false
    }
}

/// Return `true` if the type bit of `g` has a bit of `mask`.
fn has<G: GeometryFacts + ?Sized>(g: &G, mask: u32) -> bool {
    g.type_bit() & mask != 0
}

/// Return `true` if `kind` is one of the types `first..=last`, as the original tests it: an unsigned
/// subtraction. O(1).
fn in_range(kind: GeometryKind, first: i32, last: i32) -> bool {
    kind.0 >= first && kind.0 <= last
}

/// Return `true` if a curve kind has the alias 3 or is a line or a circle, for the derivative rules.
fn line_circle_or_curve(kind: GeometryKind, alias: GeometryKind) -> bool {
    in_range(kind, 1, 2) || alias == GeometryKind::ELLIPSE
}

/// The permitted geometry of a constraint on one geometry (an r node):
/// `DCM2_dm_allowed(DCM2_dimension_type, DCM2_geometry_base *, nullptr)` (0x38b500).
#[must_use]
pub fn allowed_one<G: GeometryFacts + ?Sized>(constraint: ConstraintKind, g: &G) -> bool {
    let kind = g.kind();
    let alias = g.alias();
    match constraint.0 {
        3 => kind == GeometryKind::FIXED_RADIUS_CIRCLE || kind == GeometryKind::CIRCLE,
        10 | 11 => kind == GeometryKind::ELLIPSE,
        19..=22 => kind != GeometryKind::ELLIPSE && alias == GeometryKind::ELLIPSE,
        25 => alias == GeometryKind::ELLIPSE,
        27 => in_range(kind, 16, 17),
        28 | 29 => kind == GeometryKind::PATTERN_2D,
        // The original calls DCM2_type_to_type_bp here, not the field at offset 28.
        32 => kind.type_bit() & DISTANCE_MASK != 0 || in_range(kind, 7, 11),
        33 => kind == GeometryKind::FIXED_RADIUS_CIRCLE || in_range(kind, 2, 3),
        34 => has(g, ANGLE_MASK) || in_range(kind, 7, 10),
        35 | 37 => kind == GeometryKind::CONIC,
        36 => alias == GeometryKind::ELLIPSE && !in_range(kind, 3, 4),
        39 => kind == GeometryKind::DISTANCE_SIZE,
        _ => false,
    }
}

/// The permitted geometries of a constraint on two geometries:
/// `DCM2_dm_allowed(DCM2_dimension_type, DCM2_geometry_base *, DCM2_geometry_base *)` (0x38b500).
#[must_use]
pub fn allowed_two<G: GeometryFacts + ?Sized>(constraint: ConstraintKind, a: &G, b: &G) -> bool {
    let (kind_a, kind_b) = (a.kind(), b.kind());
    // Sets and pattern nodes take part in no constraint on two geometries.
    if kind_a == GeometryKind::SET
        || kind_b == GeometryKind::SET
        || in_range(kind_b, 16, 17)
        || in_range(kind_a, 16, 17)
    {
        return false;
    }
    // The original sorts the two types and their aliases by type: (low, low_alias) <= (high, high_alias).
    let (low, low_alias, high, high_alias) = if kind_b < kind_a {
        (kind_b, b.alias(), kind_a, a.alias())
    } else {
        (kind_a, a.alias(), kind_b, b.alias())
    };
    let point = GeometryKind::POINT;
    let line = GeometryKind::LINE;
    let ellipse = GeometryKind::ELLIPSE;
    let offset_parents_differ = || a.offset_parent() != b.offset_parent();
    match constraint.0 {
        0 => has(a, DISTANCE_MASK) && has(b, DISTANCE_MASK),
        1 | 4 | 5 => has(a, ANGLE_MASK) && has(b, ANGLE_MASK),
        2 => {
            if low == GeometryKind::CONIC {
                high == point
            } else if high == GeometryKind::CONIC {
                low == point
            } else {
                has(a, CONCENTRIC_MASK) && has(b, CONCENTRIC_MASK)
            }
        }
        6 => {
            if !has(a, DISTANCE_MASK) || !has(b, DISTANCE_MASK) {
                false
            } else if low == point
                || high == point
                || (has(a, RADIUS_MASK) && has(b, RADIUS_MASK))
                || a.copy_base() == b.copy_base()
            {
                // A point, two radius geometries, or two copies of one geometry.
                true
            } else if !has(a, OFFSET_MASK) && !has(b, OFFSET_MASK) {
                low == high
            } else {
                a.offset_parent() == b.offset_parent()
            }
        }
        7 | 18 => {
            low != point
                && high != point
                && has(a, DISTANCE_MASK)
                && has(b, DISTANCE_MASK)
                && (a.type_bit() | b.type_bit()) & TANGENT_MASK != 0
        }
        12 => has(a, RADIUS_MASK) && has(b, RADIUS_MASK),
        // The original tests the type of the first geometry, not the lower type.
        15 | 24 => in_range(kind_a, 4, 5),
        19 => {
            let low_ok = if low == line {
                high != line
            } else {
                low_alias == ellipse
            };
            low_ok && (high == line || high_alias == ellipse) && offset_parents_differ()
        }
        20 => {
            if low == line && high == line {
                return false;
            }
            if high == GeometryKind::CIRCLE && in_range(low, 1, 2) {
                return false;
            }
            if !in_range(low, 1, 2) && low_alias != ellipse {
                return false;
            }
            line_circle_or_curve(high, high_alias) && offset_parents_differ()
        }
        21 | 22 => low_alias == ellipse && high_alias == ellipse && offset_parents_differ(),
        36 => {
            if low == line && high == line {
                return false;
            }
            if high == GeometryKind::CIRCLE && in_range(low, 1, 2) {
                return false;
            }
            if !line_circle_or_curve(low, low_alias) || !line_circle_or_curve(high, high_alias) {
                return false;
            }
            low != GeometryKind::PARAMETRIC && high != GeometryKind::PARAMETRIC && offset_parents_differ()
        }
        44 | 45 => low == ellipse && high == ellipse,
        78 => high == GeometryKind::CONIC && low == point,
        _ => false,
    }
}

/// The permitted geometries of a constraint on three geometries:
/// `DCM2_dm_allowed(DCM2_dimension_type, DCM2_geometry *, DCM2_geometry *, DCM2_geometry *)` (0x38ba40).
///
/// The third geometry is the axis, the pattern node, the midpoint, the transform, or the circle.
#[must_use]
pub fn allowed_three<G: GeometryFacts + ?Sized>(constraint: ConstraintKind, a: &G, b: &G, third: &G) -> bool {
    let (kind_a, kind_b, kind_third) = (a.kind(), b.kind(), third.kind());
    // The test that SYMMETRIC and PATTERNED share at the end.
    let same_shape = || {
        let same_or_radii = kind_a == kind_b || (has(a, RADIUS_MASK) && has(b, RADIUS_MASK));
        same_or_radii && (in_range(kind_a, 0, 6) || kind_a == GeometryKind::FIXED_RADIUS_CIRCLE)
    };
    // A curve type for the PATTERNED rule: 4 to 6 or 18 to 21.
    let curve = |kind: GeometryKind| in_range(kind, 4, 6) || in_range(kind, 18, 21);
    match constraint.0 {
        9 => third.kind() == GeometryKind::LINE && a.copy_base() != b.copy_base() && same_shape(),
        16 => {
            if !in_range(kind_third, 16, 17) {
                return false;
            }
            if (a.is_copy_parametric() && curve(b.kind())) || (b.is_copy_parametric() && curve(a.kind())) {
                return true;
            }
            same_shape()
        }
        14 => kind_third == GeometryKind::POINT && kind_a == kind_b && in_range(kind_a, 0, 1),
        26 => true,
        30 => {
            if kind_third != GeometryKind::RELATIVE_TRANSFORM {
                return false;
            }
            if a.is_copy_parametric() || b.is_copy_parametric() {
                a.copy_base() == b.copy_base()
            } else {
                in_range(kind_a, 0, 6) && kind_b == kind_a
            }
        }
        31 => kind_third == GeometryKind::CIRCLE && kind_a == kind_b && kind_a == GeometryKind::POINT,
        _ => false,
    }
}

/// The permitted geometries of a constraint on four geometries:
/// `DCM2_dm_allowed(DCM2_dimension_type, DCM2_geometry *, DCM2_geometry *, DCM2_geometry *, DCM2_geometry *)`
/// (0x38bcb0).
///
/// Only EQUAL_DISTANCE (13) has four geometries: the distance `a`-`b` equals the distance `c`-`d`. The two
/// pairs must differ, also in the reverse order, and each alias must be 0, 1, or 3.
#[must_use]
pub fn allowed_four<G: GeometryFacts + ?Sized>(constraint: ConstraintKind, a: &G, b: &G, c: &G, d: &G) -> bool {
    if constraint != ConstraintKind::EQUAL_DISTANCE {
        return false;
    }
    let (ia, ib, ic, id) = (a.identity(), b.identity(), c.identity(), d.identity());
    if (ib == id && ia == ic) || (ic == ib && ia == id) {
        return false;
    }
    let distance_alias = |g: &G| {
        let alias = g.alias();
        in_range(alias, 0, 1) || alias == GeometryKind::ELLIPSE
    };
    distance_alias(a) && distance_alias(b) && distance_alias(c) && distance_alias(d)
}

/// The number of equations of a constraint between two geometries: `DCM2_dm_n_constraints` (0x38b3d0).
///
/// The result is -1 for the types 23, 68, 69, and 70 (the PGM offset and the loop dimensions), as in the
/// original.
#[must_use]
pub fn n_constraints<G: GeometryFacts + ?Sized>(constraint: ConstraintKind, a: &G, b: &G) -> i32 {
    let freedoms = |g: &G| i32::try_from(g.kind().freedoms()).unwrap_or(i32::MAX);
    let rigid = |g: &G| i32::try_from(g.kind().rigid_body_freedoms()).unwrap_or(i32::MAX);
    let value = constraint.0;
    match value {
        // The bit mask 0xFDBB over the types 0 to 16.
        0 | 1 | 3 | 4 | 5 | 7 | 8 | 10..=15 => 1,
        // The bit mask 0x10200: SYMMETRIC and PATTERNED.
        9 | 16 => freedoms(a),
        2 => 2,
        17..=20 | 24 | 25 | 31 | 35 | 36 | 38 | 39 | 44..=52 | 56..=59 | 63 | 67 | 71..=75 | 80 => 1,
        21 | 22 | 43 | 53..=55 | 76..=78 | 81 => 2,
        23 | 68..=70 => -1,
        26 | 62 => freedoms(a),
        30 | 60 | 66 | 79 => 0,
        40 | 41 | 64 | 65 => rigid(a),
        42 => {
            if has(a, OFFSET_MASK) {
                3
            } else {
                rigid(a)
            }
        }
        // COINCIDENT and all other types: the rule of the two types.
        _ => {
            // Virtual slot 5 (`copy_base_type`, 0x5d3cf0) gives the type at offset 24 for all classes.
            let (kind_a, kind_b) = (a.kind(), b.kind());
            if kind_a != kind_b {
                let circle_pair = (kind_a == GeometryKind::FIXED_RADIUS_CIRCLE && kind_b == GeometryKind::CIRCLE)
                    || (kind_b == GeometryKind::FIXED_RADIUS_CIRCLE && kind_a == GeometryKind::CIRCLE);
                if circle_pair { 3 } else { 1 }
            } else if kind_a == GeometryKind::LINE {
                1
            } else {
                freedoms(a)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A test geometry: an identity, a type, and the optional identities of a copy and an offset curve.
    #[derive(Clone, Copy)]
    struct G {
        id: u32,
        kind: GeometryKind,
        copy_of: Option<u32>,
        offset_of: Option<u32>,
        copy_parametric: bool,
    }

    impl G {
        fn new(id: u32, kind: GeometryKind) -> Self {
            Self {
                id,
                kind,
                copy_of: None,
                offset_of: None,
                copy_parametric: false,
            }
        }
    }

    impl GeometryFacts for G {
        type Identity = u32;
        fn kind(&self) -> GeometryKind {
            self.kind
        }
        fn identity(&self) -> u32 {
            self.id
        }
        fn copy_base(&self) -> u32 {
            self.copy_of.unwrap_or(self.id)
        }
        fn offset_parent(&self) -> u32 {
            self.offset_of.unwrap_or(self.id)
        }
        fn is_copy_parametric(&self) -> bool {
            self.copy_parametric
        }
    }

    use ConstraintKind as C;
    use GeometryKind as K;

    fn two(constraint: ConstraintKind, a: GeometryKind, b: GeometryKind) -> bool {
        allowed_two(constraint, &G::new(1, a), &G::new(2, b))
    }

    #[test]
    fn the_masks_select_the_types_of_the_notes() {
        let types_of =
            |mask: u32| -> Vec<i32> { (0..28).filter(|&t| GeometryKind(t).type_bit() & mask != 0).collect() };
        assert_eq!(types_of(DISTANCE_MASK), [0, 1, 2, 3, 4, 5, 6, 12, 18, 19, 20, 21]);
        assert_eq!(types_of(ANGLE_MASK), [1, 3, 4, 5, 6, 16, 18, 19, 20, 21]);
        assert_eq!(types_of(CONCENTRIC_MASK), [0, 2, 3, 12]);
        assert_eq!(types_of(RADIUS_MASK), [2, 12]);
        assert_eq!(types_of(TANGENT_MASK), [2, 3, 4, 5, 6, 12, 18, 19, 20, 21]);
        assert_eq!(types_of(OFFSET_MASK), [18, 19, 20, 21]);
    }

    #[test]
    fn distances_and_angles() {
        assert!(two(C::DISTANCE, K::POINT, K::LINE));
        assert!(two(C::DISTANCE, K::CIRCLE, K::OFFSET_SPLINE));
        assert!(!two(C::DISTANCE, K::POINT, K::NUMBER));
        assert!(two(C::ANGLE, K::LINE, K::ELLIPSE));
        assert!(!two(C::ANGLE, K::POINT, K::LINE));
        assert!(!two(C::PARALLEL, K::CIRCLE, K::LINE));
        assert!(two(C::PERPENDICULAR, K::LINE, K::LINE));
    }

    #[test]
    fn sets_and_pattern_nodes_take_no_two_geometry_constraint() {
        assert!(!two(C::DISTANCE, K::SET, K::POINT));
        assert!(!two(C::ANGLE, K::LINEAR_PATTERN, K::LINE));
        assert!(!two(C::DISTANCE, K::POINT, K::CIRCULAR_PATTERN));
    }

    #[test]
    fn concentric_takes_a_conic_only_with_a_point() {
        assert!(two(C::CONCENTRIC, K::POINT, K::CIRCLE));
        assert!(two(C::CONCENTRIC, K::CONIC, K::POINT));
        assert!(!two(C::CONCENTRIC, K::CONIC, K::CIRCLE));
        assert!(!two(C::CONCENTRIC, K::CONIC, K::CONIC));
        assert!(!two(C::CONCENTRIC, K::LINE, K::CIRCLE));
    }

    #[test]
    fn coincident_rules() {
        assert!(two(C::COINCIDENT, K::POINT, K::SPLINE));
        assert!(two(C::COINCIDENT, K::CIRCLE, K::FIXED_RADIUS_CIRCLE));
        assert!(two(C::COINCIDENT, K::LINE, K::LINE));
        assert!(!two(C::COINCIDENT, K::LINE, K::CIRCLE));
        // Two offset curves need the same base curve.
        let base_a = G {
            offset_of: Some(9),
            ..G::new(1, K::OFFSET_SPLINE)
        };
        let base_b = G {
            offset_of: Some(9),
            ..G::new(2, K::OFFSET_PARAMETRIC)
        };
        let other = G {
            offset_of: Some(8),
            ..G::new(3, K::OFFSET_PARAMETRIC)
        };
        assert!(allowed_two(C::COINCIDENT, &base_a, &base_b));
        assert!(!allowed_two(C::COINCIDENT, &base_a, &other));
        // A copy of the same geometry.
        let copy = G {
            copy_of: Some(5),
            ..G::new(1, K::LINE)
        };
        let original = G::new(5, K::ELLIPSE);
        assert!(allowed_two(C::COINCIDENT, &copy, &original));
    }

    #[test]
    fn tangent_needs_one_curved_geometry_and_no_point() {
        assert!(two(C::TANGENT, K::LINE, K::CIRCLE));
        assert!(!two(C::TANGENT, K::LINE, K::LINE));
        assert!(!two(C::TANGENT, K::POINT, K::CIRCLE));
        assert!(two(C::NORMAL, K::SPLINE, K::LINE));
    }

    #[test]
    fn derivative_rules() {
        assert!(!two(C::EQUAL_DIRECTION, K::LINE, K::LINE));
        assert!(two(C::EQUAL_DIRECTION, K::LINE, K::SPLINE));
        assert!(!two(C::EQUAL_DIRECTION, K::POINT, K::SPLINE));
        assert!(!two(C::EQUAL_CURVATURE, K::LINE, K::CIRCLE));
        assert!(!two(C::EQUAL_CURVATURE, K::CIRCLE, K::CIRCLE));
        assert!(two(C::EQUAL_CURVATURE, K::CIRCLE, K::SPLINE));
        assert!(two(C::EQUAL_FIRST_DERIVATIVE, K::SPLINE, K::CONIC));
        assert!(!two(C::EQUAL_FIRST_DERIVATIVE, K::LINE, K::SPLINE));
        assert!(!two(C::EQUAL_CURVATURE_DERIVATIVE, K::PARAMETRIC, K::SPLINE));
        assert!(two(C::EQUAL_CURVATURE_DERIVATIVE, K::SPLINE, K::SPLINE));
        // The same base curve is not permitted.
        let a = G {
            offset_of: Some(7),
            ..G::new(1, K::OFFSET_SPLINE)
        };
        let b = G::new(7, K::SPLINE);
        assert!(!allowed_two(C::EQUAL_DIRECTION, &a, &b));
    }

    #[test]
    fn one_geometry_rules() {
        let one = |c, k| allowed_one(c, &G::new(1, k));
        assert!(one(C::RADIUS, K::CIRCLE));
        assert!(one(C::RADIUS, K::FIXED_RADIUS_CIRCLE));
        assert!(!one(C::RADIUS, K::ELLIPSE));
        assert!(one(C::MAJOR_RADIUS, K::ELLIPSE));
        assert!(one(C::CURVE_LENGTH, K::SPLINE));
        assert!(one(C::PATTERN_VALUE, K::CIRCULAR_PATTERN));
        assert!(one(C::LOCK_WHOLE, K::SET));
        assert!(one(C::LOCK_WHOLE, K::POINT));
        assert!(!one(C::LOCK_WHOLE, K::NUMBER));
        assert!(one(C::LOCK_CENTRE, K::ELLIPSE));
        assert!(one(C::LOCK_DIRECTION, K::LINEAR_PATTERN));
        assert!(!one(C::LOCK_DIRECTION, K::POINT));
        assert!(one(C::CONIC_RHO, K::CONIC));
        assert!(one(C::DISTANCE_SIZE_VALUE, K::DISTANCE_SIZE));
        assert!(!one(C::DISTANCE, K::POINT));
    }

    #[test]
    fn three_geometry_rules() {
        let three = |c, a, b, t| allowed_three(c, &G::new(1, a), &G::new(2, b), &G::new(3, t));
        assert!(three(C::SYMMETRIC, K::POINT, K::POINT, K::LINE));
        assert!(three(C::SYMMETRIC, K::CIRCLE, K::FIXED_RADIUS_CIRCLE, K::LINE));
        assert!(!three(C::SYMMETRIC, K::POINT, K::LINE, K::LINE));
        assert!(!three(C::SYMMETRIC, K::POINT, K::POINT, K::POINT));
        assert!(three(C::PATTERNED, K::LINE, K::LINE, K::LINEAR_PATTERN));
        assert!(three(C::MIDPOINT, K::LINE, K::LINE, K::POINT));
        assert!(!three(C::MIDPOINT, K::CIRCLE, K::CIRCLE, K::POINT));
        assert!(three(C::ARC_LENGTH, K::POINT, K::POINT, K::CIRCLE));
        assert!(three(
            C::EQUAL_RELATIVE_TRANSFORM,
            K::SPLINE,
            K::SPLINE,
            K::RELATIVE_TRANSFORM
        ));
        assert!(three(C::PATTERNED_2D, K::NUMBER, K::VECTOR, K::SET));
    }

    #[test]
    fn equal_distance_needs_two_different_pairs() {
        let p: Vec<G> = (1..=4).map(|id| G::new(id, K::POINT)).collect();
        assert!(allowed_four(C::EQUAL_DISTANCE, &p[0], &p[1], &p[2], &p[3]));
        assert!(!allowed_four(C::EQUAL_DISTANCE, &p[0], &p[1], &p[0], &p[1]));
        assert!(!allowed_four(C::EQUAL_DISTANCE, &p[0], &p[1], &p[1], &p[0]));
        let circle = G::new(5, K::CIRCLE);
        assert!(allowed_four(C::EQUAL_DISTANCE, &p[0], &circle, &p[2], &p[3]));
        let number = G::new(6, K::NUMBER);
        assert!(!allowed_four(C::EQUAL_DISTANCE, &p[0], &number, &p[2], &p[3]));
        assert!(!allowed_four(C::DISTANCE, &p[0], &p[1], &p[2], &p[3]));
    }

    #[test]
    fn row_counts() {
        let n = |c, a, b| n_constraints(c, &G::new(1, a), &G::new(2, b));
        assert_eq!(n(C::DISTANCE, K::POINT, K::POINT), 1);
        assert_eq!(n(C::CONCENTRIC, K::POINT, K::CIRCLE), 2);
        assert_eq!(n(C::COINCIDENT, K::POINT, K::POINT), 2);
        assert_eq!(n(C::COINCIDENT, K::CIRCLE, K::CIRCLE), 3);
        assert_eq!(n(C::COINCIDENT, K::CIRCLE, K::FIXED_RADIUS_CIRCLE), 3);
        assert_eq!(n(C::COINCIDENT, K::LINE, K::LINE), 1);
        assert_eq!(n(C::COINCIDENT, K::POINT, K::LINE), 1);
        assert_eq!(n(C::COINCIDENT, K::ELLIPSE, K::ELLIPSE), 5);
        assert_eq!(n(C::SYMMETRIC, K::CIRCLE, K::CIRCLE), 3);
        assert_eq!(n(C::EQUAL_FIRST_DERIVATIVE, K::SPLINE, K::SPLINE), 2);
        assert_eq!(n(C::DIRECTED_DISTANCE, K::POINT, K::POINT), 2);
        assert_eq!(n(C::PGM_OFFSET, K::LINE, K::LINE), -1);
        assert_eq!(n(C::EQUAL_RELATIVE_TRANSFORM, K::LINE, K::LINE), 0);
        assert_eq!(n(C::SYMMETRY, K::CIRCLE, K::CIRCLE), 2);
        assert_eq!(n(ConstraintKind(42), K::OFFSET_SPLINE, K::LINE), 3);
        assert_eq!(n(ConstraintKind(42), K::ELLIPSE, K::LINE), 3);
    }
}
