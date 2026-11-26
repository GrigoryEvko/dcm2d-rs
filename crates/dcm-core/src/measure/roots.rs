//! The roots of a constraint: the circle roots, the line roots, and their half spaces (notes sections 41
//! and 98).
//!
//! A root selects one of the solutions of a constraint. The dimension data keeps two roots (+100 and +104).
//! The original stores each root as an `int`. [`CircleRoot`] and [`LineRoot`] give the functions of the
//! `DCM2_dm_*` units for the two kinds.
//!
//! A circle root has two forms:
//!
//! - A minimum-distance root, 0 to 8: the table of `DCM2_dm_circle_signs` gives three signs s1, s2, and s3.
//! - A root with the bit 0x40: the bits 0, 1, and 2 give the three signs directly. The bits 0x08, 0x10, and
//!   0x20 mark the ambiguous components.

use d3u::geom::Vec2;
use dcm_types::enums::HalfSpace;

use crate::branch;
use crate::model::kinds::GeometryKind;

/// The bit of a circle root that is not a minimum-distance root.
pub const NON_MINIMUM: i32 = 0x40;

/// The table of `DCM2_dm_build_circle_root` at 0xb88e40: the minimum-distance root of each sign index
/// `[s1 > 0] + 2·[s2 > 0] + 4·[s3 > 0]`.
const ROOT_OF_SIGN_INDEX: [i32; 8] = [6, 2, 7, 5, 3, 8, 1, 4];

/// A circle root: the `int` of the dimension data for a constraint with a circle.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub struct CircleRoot(pub i32);

impl CircleRoot {
    /// Make a root from three signs: `DCM2_dm_build_circle_root(non_min, s1, s2, s3)` (0x2b6b00).
    ///
    /// The compares are signed, thus a sign of 0 counts as negative. With `non_minimum`, the result is the
    /// sign index with the bit 0x40. If not, it is the minimum-distance root of the index.
    #[must_use]
    pub fn build(non_minimum: bool, s1: i32, s2: i32, s3: i32) -> Self {
        let index = sign_index(s1, s2, s3);
        if non_minimum {
            Self(index as i32 | NON_MINIMUM)
        } else {
            Self(ROOT_OF_SIGN_INDEX[index])
        }
    }

    /// Return the three signs: `DCM2_dm_circle_signs` (0x2b5f60). O(1).
    ///
    /// The bit 0x40 is tested first. Thus a negative root (for example −1) gives the signs of its bits. A root
    /// with no bit 0x40 and no table entry (0, more than 8, or negative) gives (0, 0, +1).
    #[must_use]
    pub const fn signs(self) -> [i32; 3] {
        let root = self.0;
        if root & NON_MINIMUM != 0 {
            return [bit_sign(root, 1), bit_sign(root, 2), bit_sign(root, 4)];
        }
        match root {
            1 => [-1, 1, 1],
            2 => [1, -1, -1],
            3 => [-1, -1, 1],
            4 => [1, 1, 1],
            5 => [1, 1, -1],
            6 => [-1, -1, -1],
            7 => [-1, 1, -1],
            8 => [1, -1, 1],
            _ => [0, 0, 1],
        }
    }

    /// Return `true` for a minimum-distance root: `DCM2_dm_is_min_dist_root` (0x2b5f50), bit 6 clear.
    #[must_use]
    pub const fn is_minimum_distance(self) -> bool {
        self.0 & NON_MINIMUM == 0
    }

    /// Return `true` if the circles touch on the outside: `DCM2_dm_circle_root_tangent_outside` (0x2b6e20).
    ///
    /// With the bit 0x40, the result is bit 0 XOR bit 1 (s1 ≠ s2). If not, the roots 1, 2, 7, and 8 give
    /// `true`, and all other values `false`.
    #[must_use]
    pub const fn tangent_outside(self) -> bool {
        let root = self.0;
        if root & NON_MINIMUM != 0 {
            return (root & 1 != 0) != (root & 2 != 0);
        }
        matches!(root, 1 | 2 | 7 | 8)
    }

    /// Return `true` if component `k` is ambiguous: `DCM2_dm_comp_is_ambiguous(root, k)` (0x2b66b0).
    ///
    /// The mask is `(1 << (k + 3)) + 0x40`, with the shift count modulo 32 as `shl` does. The code adds and does
    /// not OR: for k = 3 the mask is 0x80, and the test does not need the bit 0x40.
    #[must_use]
    pub const fn is_ambiguous(self, k: i32) -> bool {
        let mask = 1i32.wrapping_shl(k.wrapping_add(3) as u32).wrapping_add(NON_MINIMUM);
        self.0 & mask == mask
    }

    /// Return the half spaces of g1 and g2: `DCM2_dm_circle_half_spaces` (0x2b6080).
    ///
    /// g1 is `Left` if s1 = +1 and `Right` if s1 = −1. g2 is `Right` if s2 = +1 and `Left` if s2 = −1. A root
    /// with no table entry gives `NotSpecified` twice. The original also returns the value of h2.
    #[must_use]
    pub const fn half_spaces(self) -> (HalfSpace, HalfSpace) {
        let root = self.0;
        if root & NON_MINIMUM != 0 {
            let h1 = if root & 1 != 0 {
                HalfSpace::Left
            } else {
                HalfSpace::Right
            };
            let h2 = if root & 2 != 0 {
                HalfSpace::Right
            } else {
                HalfSpace::Left
            };
            return (h1, h2);
        }
        match root {
            1 | 7 => (HalfSpace::Right, HalfSpace::Right),
            2 | 8 => (HalfSpace::Left, HalfSpace::Left),
            3 | 6 => (HalfSpace::Right, HalfSpace::Left),
            4 | 5 => (HalfSpace::Left, HalfSpace::Right),
            _ => (HalfSpace::NotSpecified, HalfSpace::NotSpecified),
        }
    }

    /// Return the root with a changed sign: `DCM2_dm_flip_circle_root(root, k)` (0x2b6b40).
    ///
    /// k = 0 negates the three signs, and k = 1, 2, or 3 negates sign k. The new root keeps the form of the old
    /// root, and a root with the bit 0x40 keeps its ambiguity bits 0x08, 0x10, and 0x20.
    ///
    /// # Panics
    ///
    /// If k is not 0 to 3. The original does not test k and writes outside its three signs.
    #[must_use]
    pub fn flip(self, k: i32) -> Self {
        let mut signs = self.signs();
        match k {
            0 => signs = signs.map(|s| -s),
            1..=3 => signs[(k - 1) as usize] = -signs[(k - 1) as usize],
            _ => panic!("the sign number {k} is not 0 to 3: DCM2_dm_flip_circle_root has no defined result"),
        }
        let root = self.0;
        let mut flipped = Self::build(root & NON_MINIMUM != 0, signs[0], signs[1], signs[2]).0;
        for bit in [0x08, 0x10, 0x20] {
            if root & (NON_MINIMUM | bit) == NON_MINIMUM | bit {
                flipped |= bit;
            }
        }
        Self(flipped)
    }

    /// Return the side of the centres: `DCM2_dm_circle_side(root, g1, g2)` (0x2b69f0). O(1).
    ///
    /// `first` and `second` tell if g1 and g2 are circles (the types 2 and 12). Two circles give 4, and no circle
    /// gives 0. With one circle:
    ///
    /// - A root with the bit 0x40 gives 1 if g1 is the circle and bit 0 is set, or if g2 is the circle and bit 1
    ///   is clear. Else it gives 3 if bit 2 is clear, and 2 if bit 2 is set.
    /// - Else the switch is unsigned (`cmp edi, 8` with `ja`): 2 and 8 give 1, 3 gives `2 − [second]`, 4 gives
    ///   `2 − [first]`, 5 gives 1 if `first` else 3, 6 gives 1 if `second` else 3, 7 gives 3, and all other values
    ///   give 2.
    #[must_use]
    pub const fn side(self, first: bool, second: bool) -> i32 {
        let root = self.0;
        if first && second {
            return 4;
        }
        if !first && !second {
            return 0;
        }
        if root & NON_MINIMUM != 0 {
            let first_on_side = first && root & 1 != 0;
            if first_on_side || (second && bit_sign(root, 2) == -1) {
                return 1;
            }
            return 2 + (bit_sign(root, 4) == -1) as i32;
        }
        match root {
            2 | 8 => 1,
            3 => 2 - second as i32,
            4 => 2 - first as i32,
            5 => {
                if first {
                    1
                } else {
                    3
                }
            }
            6 => {
                if second {
                    1
                } else {
                    3
                }
            }
            7 => 3,
            _ => 2,
        }
    }

    /// Return the minimum-distance root of two circles: the compare block of `measured_circle_root`
    /// (0x2b7555 to 0x2b75c4 and 0x2b7790), the branch with no help point.
    ///
    /// `d` is the length of `c1 − c2`, `ra` and `rb` the radii (0 for a geometry with no radius), and `linear`
    /// the linear resolution (manager globals +88). The original keeps `ra` at `var_210` and `rb` at
    /// `var_218`. Task G.7 confirms which geometry gives each radius.
    ///
    /// Each compare is `comisd` with `ja` or `jbe`. Thus a NaN `d` gives `5 + [ra <= rb]`. `[ra <= rb]` is
    /// `ucomisd` with `setbe`, thus a NaN radius counts as `true`.
    #[must_use]
    pub fn minimum_distance(d: f64, ra: f64, rb: f64, linear: f64) -> Self {
        let a_not_more = branch::jbe(ra, rb);
        if d > (ra + rb) - linear {
            return Self(1);
        }
        if d > ra && d > rb {
            return Self(2);
        }
        if d > (ra - rb).abs() - linear {
            Self(3 + i32::from(a_not_more))
        } else {
            Self(5 + i32::from(a_not_more))
        }
    }
}

/// Return +1 if `root` has the bit, and −1 if not.
const fn bit_sign(root: i32, bit: i32) -> i32 {
    if root & bit != 0 { 1 } else { -1 }
}

/// Return the sign index `[s1 > 0] + 2·[s2 > 0] + 4·[s3 > 0]` with signed compares.
fn sign_index(s1: i32, s2: i32, s3: i32) -> usize {
    usize::from(s1 > 0) + 2 * usize::from(s2 > 0) + 4 * usize::from(s3 > 0)
}

/// A line root: 1 to 4 for two lines, from the dot product and the cross product of their directions.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub struct LineRoot(pub i32);

impl LineRoot {
    /// Measure the root of two lines: `DCM2_dm_line_line_root(g1, g2)` (0x38ca10).
    ///
    /// `d1` and `d2` are the transformed, normalised directions (slot 172 with `(true, true)`), and `angular`
    /// is the angular resolution (manager globals +96). The result is `1 + [−A > p] + 2·[−A > q]`, with `p` the
    /// dot product and `q` the cross product. The compares are strict, and a NaN gives 0 for its term.
    #[must_use]
    pub fn measure(d1: Vec2, d2: Vec2, angular: f64) -> Self {
        let p = d1.dot(d2);
        let q = d1.cross(d2);
        Self(1 + i32::from(-angular > p) + 2 * i32::from(-angular > q))
    }

    /// Return the two bits of the root: `DCM2_dm_line_line_roots` (0x38cac0). The first is 1 for anti-aligned
    /// lines, and the second is 1 for a clockwise turn. The code shifts with `shr`, thus `root − 1` counts as an
    /// unsigned number.
    #[must_use]
    pub const fn bits(self) -> [i32; 2] {
        let bits = self.0.wrapping_sub(1) as u32;
        [(bits & 1) as i32, ((bits >> 1) & 1) as i32]
    }

    /// Change the root for an alignment: `DCM2_dm_change_line_line_root_alignment(root, a)` (0x38cae0).
    ///
    /// With r = root − 1, m = r % 2 (the C remainder, negative for a negative r), and k = r − m:
    /// - `ALIGN` (2) gives 2k + 1, and `ANTI_ALIGN` (3) gives 2k + 2.
    /// - `CLOCKWISE` (4) gives m + 3, and `ANTICLOCKWISE` (5) gives m + 1.
    /// - All other values give m + 2k + 1.
    ///
    /// The code doubles k, which is already a multiple of 2. Thus the roots 3 and 4 give 5 and 6 for each
    /// alignment but `CLOCKWISE` and `ANTICLOCKWISE`. The arithmetic wraps as the 32-bit `lea` does.
    #[must_use]
    pub const fn change_alignment(self, alignment: i32) -> Self {
        let r = self.0.wrapping_sub(1);
        let m = r % 2;
        let k = r.wrapping_sub(m);
        let twice_k = k.wrapping_mul(2);
        Self(match alignment {
            2 => twice_k.wrapping_add(1),
            3 => twice_k.wrapping_add(2),
            4 => m + 3,
            5 => m + 1,
            _ => m.wrapping_add(twice_k).wrapping_add(1),
        })
    }

    /// Return the half space of a line: `DCM2_dm_line_half_space(root, h)` (0x2b6100). Root 1 gives `Right`,
    /// root 2 gives `Left`, and all other roots give `NotSpecified`.
    #[must_use]
    pub const fn half_space(self) -> HalfSpace {
        match self.0 {
            1 => HalfSpace::Right,
            2 => HalfSpace::Left,
            _ => HalfSpace::NotSpecified,
        }
    }
}

/// The relation of two lines: `DCM2_dm_lines_root(g1, g2)` (0x38cb40).
///
/// The result is 1 (aligned) or 2 (anti-aligned) if `A > |q|`, then −1 (q ≥ 0 or NaN) or −2 (q < 0) if
/// `A > |p|`, and 0 if not. The parallel test comes first, thus two near-zero directions give 1 or 2.
#[must_use]
pub fn lines_relation(d1: Vec2, d2: Vec2, angular: f64) -> i32 {
    let p = d1.dot(d2);
    let q = d1.cross(d2);
    if angular > q.abs() {
        return 1 + i32::from(0.0 > p);
    }
    if angular > p.abs() {
        // `ucomisd 0, q` with `setbe`: 0 <= q, or unordered.
        return if q < 0.0 { -2 } else { -1 };
    }
    0
}

/// The class of a geometry type in [`pair_half_spaces`] and in `DCM2_d_node::compute_half_space` (0x40e970).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum HalfSpaceClass {
    /// The point (0)
    Point,
    /// The line (1)
    Line,
    /// The circles (2, 12): the mask 0x1004
    Circle,
    /// The curves that use the line root (4, 5, 6, 18, 20, 21): the mask 0x340070
    Curve,
    /// The ellipses (3, 19): the mask 0x80008. They use x' with a circle.
    Ellipse,
}

impl HalfSpaceClass {
    /// Return the class of a type, or `None` for a type that the function refuses. O(1).
    pub(crate) fn of(kind: GeometryKind) -> Option<Self> {
        match u32::try_from(kind.0).ok()? {
            0 => Some(Self::Point),
            1 => Some(Self::Line),
            t if t <= 21 && 0x1004 & (1 << t) != 0 => Some(Self::Circle),
            t if t <= 21 && 0x0034_0070 & (1 << t) != 0 => Some(Self::Curve),
            t if t <= 21 && 0x0008_0008 & (1 << t) != 0 => Some(Self::Ellipse),
            _ => None,
        }
    }

    /// Return `true` for the two curve classes (the mask 0x3C0078).
    fn is_curve(self) -> bool {
        matches!(self, Self::Curve | Self::Ellipse)
    }
}

/// The half space of a line root: `Right` for 1, `Left` for 2, and `current` for other values.
fn from_line_root(root: i32, current: HalfSpace) -> HalfSpace {
    match root {
        1 => HalfSpace::Right,
        2 => HalfSpace::Left,
        _ => current,
    }
}

/// Exchange `Left` and `Right`: `DCM2_toggle_half_space` (0x3886d0). Other values do not change.
fn toggle(h: HalfSpace) -> HalfSpace {
    match h {
        HalfSpace::Left => HalfSpace::Right,
        HalfSpace::Right => HalfSpace::Left,
        other => other,
    }
}

/// Return the half spaces of a pair of geometries: `DCM2_dm_half_spaces(r1, r2, t1, t2, h1, h2, fixed_pair)`
/// (0x2b61f0, notes section 100.3).
///
/// `r1` is a line root, and `r2` a circle root (or a second line root for two lines). `want` tells which of the
/// two outputs has a pointer. The result is `None` (the original returns `false` and writes nothing) when no
/// output has a pointer, or when the pair of types is not in the table. Else the caller writes each output that
/// has a pointer. O(1).
///
/// The rule x' = `r1` if `r2 & 4 != 0`, else `3 − r1`, tests a bit of the root number, also for the table roots
/// 1 to 8. The disassembly keeps `r2` in `r11` for this test.
#[must_use]
pub fn pair_half_spaces(
    r1: i32,
    r2: i32,
    t1: GeometryKind,
    t2: GeometryKind,
    want: (bool, bool),
    fixed_pair: bool,
) -> Option<(HalfSpace, HalfSpace)> {
    use HalfSpaceClass as K;
    if !want.0 && !want.1 {
        return None;
    }
    let (c1, c2) = (K::of(t1)?, K::of(t2)?);
    let x_prime = if r2 & 4 != 0 { r1 } else { 3i32.wrapping_sub(r1) };
    let circle = || CircleRoot(r2).half_spaces();
    let none = HalfSpace::NotSpecified;
    let (mut h1, mut h2) = (none, none);
    match (c1, c2) {
        (K::Point, c) if c == K::Line || c.is_curve() => h2 = from_line_root(r1, none),
        (K::Point, K::Circle) => h2 = circle().1,
        (K::Line | K::Curve | K::Ellipse, K::Point) => h1 = from_line_root(r1, none),
        (K::Line, K::Line) => {
            if matches!(r1, 1 | 2) {
                h1 = from_line_root(r1, none);
                let sum = r1.wrapping_add(r2);
                if sum & 1 == 0 {
                    h2 = HalfSpace::Left;
                } else if sum % 2 == 1 {
                    h2 = HalfSpace::Right;
                }
                if r2 == 0 {
                    (h1, h2) = (none, none);
                }
            }
        }
        (K::Line, c) if c.is_curve() => h1 = toggle(from_line_root(r1, none)),
        (K::Line | K::Ellipse, K::Circle) => {
            h2 = circle().1;
            h1 = from_line_root(x_prime, none);
        }
        (K::Curve | K::Ellipse, K::Line) => h2 = toggle(from_line_root(r1, none)),
        (K::Curve, K::Circle) => {
            h2 = circle().1;
            h1 = from_line_root(r1, none);
        }
        (K::Curve | K::Ellipse, K::Curve | K::Ellipse) => {}
        (K::Circle, K::Point) => h1 = circle().0,
        (K::Circle, K::Line) => {
            h1 = circle().0;
            h2 = from_line_root(x_prime, none);
        }
        (K::Circle, c) if c.is_curve() => {
            h1 = circle().0;
            h2 = from_line_root(x_prime, none);
        }
        (K::Circle, K::Circle) => (h1, h2) = circle(),
        _ => return None,
    }
    if fixed_pair {
        match r1 {
            1 => (h1, h2) = (HalfSpace::Right, HalfSpace::Left),
            2 => (h1, h2) = (HalfSpace::Left, HalfSpace::Right),
            _ => {}
        }
    }
    Some((h1, h2))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn build_and_signs_go_and_come_back() {
        for root in 1..=8 {
            let [s1, s2, s3] = CircleRoot(root).signs();
            assert_eq!(CircleRoot::build(false, s1, s2, s3), CircleRoot(root));
        }
        for bits in 0..8 {
            let root = CircleRoot(NON_MINIMUM | bits);
            let [s1, s2, s3] = root.signs();
            assert_eq!(CircleRoot::build(true, s1, s2, s3), root);
        }
        assert_eq!(CircleRoot(0).signs(), [0, 0, 1]);
        assert_eq!(CircleRoot(9).signs(), [0, 0, 1]);
        // A negative root has the bit 0x40.
        assert_eq!(CircleRoot(-1).signs(), [1, 1, 1]);
        assert_eq!(CircleRoot(-128).signs(), [0, 0, 1]);
        // A sign of 0 counts as negative.
        assert_eq!(CircleRoot::build(false, 0, 0, 0), CircleRoot(6));
    }

    #[test]
    fn the_flip_test_vectors_of_the_notes() {
        assert_eq!(CircleRoot(1).flip(0), CircleRoot(2));
        assert_eq!(CircleRoot(1).flip(1), CircleRoot(4));
        assert_eq!(CircleRoot(1).flip(3), CircleRoot(7));
        assert_eq!(CircleRoot(0x47).flip(0), CircleRoot(0x40));
        assert_eq!(CircleRoot(0).flip(0), CircleRoot(6));
        // The ambiguity bits stay.
        assert_eq!(
            CircleRoot(0x40 | 0x08 | 0x20 | 1).flip(1),
            CircleRoot(0x40 | 0x08 | 0x20)
        );
    }

    #[test]
    #[should_panic(expected = "not 0 to 3")]
    fn flip_refuses_a_sign_number_out_of_range() {
        let _ = CircleRoot(1).flip(4);
    }

    #[test]
    fn tangent_outside_and_half_spaces() {
        let outside: Vec<i32> = (0..=9).filter(|&r| CircleRoot(r).tangent_outside()).collect();
        assert_eq!(outside, [1, 2, 7, 8]);
        assert!(CircleRoot(0x41).tangent_outside());
        assert!(CircleRoot(0x42).tangent_outside());
        assert!(!CircleRoot(0x43).tangent_outside());
        // The half spaces agree with the signs for each table root.
        for root in 1..=8 {
            let [s1, s2, _] = CircleRoot(root).signs();
            let h1 = if s1 > 0 { HalfSpace::Left } else { HalfSpace::Right };
            let h2 = if s2 > 0 { HalfSpace::Right } else { HalfSpace::Left };
            assert_eq!(CircleRoot(root).half_spaces(), (h1, h2), "root {root}");
        }
        assert_eq!(
            CircleRoot(0).half_spaces(),
            (HalfSpace::NotSpecified, HalfSpace::NotSpecified)
        );
        assert_eq!(CircleRoot(0x41).half_spaces(), (HalfSpace::Left, HalfSpace::Left));
    }

    #[test]
    fn ambiguity_masks() {
        assert!(CircleRoot(0x48).is_ambiguous(0));
        assert!(!CircleRoot(0x08).is_ambiguous(0));
        // k = 3: 0x40 + 0x40 = 0x80. The test does not need the bit 0x40.
        assert!(CircleRoot(0x80).is_ambiguous(3));
        assert!(!CircleRoot(0x40).is_ambiguous(3));
        // k = 2: 0x20 + 0x40.
        assert!(CircleRoot(0x60).is_ambiguous(2));
        // A shift count of 32 is 0 for shl: the mask is 1 + 0x40.
        assert!(CircleRoot(0x41).is_ambiguous(29));
    }

    #[test]
    fn the_circle_side_follows_the_disassembly() {
        let side = |root: i32, first: bool, second: bool| CircleRoot(root).side(first, second);
        assert_eq!(side(3, true, true), 4);
        assert_eq!(side(3, false, false), 0);
        let table: Vec<i32> = (0..=9).map(|r| side(r, true, false)).collect();
        assert_eq!(table, [2, 2, 1, 2, 1, 1, 3, 3, 1, 2]);
        let table: Vec<i32> = (0..=9).map(|r| side(r, false, true)).collect();
        assert_eq!(table, [2, 2, 1, 1, 2, 3, 1, 3, 1, 2]);
        // The unsigned switch: a negative root without the bit 0x40 gives 2.
        assert_eq!(side(-128, true, false), 2);
        // The bit 0x40: bit 0 for a first circle, bit 1 clear for a second circle, else bit 2.
        assert_eq!(side(0x41, true, false), 1);
        assert_eq!(side(0x40, true, false), 3);
        assert_eq!(side(0x44, true, false), 2);
        assert_eq!(side(0x40, false, true), 1);
        assert_eq!(side(0x42, false, true), 3);
        assert_eq!(side(0x46, false, true), 2);
    }

    #[test]
    fn minimum_distance_roots_of_the_notes() {
        let l = 1.0e-8;
        let root = |cx: f64, r2: f64| {
            CircleRoot::minimum_distance((Vec2::new(0.0, 0.0) - Vec2::new(cx, 0.0)).length(), 1.0, r2, l)
        };
        assert_eq!(root(3.0, 1.0), CircleRoot(1));
        assert_eq!(root(1.5, 1.0), CircleRoot(2));
        assert_eq!(root(0.5, 1.0), CircleRoot(4));
        assert_eq!(root(0.5, 0.2), CircleRoot(5));
        assert_eq!(CircleRoot::minimum_distance(f64::NAN, 1.0, 2.0, l), CircleRoot(6));
        assert_eq!(CircleRoot::minimum_distance(0.1, f64::NAN, 2.0, l), CircleRoot(6));
    }

    #[test]
    fn line_roots() {
        let a = 1.0e-11;
        let x = Vec2::new(1.0, 0.0);
        assert_eq!(LineRoot::measure(x, x, a), LineRoot(1));
        assert_eq!(LineRoot::measure(x, Vec2::new(-1.0, 0.0), a), LineRoot(2));
        assert_eq!(LineRoot::measure(x, Vec2::new(0.0, -1.0), a), LineRoot(3));
        assert_eq!(LineRoot::measure(x, Vec2::new(-1.0, -1.0), a), LineRoot(4));
        assert_eq!(LineRoot(4).bits(), [1, 1]);
        assert_eq!(LineRoot(0).bits(), [1, 1]);
        assert_eq!(lines_relation(x, Vec2::new(-1.0, 0.0), a), 2);
        assert_eq!(lines_relation(x, Vec2::new(0.0, -1.0), a), -2);
        assert_eq!(lines_relation(x, Vec2::new(0.0, 1.0), a), -1);
        assert_eq!(lines_relation(x, Vec2::new(1.0, 1.0), a), 0);
        assert_eq!(lines_relation(Vec2::ZERO, Vec2::ZERO, a), 1);
    }

    #[test]
    fn the_alignment_test_vectors_of_the_notes() {
        let change = |root, a| LineRoot(root).change_alignment(a).0;
        assert_eq!(change(1, 2), 1);
        assert_eq!(change(2, 2), 1);
        assert_eq!(change(3, 2), 5);
        assert_eq!(change(4, 3), 6);
        assert_eq!(change(3, 0), 5);
        assert_eq!(change(4, 0), 6);
        assert_eq!(change(1, 4), 3);
        assert_eq!(change(2, 5), 2);
        // A negative r gives a negative C remainder.
        assert_eq!(change(-2, 4), 2);
        // r = i32::MAX, m = 1, k = i32::MAX − 1, and 2k wraps to −4.
        assert_eq!(change(i32::MIN, 2), -3);
    }

    #[test]
    fn line_half_spaces() {
        assert_eq!(LineRoot(1).half_space(), HalfSpace::Right);
        assert_eq!(LineRoot(2).half_space(), HalfSpace::Left);
        assert_eq!(LineRoot(3).half_space(), HalfSpace::NotSpecified);
    }

    #[test]
    fn the_pair_half_spaces_of_the_notes() {
        use GeometryKind as G;
        use HalfSpace::{Left, NotSpecified as N, Right};
        let both = (true, true);
        assert_eq!(pair_half_spaces(1, 0, G::LINE, G::POINT, both, false), Some((Right, N)));
        assert_eq!(
            pair_half_spaces(1, 3, G::LINE, G::LINE, both, false),
            Some((Right, Left))
        );
        assert_eq!(
            pair_half_spaces(2, 1, G::LINE, G::LINE, both, false),
            Some((Left, Right))
        );
        assert_eq!(
            pair_half_spaces(1, 1, G::CIRCLE, G::LINE, both, false),
            Some((Right, Left))
        );
        assert_eq!(
            pair_half_spaces(1, 4, G::POINT, G::LINE, both, true),
            Some((Right, Left))
        );
    }

    #[test]
    fn the_pair_half_spaces_refuse_and_override() {
        use GeometryKind as G;
        use HalfSpace::{Left, NotSpecified as N, Right};
        assert_eq!(pair_half_spaces(1, 0, G::LINE, G::POINT, (false, false), false), None);
        assert_eq!(pair_half_spaces(1, 0, G::POINT, G::POINT, (true, true), false), None);
        assert_eq!(
            pair_half_spaces(1, 0, G::LINE, GeometryKind(22), (true, true), false),
            None
        );
        // A negative odd sum gives no change: −3 % 2 is −1 in C.
        assert_eq!(
            pair_half_spaces(1, -4, G::LINE, G::LINE, (true, true), false),
            Some((Right, N))
        );
        // Two lines with the second root 0 give no half space.
        assert_eq!(
            pair_half_spaces(1, 0, G::LINE, G::LINE, (true, true), false),
            Some((N, N))
        );
        // The fixed pair replaces the table values.
        assert_eq!(
            pair_half_spaces(2, 7, G::CIRCLE, G::CIRCLE, (true, true), true),
            Some((Left, Right))
        );
        // Two curves give `true` and no half space.
        assert_eq!(
            pair_half_spaces(1, 0, G::ELLIPSE, G::PARAMETRIC, (true, false), false),
            Some((N, N))
        );
    }
}
