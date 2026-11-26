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
        let a_not_more = !matches!(ra.partial_cmp(&rb), Some(core::cmp::Ordering::Greater));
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
}
