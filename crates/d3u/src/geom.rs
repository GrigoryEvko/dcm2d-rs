//! Plane geometry values: vectors and transforms.
//!
//! The Linux build of the original library uses SSE instructions only. It has no fused
//! multiply-add instruction and no AVX instruction (measured: `rg -l -i vfmadd disasm` finds no file).
//! Thus the original rounds each product before it adds the products.
//! The functions in this module keep the same sequence of operations, thus they give the same bits.

use std::ops::{Add, Mul, Neg, Sub};

use crate::maths;

/// A vector or a point in the plane: `D3U_vec2` in the original library.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Vec2 {
    /// The x coordinate
    pub x: f64,
    /// The y coordinate
    pub y: f64,
}

impl Vec2 {
    /// The zero vector.
    pub const ZERO: Self = Self::new(0.0, 0.0);

    /// Make a vector from its two coordinates.
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Return the scalar product `x * other.x + y * other.y`.
    ///
    /// `D3U_vec2::operator%(D3U_vec2 const&)` (0xb5f160) rounds each product, then adds.
    #[must_use]
    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y
    }

    /// Return the z component of the cross product, `x * other.y - y * other.x`.
    ///
    /// The value is positive if `other` is counterclockwise from `self`.
    /// `D3U_vec2::operator*(D3U_vec2 const&)` (0xb5f1a0) rounds each product, then subtracts.
    #[must_use]
    pub fn cross(self, other: Self) -> f64 {
        self.x * other.y - self.y * other.x
    }

    /// Return the square of the length: `D3U_vec2::length_squared` (0xb5f020).
    #[must_use]
    pub fn length_squared(self) -> f64 {
        self.x * self.x + self.y * self.y
    }

    /// Return the length.
    ///
    /// `D3U_vec2::length` (0xb5f680) does not use `hypot`. It divides the smaller coordinate by the
    /// larger magnitude `m`, and returns `sqrt(1 + r * r) * m`. If `m` is zero, it returns zero.
    /// The core uses this function, for example `DCM2_idim_sys_manager::partition` (0x6ac5a0).
    #[must_use]
    pub fn length(self) -> f64 {
        let (ax, ay) = (self.x.abs(), self.y.abs());
        // The comparisons keep the NaN behavior of `maxsd` and `blendvpd` in the original.
        let larger = if ay > ax { ay } else { ax };
        let other = if ax < ay { self.x } else { self.y };
        if larger == 0.0 {
            return 0.0;
        }
        let ratio = other / larger;
        maths::sqrt(ratio * ratio + 1.0) * larger
    }

    /// Return the unit vector of this vector: `D3U_normalise(const D3U_vec2 &)` (0xb5f8e0).
    ///
    /// The length is the scaled length of [`Self::length`]. If the length is more than 1e-20 (the double at
    /// 0xb88cb0), the result is `(x / len, y / len)`. Else, also for a zero vector and for a NaN, the result is
    /// (1, 0).
    #[must_use]
    pub fn normalised(self) -> Self {
        let len = self.length();
        if len > 1.0e-20 {
            Self::new(self.x / len, self.y / len)
        } else {
            Self::new(1.0, 0.0)
        }
    }

    /// Return the angle of the vector from the x axis, in radians, in the range `[-PI, PI]`.
    ///
    /// `D3U_vec2::argument` (0xb5f060) returns `+0.0` for a zero vector, also for negative zeros.
    /// For other vectors, it returns `atan2(y, x)`.
    #[must_use]
    pub fn argument(self) -> f64 {
        if self.x == 0.0 && self.y == 0.0 {
            0.0
        } else {
            maths::atan2(self.y, self.x)
        }
    }

    /// Return `true` if the vector is shorter than the linear resolution.
    ///
    /// `D3U_vec2::zero_length` (0xb5f350) compares the squares: `linear^2 > x^2 + y^2`.
    #[must_use]
    pub fn is_zero_length(self, res: &Resolution) -> bool {
        res.linear_squared > self.length_squared()
    }

    /// Return `true` if the unit direction `self` is parallel to the unit direction `other`.
    ///
    /// `D3U_dir2::is_parallel` (0xb5b7a0) compares the square of the cross product with the square of
    /// the angular resolution. If `strict` is true, it uses `1e-16` in place of the resolution.
    /// Opposite directions are parallel.
    #[must_use]
    pub fn is_parallel(self, other: Self, res: &Resolution, strict: bool) -> bool {
        let cross = self.cross(other);
        let squared = cross * cross;
        if strict {
            squared <= 1.0e-16
        } else {
            res.angular_squared >= squared
        }
    }

    /// Return `true` if the unit direction `self` is normal to the unit direction `other`.
    ///
    /// `D3U_dir2::is_normal` (0xb5b720) compares the square of the scalar product with the square of
    /// the angular resolution.
    #[must_use]
    pub fn is_normal(self, other: Self, res: &Resolution) -> bool {
        let dot = self.dot(other);
        res.angular_squared >= dot * dot
    }
}

/// The two resolutions of the utility layer: `D3U_resolution` in the original library (32 bytes).
///
/// The constructor `D3U_resolution(double, double)` (0xb72070) stores the two values and their squares.
/// The tests of this module use the squares. The names are an interpretation: `DCM2_cc_curve::set_accuracies`
/// takes the arguments `resabs` and `resnor`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Resolution {
    /// The linear resolution (byte offset 0)
    pub linear: f64,
    /// The angular resolution, in radians (byte offset 8)
    pub angular: f64,
    /// The square of the linear resolution (byte offset 16)
    pub linear_squared: f64,
    /// The square of the angular resolution (byte offset 24)
    pub angular_squared: f64,
}

impl Resolution {
    /// Make the resolutions and their squares.
    #[must_use]
    pub fn new(linear: f64, angular: f64) -> Self {
        Self {
            linear,
            angular,
            linear_squared: linear * linear,
            angular_squared: angular * angular,
        }
    }
}

impl Add for Vec2 {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }
}

impl Sub for Vec2 {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y)
    }
}

impl Neg for Vec2 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y)
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;
    fn mul(self, factor: f64) -> Self {
        Self::new(self.x * factor, self.y * factor)
    }
}

/// A transform of the plane, as the C interface gives it: `double [3][3]`.
///
/// The matrix is in row order, and it operates on the column vector `(x, y, 1)`.
/// The original library writes row 0 as `(c, s, tx)`, row 1 as `(-s, c, ty)`, and row 2 as `(0, 0, 1)`.
/// Here, `(c, s)` is a unit vector and `(tx, ty)` is the translation. The evidence:
///
/// - `DCM2_transform_2d::output` (0xb17030, 0xb16d80) and `D3U_trans2::output` (0xb5d630) write this form.
/// - `DCM2_transform_2d::set_transform` (0xb17670) and `D3U_trans2::set_transform` (0xb5d800) read
///   `c` from `[0][0]`, `s` from `[0][1]`, `tx` from `[0][2]`, and `ty` from `[1][2]`.
/// - `DCM2_transform_2d::apply` (0xb18e00) and `D3U_trans2::apply` (0xb5e6d0) compute
///   `x' = c x + s y + tx` and `y' = -s x + c y + ty`.
/// - `dimension_system::transform` (0x3a4b00) gets its matrix from `DCM2_transform_2d::output`
///   through `DCM2_idimension_system::transform` (0x631560).
///
/// The matrix holds only the rigid part. The scale and the two offsets of the internal freedoms
/// go out in different arguments. Refer to [`Trans2`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Transform2(pub [[f64; 3]; 3]);

impl Transform2 {
    /// The transform that changes nothing.
    pub const IDENTITY: Self = Self([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);

    /// Make the rigid transform that the original library writes for the values `c`, `s`, and `t`.
    ///
    /// For a rotation angle `a`, the library sets `c = cos(a)` and `s = sin(a)`
    /// (`DCM2_transform_2d::set_rotation`, 0xb17ff0, and `D3U_trans2::set_rotation`, 0xb5dee0).
    /// Thus a positive angle turns the points clockwise. But `D3U_dir2::rotate` (0xb5b910) turns a
    /// direction counterclockwise for a positive angle.
    #[must_use]
    pub const fn rigid(c: f64, s: f64, t: Vec2) -> Self {
        Self([[c, s, t.x], [-s, c, t.y], [0.0, 0.0, 1.0]])
    }

    /// Return the translation: the values at `[0][2]` and `[1][2]`.
    #[must_use]
    pub const fn translation(&self) -> Vec2 {
        Vec2::new(self.0[0][2], self.0[1][2])
    }

    /// Return the point `p` after the transform.
    ///
    /// The sequence of operations is the same as in `D3U_trans2::apply` (0xb5e6d0):
    /// the sum of the two rounded products, then the addition of the translation.
    #[must_use]
    pub fn apply(&self, p: Vec2) -> Vec2 {
        let m = &self.0;
        Vec2::new(
            m[0][0] * p.x + m[0][1] * p.y + m[0][2],
            m[1][0] * p.x + m[1][1] * p.y + m[1][2],
        )
    }

    /// Return the direction `d` after the transform, without the translation.
    ///
    /// The sequence of operations is the same as in `D3U_trans2::apply_rotation` (0xb5e7a0).
    #[must_use]
    pub fn apply_direction(&self, d: Vec2) -> Vec2 {
        let m = &self.0;
        Vec2::new(m[0][0] * d.x + m[0][1] * d.y, m[1][0] * d.x + m[1][1] * d.y)
    }

    /// Return true if the 2x2 part has the form `[[a, b], [-b, a]]` in the tolerance `tol`.
    ///
    /// `DCM2_transform_2d::set_transform` (0xb17670) does this test on the matrix from the application.
    /// It compares `[1][1]` with `[0][0]`, and `[1][0]` with `-[0][1]`. It does not examine the length of `(a, b)`.
    #[must_use]
    pub fn has_rotation_form(&self, tol: f64) -> bool {
        let m = &self.0;
        (m[1][1] - m[0][0]).abs() <= tol && (m[1][0] + m[0][1]).abs() <= tol
    }

    /// Return the transform that applies `self` first and `next` second: the matrix product `next * self`.
    ///
    /// The order follows from the column-vector convention of this type. O(27) operations.
    #[must_use]
    pub fn then(&self, next: &Self) -> Self {
        let (a, b) = (&next.0, &self.0);
        let mut out = [[0.0; 3]; 3];
        for (i, row) in out.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        Self(out)
    }
}

impl Default for Transform2 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// The transform of the utility layer: `D3U_trans2` in the original library (56 bytes).
///
/// The fields have the sequence of the original: two offsets, the scale, the unit vector `(c, s)`, and
/// the translation. The two offsets are the internal freedoms of a geometry, for example a change of
/// radius. `DCM_transform_status` gives them the bits `DCM_NON_ZERO_INTERNAL_FREEDOM_OFFSET1` and
/// `DCM_NON_ZERO_INTERNAL_FREEDOM_OFFSET2`.
/// The core has a different type, `DCM2_transform_2d`, with a scale object that can be anisotropic.
/// `DCM2_transform_2d::make_equal_to` (0xb1b0f0) copies a `D3U_trans2` into it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Trans2 {
    /// The first internal freedom (byte offset 0)
    pub offset_1: f64,
    /// The second internal freedom (byte offset 8)
    pub offset_2: f64,
    /// The isotropic scale (byte offset 16). The value 1 gives no scale.
    pub scale: f64,
    /// The cosine of the rotation (byte offset 24)
    pub c: f64,
    /// The sine of the rotation (byte offset 32)
    pub s: f64,
    /// The translation (byte offsets 40 and 48)
    pub translation: Vec2,
}

impl Trans2 {
    /// The tolerance that `D3U_trans2::set_transform` (0xb5d800) uses to normalise `(c, s)`.
    pub const NORMALISE_TOLERANCE: f64 = 1.0e-10;

    /// The transform that changes nothing: `D3U_trans2::set_identity` (0xb5dda0).
    pub const IDENTITY: Self = Self {
        offset_1: 0.0,
        offset_2: 0.0,
        scale: 1.0,
        c: 1.0,
        s: 0.0,
        translation: Vec2::ZERO,
    };

    /// Make a transform from a matrix of the C interface with the procedure of `D3U_trans2::set_transform` (0xb5d800).
    ///
    /// The function reads only `[0][0]`, `[0][1]`, `[0][2]`, and `[1][2]`. If the length of `(c, s)` is
    /// more than [`Self::NORMALISE_TOLERANCE`] and is not 1 in that tolerance, it divides `(c, s)` by the length.
    #[must_use]
    pub fn from_matrix(m: &Transform2, offset_1: f64, offset_2: f64, scale: f64) -> Self {
        Self::normalised(m, offset_1, offset_2, scale, Self::NORMALISE_TOLERANCE)
    }

    /// Make a transform from a matrix with the overload of `D3U_trans2::set_transform` for a matrix that is not
    /// `const` (0xb5da20): the same procedure as [`Self::from_matrix`] with the tolerance 1e-16 (the double at
    /// 0xb96868).
    #[must_use]
    pub fn from_mutable_matrix(m: &Transform2, offset_1: f64, offset_2: f64, scale: f64) -> Self {
        Self::normalised(m, offset_1, offset_2, scale, 1.0e-16)
    }

    /// The procedure of the two overloads of `D3U_trans2::set_transform` with the tolerance `tolerance`.
    fn normalised(m: &Transform2, offset_1: f64, offset_2: f64, scale: f64, tolerance: f64) -> Self {
        let (mut c, mut s) = (m.0[0][0], m.0[0][1]);
        let length = maths::sqrt(c * c + s * s);
        if length > tolerance && (length - 1.0).abs() > tolerance {
            c /= length;
            s /= length;
        }
        Self {
            offset_1,
            offset_2,
            scale,
            c,
            s,
            translation: m.translation(),
        }
    }

    /// `D3U_trans2::then_scale(k)` (0xb5e540): multiply the scale and the translation by `k`. O(1).
    pub fn then_scale(&mut self, k: f64) {
        self.translation = Vec2::new(k * self.translation.x, k * self.translation.y);
        self.scale *= k;
    }

    /// `D3U_trans2::then_offset_1(v)` (0xb5e560): add `v` to the first offset, divided by the scale if the scale is not 1 and
    /// not 0 to 1e-16 (`|scale − 1| >= 1e-16` and `|scale| >= 1e-16`, thus a NaN scale adds `v`). O(1).
    pub fn then_offset_1(&mut self, v: f64) {
        self.offset_1 = Self::offset_plus(self.offset_1, v, self.scale);
    }

    /// `D3U_trans2::then_offset_2(v)` (0xb5e5c0): as [`Self::then_offset_1`] for the second offset. O(1).
    pub fn then_offset_2(&mut self, v: f64) {
        self.offset_2 = Self::offset_plus(self.offset_2, v, self.scale);
    }

    /// The new offset of `then_offset_1` and `then_offset_2`.
    fn offset_plus(offset: f64, v: f64, scale: f64) -> f64 {
        if (scale - 1.0).abs() >= 1.0e-16 && scale.abs() >= 1.0e-16 {
            offset + v / scale
        } else {
            offset + v
        }
    }

    /// Return the seven doubles of the class in the sequence of the original: the two offsets, the scale, `(c, s)`,
    /// and the translation.
    #[must_use]
    pub const fn values(&self) -> [f64; 7] {
        [
            self.offset_1,
            self.offset_2,
            self.scale,
            self.c,
            self.s,
            self.translation.x,
            self.translation.y,
        ]
    }

    /// Return the rigid part as a matrix of the C interface with the procedure of `D3U_trans2::output` (0xb5d630).
    #[must_use]
    pub const fn to_matrix(&self) -> Transform2 {
        Transform2::rigid(self.c, self.s, self.translation)
    }

    /// Return the point `p` after the transform: the rotation, then the scale, then the translation.
    ///
    /// `D3U_trans2::apply` (0xb5e6d0) does not multiply when `|scale - 1| < 1e-16`.
    /// Only the value 1 is that near to 1, and a multiplication by 1 changes no bit. Thus this function always multiplies.
    #[must_use]
    pub fn apply(&self, p: Vec2) -> Vec2 {
        let turned = Vec2::new(self.c * p.x + self.s * p.y, -self.s * p.x + self.c * p.y);
        turned * self.scale + self.translation
    }
}

impl Default for Trans2 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cross_is_positive_counterclockwise() {
        let x = Vec2::new(1.0, 0.0);
        let y = Vec2::new(0.0, 1.0);
        assert!(x.cross(y) > 0.0);
        assert!(y.cross(x) < 0.0);
        assert_eq!(x.dot(y), 0.0);
    }

    #[test]
    fn dot_rounds_each_product() {
        // (1 + e)(1 - e) = 1 - e^2 rounds to 1. A fused multiply-add keeps -e^2 and gives -2^-54.
        // 2^-27: the biased exponent 1023 - 27 and no fraction bits.
        let e = f64::from_bits(996_u64 << 52);
        assert_eq!(e * 134_217_728.0, 1.0);
        let a = Vec2::new(1.0 + e, 1.0);
        let b = Vec2::new(1.0 - e, -1.0);
        assert_eq!(a.dot(b), 0.0);
        assert_eq!(a.cross(Vec2::new(1.0, 1.0 - e)), 0.0);
    }

    #[test]
    fn length_is_the_scaled_norm() {
        assert_eq!(Vec2::new(3.0, 4.0).length(), 5.0);
        assert_eq!(Vec2::new(-4.0, 3.0).length(), 5.0);
        assert_eq!((Vec2::new(1.0, 2.0) - Vec2::new(1.0, 2.0)).length(), 0.0);
        assert_eq!(Vec2::new(1.0e300, 1.0e300).length(), maths::sqrt(2.0) * 1.0e300);
        assert_eq!(Vec2::new(2.0, 1.0).length_squared(), 5.0);
    }

    #[test]
    fn normalised_divides_by_the_scaled_length_or_gives_the_x_axis() {
        assert_eq!(Vec2::new(3.0, 4.0).normalised(), Vec2::new(0.6, 0.8));
        assert_eq!(Vec2::new(0.0, 0.0).normalised(), Vec2::new(1.0, 0.0));
        assert_eq!(Vec2::new(1.0e-21, 0.0).normalised(), Vec2::new(1.0, 0.0));
        assert_eq!(Vec2::new(f64::NAN, 1.0).normalised(), Vec2::new(1.0, 0.0));
        assert_eq!(Vec2::new(0.0, -2.0).normalised(), Vec2::new(0.0, -1.0));
    }

    #[test]
    fn argument_of_a_negative_zero_vector_is_zero() {
        assert_eq!(Vec2::new(-0.0, -0.0).argument().to_bits(), 0.0_f64.to_bits());
        assert_eq!(Vec2::new(-1.0, 0.0).argument(), std::f64::consts::PI);
        assert_eq!(Vec2::new(0.0, 1.0).argument(), std::f64::consts::FRAC_PI_2);
    }

    #[test]
    fn resolution_tests_compare_the_squares() {
        let res = Resolution::new(1.0e-8, 1.0e-6);
        assert!(Vec2::new(0.5e-8, 0.5e-8).is_zero_length(&res));
        assert!(!Vec2::new(1.0e-8, 0.0).is_zero_length(&res));
        let x = Vec2::new(1.0, 0.0);
        let near_x = Vec2::new(1.0, 0.5e-6);
        assert!(x.is_parallel(near_x, &res, false));
        assert!(x.is_parallel(-x, &res, true));
        assert!(!x.is_parallel(near_x, &res, true));
        assert!(x.is_normal(Vec2::new(0.5e-6, 1.0), &res));
        assert!(!x.is_normal(near_x, &res));
    }

    #[test]
    fn rigid_matrix_has_the_translation_in_the_last_column() {
        let t = Transform2::rigid(1.0, 0.0, Vec2::new(5.0, -2.0));
        assert_eq!(t.0[0][2], 5.0);
        assert_eq!(t.0[1][2], -2.0);
        assert_eq!(t.0[2], [0.0, 0.0, 1.0]);
        assert_eq!(t.translation(), Vec2::new(5.0, -2.0));
        assert_eq!(t.apply(Vec2::ZERO), Vec2::new(5.0, -2.0));
        assert_eq!(t.apply_direction(Vec2::new(1.0, 0.0)), Vec2::new(1.0, 0.0));
    }

    #[test]
    fn positive_sine_turns_clockwise() {
        // c = cos(90 degrees), s = sin(90 degrees): the x axis goes to the negative y axis.
        let t = Transform2::rigid(0.0, 1.0, Vec2::ZERO);
        assert_eq!(t.apply(Vec2::new(1.0, 0.0)), Vec2::new(0.0, -1.0));
        assert_eq!(t.apply(Vec2::new(0.0, 1.0)), Vec2::new(1.0, 0.0));
        assert!(t.has_rotation_form(0.0));
    }

    #[test]
    fn then_applies_self_first() {
        let turn = Transform2::rigid(0.0, 1.0, Vec2::ZERO);
        let shift = Transform2::rigid(1.0, 0.0, Vec2::new(10.0, 0.0));
        let p = Vec2::new(1.0, 2.0);
        assert_eq!(turn.then(&shift).apply(p), shift.apply(turn.apply(p)));
        assert_eq!(shift.then(&turn).apply(p), turn.apply(shift.apply(p)));
        assert_ne!(turn.then(&shift), shift.then(&turn));
        assert_eq!(Transform2::IDENTITY.then(&turn), turn);
    }

    #[test]
    fn rotation_form_rejects_a_shear() {
        let mut shear = Transform2::IDENTITY;
        shear.0[0][1] = 0.5;
        assert!(!shear.has_rotation_form(1.0e-12));
        assert!(Transform2::rigid(0.6, 0.8, Vec2::new(1.0, 1.0)).has_rotation_form(0.0));
    }

    #[test]
    fn the_mutable_overload_normalises_to_1e_16() {
        // The matrix of slot 195 in the pgm seed 3022 and the D3U_trans2 of the original after set_transform
        // (0xb5da20), measured with gdb.
        let (c, s) = (
            f64::from_bits(0x3FEF_FCA5_62CF_C7AC),
            f64::from_bits(0x3F9D_4C92_ECAD_C051),
        );
        let m = Transform2::rigid(c, s, Vec2::ZERO);
        let t = Trans2::from_mutable_matrix(&m, 0.0, 0.0, 0.0);
        assert_eq!(
            (t.c.to_bits(), t.s.to_bits()),
            (0x3FEF_FCA5_62CF_C7AA, 0x3F9D_4C92_ECAD_C04F)
        );
        let t = Trans2::from_matrix(&m, 0.0, 0.0, 0.0);
        assert_eq!((t.c, t.s), (c, s));
        let mut t = Trans2::from_mutable_matrix(&Transform2::IDENTITY, 0.0, 0.0, 0.0);
        t.then_scale(2.0);
        t.then_offset_1(3.0);
        t.then_offset_2(-1.0);
        assert_eq!(t.values(), [3.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn trans2_reads_and_writes_the_same_matrix() {
        let m = Transform2::rigid(0.6, 0.8, Vec2::new(3.0, -1.0));
        let t = Trans2::from_matrix(&m, 0.0, 0.0, 1.0);
        assert_eq!(t.to_matrix(), m);
        let p = Vec2::new(2.0, 5.0);
        assert_eq!(t.apply(p), m.apply(p));
    }

    #[test]
    fn trans2_normalises_the_rotation() {
        let m = Transform2::rigid(1.2, 1.6, Vec2::ZERO);
        let t = Trans2::from_matrix(&m, 0.0, 0.0, 1.0);
        assert!((t.c - 0.6).abs() < 1.0e-15 && (t.s - 0.8).abs() < 1.0e-15);
        let scaled = Trans2 {
            scale: 2.0,
            ..Trans2::IDENTITY
        };
        assert_eq!(scaled.apply(Vec2::new(1.0, 1.0)), Vec2::new(2.0, 2.0));
    }
}
