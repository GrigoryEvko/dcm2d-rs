//! The internal transform of the original: `DCM2_transform_2d` (56 bytes) and its scale objects.
//!
//! A construction writes a transform, not new geometry values (notes section 24). This module copies the
//! functions of the transform with their exact order of operations (notes section 94, porting notes of
//! the research agent).
//!
//! The rotation convention: `x' = c·x + s·y` and `y' = c·y − s·x`. Thus a positive angle turns the
//! points clockwise (notes section 11).

// The code keeps the operand order of the original, for example `tx = v.x + tx`. The sum is the same for
// `tx += v.x`, but on x86 the payload of a NaN result comes from the first operand when both are NaN.
#![allow(clippy::assign_op_pattern)]

use d3u::geom::{Trans2, Vec2};
use d3u::maths;

use crate::branch;

/// The tolerance of the eigenvector tests of an anisotropic scale: the constant 1e-10 of
/// `DCM2_orth_scale_transform_2d::then_scale` (0xb15f50).
const EIGEN_TOLERANCE: f64 = 1.0e-10;

/// The scale object of a transform: `DCM2_scale_trf_base` and its three kinds (the dword at +8).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Scale {
    /// Kind 0: `DCM2_identity_trf`, one shared object in the original
    Identity,
    /// Kind 1: `DCM2_iso_scale_transform_2d` with the factor λ (+16)
    Iso(f64),
    /// Kind 2: `DCM2_orth_scale_transform_2d`: λ1 (+16) along the first eigenvector (ex, ey) (+32, +40), and
    /// λ2 (+24) across it
    Orth {
        /// λ1
        lambda1: f64,
        /// λ2
        lambda2: f64,
        /// The first eigenvector
        e: Vec2,
    },
}

impl Scale {
    /// Return the kind: 0, 1, or 2.
    #[must_use]
    pub const fn kind(&self) -> i32 {
        match self {
            Self::Identity => 0,
            Self::Iso(_) => 1,
            Self::Orth { .. } => 2,
        }
    }

    /// Reset the scale and keep its kind: slot 2 (`set_identity`). Kind 1 gets λ = 1.0. Kind 2 gets
    /// λ1 = λ2 = 1.0 and e = (1, 0) (0xb1ba00).
    pub fn set_identity(&mut self) {
        match self {
            Self::Identity => {}
            Self::Iso(lambda) => *lambda = 1.0,
            Self::Orth { lambda1, lambda2, e } => {
                *lambda1 = 1.0;
                *lambda2 = 1.0;
                *e = Vec2::new(1.0, 0.0);
            }
        }
    }

    /// Return `true` if the scale is isotropic: slot 16. Kind 2 compares λ1 == λ2 exactly (0xb1baa0).
    #[must_use]
    pub fn is_isotropic(&self) -> bool {
        match *self {
            Self::Identity | Self::Iso(_) => true,
            Self::Orth { lambda1, lambda2, .. } => lambda1 == lambda2,
        }
    }

    /// Return `true` if the scale is isotropic to a tolerance: slot 18. Kind 2 tests `|λ1 − λ2| < tol`.
    #[must_use]
    pub fn is_isotropic_to(&self, tol: f64) -> bool {
        match *self {
            Self::Identity | Self::Iso(_) => true,
            Self::Orth { lambda1, lambda2, .. } => (lambda1 - lambda2).abs() < tol,
        }
    }

    /// Return `true` if the scale is exactly the identity: slot 15 (`v_am_i_identity()`). Kind 1 needs λ = 1.0
    /// (0xb1b9c0), and kind 2 needs λ1 = λ2 = 1.0 (0xb1ba70). The kind 0 is not asked: the callers test the kind first.
    #[must_use]
    #[expect(
        clippy::float_cmp,
        reason = "the original compares the scale factors with 1.0 exactly"
    )]
    pub fn is_exact_identity(&self) -> bool {
        match *self {
            Self::Identity => true,
            Self::Iso(lambda) => lambda == 1.0,
            Self::Orth { lambda1, lambda2, .. } => lambda1 == 1.0 && lambda2 == 1.0,
        }
    }

    /// Return `true` if the scale is the identity to a tolerance: slot 17. The tests are strict:
    /// `tol > |λ − 1|` (0xb14ca0, 0xb14df0). A NaN λ gives `false`.
    #[must_use]
    pub fn is_identity(&self, tol: f64) -> bool {
        match *self {
            Self::Identity => true,
            Self::Iso(lambda) => tol > (lambda - 1.0).abs(),
            Self::Orth { lambda1, lambda2, .. } => tol > (lambda1 - 1.0).abs() && tol > (lambda2 - 1.0).abs(),
        }
    }

    /// Return `true` if the scale is invertible: slot 19. Kind 0 is always invertible. Kind 1 needs
    /// `|λ| >= tol` (0xb14c80), and kind 2 needs it for λ1 and λ2 (0xb14db0). A NaN gives `false`.
    #[must_use]
    pub fn is_invertible(&self, tol: f64) -> bool {
        match *self {
            Self::Identity => true,
            Self::Iso(lambda) => lambda.abs() >= tol,
            Self::Orth { lambda1, lambda2, .. } => lambda1.abs() >= tol && lambda2.abs() >= tol,
        }
    }

    /// Scale a point: slot 24 (`v_apply`).
    ///
    /// Kind 1 gives `(x·λ, λ·y)` (0xb1bb70). Kind 2 (0xb14cd0) projects onto the eigenvectors, scales, and
    /// projects back, in the order of the original.
    #[must_use]
    pub fn apply(&self, x: f64, y: f64) -> (f64, f64) {
        match *self {
            Self::Identity => (x, y),
            Self::Iso(lambda) => (x * lambda, lambda * y),
            Self::Orth { lambda1, lambda2, e } => {
                let u = ((e.x * x) + (e.y * y)) * lambda1;
                let v = ((e.x * y) - (x * e.y)) * lambda2;
                ((e.x * u) - (e.y * v), (u * e.y) + (v * e.x))
            }
        }
    }

    /// The isotropic factor: slot 26. 1.0 for kind 0, λ for kind 1, λ1 for kind 2 (0xb1bac0).
    #[must_use]
    pub const fn iso_scale(&self) -> f64 {
        match *self {
            Self::Identity => 1.0,
            Self::Iso(lambda) => lambda,
            Self::Orth { lambda1, .. } => lambda1,
        }
    }

    /// λ1: slot 28.
    #[must_use]
    pub const fn lambda1(&self) -> f64 {
        match *self {
            Self::Identity => 1.0,
            Self::Iso(lambda) => lambda,
            Self::Orth { lambda1, .. } => lambda1,
        }
    }

    /// λ2: slot 29.
    #[must_use]
    pub const fn lambda2(&self) -> f64 {
        match *self {
            Self::Identity => 1.0,
            Self::Iso(lambda) => lambda,
            Self::Orth { lambda2, .. } => lambda2,
        }
    }

    /// The first eigenvector: slot 21. Kinds 0 and 1 use the base function, which gives (1, 0)
    /// (interpretation: `DCM2_scale_trf_base::e1` at 0x266990 is not read).
    #[must_use]
    pub const fn e1(&self) -> Vec2 {
        match *self {
            Self::Orth { e, .. } => e,
            Self::Identity | Self::Iso(_) => Vec2 { x: 1.0, y: 0.0 },
        }
    }

    /// Turn the eigenvector of a kind-2 scale by `(c, s)`: slot 11 (`rotate`, 0xb15550). The other kinds
    /// use the base function, which does nothing.
    ///
    /// The new vector is `(c·ex + s·ey, (−s)·ex + c·ey)`, then divided by its length if its squared length
    /// is not exactly 1.0.
    pub fn rotate(&mut self, c: f64, s: f64) {
        if let Self::Orth { e, .. } = self {
            let x = (c * e.x) + (s * e.y);
            let y = ((-s) * e.x) + (c * e.y);
            let n2 = (x * x) + (y * y);
            *e = if n2 == 1.0 {
                Vec2::new(x, y)
            } else {
                let n = maths::sqrt(n2);
                Vec2::new(x / n, y / n)
            };
        }
    }

    /// Give the scale a direction with no scale: slot 3. Only kind 2 changes: λ1 = λ2 = 1.0 and e = `e`
    /// (0xb1ba20). Kind 0 is replaced in [`Transform2d::set_directed_identity`].
    pub fn set_directed_identity(&mut self, direction: Vec2) {
        if let Self::Orth { lambda1, lambda2, e } = self {
            *lambda1 = 1.0;
            *lambda2 = 1.0;
            *e = direction;
        }
    }

    /// Set the inverse of `a` and keep the kind: slot 6 (`set_inverse(a, tol)`). O(1).
    ///
    /// - Kind 0 (0x2668e0): nothing.
    /// - Kind 1 (0xb158d0): λ = 1.0 / (slot 26 of `a`) if `a` is not kind 0, is invertible to `tol`, and is
    ///   isotropic to `tol` (a kind 2). Else λ = 1.0.
    /// - Kind 2 (0xb15610): slot 2 if `a` is not kind 0 and not invertible to `tol`. Else e = the slot 21 of `a`,
    ///   λ1 = 1.0 / (slot 28 of `a`), and λ2 = 1.0 / (slot 29 of `a`), or 1.0 for a kind 0.
    pub fn set_inverse(&mut self, a: &Self, tol: f64) {
        match self {
            Self::Identity => {}
            Self::Iso(lambda) => {
                let invert = a.kind() != 0 && a.is_invertible(tol) && (a.kind() <= 1 || a.is_isotropic_to(tol));
                *lambda = if invert { 1.0 / a.iso_scale() } else { 1.0 };
            }
            Self::Orth { lambda1, lambda2, e } => {
                if a.kind() != 0 && !a.is_invertible(tol) {
                    self.set_identity();
                } else if a.kind() == 0 {
                    (*lambda1, *lambda2, *e) = (1.0, 1.0, a.e1());
                } else {
                    (*lambda1, *lambda2, *e) = (1.0 / a.lambda1(), 1.0 / a.lambda2(), a.e1());
                }
            }
        }
    }

    /// `DCM2_scaling_factory::make_inverse_scaling` (0xb16480) for the kinds 1 and 2: a new scale of the same kind
    /// with the inverse factors and, for kind 2, the eigenvector of `self`. Kind 0 gives kind 0. O(1).
    #[must_use]
    pub fn inverse_scaling(&self) -> Self {
        match *self {
            Self::Identity => Self::Identity,
            Self::Iso(lambda) => Self::Iso(1.0 / lambda),
            Self::Orth { lambda1, lambda2, e } => Self::Orth {
                lambda1: 1.0 / lambda1,
                lambda2: 1.0 / lambda2,
                e,
            },
        }
    }

    /// Keep the product of this scale and the scale `a` away from 0: slot 14 (`bound_product_away_from_degeneracy(a,
    /// m)`). The result is `true` if a factor changed. O(1).
    ///
    /// Each compare is `comisd m, x` with `ja`, thus a NaN gives no change.
    ///
    /// - Kind 0 (0x2667b0): `false`.
    /// - Kind 1 (0xb14fe0): for an `a` of kind 0, λ becomes m if m > λ. For an `a` of kind 1, λ becomes m / λa if
    ///   m > λa·λ (λa is slot 26). For an `a` of kind 2, with n = `minsd(|λ2a|, |λ1a|)`, λ becomes ±m / n if m > n·λ.
    ///   The sign is the sign of λ (`cmpltsd` and `blendvpd`: −m only if λ < 0).
    /// - Kind 2 (0xb151f0): λ1 becomes m / λ1a if m > |λ1a·λ1| (m if `a` is kind 0 and m > |λ1|). Then λ2 in the same
    ///   way with λ2a.
    pub fn bound_product_away_from_degeneracy(&mut self, a: &Self, m: f64) -> bool {
        let a_kind = a.kind();
        match self {
            Self::Identity => false,
            Self::Iso(lambda) => {
                if a_kind == 0 {
                    let bound = m > *lambda;
                    if bound {
                        *lambda = m;
                    }
                    bound
                } else if a_kind == 1 {
                    let bound = m > a.iso_scale() * *lambda;
                    if bound {
                        *lambda = m / a.iso_scale();
                    }
                    bound
                } else {
                    let n = branch::minsd(a.lambda2().abs(), a.lambda1().abs());
                    let bound = m > n * *lambda;
                    if bound {
                        let signed = if *lambda < 0.0 { -m } else { m };
                        *lambda = signed / n;
                    }
                    bound
                }
            }
            Self::Orth { lambda1, lambda2, .. } => {
                let mut changed = false;
                if a_kind == 0 {
                    if m > lambda1.abs() {
                        *lambda1 = m;
                        changed = true;
                    }
                    if m > lambda2.abs() {
                        *lambda2 = m;
                        changed = true;
                    }
                } else {
                    if m > (a.lambda1() * *lambda1).abs() {
                        *lambda1 = m / a.lambda1();
                        changed = true;
                    }
                    if m > (a.lambda2() * *lambda2).abs() {
                        *lambda2 = m / a.lambda2();
                        changed = true;
                    }
                }
                changed
            }
        }
    }

    /// Apply `other` after this scale: slot 9 (`then_scale`).
    ///
    /// Kind 0 does nothing (0x266900). Kind 1 gives `λ = λ_other · λ` (0xb1b990). Kind 2 multiplies the two
    /// factors, and copies the eigenvector of `other` when the two eigenvectors differ (0xb15f50).
    pub fn then_scale(&mut self, other: &Self) {
        match self {
            Self::Identity => {}
            Self::Iso(lambda) => *lambda = other.iso_scale() * *lambda,
            Self::Orth { lambda1, lambda2, e } => orth_then_scale(lambda1, lambda2, e, other),
        }
    }
}

/// `DCM2_orth_scale_transform_2d::then_scale` (0xb15f50) with the devirtualized tests of the original.
fn orth_then_scale(lambda1: &mut f64, lambda2: &mut f64, e: &mut Vec2, other: &Scale) {
    let tol = EIGEN_TOLERANCE;
    let other_kind = other.kind();
    let eigenvectors_match = |e: Vec2| (e - other.e1()).length_squared() <= tol;
    let simple =
        (*lambda1 - *lambda2).abs() < tol || other_kind <= 1 || other.is_isotropic_to(tol) || eigenvectors_match(*e);
    if !simple {
        // The original computes the angles of the two eigenvectors here, and does not use them.
        if other_kind != 0 {
            *lambda1 = other.lambda1() * *lambda1;
            *lambda2 = other.lambda2() * *lambda2;
        }
        return;
    }
    let new_lambda2 = if other_kind != 0 {
        *lambda1 = other.lambda1() * *lambda1;
        other.lambda2() * *lambda2
    } else {
        1.0 * *lambda2
    };
    *lambda2 = new_lambda2;
    // `comisd tol, |λ1 − λ2|` with `jbe` (0xb16034): a NaN difference also returns.
    if branch::jbe(tol, (*lambda1 - new_lambda2).abs()) || other_kind <= 1 {
        return;
    }
    if !other.is_isotropic_to(tol) && !eigenvectors_match(*e) {
        *e = other.e1();
    }
}

/// The internal transform: `DCM2_transform_2d` (56 bytes).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Transform2d {
    /// Offset 1 (+0): for example a radius change
    pub offset_1: f64,
    /// Offset 2 (+8): for example the change of the minor radius of an ellipse
    pub offset_2: f64,
    /// The scale (+16)
    pub scale: Scale,
    /// c (+24)
    pub c: f64,
    /// s (+32)
    pub s: f64,
    /// tx (+40)
    pub tx: f64,
    /// ty (+48)
    pub ty: f64,
}

impl Default for Transform2d {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// The flags of [`Transform2d::output`].
pub mod output_bits {
    /// The motion is not rigid-identity: a rotation or a translation
    pub const MOTION: i32 = 1;
    /// Offset 1 is not zero
    pub const OFFSET_1: i32 = 2;
    /// Offset 2 is not zero
    pub const OFFSET_2: i32 = 4;
    /// The scale is not the identity
    pub const SCALE: i32 = 8;
}

impl Transform2d {
    /// The identity: c = 1, s = 0, no translation, no offsets, the identity scale.
    pub const IDENTITY: Self = Self {
        offset_1: 0.0,
        offset_2: 0.0,
        scale: Scale::Identity,
        c: 1.0,
        s: 0.0,
        tx: 0.0,
        ty: 0.0,
    };

    /// Return the translation.
    #[must_use]
    pub const fn translation(&self) -> Vec2 {
        Vec2 { x: self.tx, y: self.ty }
    }

    /// The displacement of the point `p`: `translation(const DCM2_vec_2d &)` (0xb1a740). O(1).
    ///
    /// The scale (slot 24) applies to `p` first. Then the rotation, with the packed instructions of the original:
    /// `x' = (s·y) + (c·x)` and `y' = (c·y) + (−(s·x))`. The result is `(tx, ty) + ((x', y') − p)`.
    #[must_use]
    pub fn translation_at(&self, p: Vec2) -> Vec2 {
        let (x, y) = self.scale.apply(p.x, p.y);
        let x1 = (self.s * y) + (self.c * x);
        let y1 = (self.c * y) + (-(self.s * x));
        let moved = Vec2::new(x1 - p.x, y1 - p.y);
        Vec2::new(self.tx + moved.x, self.ty + moved.y)
    }

    /// Apply the transform to a point with a tolerance for the scale: `apply(DCM2_vec_2d *, const double &)`
    /// (0xb18cd0) and `apply(double &, double &, const double &)` (0xb192d0).
    ///
    /// A kind-2 scale applies before the rotation, and a kind-1 scale after it. Each applies only if it is
    /// not the identity to `tol`.
    #[must_use]
    pub fn apply_with_tolerance(&self, p: Vec2, tol: f64) -> Vec2 {
        let (mut x, mut y) = (p.x, p.y);
        if self.scale.kind() == 2 && !self.scale.is_identity(tol) {
            (x, y) = self.scale.apply(x, y);
        }
        let mut x1 = (self.c * x) + (self.s * y);
        let mut y1 = (self.c * y) - (self.s * x);
        if self.scale.kind() == 1 && !self.scale.is_identity(tol) {
            (x1, y1) = self.scale.apply(x1, y1);
        }
        Vec2::new(x1 + self.tx, y1 + self.ty)
    }

    /// Apply the transform to a point with no tolerance: `apply(DCM2_vec_2d *)` (0xb18e00).
    ///
    /// For kind 2, the scale applies first. For the other kinds, the rotation applies first, then the scale
    /// always (also a scale near 1), then the translation. The rotation sums give the same bits as
    /// [`Self::apply_with_tolerance`].
    #[must_use]
    pub fn apply(&self, p: Vec2) -> Vec2 {
        let (x1, y1) = if self.scale.kind() == 2 {
            let (x, y) = self.scale.apply(p.x, p.y);
            ((self.c * x) + (self.s * y), (self.c * y) - (self.s * x))
        } else {
            // The original uses packed instructions: (s·y) + (c·x) and (c·y) + (−(s·x)).
            let x1 = (self.s * p.y) + (self.c * p.x);
            let y1 = (self.c * p.y) + (-(self.s * p.x));
            self.scale.apply(x1, y1)
        };
        Vec2::new(x1 + self.tx, y1 + self.ty)
    }

    /// Set the identity: `set_identity` (0xb17d40). The scale keeps its kind (slot 2).
    pub fn set_identity(&mut self) {
        self.c = 1.0;
        self.s = 0.0;
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        self.tx = 0.0;
        self.ty = 0.0;
        self.scale.set_identity();
    }

    /// Set a pure translation: `set_translation` (0xb17e00).
    pub fn set_translation(&mut self, v: Vec2) {
        self.c = 1.0;
        self.s = 0.0;
        self.tx = v.x;
        self.ty = v.y;
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        self.scale.set_identity();
    }

    /// Replace the scale with a rigid motion that moves the point `p` to the same place:
    /// `DCM2_simplify_transform::point(p, T, true, tol)` (0xb1b200, and the part 0xb19080). O(1).
    ///
    /// A scale of kind 0 changes nothing. R(q) is the rotation (c, s) of q, as the original computes it:
    /// `((q.y·s) + (c·q.x), (q.y·c) + ((−s)·q.x))`.
    ///
    /// - A scale of kind 1, or an isotropic scale (slot 16): (c, s) becomes (1, 0) if `tol` is more than |s| and |c|,
    ///   else `sincos(atan2(s, c))`. The translation becomes `0 + (t + (λ − 1)·R(p))`, with λ the slot 26.
    /// - Else the translation becomes `(T(p) − R(p)) + 0`, and (c, s) stays.
    ///
    /// Then the offsets are 0 and the scale gets its slot 2 (`set_identity`, the kind stays). The additions of 0 change
    /// a negative zero to a positive zero, as the original does.
    pub fn simplify_at_point(&mut self, p: Vec2, tol: f64) {
        if self.scale.kind() == 0 {
            return;
        }
        let (c, s) = (self.c, self.s);
        let rotated = Vec2::new((p.y * s) + (c * p.x), (p.y * c) + ((-s) * p.x));
        if self.scale.kind() <= 1 || self.scale.is_isotropic() {
            let (c2, s2) = if tol > s.abs() && tol > c.abs() {
                (1.0, 0.0)
            } else {
                let (sin, cos) = maths::sincos(maths::atan2(s, c));
                (cos, sin)
            };
            let k = self.scale.iso_scale() - 1.0;
            let shift = Vec2::new(rotated.x * k, rotated.y * k);
            let (tx, ty) = (self.tx + shift.x, self.ty + shift.y);
            self.c = c2;
            self.s = s2;
            self.offset_1 = 0.0;
            self.offset_2 = 0.0;
            self.scale.set_identity();
            self.tx = 0.0 + tx;
            self.ty = 0.0 + ty;
        } else {
            let q = self.apply(p) - rotated;
            self.tx = q.x + 0.0;
            self.ty = q.y + 0.0;
            self.scale.set_identity();
            self.offset_1 = 0.0;
            self.offset_2 = 0.0;
        }
    }

    /// Replace the scale with a rigid motion that moves the circle with the centre `c` and the radius `r` onto its
    /// scaled image: `DCM2_simplify_transform::circle(c, r, T, Lg)` (0xb1b540). O(1).
    ///
    /// A scale of kind 0 changes nothing. Else, with λ the slot 26 of the scale and o the offset 1, the radius change
    /// is `(λ − 1)·r + o` if 0.2·Lg is more than |o|, else `(λ − 1)·(r + o) + o`. Then
    /// `DCM2_simplify_transform::point(c, T, false, 0.0)` (the second path of [`Self::simplify_at_point`]: the
    /// translation becomes `(T(c) − R(c)) + 0`, the offsets 0, and the scale the identity), and the offset 1 becomes
    /// the radius change plus the offset 1.
    pub fn simplify_circle(&mut self, c: Vec2, r: f64, lg: f64) {
        if self.scale.kind() == 0 {
            return;
        }
        let k = self.scale.iso_scale() - 1.0;
        let o = self.offset_1;
        let change = if 0.2 * lg > o.abs() { k * r } else { k * (r + o) } + o;
        let rotated = Vec2::new((c.y * self.s) + (self.c * c.x), (c.y * self.c) + ((-self.s) * c.x));
        let q = self.apply(c) - rotated;
        self.tx = q.x + 0.0;
        self.ty = q.y + 0.0;
        self.scale.set_identity();
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        self.offset_1 = change + self.offset_1;
    }

    /// Replace the scale with a rigid motion that moves the ellipse with the centre `c` and the radii `a` and `b` onto
    /// its scaled image: `DCM2_simplify_transform::ellipse(c, a, b, T, Lg)` (0xb1b610). O(1).
    ///
    /// A scale of kind 0 changes nothing. Else, with λ the slot 26 of the scale and k = λ − 1: the change of the major
    /// radius is `a·k` if 0.2·Lg is more than |o1|, else `(o1 + a)·k`; the change of the minor radius is `(o2 + b)·k`
    /// if 0.2·Lg is not more than |o2|, else `b·k`. The translation gets `R(c)·k` with the rotation R of T, the scale
    /// becomes the identity (slot 2), and the offsets get the two changes.
    pub fn simplify_ellipse(&mut self, c: Vec2, a: f64, b: f64, lg: f64) {
        if self.scale.kind() == 0 {
            return;
        }
        let k = self.scale.iso_scale() - 1.0;
        let limit = 0.2 * lg;
        let d1 = if limit > self.offset_1.abs() {
            a * k
        } else {
            (self.offset_1 + a) * k
        };
        let d2 = if limit <= self.offset_2.abs() {
            (self.offset_2 + b) * k
        } else {
            b * k
        };
        let rotated = Vec2::new((c.y * self.s) + (self.c * c.x), (c.y * self.c) + ((-self.s) * c.x));
        self.tx += rotated.x * k;
        self.ty += rotated.y * k;
        self.scale.set_identity();
        self.offset_1 += d1;
        self.offset_2 += d2;
    }

    /// Replace the scale with a rigid motion that moves the line through `p` with the direction `d` onto its scaled
    /// image: `DCM2_simplify_transform::line(p, d, T, true, L, A, E)` (0xb1b220). O(1).
    ///
    /// T0 is a copy of the transform. A scale that is not kind 0 gets [`Self::simplify_at_point`] at `p` with E. Then
    /// u is the normalised rotation of T0 of the scaled direction (slot 24 of the scale of T0), and w the rotation of
    /// the transform of `d`. The transform turns around T0(p) by the angle from w to u: [`Self::then_rotate_composed`]
    /// with the sine −(w × u) and the cosine w % u.
    pub fn simplify_along_line(&mut self, p: Vec2, d: Vec2, linear: f64, angular: f64, epsilon: f64) {
        let t0 = *self;
        if self.scale.kind() != 0 {
            self.simplify_at_point(p, epsilon);
        }
        let (x, y) = t0.scale.apply(d.x, d.y);
        let u = Vec2::new((y * t0.s) + (t0.c * x), (y * t0.c) + ((-t0.s) * x)).normalised();
        let w = Vec2::new((d.y * self.s) + (self.c * d.x), (d.y * self.c) + ((-self.s) * d.x));
        let cosine = w.dot(u);
        let sine = w.cross(u);
        let centre = t0.apply(p);
        self.then_rotate_composed(centre, -sine, cosine, linear, angular, epsilon);
    }

    /// Remove a scale that is the identity: `remove_scale_trf(tol)` (0xb1a9d0). O(1).
    ///
    /// A scale of kind 2 that is the identity to `tol` (slot 17, [`Scale::is_identity`]) becomes the shared kind-0
    /// scale. A scale of kind 1 keeps its object, also if it is the identity.
    pub fn remove_scale_trf(&mut self, tol: f64) {
        if self.scale.kind() == 2 && self.scale.is_identity(tol) {
            self.scale = Scale::Identity;
        }
    }

    /// Add a translation after the transform: `then_translate` (0xb18630).
    pub fn then_translate(&mut self, v: Vec2) {
        self.tx = v.x + self.tx;
        self.ty = v.y + self.ty;
    }

    /// Scale the transform by the factor `a` around the origin after it: `then_scale(const double &)` (0xb186d0).
    ///
    /// The translation becomes `(tx·a, ty·a)`. Then slot 10 of the scale (`then_iso_scale`): kind 1 gives `λ·a`
    /// (0xb1b980), and kind 2 adds `a` to λ1 and λ2 (0xb1ba50, an addition in the original). A kind-0 scale becomes
    /// a kind-1 scale ([`Self::set_scale`]) if `a` is not 1.0. O(1).
    pub fn then_scale_factor(&mut self, a: f64) {
        self.tx = self.tx * a;
        self.ty = self.ty * a;
        match &mut self.scale {
            Scale::Identity => {
                if a != 1.0 {
                    self.set_scale(a);
                }
            }
            Scale::Iso(lambda) => *lambda = *lambda * a,
            Scale::Orth { lambda1, lambda2, .. } => {
                *lambda1 = *lambda1 + a;
                *lambda2 = *lambda2 + a;
            }
        }
    }

    /// Scale the transform by the factor `a` around the centre `p` after it: `then_scale(const DCM2_vec_2d &, const
    /// double &)` (0xb18650).
    ///
    /// The translation becomes `(p.x·(1 − a) + a·tx, a·ty + (1 − a)·p.y)`. The scale changes as in
    /// [`Self::then_scale_factor`]. O(1).
    pub fn then_scale_about(&mut self, p: Vec2, a: f64) {
        let k = 1.0 - a;
        let (x, y) = (p.x * k, k * p.y);
        self.tx = x + a * self.tx;
        self.ty = a * self.ty + y;
        match &mut self.scale {
            Scale::Identity => {
                if a != 1.0 {
                    self.set_scale(a);
                }
            }
            Scale::Iso(lambda) => *lambda = *lambda * a,
            Scale::Orth { lambda1, lambda2, .. } => {
                *lambda1 = *lambda1 + a;
                *lambda2 = *lambda2 + a;
            }
        }
    }

    /// A rotation by `angle` and an anisotropic scale around the centre `p`, then the translation `t`:
    /// `DCM2_transform_2d(P, e, λ1, λ2, angle, t)` (0xb18fb0), and with λ2 = 1.0 the constructor
    /// `DCM2_transform_2d(P, e, λ, angle, t)` (0xb18ed0). O(1).
    ///
    /// The offsets are 0, (c, s) comes from C `sincos(angle)`, and the scale is a kind-2 scale with λ1 along `e` and
    /// λ2 across it. With the translation 0, q = [`Self::apply`] of `p`. Then the translation is `(t − q) + p`, thus
    /// the transform moves `p` by `t`.
    #[must_use]
    pub fn anisotropic_about(p: Vec2, e: Vec2, lambda1: f64, lambda2: f64, angle: f64, t: Vec2) -> Self {
        let (s, c) = maths::sincos(angle);
        let mut tr = Self {
            offset_1: 0.0,
            offset_2: 0.0,
            scale: Scale::Orth { lambda1, lambda2, e },
            c,
            s,
            tx: 0.0,
            ty: 0.0,
        };
        let q = tr.apply(p);
        tr.tx = (t.x - q.x) + p.x;
        tr.ty = (t.y - q.y) + p.y;
        tr
    }

    /// Set a pure rotation by the angle `a`: `set_rotation` (0xb17ff0), with C `sincos`.
    pub fn set_rotation(&mut self, a: f64) {
        let (s, c) = maths::sincos(a);
        self.c = c;
        self.s = s;
        self.tx = 0.0;
        self.ty = 0.0;
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        self.scale.set_identity();
    }

    /// Set a pure rotation around the centre `p` with the sine part `s` and the cosine part `c`: `set_rotation(P, s, c,
    /// tol)` (0xb17e30).
    ///
    /// With n = `sqrt((c·c) + (s·s))` and `tol·tol <= n·n`: c' = c/n, s' = s/n, and the translation `((1 − c')·Px −
    /// s'·Py, (1 − c')·Py + s'·Px)` (`addsubpd`). The offsets become 0 and the scale the identity (its slot 2).
    ///
    /// # Panics
    ///
    /// For `tol·tol > n·n` (and a NaN): the original then gives the scale slot 2 the arguments of the rotation, which
    /// are not read (task B.4).
    pub fn set_rotation_about(&mut self, p: Vec2, s: f64, c: f64, tol: f64) {
        let n2 = (c * c) + (s * s);
        assert!(
            tol * tol <= n2,
            "the short rotation of DCM2_transform_2d::set_rotation (0xb17e30) comes with task B.4"
        );
        let n = maths::sqrt(n2);
        let (c, s) = (c / n, s / n);
        let k = 1.0 - c;
        self.c = c;
        self.s = s;
        self.tx = (k * p.x) - (s * p.y);
        self.ty = (k * p.y) + (s * p.x);
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        self.scale.set_identity();
    }

    /// Set the identity with a scale direction: `set_directed_identity` (0xb17d70).
    ///
    /// A kind-0 scale becomes a new kind-2 scale with λ1 = λ2 = 1.0 and the eigenvector `e`. Thus `apply` then
    /// scales before the rotation.
    pub fn set_directed_identity(&mut self, e: Vec2) {
        self.c = 1.0;
        self.s = 0.0;
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        self.tx = 0.0;
        self.ty = 0.0;
        if self.scale.kind() == 0 {
            self.scale = Scale::Orth {
                lambda1: 1.0,
                lambda2: 1.0,
                e,
            };
        } else {
            self.scale.set_directed_identity(e);
        }
    }

    /// Turn the transform around the centre `p` after it: `then_rotate(P, u, v)` (0xb18430).
    ///
    /// `u` is the sine part and `v` the cosine part. Their length need not be 1. The offsets and the scale do
    /// not change. A zero length gives NaN values, as in the original.
    pub fn then_rotate(&mut self, p: Vec2, u: f64, v: f64) {
        let n = maths::sqrt((v * v) + (u * u));
        let cb = v / n;
        let sa = u / n;
        let kx = ((1.0 - cb) * p.x) - (sa * p.y);
        let ky = ((1.0 - cb) * p.y) + (sa * p.x);
        let tx = ((self.ty * sa) + (self.tx * cb)) + kx;
        let ty = ((self.ty * cb) - (self.tx * sa)) + ky;
        let c = (self.c * cb) - (sa * self.s);
        let s = (self.s * cb) + (self.c * sa);
        self.tx = tx;
        self.ty = ty;
        self.c = c;
        self.s = s;
    }

    /// Turn the transform around `p` after it, through the general composition:
    /// `then_rotate(P, u, v, tol, t2, t3)` (0xb199c0).
    ///
    /// R stays the identity if `tol·tol > v·v + u·u` (`comisd` with `jbe`, thus a NaN builds R). Else the code
    /// builds R directly (0xb19ab0 to 0xb19b05): c = v/n, s = u/n, and the translation
    /// `((1 − c)·Px − s·Py, (1 − c)·Py + s·Px)`. Then `self = R ∘ self` with [`Self::compose_onto`]. This path
    /// can give other bits than [`Self::then_rotate`] for the same rotation.
    pub fn then_rotate_composed(&mut self, p: Vec2, u: f64, v: f64, tol: f64, tol_a: f64, tol_e: f64) {
        let mut r = Self::IDENTITY;
        let n2 = (v * v) + (u * u);
        if branch::jbe(tol * tol, n2) {
            let n = maths::sqrt(n2);
            let c = v / n;
            let s = u / n;
            let k = 1.0 - c;
            r.c = c;
            r.s = s;
            r.tx = (k * p.x) - (s * p.y);
            r.ty = (k * p.y) + (s * p.x);
        }
        r.compose_onto(self, tol_a, tol_e, false);
    }

    /// Turn the transform by the angle `a` around the origin after it: `then_rotate(a, tol, t2, t3)` (0xb19bc0).
    pub fn then_rotate_angle(&mut self, a: f64, tol: f64, tol_a: f64, tol_e: f64) {
        let (s, c) = maths::sincos(a);
        self.then_rotate_composed(Vec2::ZERO, s, c, tol, tol_a, tol_e);
    }

    /// Replace `b` with `self ∘ b` (b first, then self): `DCM2_transform_2d::apply(B, tolA, tolE, renorm)`
    /// (0xb194e0).
    ///
    /// 1. The translation of `b` goes through `self` with the tolerance `tol_e`.
    /// 2. The scales combine (kind-2 scales turn their eigenvectors into the frame of `b` and back).
    /// 3. The rotations multiply, and (c, s) is normalised by the rules of the original.
    /// 4. The offsets: unless `self` has an anisotropic scale, `b`'s offsets are scaled by `self`'s
    ///    isotropic factor, and `self`'s offsets add.
    pub fn compose_onto(&self, b: &mut Self, tol_a: f64, tol_e: f64, renorm: bool) {
        let t = self.apply_with_tolerance(b.translation(), tol_e);
        b.tx = t.x;
        b.ty = t.y;
        let a_kind = self.scale.kind();
        if a_kind != 0 {
            match (b.scale.kind(), a_kind) {
                (2, _) => {
                    b.scale.rotate(b.c, b.s);
                    b.scale.then_scale(&self.scale);
                    b.scale.rotate(b.c, -b.s);
                }
                (_, 2) => {
                    b.scale = self.scale;
                    b.scale.rotate(b.c, -b.s);
                }
                (0, _) => b.scale = Scale::Iso(self.scale.iso_scale()),
                _ => b.scale.then_scale(&self.scale),
            }
        }
        // The original uses packed instructions: (−sA)·sB + cB·cA and cA·sB + cB·sA.
        let mut c = ((-self.s) * b.s) + (b.c * self.c);
        let mut s = (self.c * b.s) + (b.c * self.s);
        let normalise_by_length = |c: &mut f64, s: &mut f64| {
            let n = maths::sqrt((*c * *c) + (*s * *s));
            if n > tol_e && (n - 1.0).abs() > tol_e {
                *c /= n;
                *s /= n;
            }
        };
        if a_kind <= 1 || self.scale.is_isotropic() {
            if c.abs() > tol_a + 1.0 {
                let q = ((s * s) / (c * c)) + 1.0;
                let d = c.abs() * maths::sqrt(q);
                c /= d;
                s /= d;
            } else if renorm {
                normalise_by_length(&mut c, &mut s);
            }
        } else {
            normalise_by_length(&mut c, &mut s);
        }
        b.c = c;
        b.s = s;
        if a_kind > 1 && !self.scale.is_isotropic() {
            return;
        }
        if a_kind != 0 {
            let lambda = self.scale.iso_scale();
            b.offset_1 = lambda * b.offset_1;
            b.offset_2 = lambda * b.offset_2;
        }
        b.offset_1 += self.offset_1;
        b.offset_2 += self.offset_2;
    }

    /// Return the inverse: `inverse(const double &tol)` (0xb17120).
    ///
    /// A scale that is not invertible to `tol` gives the identity. Kind 0 gives `(c, −s)`, the turned negative
    /// translation, and negative offsets. Kind 2 gives the inverse scale (`make_inverse_scaling`, 0xb16480) turned
    /// by (c, s), and the offsets 0.
    #[must_use]
    pub fn inverse(&self, tol: f64) -> Self {
        if !self.scale.is_invertible(tol) {
            return Self::IDENTITY;
        }
        let (c, s) = (self.c, self.s);
        let tx = ((-self.tx) * c) + (s * self.ty);
        let ty = (s * (-self.tx)) - (self.ty * c);
        match self.scale {
            Scale::Identity => Self {
                offset_1: -self.offset_1,
                offset_2: -self.offset_2,
                scale: Scale::Identity,
                c,
                s: -s,
                tx,
                ty,
            },
            Scale::Iso(lambda) if !self.scale.is_identity(tol) => {
                let inverse = Scale::Iso(1.0 / lambda);
                let (tx, ty) = inverse.apply(tx, ty);
                Self {
                    offset_1: -self.offset_1 * (1.0 / lambda),
                    offset_2: -self.offset_2 * (1.0 / lambda),
                    scale: inverse,
                    c,
                    s: -s,
                    tx,
                    ty,
                }
            }
            Scale::Iso(_) => {
                // A kind-1 scale that is the identity to `tol` takes the kind-0 formulas. Interpretation: the
                // scale becomes the identity, as in the kind-0 branch. The end of this branch is not read.
                Self {
                    offset_1: -self.offset_1,
                    offset_2: -self.offset_2,
                    scale: Scale::Identity,
                    c,
                    s: -s,
                    tx,
                    ty,
                }
            }
            Scale::Orth { .. } => {
                // 0xb174e0 thru 0xb175b2: the inverse scale turns by (c, s) and applies to (−tx, −ty) before the
                // inverse rotation. The offsets become 0.
                let mut inverse = self.scale.inverse_scaling();
                inverse.rotate(c, s);
                let (px, py) = inverse.apply(-self.tx, -self.ty);
                Self {
                    offset_1: 0.0,
                    offset_2: 0.0,
                    scale: inverse,
                    c,
                    s: -s,
                    tx: (px * c) - (s * py),
                    ty: (c * py) + (s * px),
                }
            }
        }
    }

    /// Set the inverse of `a`: `set_inverse(const DCM2_transform_2d *a, const double &tol)` (0xb17a40). The result
    /// is the invertible test of the scale of `a` (`true` for kind 0). O(1).
    ///
    /// Unlike [`Self::inverse`], the scale object of `self` keeps its kind if it is not kind 0. The steps, from the
    /// disassembly, with (c', s') = (c, −s) of `a`, which are written first:
    ///
    /// - A kind-0 scale of `a`: the translation `((ty·s) − (tx·c), ((−ty)·c) − (tx·s))`, slot 2 of the scale of
    ///   `self`, and the negative offsets.
    /// - A scale of `a` that is not invertible to `tol`: the translation (0.0, 1.0) (the constant at 0xb989a0), slot
    ///   2, and the offsets 0.
    /// - Else a kind-0 scale of `self` becomes a copy of the scale of `a` (`make_scaling`), and then its slot 6
    ///   ([`Scale::set_inverse`]) gets the scale of `a`.
    ///   - Kind 2 for `self`: slot 11 (`rotate(c, s)` of `a`), the translation (−tx, −ty) of `a` through slot 24,
    ///     and then the translation `(s'·ty + c'·tx, c'·ty + tx·(−s'))`.
    ///   - Else the translation `((−tx)·c' + (−ty)·s', s'·tx + (−ty)·c')`. Then slot 2 if `a` is kind 0 or the
    ///     identity to `tol` (slot 17), else slot 24 on the translation.
    ///   - The offsets: if `a` is kind 2 and not isotropic (slot 16), they do not change. Else they become the
    ///     negative offsets of `a`, multiplied by the slot 26 of `self` if it is not kind 0.
    pub fn set_inverse(&mut self, a: &Self, tol: f64) -> bool {
        self.c = a.c;
        self.s = -a.s;
        if a.scale.kind() == 0 {
            self.tx = (a.ty * a.s) - (a.tx * a.c);
            self.ty = ((-a.ty) * a.c) - (a.tx * a.s);
            self.scale.set_identity();
            self.offset_1 = -a.offset_1;
            self.offset_2 = -a.offset_2;
            return true;
        }
        if !a.scale.is_invertible(tol) {
            self.tx = 0.0;
            self.ty = 1.0;
            self.scale.set_identity();
            self.offset_1 = 0.0;
            self.offset_2 = 0.0;
            return false;
        }
        if self.scale.kind() == 0 {
            self.scale = a.scale;
        }
        self.scale.set_inverse(&a.scale, tol);
        let (c, s) = (self.c, self.s);
        if self.scale.kind() == 2 {
            self.scale.rotate(a.c, a.s);
            let (x, y) = self.scale.apply(-a.tx, -a.ty);
            self.tx = (s * y) + (c * x);
            self.ty = (c * y) + (x * (-s));
        } else {
            let (mtx, mty) = (-a.tx, -a.ty);
            self.tx = (mtx * c) + (mty * s);
            self.ty = (s * a.tx) + (mty * c);
            if a.scale.is_identity(tol) {
                self.scale.set_identity();
            } else {
                (self.tx, self.ty) = self.scale.apply(self.tx, self.ty);
            }
        }
        if a.scale.kind() > 1 && !a.scale.is_isotropic() {
            return true;
        }
        self.offset_1 = -a.offset_1;
        self.offset_2 = -a.offset_2;
        if self.scale.kind() != 0 {
            let lambda = self.scale.iso_scale();
            self.offset_1 = lambda * self.offset_1;
            self.offset_2 = lambda * self.offset_2;
        }
        true
    }

    /// Set the average of two transforms: `set_average(T1, T2, tolL, a4, tolR, tolT)` (0xb180b0).
    ///
    /// A transform near the identity (`tol_r > |s|`, `tol_r > |c − 1|`, `tol_t² > tx² + ty²`, and its scale the
    /// identity to `tol_r`) gives the other transform. Otherwise (c, s) and the translation are the means, (c, s)
    /// is normalised (a length up to `tol_l` gives the quarter turn `(s1, −c1)`), and the offsets are zero.
    ///
    /// # Panics
    ///
    /// If a scale has kind 2. The average of anisotropic scales comes with the bi-scalable sets (TODO: task
    /// B.5, `DCM2_orth_scale_transform_2d::set_average` at 0xb15a70).
    pub fn set_average(&mut self, t1: &Self, t2: &Self, tol_l: f64, tol_r: f64, tol_t: f64) {
        let near_identity = |t: &Self| {
            tol_r > t.s.abs()
                && tol_r > (t.c - 1.0).abs()
                && tol_t * tol_t > (t.tx * t.tx) + (t.ty * t.ty)
                && (t.scale.kind() == 0 || t.scale.is_identity(tol_r))
        };
        if near_identity(t1) {
            self.copy_from(t2);
            return;
        }
        if near_identity(t2) {
            self.copy_from(t1);
            return;
        }
        let mut c = (t2.c + t1.c) * 0.5;
        let mut s = (t2.s + t1.s) * 0.5;
        let n = maths::sqrt((c * c) + (s * s));
        // `comisd n, tolL` with `jbe` (0xb18258): a NaN length also takes the quarter turn.
        if branch::jbe(n, tol_l) {
            c = t1.s;
            s = -t1.c;
        } else {
            c /= n;
            s /= n;
        }
        self.c = c;
        self.s = s;
        self.tx = (t2.tx + t1.tx) * 0.5;
        self.ty = (t2.ty + t1.ty) * 0.5;
        self.offset_1 = 0.0;
        self.offset_2 = 0.0;
        assert!(
            t1.scale.kind() != 2 && t2.scale.kind() != 2 && self.scale.kind() != 2,
            "the average of anisotropic scales is not ported yet (task B.5)"
        );
        let more_general = if t1.scale.kind() != 0 || t2.scale.kind() != 0 {
            1
        } else {
            0
        };
        if self.scale.kind() == 0 && more_general == 1 {
            self.scale = Scale::Iso(1.0);
        }
        if let Scale::Iso(lambda) = &mut self.scale {
            // `DCM2_iso_scale_transform_2d::set_average` (0xb15980): (λ2 + λ1) · 0.5, with 1.0 for kind 0.
            *lambda = (t2.scale.iso_scale() + t1.scale.iso_scale()) * 0.5;
        }
    }

    /// Copy all values of `src`, as the original copies a transform.
    ///
    /// A kind-0 scale object is replaced with a copy of the scale of `src` (`make_scaling`). Another object keeps
    /// its kind and copies with its slot 4 (`set_transform`): kind 1 takes 1.0 from kind 0, λ from kind 1, and
    /// λ1 from an isotropic kind 2. It keeps its λ for an anisotropic kind 2 (0xb15740). Kind 2 takes λ1, λ2, and
    /// the first eigenvector of each kind (0xb153e0).
    pub fn copy_from(&mut self, src: &Self) {
        let scale = match self.scale {
            Scale::Identity => src.scale,
            Scale::Iso(lambda) => Scale::Iso(match src.scale {
                Scale::Identity => 1.0,
                Scale::Iso(l) => l,
                Scale::Orth { lambda1, lambda2, .. } if lambda1 == lambda2 => lambda1,
                Scale::Orth { .. } => lambda,
            }),
            // `DCM2_orth_scale_transform_2d::set_transform` (0xb153e0): e from slot 21, λ1 and λ2 from the slots 28
            // and 29 (1.0 for a kind 0).
            Scale::Orth { .. } => Scale::Orth {
                lambda1: src.scale.lambda1(),
                lambda2: src.scale.lambda2(),
                e: src.scale.e1(),
            },
        };
        *self = *src;
        self.scale = scale;
    }

    /// Write the rigid part as the 3×3 matrix of the C interface and give the flags: `output(m, _, _, tolR,
    /// tolL, o1, o2, l1, l2)` (0xb16d80).
    ///
    /// The result is the matrix, the flags of [`output_bits`], the offsets, and the two scale factors. An offset
    /// counts as zero when `0.2·tolL > |o|`. The motion bit clears when the transform is the identity to
    /// `tol_r` and `tol_l`.
    #[must_use]
    pub fn output(&self, tol_r: f64, tol_l: f64) -> ([[f64; 3]; 3], i32, f64, f64, f64, f64) {
        let m = [[self.c, self.s, self.tx], [-self.s, self.c, self.ty], [0.0, 0.0, 1.0]];
        let mut flags = output_bits::MOTION | output_bits::OFFSET_1 | output_bits::OFFSET_2 | output_bits::SCALE;
        if self.am_i_offset_and_scale_only(tol_r, tol_l) {
            flags &= !output_bits::MOTION;
        }
        if 0.2 * tol_l > self.offset_1.abs() {
            flags &= !output_bits::OFFSET_1;
        }
        if 0.2 * tol_l > self.offset_2.abs() {
            flags &= !output_bits::OFFSET_2;
        }
        let (l1, l2) = (self.scale.lambda1(), self.scale.lambda2());
        if self.scale.kind() == 0 || self.scale.is_identity(tol_r) {
            flags &= !output_bits::SCALE;
        }
        (m, flags, self.offset_1, self.offset_2, l1, l2)
    }

    /// Read a 3×3 matrix of the C interface: `set_transform(m, tolO, tolN, o1, o2, scale)` (0xb17670).
    ///
    /// Return `true` if the matrix is rigid to `tol_o`, or if `m` is `None` (a null pointer). The two rigidity
    /// tests are `comisd` with `jbe`, thus a NaN difference counts as rigid, and the second test runs only after
    /// the first one passes. The values are stored also when a test fails. (c, s) is divided by its length if
    /// the length is more than `tol_n` and not 1 to `tol_n`. Row 2 is not read. Each output that is `Some` is
    /// written: the two offsets, then the scale with [`Self::set_scale`].
    pub fn set_transform(
        &mut self,
        m: Option<&[[f64; 3]; 3]>,
        tol_o: f64,
        tol_n: f64,
        offset_1: Option<f64>,
        offset_2: Option<f64>,
        scale: Option<f64>,
    ) -> bool {
        let mut rigid = true;
        if let Some(m) = m {
            let (mut c, mut s) = (m[0][0], m[0][1]);
            rigid = branch::jbe((m[1][1] - c).abs(), tol_o) && branch::jbe((m[1][0] + s).abs(), tol_o);
            let n = maths::sqrt((c * c) + (s * s));
            if n > tol_n && (n - 1.0).abs() > tol_n {
                c /= n;
                s /= n;
            }
            self.c = c;
            self.s = s;
            self.tx = m[0][2];
            self.ty = m[1][2];
        }
        if let Some(o1) = offset_1 {
            self.offset_1 = o1;
        }
        if let Some(o2) = offset_2 {
            self.offset_2 = o2;
        }
        if let Some(lambda) = scale {
            self.set_scale(lambda);
        }
        rigid
    }

    /// Set an isotropic scale: `set_scale(const double &)` (0xb175e0).
    ///
    /// A kind-0 scale becomes a new kind-1 scale only if `lambda != 1.0` (thus also for NaN). Kind 1 takes λ.
    /// Kind 2 takes λ1 = λ2 = λ only if λ1 == λ2 exactly (slot 16). Else it does not change.
    pub fn set_scale(&mut self, lambda: f64) {
        match &mut self.scale {
            Scale::Identity => {
                if lambda != 1.0 {
                    self.scale = Scale::Iso(lambda);
                }
            }
            Scale::Iso(l) => *l = lambda,
            Scale::Orth { lambda1, lambda2, .. } if *lambda1 == *lambda2 => {
                *lambda1 = lambda;
                *lambda2 = lambda;
            }
            Scale::Orth { .. } => {}
        }
    }

    /// Copy a `D3U_trans2`: `make_equal_to` (0xb1b0f0).
    ///
    /// A kind-0 scale becomes kind 1 only if the scale of `t` is not exactly 1.0.
    pub fn make_equal_to(&mut self, t: &Trans2) {
        self.offset_1 = t.offset_1;
        self.offset_2 = t.offset_2;
        self.set_scale(t.scale);
        self.c = t.c;
        self.s = t.s;
        self.tx = t.translation.x;
        self.ty = t.translation.y;
    }

    /// Return `true` if the transform changes nothing but its offsets: `am_i_offset_and_scale_only` (0xb1a580).
    ///
    /// All tests are strict. Despite the name, a scale that is not the identity to `tol_r` gives `false`.
    #[must_use]
    pub fn am_i_offset_and_scale_only(&self, tol_r: f64, tol_l: f64) -> bool {
        tol_r > self.s.abs()
            && tol_r > (self.c - 1.0).abs()
            && tol_l * tol_l > (self.tx * self.tx) + (self.ty * self.ty)
            && (self.scale.kind() == 0 || self.scale.is_identity(tol_r))
    }

    /// Return `true` if the transform is the identity to the tolerances: `am_i_identity(const double &tolR, const
    /// double &tolL)` (0xb1a0c0).
    ///
    /// The three compares are `comisd` with `jbe` to the result `false` (0xb1a0d9, 0xb1a0f0, 0xb1a114). Thus a NaN
    /// gives `false`. The offsets have no effect. A scale of kind 0 gives `true`. Else the scale test (slot 17) gets
    /// `tol_r`.
    #[must_use]
    pub fn am_i_identity(&self, tol_r: f64, tol_l: f64) -> bool {
        if crate::branch::jbe(tol_r, self.s.abs()) || crate::branch::jbe(tol_r, (self.c - 1.0).abs()) {
            return false;
        }
        if crate::branch::jbe(tol_l * tol_l, (self.tx * self.tx) + (self.ty * self.ty)) {
            return false;
        }
        self.scale.kind() == 0 || self.scale.is_identity(tol_r)
    }

    /// Return `true` if the transform is a translation to the tolerance: `am_i_translation_only(const double &tol)`
    /// (0xb1a420). O(1).
    ///
    /// The result is `false` unless tol > |s| (`comisd` with `ja`, thus a NaN gives `false`). Then a scale of kind 0,
    /// or a scale whose slot 17 gives `true` (the original leaves |s| in `xmm0` as the tolerance of that slot), and
    /// c > 0 (`setnbe`).
    #[must_use]
    pub fn am_i_translation_only(&self, tol: f64) -> bool {
        let s = self.s.abs();
        if tol > s {
            (self.scale.kind() == 0 || self.scale.is_identity(s)) && self.c > 0.0
        } else {
            false
        }
    }

    /// Return `true` if the transform and its offsets are the identity to the tolerances: `am_i_offset_identity(const
    /// double &tolR, const double &tolL)` (0xb1a260).
    ///
    /// The five compares are `comisd` with `jbe` (or `ja` to the next test) to the result `false`, thus a NaN gives
    /// `false`: `0.2·tolL > |o1|`, `0.2·tolL > |o2|`, `tolR > |s|`, `tolR > |c − 1|`, and `tolL·tolL > tx² + ty²`.
    /// Then a scale of kind 0 gives `true`, and a different scale gets the test of slot 17 with `tolR`.
    #[must_use]
    pub fn am_i_offset_identity(&self, tol_r: f64, tol_l: f64) -> bool {
        let zero = 0.2 * tol_l;
        if crate::branch::jbe(zero, self.offset_1.abs())
            || crate::branch::jbe(zero, self.offset_2.abs())
            || crate::branch::jbe(tol_r, self.s.abs())
            || crate::branch::jbe(tol_r, (self.c - 1.0).abs())
            || crate::branch::jbe(tol_l * tol_l, (self.tx * self.tx) + (self.ty * self.ty))
        {
            return false;
        }
        self.scale.kind() == 0 || self.scale.is_identity(tol_r)
    }

    /// Return `true` if offset 1 is zero to the tolerance: `am_i_zero_offset_1` (0xb1a140): `0.2·tolL > |o1|`.
    #[must_use]
    pub fn am_i_zero_offset_1(&self, tol_l: f64) -> bool {
        0.2 * tol_l > self.offset_1.abs()
    }

    /// Return `true` if offset 2 is zero to the tolerance: `am_i_zero_offset_2` (0xb1a160).
    #[must_use]
    pub fn am_i_zero_offset_2(&self, tol_l: f64) -> bool {
        0.2 * tol_l > self.offset_2.abs()
    }

    /// Return `true` if the rotation is a half turn: `am_i_PI_flip(double tol)` (0xb1a8d0).
    ///
    /// If `tol > |s|` and `tol > |c|`, the result is `tol > π`. Otherwise it is `tol > |π − |atan2(s, c)||`.
    #[must_use]
    pub fn am_i_pi_flip(&self, tol: f64) -> bool {
        let pi = core::f64::consts::PI;
        if tol > self.s.abs() && tol > self.c.abs() {
            return tol > pi;
        }
        tol > (pi - maths::atan2(self.s, self.c).abs()).abs()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rigid(c: f64, s: f64, tx: f64, ty: f64) -> Transform2d {
        Transform2d {
            c,
            s,
            tx,
            ty,
            ..Transform2d::IDENTITY
        }
    }

    #[test]
    fn apply_gives_the_test_vector_of_the_notes() {
        let t = rigid(0.6, 0.8, 1.0, 2.0);
        let p = t.apply_with_tolerance(Vec2::new(3.0, 4.0), 1.0e-15);
        assert_eq!(p.x.to_bits(), 0x4018_0000_0000_0000);
        assert_eq!(p.y.to_bits(), 0x3FFF_FFFF_FFFF_FFFE);
        assert_eq!(t.apply(Vec2::new(3.0, 4.0)), p);
    }

    #[test]
    fn am_i_offset_identity_tests_the_offsets_and_refuses_a_nan() {
        let mut t = rigid(1.0, 0.0, 0.5e-8, 0.0);
        assert!(t.am_i_offset_identity(1.0e-15, 1.0e-8));
        t.offset_1 = 0.2e-8;
        assert!(!t.am_i_offset_identity(1.0e-15, 1.0e-8));
        assert!(t.am_i_identity(1.0e-15, 1.0e-8));
        t.offset_1 = 0.0;
        t.tx = f64::NAN;
        assert!(!t.am_i_offset_identity(1.0e-15, 1.0e-8));
    }

    #[test]
    fn then_rotate_gives_the_test_vector_of_the_notes() {
        let mut t = Transform2d::IDENTITY;
        t.then_rotate(Vec2::new(1.0, 0.0), 1.0, 0.0);
        assert_eq!((t.c, t.s, t.tx, t.ty), (0.0, 1.0, 1.0, 1.0));
        assert_eq!(t.apply(Vec2::new(2.0, 0.0)), Vec2::new(1.0, -1.0));
    }

    #[test]
    fn compose_gives_the_test_vector_of_the_notes() {
        let a = rigid(0.6, 0.8, 1.0, 2.0);
        let mut b = a;
        a.compose_onto(&mut b, 1.0e-15, 1.0e-15, false);
        assert_eq!(b.tx.to_bits(), 0x4009_9999_9999_999A);
        assert_eq!(b.ty.to_bits(), 0x4003_3333_3333_3333);
        assert_eq!(b.c.to_bits(), 0xBFD1_EB85_1EB8_51EE);
        assert_eq!(b.s.to_bits(), 0x3FEE_B851_EB85_1EB8);
    }

    #[test]
    fn the_inverse_gives_the_test_vector_of_the_notes() {
        let t = rigid(0.6, 0.8, 1.0, 2.0).inverse(1.0e-15);
        assert_eq!((t.tx, t.ty, t.s), (1.0, -2.0, -0.8));
        assert_eq!(t.c, 0.6);
    }

    #[test]
    fn the_average_gives_the_test_vector_of_the_notes() {
        let t1 = rigid(1.0, 0.0, 2.0, 0.0);
        let t2 = rigid(0.0, 1.0, 0.0, 2.0);
        let mut avg = Transform2d::IDENTITY;
        avg.set_average(&t1, &t2, 1.0e-12, 1.0e-12, 1.0e-12);
        assert_eq!(avg.c.to_bits(), 0x3FE6_A09E_667F_3BCC);
        assert_eq!(avg.s.to_bits(), 0x3FE6_A09E_667F_3BCC);
        assert_eq!((avg.tx, avg.ty, avg.offset_1, avg.offset_2), (1.0, 1.0, 0.0, 0.0));
        // A transform near the identity gives the other transform.
        let mut copy = Transform2d::IDENTITY;
        copy.set_average(&Transform2d::IDENTITY, &t2, 1.0e-12, 1.0e-12, 1.0e-12);
        assert_eq!(copy, t2);
    }

    #[test]
    fn the_scale_kinds_apply_on_different_sides_of_the_rotation() {
        let mut iso = rigid(0.0, 1.0, 0.0, 0.0);
        iso.scale = Scale::Iso(2.0);
        // Rotate (1, 0) to (0, −1), then scale: (0, −2).
        assert_eq!(
            iso.apply_with_tolerance(Vec2::new(1.0, 0.0), 1.0e-15),
            Vec2::new(0.0, -2.0)
        );
        let mut orth = rigid(0.0, 1.0, 0.0, 0.0);
        orth.scale = Scale::Orth {
            lambda1: 3.0,
            lambda2: 1.0,
            e: Vec2::new(1.0, 0.0),
        };
        // Scale along x first: (3, 0), then rotate: (0, −3).
        assert_eq!(
            orth.apply_with_tolerance(Vec2::new(1.0, 0.0), 1.0e-15),
            Vec2::new(0.0, -3.0)
        );
    }

    #[test]
    fn a_scale_near_one_applies_only_without_a_tolerance() {
        let mut t = Transform2d::IDENTITY;
        t.scale = Scale::Iso(1.0 + 1.0e-14);
        let p = Vec2::new(3.0, 0.0);
        assert_eq!(t.apply_with_tolerance(p, 1.0e-12), p);
        assert_ne!(t.apply(p), p);
    }

    #[test]
    fn output_flags() {
        let t = rigid(1.0, 0.0, 0.0, 0.0);
        let (m, flags, ..) = t.output(1.0e-15, 1.0e-8);
        assert_eq!(flags, 0);
        assert_eq!(m, [[1.0, 0.0, 0.0], [-0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        let mut moved = rigid(1.0, 0.0, 1.0, 0.0);
        moved.offset_1 = 1.0e-9;
        let (_, flags, ..) = moved.output(1.0e-15, 1.0e-8);
        // 0.2 · 1e-8 = 2e-9 > 1e-9: offset 1 counts as zero.
        assert_eq!(flags, output_bits::MOTION);
    }

    #[test]
    fn set_transform_reports_a_rigid_matrix_and_stores_also_a_bad_one() {
        let mut t = Transform2d::IDENTITY;
        let rigid = [[0.6, 0.8, 5.0], [-0.8, 0.6, 7.0], [0.0, 0.0, 1.0]];
        assert!(t.set_transform(Some(&rigid), 1.0e-12, 1.0e-12, None, None, None));
        assert_eq!((t.c, t.s, t.tx, t.ty), (0.6, 0.8, 5.0, 7.0));
        let scaled = [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(!t.set_transform(Some(&scaled), 1.0e-12, 1.0e-12, None, None, None));
        assert_eq!((t.c, t.s), (1.0, 0.0));
        // A NaN difference counts as rigid.
        let nan = [[f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(t.set_transform(Some(&nan), 1.0e-12, 1.0e-12, None, None, None));
        // A null matrix gives true, and the outputs are written.
        let mut u = Transform2d::IDENTITY;
        assert!(u.set_transform(None, 0.0, 0.0, Some(1.0), Some(2.0), Some(3.0)));
        assert_eq!((u.offset_1, u.offset_2, u.scale), (1.0, 2.0, Scale::Iso(3.0)));
    }

    #[test]
    fn pi_flip_and_zero_offsets() {
        assert!(rigid(-1.0, 0.0, 0.0, 0.0).am_i_pi_flip(1.0e-12));
        assert!(!rigid(1.0, 0.0, 0.0, 0.0).am_i_pi_flip(1.0e-12));
        let mut t = Transform2d::IDENTITY;
        t.offset_2 = 1.0e-10;
        assert!(t.am_i_zero_offset_2(1.0e-8));
        assert!(!t.am_i_zero_offset_2(1.0e-10));
    }

    #[test]
    fn orth_rotate_normalises_only_a_length_other_than_one() {
        let mut s = Scale::Orth {
            lambda1: 2.0,
            lambda2: 1.0,
            e: Vec2::new(1.0, 0.0),
        };
        s.rotate(0.0, 1.0);
        assert_eq!(s.e1(), Vec2::new(0.0, -1.0));
    }

    #[test]
    fn then_scale_multiplies_the_factors() {
        let mut iso = Scale::Iso(2.0);
        iso.then_scale(&Scale::Iso(3.0));
        assert_eq!(iso, Scale::Iso(6.0));
        let mut orth = Scale::Orth {
            lambda1: 2.0,
            lambda2: 1.0,
            e: Vec2::new(1.0, 0.0),
        };
        orth.then_scale(&Scale::Iso(3.0));
        assert_eq!(
            orth,
            Scale::Orth {
                lambda1: 6.0,
                lambda2: 3.0,
                e: Vec2::new(1.0, 0.0)
            }
        );
    }

    #[test]
    fn the_bound_keeps_the_product_of_the_scales_away_from_zero() {
        // Kind 0 never changes.
        let mut identity = Scale::Identity;
        assert!(!identity.bound_product_away_from_degeneracy(&Scale::Iso(1.0e-9), 1.0e-4));
        // Kind 1 with a kind-1 scale: λ becomes m / λa if m > λa·λ.
        let mut iso = Scale::Iso(0.5);
        assert!(iso.bound_product_away_from_degeneracy(&Scale::Iso(1.0e-4), 1.0e-3));
        assert_eq!(iso, Scale::Iso(1.0e-3 / 1.0e-4));
        assert!(!iso.bound_product_away_from_degeneracy(&Scale::Iso(1.0), 1.0e-3));
        // Kind 1 with a kind-2 scale: the smaller |λ| of the two, and the sign of λ.
        let a = Scale::Orth {
            lambda1: 2.0,
            lambda2: -0.5,
            e: Vec2::new(1.0, 0.0),
        };
        let mut negative = Scale::Iso(-1.0e-6);
        assert!(negative.bound_product_away_from_degeneracy(&a, 1.0e-3));
        assert_eq!(negative, Scale::Iso(-1.0e-3 / 0.5));
        // Kind 2: each factor on its own, and a NaN changes nothing.
        let mut orth = Scale::Orth {
            lambda1: 1.0e-6,
            lambda2: 1.0,
            e: Vec2::new(0.0, 1.0),
        };
        assert!(orth.bound_product_away_from_degeneracy(&Scale::Identity, 1.0e-3));
        assert_eq!(orth.lambda1(), 1.0e-3);
        assert_eq!(orth.lambda2(), 1.0);
        assert!(!orth.bound_product_away_from_degeneracy(&Scale::Iso(f64::NAN), 1.0e-3));
    }

    #[test]
    fn remove_scale_trf_drops_only_an_identity_of_kind_2() {
        let orth = |lambda1| Scale::Orth {
            lambda1,
            lambda2: 1.0,
            e: Vec2::new(1.0, 0.0),
        };
        let mut t = Transform2d {
            scale: orth(1.0),
            ..Transform2d::IDENTITY
        };
        t.remove_scale_trf(1.0e-10);
        assert_eq!(t.scale, Scale::Identity);
        t.scale = orth(2.0);
        t.remove_scale_trf(1.0e-10);
        assert_eq!(t.scale, orth(2.0));
        t.scale = Scale::Iso(1.0);
        t.remove_scale_trf(1.0e-10);
        assert_eq!(t.scale, Scale::Iso(1.0));
    }

    #[test]
    fn a_scale_about_a_centre_keeps_the_centre_and_simplifies_to_a_rigid_motion() {
        let c = Vec2::new(2.0, 3.0);
        let mut t = Transform2d::IDENTITY;
        t.then_scale_about(c, 2.0);
        assert_eq!(t.scale, Scale::Iso(2.0));
        assert_eq!(t.apply(c), c);
        assert_eq!(t.apply(Vec2::new(3.0, 3.0)), Vec2::new(4.0, 3.0));
        // A circle of the radius 1 at (3, 3) goes to the radius 2 at (4, 3): the scale becomes the identity, the
        // translation moves the centre, and the offset 1 adds 1 to the radius.
        let mut circle = t;
        circle.simplify_circle(Vec2::new(3.0, 3.0), 1.0, 1.0e-8);
        assert_eq!(circle.scale, Scale::Iso(1.0));
        assert_eq!(circle.apply(Vec2::new(3.0, 3.0)), Vec2::new(4.0, 3.0));
        assert_eq!(circle.offset_1, 1.0);
        // An ellipse with the radii 2 and 1 gets the changes 2 and 1.
        let mut ellipse = t;
        ellipse.simplify_ellipse(Vec2::new(3.0, 3.0), 2.0, 1.0, 1.0e-8);
        assert_eq!(ellipse.scale, Scale::Iso(1.0));
        assert_eq!((ellipse.offset_1, ellipse.offset_2), (2.0, 1.0));
        assert_eq!(ellipse.apply(Vec2::new(3.0, 3.0)), Vec2::new(4.0, 3.0));
    }

    #[test]
    fn the_simplified_transforms_keep_the_image_of_the_point_and_of_the_line() {
        let (c, s) = (0.6, 0.8);
        let scaled = |scale| Transform2d {
            scale,
            c,
            s,
            tx: 1.5,
            ty: -2.0,
            ..Transform2d::IDENTITY
        };
        let p = Vec2::new(3.0, 1.0);
        let close = |a: Vec2, b: Vec2| (a - b).length() < 1.0e-12;
        // An isotropic scale: the rotation stays, and the point goes to the same place.
        let iso = scaled(Scale::Iso(2.0));
        let mut rigid = iso;
        rigid.simplify_at_point(p, 1.0e-10);
        assert_eq!(rigid.scale, Scale::Iso(1.0));
        assert!(close(rigid.apply(p), iso.apply(p)));
        // An anisotropic scale: the rotation stays, and the translation moves the point.
        let orth = scaled(Scale::Orth {
            lambda1: 2.0,
            lambda2: 0.5,
            e: Vec2::new(1.0, 0.0),
        });
        let mut rigid = orth;
        rigid.simplify_at_point(p, 1.0e-10);
        assert_eq!((rigid.c, rigid.s), (c, s));
        assert!(rigid.scale.is_identity(1.0e-15));
        assert!(close(rigid.apply(p), orth.apply(p)));
        // The line: the base point goes to the same place, and the direction turns to the scaled direction.
        let mut line = orth;
        line.simplify_along_line(p, Vec2::new(1.0, 1.0), 1.0e-8, 1.0e-10, 1.0e-10);
        assert!(close(line.apply(p), orth.apply(p)));
        let image = |t: &Transform2d, v: Vec2| (t.apply(p + v) - t.apply(p)).normalised();
        assert!(close(
            image(&line, Vec2::new(1.0, 1.0)),
            image(&orth, Vec2::new(1.0, 1.0))
        ));
    }
}
