//! The second derivatives of a set member in a numerical set: `DCM2_matrix_row::convert_to_set_2nd_derivatives`
//! (0x704ce0) and `convert_to_set_2nd_x_derivatives` (0x704ea0).
//!
//! A row first gets the second derivatives of its two ends as for each other geometry: the 7 × 7 blocks B₁₁, B₂₂, and
//! B₁₂ of the components of the ends. For an end in a numerical set (a record of the set types 7 to 10, refer to
//! [`System::numerical_set_record`]), the conversion changes its blocks into the blocks of the components of the set
//! (the translation, the rotation, and the scales), and the row writes them with the columns of the set record.
//!
//! The conversion of B₁₁ (and B₂₂) is a switch on the type of the set (+24 of the numeric geometry of the set):
//!
//! - 10, a rigid set: `DCM2_derivatives::dm_set_2nd_derivatives` (0x3cff70)
//! - 7, a scalable set: `dm_scalable_set_2nd_derivatives` (0x3d1150)
//! - 8 and 9, a uni- and a bi-scalable set: `dm_ani_set_2nd_derivatives(ng, set, B, out, &fail, bi)` (0x3d0670).
//!
//! Each function writes a new 7 × 7 matrix, which then replaces the block (`copy_submatrix`). The functions read the
//! first derivatives d of the member (+88 of its numeric geometry), which `dm_derivatives` (0x3f48e0) writes in
//! `DCM2_dimension_row::write_2nd_derivatives` (0x704f80) just before the conversion.
//!
//! The conversion of B₁₂ (`dm_set_2nd_x_derivatives`, 0x3d2290) runs if one end is in a set: B₁₂ becomes P₁ᵀ (B₁₂ P₂)
//! with the partials P of each end (`init_partials` 0x3c1bf0 for the type 10, `init_scalable_partials` 0x3c16f0 for
//! the type 7, `init_uni_partials` 0x3c1ed0 for the type 8, and the identity for each other end).
//!
//! In the formulas, C is the reference point of the set record (+8), L its angle scale (+40), S its scale (+80), R
//! the reference point of the member record (+8), and L_m its angle scale (+40). `a % b` is the scalar product
//! ([`Vec2::dot`]), and `!a` is (a.y, −a.x).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::subdiagram::NumericG;
use crate::measure::derivative::GeometryDerivatives;
use crate::model::geometry::GeometryValue;
use crate::system::System;

/// The size of the blocks of the second derivatives of the two ends of a row.
pub(super) const BLOCK: usize = 7;

/// The value at the row `i` and the column `j` of `m`. O(1).
fn at(m: &Matrix, i: usize, j: usize) -> f64 {
    m.get(i, j).expect("the entry is in the matrix")
}

/// Write `value` at the row `i` and the column `j` of `m`. O(1).
fn put(m: &mut Matrix, i: usize, j: usize, value: f64) {
    *m.get_mut(i, j).expect("the entry is in the matrix") = value;
}

/// `D3U_vec2::operator!` (0xb5f1e0): (y, −x).
const fn perpendicular(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// `DCM2_chain_rule_helpers::chain_rule_1(M, u, w, d0, d1, out)` (0x3c20f0) with the 2 × 2 part of the member block
/// `m`: out(0, 0) = M₀₀, out(1, 1) = M₁₁, out(0, 1) = M₀₁, out(0, 2) = M₀₀·uₓ + M₀₁·u_y, out(1, 2) = M₁₁·u_y +
/// M₀₁·uₓ, and out(2, 2) = (2M₀₁·uₓ)·u_y + (M₀₀·uₓ)·uₓ + (M₁₁·u_y)·u_y + d₀·wₓ + d₁·w_y, in the order of the
/// additions of the original. O(1).
fn chain_rule_1(m: &Matrix, u: Vec2, w: Vec2, d: [f64; 2], out: &mut Matrix) {
    let (m00, m01, m11) = (at(m, 0, 0), at(m, 0, 1), at(m, 1, 1));
    put(out, 0, 0, m00);
    put(out, 1, 1, m11);
    put(out, 0, 1, m01);
    put(out, 0, 2, m00 * u.x + m01 * u.y);
    put(out, 1, 2, m11 * u.y + m01 * u.x);
    let v = (m01 + m01) * u.x * u.y + m00 * u.x * u.x + m11 * u.y * u.y + d[0] * w.x + d[1] * w.y;
    put(out, 2, 2, v);
}

/// `DCM2_chain_rule_helpers::chain_rule_2(a, b, c, v, u, p, q, r, out)` (0x3c1fe0): out(0, 0) = (a·vₓ)·vₓ, out(1, 1) =
/// (a·v_y)·v_y, out(0, 1) = (a·vₓ)·v_y, out(0, 2) = ((a·vₓ)·p − vₓ·b) + r·uₓ, out(1, 2) = ((a·v_y)·p − v_y·b) + r·u_y,
/// and out(2, 2) = ((a·p)·p − (b + b)·p) + c + r·q. O(1).
#[allow(clippy::too_many_arguments)]
fn chain_rule_2(a: f64, b: f64, c: f64, v: Vec2, u: Vec2, p: f64, q: f64, r: f64, out: &mut Matrix) {
    put(out, 0, 0, a * v.x * v.x);
    put(out, 1, 1, a * v.y * v.y);
    put(out, 0, 1, a * v.x * v.y);
    put(out, 0, 2, (a * v.x * p - v.x * b) + r * u.x);
    put(out, 1, 2, (a * v.y * p - v.y * b) + r * u.y);
    put(out, 2, 2, ((a * p * p - (b + b) * p) + c) + r * q);
}

/// `operator*(const matrix &, const D3U_vec2 &)` (0xb5ff20) of the 2 × 2 part of `m`: (M₀₀·x + M₀₁·y, y·M₁₁ + M₁₀·x).
/// O(1).
fn times(m: &Matrix, v: Vec2) -> Vec2 {
    Vec2::new(
        at(m, 0, 0) * v.x + at(m, 0, 1) * v.y,
        v.y * at(m, 1, 1) + at(m, 1, 0) * v.x,
    )
}

/// `operator*(const matrix &, const matrix &)` (0x6bf6d0): each entry is the sum from 0.0 of the products in the
/// order of the inner index. O(n·m·k).
fn product(a: &Matrix, b: &Matrix) -> Matrix {
    let mut out = Matrix::zeros(a.rows(), b.cols());
    for i in 0..a.rows() {
        for j in 0..b.cols() {
            let mut sum = 0.0;
            for k in 0..a.cols() {
                sum += at(a, i, k) * at(b, k, j);
            }
            put(&mut out, i, j, sum);
        }
    }
    out
}

impl<F: Application> System<F> {
    /// `DCM2_matrix_row::convert_to_set_2nd_derivatives(g, ng, &set_ng, M, &fail)` (0x704ce0) of the member record
    /// `member` in the set record `set`, with the block `m` of the member and its first derivatives `d`. The result
    /// is the new block, and `true` for a failure. O(1).
    ///
    /// # Panics
    ///
    /// For the member types and the set types with no port (refer to the functions of the module).
    pub(super) fn convert_to_set_2nd_derivatives(
        &self,
        member: &NumericG,
        set: &NumericG,
        m: &Matrix,
        d: &GeometryDerivatives,
    ) -> (Matrix, bool) {
        let mut out = Matrix::zeros(BLOCK, BLOCK);
        let mut fail = false;
        match self.geometry(set.node).kind.0 {
            10 => self.set_2nd_derivatives(member, set, m, d, &mut out),
            7 => self.scalable_set_2nd_derivatives(member, set, m, d, &mut out),
            8 | 9 => fail = self.ani_set_2nd_derivatives(member),
            kind => unreachable!("a numerical set has the type 7 thru 10, not {kind}"),
        }
        (out, fail)
    }

    /// `DCM2_derivatives::dm_set_2nd_derivatives(ng, set, M, out)` (0x3cff70) of a rigid set. O(1).
    ///
    /// - A point, a circle, and a fixed-radius circle (the label 11): with P the position (slot 169 of the member, the
    ///   centre of a circle), [`chain_rule_1`] with u = !(P − C), w = C − P, and (d₀, d₁).
    /// - A line with the direction u (slot 52): [`chain_rule_2`] with a = M₀₀, b = M₀₁·L_m, c = (M₁₁·L_m)·L_m, v =
    ///   (−u_y, uₓ), u, p = (C − R) % u, q = (C − R) % !u, and r = d₀.
    ///
    /// Then (the label 7): out(0, 2) and out(1, 2) divide by L, out(2, 2) by L·L, and out(1, 0), out(2, 0), and
    /// out(2, 1) get the values of out(0, 1), out(0, 2), and out(1, 2).
    ///
    /// # Panics
    ///
    /// For the other member types (the parametric curves and the ellipses): task N.3.
    fn set_2nd_derivatives(
        &self,
        member: &NumericG,
        set: &NumericG,
        m: &Matrix,
        d: &GeometryDerivatives,
        out: &mut Matrix,
    ) {
        let ng = self.numeric_geometry(member);
        let c = set.reference;
        let l = set.angle_scale;
        match ng.value {
            GeometryValue::Point { position: p } | GeometryValue::Circle { centre: p, .. } => {
                chain_rule_1(m, perpendicular(p - c), c - p, [d.values[0], d.values[1]], out);
            }
            GeometryValue::Line { direction: u, .. } => {
                let lm = member.angle_scale;
                let v = Vec2::new(-u.y, u.x);
                let offset = c - member.reference;
                let p = offset.dot(u);
                let q = offset.dot(Vec2::new(u.y, -u.x));
                let b = at(m, 0, 1) * lm;
                let cc = at(m, 1, 1) * lm * lm;
                chain_rule_2(at(m, 0, 0), b, cc, v, u, p, q, d.values[0], out);
            }
            value => panic!("dm_set_2nd_derivatives (0x3cff70) of a member {value:?} comes with task N.3"),
        }
        for (i, j) in [(0, 2), (1, 2)] {
            put(out, i, j, at(out, i, j) / l);
        }
        put(out, 2, 2, at(out, 2, 2) / (l * l));
        put(out, 1, 0, at(out, 0, 1));
        put(out, 2, 0, at(out, 0, 2));
        put(out, 2, 1, at(out, 1, 2));
    }

    /// `DCM2_derivatives::dm_scalable_set_2nd_derivatives(ng, set, M, out)` (0x3d1150) of a scalable set. O(1).
    ///
    /// A point or a fixed-radius circle (the cases 0 and 12), with P the position (slot 169), D = P − C, the 2 × 2
    /// part M₂ of M, and d = (d₀, d₁):
    ///
    /// 1. [`chain_rule_1`] with M₂, u = !D, w = −D, and d.
    /// 2. out(0, 3) and out(1, 3) get M₂·D.
    /// 3. With !D = (a, b): out(2, 3) = d % !D + ((((a·D_y) + (Dₓ·b))·M₀₁ + (a·M₀₀)·Dₓ) + (b·M₁₁)·D_y).
    /// 4. out(3, 3) = (d + M₂·D) % D.
    ///
    /// Then (the label 4): out(0, 2), out(0, 3), out(1, 2), and out(1, 3) divide by L, out(2, 2), out(2, 3), and
    /// out(3, 3) by L·L, and the lower part gets the values of the upper part.
    ///
    /// # Panics
    ///
    /// For the other member types (a line, a circle, an ellipse, and the parametric curves): task N.3.
    fn scalable_set_2nd_derivatives(
        &self,
        member: &NumericG,
        set: &NumericG,
        m: &Matrix,
        d: &GeometryDerivatives,
        out: &mut Matrix,
    ) {
        let ng = self.numeric_geometry(member);
        let c = set.reference;
        let l = set.angle_scale;
        let p = match ng.value {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } if ng.fixed_radius => centre,
            value => panic!("dm_scalable_set_2nd_derivatives (0x3d1150) of a member {value:?} comes with task N.3"),
        };
        let dv = Vec2::new(d.values[0], d.values[1]);
        let delta = p - c;
        let normal = perpendicular(delta);
        // The original also computes M₂·!D, which no step reads.
        let md = times(m, delta);
        chain_rule_1(m, normal, Vec2::new(-delta.x, -delta.y), [dv.x, dv.y], out);
        put(out, 0, 3, md.x);
        put(out, 1, 3, md.y);
        let (a, b) = (normal.x, normal.y);
        let mixed = (a * delta.y + delta.x * b) * at(m, 0, 1) + a * at(m, 0, 0) * delta.x + b * at(m, 1, 1) * delta.y;
        put(out, 2, 3, dv.dot(normal) + mixed);
        put(out, 3, 3, (dv + md).dot(delta));
        for (i, j) in [(0, 2), (0, 3), (1, 2), (1, 3)] {
            put(out, i, j, at(out, i, j) / l);
        }
        let l2 = l * l;
        for (i, j) in [(2, 2), (2, 3), (3, 3)] {
            put(out, i, j, at(out, i, j) / l2);
        }
        for (i, j) in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
            put(out, j, i, at(out, i, j));
        }
    }

    /// `DCM2_derivatives::dm_ani_set_2nd_derivatives(ng, set, M, out, &fail, bi)` (0x3d0670) of a uni- or a
    /// bi-scalable set for the member `member`. The result is the failure flag. O(1).
    ///
    /// A member that is not a point sets the failure, and the block gets no entry: the divisions and the copies at
    /// the end of the function read zeros.
    ///
    /// # Panics
    ///
    /// For a point member: task N.3.
    fn ani_set_2nd_derivatives(&self, member: &NumericG) -> bool {
        assert!(
            !matches!(self.numeric_geometry(member).value, GeometryValue::Point { .. }),
            "dm_ani_set_2nd_derivatives (0x3d0670) of a point member comes with task N.3"
        );
        true
    }

    /// `DCM2_matrix_row::convert_to_set_2nd_x_derivatives(ng1, ng2, set1, set2, B₁₂, &fail)` (0x704ea0): with one end in
    /// a set, `dm_set_2nd_x_derivatives` (0x3d2290) makes B₁₂ = P₁ᵀ (B₁₂ P₂) with the partials of each end
    /// ([`Self::set_partials`]), from 0.0 (`add_submatrix` into a new matrix). The result is the failure flag of the
    /// partials. O(1) for the 7 × 7 blocks.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::set_partials`].
    pub(super) fn convert_to_set_2nd_x_derivatives(
        &self,
        members: [&NumericG; 2],
        sets: [Option<&NumericG>; 2],
        b12: &Matrix,
    ) -> (Matrix, bool) {
        let mut fail = false;
        let p1 = self.set_partials(members[0], sets[0], b12.rows(), &mut fail);
        let p2 = self.set_partials(members[1], sets[1], b12.cols(), &mut fail);
        let right = product(b12, &p2);
        let full = product(&p1.transpose(), &right);
        let mut out = Matrix::zeros(BLOCK, BLOCK);
        for i in 0..full.rows().min(BLOCK) {
            for j in 0..full.cols().min(BLOCK) {
                put(&mut out, i, j, 0.0 + at(&full, i, j));
            }
        }
        (out, fail)
    }

    /// The partials of an end in `dm_set_2nd_x_derivatives` (0x3d2290): an n × n matrix with the derivatives of the
    /// components of the member by the components of the set. O(n²).
    ///
    /// - The type 10 (`init_partials`, 0x3c1bf0): a point or a circle (the label 10) gets P(0, 0) = P(1, 1) = 1 and
    ///   P(0, 2), P(1, 2) = !(P − C) / L with its position P. A line with the direction u gets P(0, 0) = −u_y, P(0, 1)
    ///   = uₓ, P(0, 2) = ((C − R) % u) / L, and P(1, 2) = −L_m / L.
    /// - The type 7 (`init_scalable_partials`, 0x3c16f0): a point gets P(0, 0) = P(1, 1) = 1, P(0, 2) = D_y/L, P(0, 3)
    ///   = Dₓ/L, P(1, 2) = −Dₓ/L, and P(1, 3) = D_y/L with D = P − C.
    /// - The type 8 (`init_uni_partials`, 0x3c1ed0): the partials of the type 10, then a point gets P(0, 3) and
    ///   P(1, 3) = (((P − C) % e₁)·e₁) / S with the scale direction e₁ (`get_set_e1(true)`), if n is more than 3. A
    ///   member that is not a point sets the failure.
    /// - Each other end (the type 9 and an end in no set) gets the identity.
    ///
    /// # Panics
    ///
    /// For the member types with no port: task N.3.
    fn set_partials(&self, member: &NumericG, set: Option<&NumericG>, n: usize, fail: &mut bool) -> Matrix {
        let mut out = Matrix::zeros(n, n);
        let kind = set.map_or(-1, |s| self.geometry(s.node).kind.0);
        let Some(set) = set.filter(|_| matches!(kind, 7 | 8 | 10)) else {
            for i in 0..n {
                put(&mut out, i, i, 1.0);
            }
            return out;
        };
        let ng = self.numeric_geometry(member);
        let c = set.reference;
        let l = set.angle_scale;
        if kind == 7 {
            let p = match ng.value {
                GeometryValue::Point { position } => position,
                value => panic!("init_scalable_partials (0x3c16f0) of a member {value:?} comes with task N.3"),
            };
            let delta = p - c;
            let normal = perpendicular(delta);
            put(&mut out, 0, 0, 1.0);
            put(&mut out, 0, 2, normal.x / l);
            put(&mut out, 0, 3, delta.x / l);
            put(&mut out, 1, 1, 1.0);
            put(&mut out, 1, 2, normal.y / l);
            put(&mut out, 1, 3, delta.y / l);
            return out;
        }
        match ng.value {
            GeometryValue::Point { position: p } | GeometryValue::Circle { centre: p, .. } => {
                let normal = perpendicular(p - c);
                put(&mut out, 1, 1, 1.0);
                put(&mut out, 0, 0, 1.0);
                put(&mut out, 0, 2, normal.x / l);
                put(&mut out, 1, 2, normal.y / l);
            }
            GeometryValue::Line { direction: u, .. } => {
                let v = Vec2::new(-u.y, u.x);
                put(&mut out, 0, 0, v.x);
                put(&mut out, 0, 1, v.y);
                put(&mut out, 0, 2, (c - member.reference).dot(u) / l);
                put(&mut out, 1, 2, -member.angle_scale / l);
            }
            value => panic!("init_partials (0x3c1bf0) of a member {value:?} comes with task N.3"),
        }
        if kind == 8 {
            match ng.value {
                GeometryValue::Point { position: p } => {
                    let e1 = self.aniso_set_direction_turned(set.node);
                    let along = Vec2::new(e1.x * (p - c).dot(e1), e1.y * (p - c).dot(e1));
                    if n > 3 {
                        put(&mut out, 0, 3, along.x / set.scale_scale);
                        put(&mut out, 1, 3, along.y / set.scale_scale);
                    }
                }
                _ => *fail = true,
            }
        }
        out
    }
}
