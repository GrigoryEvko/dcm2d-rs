//! The second derivatives (slot 288, `write_2nd_derivatives`) of the singular tangent rows and the star rows, and
//! their non-zero entries (slot 296):
//!
//! - `DCM2_singular_tangent_row::write_2nd_derivatives` (0x706630) with `dm_singular_tangent_2nd_derivatives`
//!   (0x3c4bc0).
//! - `DCM2_pattern_row::write_2nd_derivatives` (0x705a60) with `dm_lpattern_2nd_derivatives` (0x3c36b0).
//! - `DCM2_symmetry_row::write_2nd_derivatives` (0x705490) with `dm_symmetry_2nd_derivatives` (0x3c2920).
//!
//! Each row has three geometries g1, g2, and g3, and six blocks: (g1, g1), (g2, g2), (g3, g3), (g1, g2), (g1, g3),
//! and (g2, g3). A block has a row for each component of its first geometry and a column for each component of its
//! second geometry. The helpers are the static functions `norm_diff_2nd_d` (0x3c1330) and the copy 0x3c14c0 of
//! `norm_diff_derivatives`.
//!
//! `minimise` (the drag mode 2 of a last chance) and `second_order_subdiagram_diagnostics` read these blocks.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::measure::derivative::NumericGeometry;
use crate::measure::parametric::second::{SecondEnd, dm_parameter_2nd_derivatives, dm_parametric_2nd_derivatives};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::GNode;

/// The side of the blocks of `dm_singular_tangent_2nd_derivatives` (0x3c4bc0): 6.
const SINGULAR_BLOCK: usize = 6;

/// The side of the blocks of the two ends of a star row (0x705a60, 0x705490): 7.
const STAR_BLOCK: usize = 7;

/// The side of the block (g3, g3) of a star row: 6.
const STAR_THIRD_BLOCK: usize = 6;

/// The second derivatives of the unit vector of v = p − q with respect to the components i and j of p:
/// `norm_diff_2nd_d(i, j, p, q, limit)` (0x3c1330). O(1).
///
/// With l = |v| (`D3U_vec2::length`): if `limit > l` (`comisd` with `ja`, thus a NaN continues), the result is
/// (0, 0). Else, with l² = l·l and l³ = l·l², and the SSE operations of the original in their order:
///
/// - i ≠ j: `(((v.x·v.x)·3/l² − 1)·v.y/l³, ((v.y·v.y)·3/l² − 1)·v.x/l³)`.
/// - i = j = 0: `((v.x·v.x/l² − 1)·(3·v.x)/l³, ((v.x·v.x)·3/l² − 1)·v.y/l³)`.
/// - i = j = 1: `(((v.y·v.y)·3/l² − 1)·v.x/l³, (v.y·v.y/l² − 1)·(3·v.y)/l³)`.
///
/// The constants are the two pairs at 0xb8f270 (−1.0) and 0xb8f280 (3.0).
#[must_use]
pub fn norm_diff_2nd_d(i: usize, j: usize, p: Vec2, q: Vec2, limit: f64) -> Vec2 {
    let v = p - q;
    let l = v.length();
    if limit > l {
        return Vec2::ZERO;
    }
    let l2 = l * l;
    let l3 = l * l2;
    let (xx, yy) = (v.x * v.x, v.y * v.y);
    if i != j {
        Vec2::new(((xx * 3.0) / l2 + -1.0) * v.y / l3, ((yy * 3.0) / l2 + -1.0) * v.x / l3)
    } else if i == 0 {
        Vec2::new((xx / l2 + -1.0) * (v.x * 3.0) / l3, ((xx * 3.0) / l2 + -1.0) * v.y / l3)
    } else {
        Vec2::new(((yy * 3.0) / l2 + -1.0) * v.x / l3, (yy / l2 + -1.0) * (v.y * 3.0) / l3)
    }
}

/// The derivatives of the unit vector of v = p − q with respect to p.x, p.y, q.x, and q.y: the copy 0x3c14c0 of
/// `norm_diff_derivatives(p, q, &a, &b, &c, &d, limit)`. O(1).
///
/// With l = |v|: if `limit > l` (`comisd` with `jbe` to the computation, thus a NaN computes), the four results are
/// v. Else, with n = v / l: a = ((1, 0) − (n·v.x)/l)/l, b = ((0, 1) − (n·v.y)/l)/l, c = −a, and d = −b. The copy
/// 0x3d2590 of the first derivatives is different for a short vector.
#[must_use]
pub fn norm_diff_derivatives(p: Vec2, q: Vec2, limit: f64) -> [Vec2; 4] {
    let v = p - q;
    let l = v.length();
    if limit > l {
        return [v; 4];
    }
    let divide = |w: Vec2, f: f64| Vec2::new(w.x / f, w.y / f);
    let n = divide(v, l);
    let a = divide(Vec2::new(1.0, 0.0) - divide(n * v.x, l), l);
    let b = divide(Vec2::new(0.0, 1.0) - divide(n * v.y, l), l);
    [a, b, -a, -b]
}

/// Write `value` at the row `i` and the column `j` of `m`. O(1).
fn put(m: &mut Matrix, i: usize, j: usize, value: f64) {
    *m.get_mut(i, j).expect("the entry is in the block") = value;
}

/// The value at the row `i` and the column `j` of `m`. O(1).
fn at(m: &Matrix, i: usize, j: usize) -> f64 {
    m.get(i, j).expect("the entry is in the block")
}

/// `matrix::operator*=(double)`: each entry times `f`. O(entries).
fn scale(m: &mut Matrix, f: f64) {
    for x in m.as_column_major_mut() {
        *x *= f;
    }
}

/// The values of the three numeric geometries of a singular tangent row (the point, the first curve, and the second
/// curve) that `dm_singular_tangent_2nd_derivatives` reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SingularInputs {
    /// The type of each numeric geometry
    pub kinds: [i32; 3],
    /// Slot 169 (`value(true)`) of each geometry: a point or the centre of a circle, (0, 0) for a line
    pub positions: [Vec2; 3],
    /// Slot 52 (`line_direction(true, true)`) of a line, (0, 0) for the other types
    pub directions: [Vec2; 3],
    /// The angle scale of each numeric geometry (+40)
    pub angle_scales: [f64; 3],
}

/// `DCM2_derivatives::dm_singular_tangent_2nd_derivatives(ng1, ng2, ng3, A, B, C, D, E, F)` (0x3c4bc0). The result
/// is the six 6 × 6 blocks [A (g1, g1), B (g2, g2), C (g3, g3), D (g1, g2), E (g1, g3), F (g2, g3)]. `relative` is
/// 10ε of the manager globals (+104), and `s` is the angle scale S/(2π) (`*(*derivatives + 8)`). O(1).
///
/// With p, c₂, and c₃ the values of slot 169, N(i, j, x) = [`norm_diff_2nd_d`] of p and x, and the four vectors of
/// [`norm_diff_derivatives`] (a, b, c, e):
///
/// - g2 a circle and g3 a line with the direction d: m = −(d.y, −d.x) and u = `normalise(p − c₂)`. For i, j in {0,
///   1}: A(i, j) = B(i, j) = N(i, j, c₂) % d, and D(i, j) = (−N(i, j, c₂)) % d. With the vectors of p and c₂: E(0, 1)
///   = a % m, E(1, 1) = b % m, F(0, 1) = c % m, F(1, 1) = e % m. C(1, 1) = (u % m)/(L₃·L₃).
/// - g2 and g3 two circles: u₂ = `normalise(p − c₂)`, u₃ = `normalise(p − c₃)`, (α₀, α₁, γ₀, γ₁) the vectors of p
///   and c₂, and (β₀, β₁, δ₀, δ₁) the vectors of p and c₃. For i, j in {0, 1}, with `*` the cross product:
///   A(i, j) = ((N(i, j, c₂) * u₃ + αᵢ * βⱼ) + αⱼ * βᵢ) + u₂ * N(i, j, c₃), B(i, j) = N(i, j, c₂) * u₃, C(i, j) =
///   u₂ * N(i, j, c₃), D(i, j) = (−N(i, j, c₂)) * u₃ + γⱼ * βᵢ, E(i, j) = u₂ * (−N(i, j, c₃)) + αᵢ * δⱼ, and F(i, j)
///   = γᵢ * δⱼ.
/// - g2 a line with the direction d (and g3 a circle): m = −(d.y, −d.x) and u = `normalise(p − c₃)`. A(i, j) = C(i,
///   j) = N(i, j, c₃) % d, and E(i, j) = (−N(i, j, c₃)) % d. With the vectors of p and c₃: D(0, 1) = a % m, D(1, 1)
///   = b % m, F(1, 0) = c % m, F(1, 1) = e % m. B(1, 1) = ((−u) % d)/(L₂·L₂).
/// - The other types write nothing.
///
/// Last, each block gets the factor S/(2π). The function does not call `zero_derivatives`.
#[must_use]
pub fn dm_singular_tangent_2nd_derivatives(x: &SingularInputs, relative: f64, s: f64) -> [Matrix; 6] {
    let mut m = [(); 6].map(|()| Matrix::zeros(SINGULAR_BLOCK, SINGULAR_BLOCK));
    let [p, c2, c3] = x.positions;
    let circle = |t: i32| t == 2 || t == 12;
    let normal = |d: Vec2| -Vec2::new(d.y, -d.x);
    let n2 = |i: usize, j: usize, q: Vec2| norm_diff_2nd_d(i, j, p, q, relative);
    {
        let [a, b, c, d, e, f] = &mut m;
        if circle(x.kinds[1]) {
            if x.kinds[2] == 1 {
                let dir = x.directions[2];
                let w = normal(dir);
                let u = (p - c2).normalised();
                for i in 0..2 {
                    for j in 0..2 {
                        put(a, i, j, n2(i, j, c2).dot(dir));
                        put(b, i, j, n2(i, j, c2).dot(dir));
                        put(d, i, j, (-n2(i, j, c2)).dot(dir));
                    }
                }
                let [va, vb, vc, ve] = norm_diff_derivatives(p, c2, relative);
                put(e, 0, 1, va.dot(w));
                put(e, 1, 1, vb.dot(w));
                put(f, 0, 1, vc.dot(w));
                put(f, 1, 1, ve.dot(w));
                let l3 = x.angle_scales[2];
                put(c, 1, 1, u.dot(w) / (l3 * l3));
            } else if circle(x.kinds[2]) {
                let alpha = norm_diff_derivatives(p, c2, relative);
                let beta = norm_diff_derivatives(p, c3, relative);
                let u2 = (p - c2).normalised();
                let u3 = (p - c3).normalised();
                for i in 0..2 {
                    for j in 0..2 {
                        let v46 = alpha[j].cross(beta[i]) + (n2(i, j, c2).cross(u3) + alpha[i].cross(beta[j]));
                        put(a, i, j, u2.cross(n2(i, j, c3)) + v46);
                        put(b, i, j, n2(i, j, c2).cross(u3));
                        put(c, i, j, u2.cross(n2(i, j, c3)));
                        let v47 = (-n2(i, j, c2)).cross(u3);
                        put(d, i, j, alpha[2 + j].cross(beta[i]) + v47);
                        let v48 = alpha[i].cross(beta[2 + j]);
                        put(e, i, j, u2.cross(-n2(i, j, c3)) + v48);
                        put(f, i, j, alpha[2 + i].cross(beta[2 + j]));
                    }
                }
            }
        } else if x.kinds[1] == 1 {
            let dir = x.directions[1];
            let w = normal(dir);
            let u = (p - c3).normalised();
            for i in 0..2 {
                for j in 0..2 {
                    put(a, i, j, n2(i, j, c3).dot(dir));
                    put(c, i, j, n2(i, j, c3).dot(dir));
                    put(e, i, j, (-n2(i, j, c3)).dot(dir));
                }
            }
            let [va, vb, vc, ve] = norm_diff_derivatives(p, c3, relative);
            put(d, 0, 1, va.dot(w));
            put(d, 1, 1, vb.dot(w));
            put(f, 1, 0, vc.dot(w));
            put(f, 1, 1, ve.dot(w));
            let l2 = x.angle_scales[1];
            put(b, 1, 1, (-u).dot(dir) / (l2 * l2));
        }
    }
    for block in &mut m {
        scale(block, s);
    }
    m
}

/// The values of one end of a star row that the second derivatives read.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct StarEnd {
    /// Slot 169 (`value(true)`) of a point or a circle
    pub position: Vec2,
    /// Slot 52 (`line_direction(true, true)`) of a line, slot 94 (`pattern_direction(true, true)`) of a pattern
    pub direction: Vec2,
    /// Slot 51 (`line_base_point(true)`) of a line
    pub base: Vec2,
    /// The reference point of the numeric geometry (+8)
    pub reference: Vec2,
    /// The angle scale of the numeric geometry (+40)
    pub angle_scale: f64,
}

/// The inputs of `dm_lpattern_2nd_derivatives` and `dm_symmetry_2nd_derivatives`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct StarInputs {
    /// Slot 3 (`alias`) of the geometry of gact
    pub alias: i32,
    /// The star component (+552)
    pub component: i32,
    /// gact, goth, and the third geometry (the pattern or the axis)
    pub ends: [StarEnd; 3],
    /// `root(1) == 2` of the dimension data (the symmetry only)
    pub root_2: bool,
    /// `DCM2_gm_projected_point` of the reference point of gact onto the axis (the symmetry only)
    pub projected: Vec2,
}

/// The six blocks of a star row: 7 × 7, except the 6 × 6 block (g3, g3).
fn star_blocks() -> [Matrix; 6] {
    let side = [
        STAR_BLOCK,
        STAR_BLOCK,
        STAR_THIRD_BLOCK,
        STAR_BLOCK,
        STAR_BLOCK,
        STAR_BLOCK,
    ];
    side.map(|n| Matrix::zeros(n, n))
}

/// The angle equation of the two ends of a star row (LABEL_6 of 0x3c36b0, and a6 = 1 of 0x3c2920). The result is
/// `false` if `10ε > |p₁ − p₂|` (`comisd` with `ja`): then the function returns with the blocks of zeros. O(1).
///
/// With v = p₁ − p₂, N(i, j) = [`norm_diff_2nd_d`] of p₁ and p₂, and `product` the cross product (the pattern) or
/// the scalar product (the symmetry) with the direction d of g3: A(i, j) = product(N(i, j), d), B = A, D = −A,
/// C(1, 1) = product(−v, d)/|v|. With the four vectors (a, b, c, e) of [`norm_diff_derivatives`] and w (d for the
/// pattern, the negative normal −(d.y, −d.x) for the symmetry): E(0, 1) = a % w, E(1, 1) = b % w, F(0, 1) = c % w,
/// and F(1, 1) = e % w. Each block gets the factor S/(2π).
fn star_angle(x: &StarInputs, relative: f64, s: f64, symmetry: bool, m: &mut [Matrix; 6]) -> bool {
    let [p1, p2] = [x.ends[0].position, x.ends[1].position];
    let dir = x.ends[2].direction;
    let v = p1 - p2;
    let length = v.length();
    if relative > length {
        return false;
    }
    let product = |a: Vec2| if symmetry { a.dot(dir) } else { a.cross(dir) };
    let [a, b, c, d, e, f] = &mut *m;
    put(a, 0, 0, product(norm_diff_2nd_d(0, 0, p1, p2, relative)));
    let a01 = product(norm_diff_2nd_d(0, 1, p1, p2, relative));
    put(a, 1, 0, a01);
    put(a, 0, 1, a01);
    put(a, 1, 1, product(norm_diff_2nd_d(1, 1, p1, p2, relative)));
    for (i, j) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
        put(b, i, j, at(a, i, j));
    }
    for (i, j) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
        put(d, i, j, -at(a, i, j));
    }
    put(c, 1, 1, product(-v) / length);
    let [va, vb, vc, ve] = norm_diff_derivatives(p1, p2, relative);
    let w = if symmetry { -Vec2::new(dir.y, -dir.x) } else { dir };
    put(e, 0, 1, va.dot(w));
    put(e, 1, 1, vb.dot(w));
    put(f, 0, 1, vc.dot(w));
    put(f, 1, 1, ve.dot(w));
    for block in m.iter_mut() {
        scale(block, s);
    }
    true
}

/// The paths of `dm_lpattern_2nd_derivatives` (0x3c36b0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PatternPath {
    /// LABEL_6: the angle equation of two points
    Angle,
    /// LABEL_28: the offset equation of two points
    Offset,
    /// LABEL_25: the equation of two lines
    Lines,
    /// LABEL_11 and LABEL_12: no second derivative
    Zero,
}

/// The path of `dm_lpattern_2nd_derivatives` for the alias of gact, the component, and the row k. O(1).
const fn pattern_path(alias: i32, component: i32, k: i32) -> PatternPath {
    // LABEL_23 with a6, and LABEL_4.
    const fn by_k(a6: i32) -> PatternPath {
        match a6 {
            1 => PatternPath::Angle,
            2 => PatternPath::Lines,
            0 => PatternPath::Offset,
            _ => PatternPath::Zero,
        }
    }
    const fn label_4(a6: i32) -> PatternPath {
        match a6 {
            2 => PatternPath::Zero,
            1 => PatternPath::Angle,
            0 => PatternPath::Offset,
            _ => PatternPath::Zero,
        }
    }
    match alias {
        0 | 2 => match component {
            2 => PatternPath::Angle,
            3 => by_k(k),
            1 => PatternPath::Offset,
            _ => PatternPath::Zero,
        },
        1 => match component {
            3 => by_k(k.wrapping_add(2)),
            1 => PatternPath::Lines,
            _ => PatternPath::Zero,
        },
        3 => match component {
            3 => label_4(k),
            1 => by_k(k),
            _ => PatternPath::Zero,
        },
        4 | 5 => label_4(k),
        _ => PatternPath::Zero,
    }
}

/// `DCM2_derivatives::dm_lpattern_2nd_derivatives(ng1, ng2, ng3, data, component, k, A, B, C, D, E, F)` (0x3c36b0).
/// The result is the six blocks [A (g1, g1), B (g2, g2), C (g3, g3), D (g1, g2), E (g1, g3), F (g2, g3)], with g3 the
/// pattern. O(1).
///
/// The path comes from the alias of gact (slot 3), the component, and k (`pattern_path`). With the unit direction d
/// of the pattern (slot 94), its normal n = (d.y, −d.x), and its angle scale Lₚ:
///
/// - The angle (the points, the component 2, or 3 with k = 1): `star_angle` with the cross product. A short p₁ − p₂
///   returns at once.
/// - The offset (the points, the component 1, or 3 with k = 0): C(1, 1) = (−(p₂ − p₁)) % d, E(0, 1) = n.x, E(1, 1) =
///   n.y, F(0, 1) = −n.x, F(1, 1) = −n.y.
/// - The lines (the component 1, or 3 with k = 0): with the directions d₁ and d₂ (slot 52) and the base points b₁ and
///   b₂ (slot 51) of the two lines, q = (b₂ − b₁) * d₂, t = d % d₂, and c = d * d₂: if c·c > 10ε (`comisd` with `ja`),
///   (e₁, e₂, e₃) = (−t, t, t) if 0.0 > d₁ % d₂, else (t, −t, t). With c² = c·c and r = ((e₃·e₃ + 1.0)·q)/(c·c²):
///   B(0, 1) = e₃/c², B(1, 1) = C(1, 1) = r, F(1, 1) = −r, D(0, 1) = e₂/c², E(0, 1) = e₁/c², F(0, 1) = −(e₃/c²).
///   Then B(1, 1) /= L₂·L₂, B(0, 1) and B(1, 0) get B(0, 1)/L₂, and D(1, 1) and F(1, 1) get the division by L₂.
///
/// Last (LABEL_13): E(0, 1), E(1, 1), F(0, 1), F(1, 1), C(0, 1), and C(1, 1) get the division by Lₚ, and C(1, 1)
/// gets it again. The function does not call `zero_derivatives`.
#[must_use]
pub fn dm_lpattern_2nd_derivatives(x: &StarInputs, k: i32, relative: f64, s: f64) -> [Matrix; 6] {
    let mut m = star_blocks();
    let [g1, g2, pattern] = x.ends;
    let dir = pattern.direction;
    let n = Vec2::new(dir.y, -dir.x);
    match pattern_path(x.alias, x.component, k) {
        PatternPath::Angle => {
            if !star_angle(x, relative, s, false, &mut m) {
                return m;
            }
        }
        PatternPath::Offset => {
            let [_, _, c, _, e, f] = &mut m;
            put(c, 1, 1, (-(g2.position - g1.position)).dot(dir));
            put(e, 0, 1, n.x);
            put(f, 0, 1, -n.x);
            put(e, 1, 1, n.y);
            put(f, 1, 1, -n.y);
        }
        PatternPath::Lines => {
            let (d1, d2) = (g1.direction, g2.direction);
            let q = (g2.base - g1.base).cross(d2);
            let t = dir.dot(d2);
            let c = dir.cross(d2);
            let c2 = c * c;
            if c2 > relative {
                let (e1, e2, e3) = if 0.0 > d1.dot(d2) { (-t, t, t) } else { (t, -t, t) };
                let r = ((e3 * e3 + 1.0) * q) / (c * c2);
                let l2 = g2.angle_scale;
                let [_, b, cc, d, e, f] = &mut m;
                put(b, 0, 1, e3 / c2);
                put(b, 1, 1, r);
                put(cc, 1, 1, r);
                put(f, 1, 1, -r);
                put(d, 0, 1, e2 / c2);
                put(e, 0, 1, e1 / c2);
                put(f, 0, 1, -(e3 / c2));
                put(b, 1, 1, at(b, 1, 1) / (l2 * l2));
                let b01 = at(b, 0, 1) / l2;
                put(b, 0, 1, b01);
                put(b, 1, 0, b01);
                put(d, 1, 1, at(d, 1, 1) / l2);
                put(f, 1, 1, at(f, 1, 1) / l2);
            }
        }
        PatternPath::Zero => {}
    }
    divide_entries(
        &mut m,
        &[(4, 0, 1), (4, 1, 1), (5, 0, 1), (5, 1, 1), (2, 0, 1), (2, 1, 1)],
        pattern.angle_scale,
    );
    divide_entries(&mut m, &[(2, 1, 1)], pattern.angle_scale);
    m
}

/// Divide the entries (block, row, column) of the six blocks by `f`. O(entries).
fn divide_entries(m: &mut [Matrix; 6], entries: &[(usize, usize, usize)], f: f64) {
    for &(b, i, j) in entries {
        let value = at(&m[b], i, j) / f;
        put(&mut m[b], i, j, value);
    }
}

/// The paths of `dm_symmetry_2nd_derivatives` (0x3c2920).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum SymmetryPath {
    /// a6 = 1: the angle equation of two points or circles
    Angle,
    /// a6 = 0: the middle point of two points or circles on the axis
    Middle,
    /// a6 = 3 and LABEL_35: the equation of two lines
    Lines,
    /// LABEL_7 and LABEL_8: no second derivative
    Zero,
}

/// The path of `dm_symmetry_2nd_derivatives` for the alias of gact, the component, and the row k. O(1).
const fn symmetry_path(alias: i32, component: i32, k: i32) -> SymmetryPath {
    const fn common(a6: i32) -> SymmetryPath {
        match a6 {
            1 => SymmetryPath::Angle,
            3 => SymmetryPath::Lines,
            0 => SymmetryPath::Middle,
            _ => SymmetryPath::Zero,
        }
    }
    if alias == 0 || alias == 2 {
        return common(k);
    }
    if alias > 2 {
        return match (alias, component) {
            (3, 3) if k != 2 => common(k),
            (3, 1) => common(k),
            _ => SymmetryPath::Zero,
        };
    }
    match component {
        3 => common(k.wrapping_add(2)),
        1 => SymmetryPath::Lines,
        _ => SymmetryPath::Zero,
    }
}

/// `DCM2_derivatives::dm_symmetry_2nd_derivatives(ng1, ng2, ng3, data, component, k, A, B, C, D, E, F)` (0x3c2920).
/// The result is the six blocks [A (g1, g1), B (g2, g2), C (g3, g3), D (g1, g2), E (g1, g3), F (g2, g3)], with g3 the
/// axis. O(1).
///
/// The path comes from the alias of gact (slot 3), the component, and k (`symmetry_path`). The points and the
/// circles take the path of k and do not read the component. With the unit direction d of the axis (slot 52), its
/// angle scale L₃, σ = −1 for the data root 2 (else 1), and τ = −σ:
///
/// - The angle (k = 1): `star_angle` with the scalar product. A short p₁ − p₂ returns at once.
/// - The middle point (k = 0): with n = (d.y, −d.x) and the reference point r₃ of the axis: C(1, 1) = (−((p₁ + p₂) −
///   2.0·r₃)) % n, E(0, 1) = F(0, 1) = d.x, and E(1, 1) = F(1, 1) = d.y.
/// - The lines: with the reference point r₁ of gact, its projection m onto the axis, h = (r₁ − m) * d, the
///   directions d₁ and d₂ of the two lines, and w = d₁ + σ·d₂: A(1, 1) = ((d % d₁)·h)/L₃², B(1, 1) = (((d % d₂)·σ)·h)
///   /L₃², C(1, 1) = (w % d)·h, C(0, 1) = C(1, 0) = w * d, E(1, 0) = (d * d₁)/L₁, E(1, 1) = (−h·(d % d₁))/L₁, F(1, 0)
///   = ((σ·d) * d₂)/L₂, and F(1, 1) = ((d % d₂)·(h·τ))/L₂.
///
/// Last (LABEL_25): E(0, 1), E(1, 1), F(0, 1), F(1, 1), C(0, 1), and C(1, 0) get the division by L₃, and C(1, 1) gets
/// it two times. The function does not call `zero_derivatives`.
#[must_use]
pub fn dm_symmetry_2nd_derivatives(x: &StarInputs, k: i32, relative: f64, s: f64) -> [Matrix; 6] {
    let mut m = star_blocks();
    let [g1, g2, axis] = x.ends;
    let dir = axis.direction;
    let l3 = axis.angle_scale;
    let (sigma, tau) = if x.root_2 { (-1.0, 1.0) } else { (1.0, -1.0) };
    match symmetry_path(x.alias, x.component, k) {
        SymmetryPath::Angle => {
            if !star_angle(x, relative, s, true, &mut m) {
                return m;
            }
        }
        SymmetryPath::Middle => {
            let n = Vec2::new(dir.y, -dir.x);
            let sum = (g1.position + g2.position) - axis.reference * 2.0;
            let [_, _, c, _, e, f] = &mut m;
            put(c, 1, 1, (-sum).dot(n));
            put(f, 0, 1, dir.x);
            put(e, 0, 1, dir.x);
            put(f, 1, 1, dir.y);
            put(e, 1, 1, dir.y);
        }
        SymmetryPath::Lines => {
            let l33 = l3 * l3;
            let (d1, d2) = (g1.direction, g2.direction);
            let h = (g1.reference - x.projected).cross(dir);
            let [a, b, c, _, e, f] = &mut m;
            put(a, 1, 1, (dir.dot(d1) * h) / l33);
            put(b, 1, 1, ((dir.dot(d2) * sigma) * h) / l33);
            let w = d1 + d2 * sigma;
            put(c, 1, 1, w.dot(dir) * h);
            let across = w.cross(dir);
            put(c, 0, 1, across);
            put(c, 1, 0, across);
            put(e, 1, 0, dir.cross(d1) / g1.angle_scale);
            put(e, 1, 1, (-h * dir.dot(d1)) / g1.angle_scale);
            put(f, 1, 0, (dir * sigma).cross(d2) / g2.angle_scale);
            put(f, 1, 1, (dir.dot(d2) * (h * tau)) / g2.angle_scale);
        }
        SymmetryPath::Zero => {}
    }
    divide_entries(
        &mut m,
        &[(4, 0, 1), (4, 1, 1), (5, 0, 1), (5, 1, 1), (2, 0, 1), (2, 1, 0)],
        l3,
    );
    divide_entries(&mut m, &[(2, 1, 1), (2, 1, 1)], l3);
    m
}

/// Slot 169 (`value(true)`) of a numeric geometry: the position of a point, the centre of a circle, else (0, 0).
fn slot_169(g: &NumericGeometry) -> Vec2 {
    match g.value {
        GeometryValue::Point { position } => position,
        GeometryValue::Circle { centre, .. } => centre,
        _ => Vec2::ZERO,
    }
}

/// Slot 52 (`line_direction(true, true)`) of a line numeric geometry, else (0, 0).
fn slot_52(g: &NumericGeometry) -> Vec2 {
    match g.value {
        GeometryValue::Line { direction, .. } => direction,
        _ => Vec2::ZERO,
    }
}

impl<F: Application> System<F> {
    /// The three geometries of a singular tangent row, a star row, or a midstar row (slot 296,
    /// `non_zero_2nd_derivative_entries`, 0x7043b0, 0x704280, 0x7041e0, and 0x704c20: `more_non_zero_2nd_derivatives`
    /// of each), or `None` for the other rows. O(1).
    #[must_use]
    pub fn second_row_geometries(&self, row: &MatrixRow) -> Option<[Id<GNode>; 3]> {
        if let Some(st) = &row.singular {
            assert!(
                st.class == super::singular_tangent_row::SingularClass::Tangent,
                "the second derivatives of a DCM2_sing_tang_para_row (0x707a70, 0x704950) or a \
                 DCM2_singular_parametric_row (0x7081b0, 0x7049d0) come with task N.3 (part s)"
            );
            return Some(st.g);
        }
        // `DCM2_midstar_row::non_zero_2nd_derivative_entries` (0x704c20): gact, goth, and the centre.
        if row.midstar.is_some() {
            return Some(self.midstar_row_geometries(row));
        }
        let star = row.pattern?;
        Some([self.gact_node(star), self.goth_node(star), self.star_third_node(star)])
    }

    /// Slot 288 (`write_2nd_derivatives(H, limits, k, &flag)`) of a singular tangent row (0x706630) or a star row
    /// (0x705a60, 0x705490) for the row k: the three geometries and their six blocks, or `None` for the other rows.
    /// The flag stays clear: only the numerical sets set it. O(1).
    ///
    /// - The singular tangent row calls `use_safe_equation` (0x6de850) and does not read the result. Then
    ///   [`dm_singular_tangent_2nd_derivatives`] of the point (+152) and the two curves (+160, +168).
    /// - A linear pattern row: [`dm_lpattern_2nd_derivatives`] of gact, goth, and the pattern, with the star
    ///   component (+552) and k.
    /// - A symmetry row: [`dm_symmetry_2nd_derivatives`] of gact, goth, and the axis, with the data of the SYMMETRIC
    ///   d node (slot 40 of +560).
    /// - A midstar row (0x708670): [`System::midstar_2nd_blocks`], with a block (g3, g3) of no rows.
    ///
    /// The angle scale S/(2π) is `*(*derivatives + 8)`, and 10ε is the manager globals +104.
    ///
    /// # Panics
    ///
    /// For a geometry in a numerical set (a record of the types 7 to 10: `dm_*_derivatives` and the set conversions
    /// 0x704ce0 and 0x704ea0), for a circular pattern (`dm_cpattern_2nd_derivatives`, 0x3c42f0), and for the panics
    /// of the values of the first derivatives.
    #[must_use]
    pub fn second_row_blocks(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        k: usize,
    ) -> Option<([Id<GNode>; 3], [Matrix; 6])> {
        let g = self.second_row_geometries(row)?;
        if row.midstar.is_some() {
            return Some((g, self.midstar_2nd_blocks(s, row)));
        }
        let records: [&NumericG; 3] = g
            .map(|x| Self::numeric_record(s, x).expect("each geometry of a singular tangent or star row has a record"));
        assert!(
            records
                .iter()
                .all(|r| !(7..=10).contains(&self.geometry(r.node).kind.0)),
            "the numerical sets of write_2nd_derivatives of a singular tangent row (0x706630) or a star row (0x705a60, \
             0x705490: convert_to_set_2nd_derivatives 0x704ce0) are not in the slice"
        );
        let relative = self.globals.resolutions.relative;
        let scale = s.scales.scales[0];
        let k = i32::try_from(k).unwrap_or(i32::MAX);
        if row.singular.is_some() {
            let ng = records.map(|r| self.numeric_geometry(r));
            let x = SingularInputs {
                kinds: ng.map(|n| n.kind()),
                positions: ng.map(|n| slot_169(&n)),
                directions: ng.map(|n| slot_52(&n)),
                angle_scales: ng.map(|n| n.angle_scale),
            };
            return Some((g, dm_singular_tangent_2nd_derivatives(&x, relative, scale)));
        }
        let star = row.pattern.expect("a star row has its star");
        let end = |r: &NumericG| StarEnd {
            reference: r.reference,
            angle_scale: r.angle_scale,
            ..StarEnd::default()
        };
        let mut ends = records.map(end);
        if self.is_symmetry_star(star) {
            let (inputs, _, kind, component) = self.symmetry_row_values(star);
            for ((e, v), r) in ends
                .iter_mut()
                .zip([inputs.ends[0], inputs.ends[1], inputs.axis])
                .zip(records)
            {
                e.position = v.point;
                e.base = v.point;
                e.direction = v.direction;
                if self.geometry(r.node).kind == GeometryKind::LINE {
                    e.direction = slot_52(&self.numeric_geometry(r));
                }
            }
            let x = StarInputs {
                alias: GeometryKind(kind).class_alias().0,
                component,
                ends,
                root_2: inputs.sign == -1,
                projected: self.symmetry_projected(g[2], ends[0].reference),
            };
            return Some((g, dm_symmetry_2nd_derivatives(&x, k, relative, scale)));
        }
        assert!(
            self.geometry(g[2]).kind == GeometryKind::LINEAR_PATTERN,
            "dm_cpattern_2nd_derivatives (0x3c42f0) of DCM2_pattern_row::write_2nd_derivatives (0x705a60) is not in \
             the slice"
        );
        let values = self.pattern_row_values(row);
        ends[0].position = values.p[0];
        ends[1].position = values.p[1];
        ends[2].direction = values.direction;
        let x = StarInputs {
            alias: values.alias,
            component: values.component,
            ends,
            root_2: false,
            projected: Vec2::ZERO,
        };
        Some((g, dm_lpattern_2nd_derivatives(&x, k, relative, scale)))
    }

    /// P‴ of the geometry of a help parameter at t, for T″ of `DCM2_parametric_derivatives` (0x77c850). O(1) for an
    /// ellipse, O(p²) in the degree of a spline.
    ///
    /// With the manager globals byte +19 (`use_best_code`), slot 61 of the geometry with the third derivative
    /// (`slot_61_ellipse`, or [`crate::construct::geometry::BondGeometry::spline_third_derivative`]). Else
    /// `DCM2_geometry::estimate_3rd_derivative(t, true, DCM_PN_DEFAULT)` (0x77ae00):
    ///
    /// 1. P″(t) of slot 61 with `true` and the side 2.
    /// 2. h = 100·a, with the parametric accuracy a of slot 187 (`calc_par_acc`, 0x773000:
    ///    [`crate::model::help_parameter::ParametricLimits::accuracy`] of the limits of slot 66). An ellipse has the
    ///    limits 2π and 0.0, thus a = 10ε·2π.
    /// 3. The bound handler of slot 199 ([`Self::help_parameter_bounds`]: none for an ellipse, a `DCM2_para_limits`
    ///    for a spline) gives `BH_step_over_bound(t, h, globals)` (slot 14, the base 0x2b9a40, [`step_over_bound`]):
    ///    1 gives h = −h, and 2 gives (0, 0) at once.
    /// 4. The side `DCM_PN_DEFAULT` does not read the discontinuities. The result is (P″(t + h) − P″(t))/h.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 2192: the estimate runs (the byte +19 is clear), and
    /// at t = 0x3FD0C152382D7365 it gives (0xBFD27CC8BFCAF553, 0x3FE24FF7553FD301), as the port does.
    ///
    /// # Panics
    ///
    /// For a geometry other than an ellipse or a spline, and for the panics of [`Self::help_parameter_limits`], [`Self::help_parameter_bounds`], and the spline
    /// evaluator.
    pub fn help_parameter_third_derivative(&self, g: Id<GNode>, t: f64) -> Vec2 {
        use crate::construct::spline_root::PN_DEFAULT;
        let kind = self.geometry(g).kind;
        assert!(
            matches!(kind, GeometryKind::ELLIPSE | GeometryKind::SPLINE),
            "estimate_3rd_derivative (0x77ae00) of the help parameter of the geometry type {} comes with task N.3",
            kind.0
        );
        let globals = self.bond_globals();
        let view = globals.view;
        let geometry = self.bond_geometry(g);
        let second = |x: f64| match kind {
            GeometryKind::ELLIPSE => geometry.slot_61_ellipse(&view, x, true, globals.accuracy).second,
            _ => geometry.spline_evaluator(&view, x, true, PN_DEFAULT).second,
        };
        if self.globals.use_best_code {
            // Slot 61 with (null, null, null, &P‴, true, t, DCM_PN_DEFAULT, false).
            return match kind {
                GeometryKind::ELLIPSE => geometry.slot_61_ellipse(&view, t, true, globals.accuracy).third,
                _ => geometry.spline_third_derivative(&view, t, true, PN_DEFAULT),
            };
        }
        let here = second(t);
        let relative = self.globals.resolutions.relative;
        let mut h = self
            .help_parameter_limits(g, "estimate_3rd_derivative (0x77ae00)")
            .accuracy(relative)
            * 100.0;
        // The `DCM2_period_limits` of a periodic spline: `BH_step_over_bound` (0x2b9c70) gives 0.
        if let Some(super::parameter_bounds::ParameterHandler::Limits(bounds)) = self.help_parameter_bounds(g) {
            match step_over_bound(bounds, t, h) {
                1 => h = -h,
                2 => return Vec2::ZERO,
                _ => {}
            }
        }
        let step = second(t + h) - here;
        Vec2::new(step.x / h, step.y / h)
    }

    /// `DCM2_parametric_row::write_2nd_derivatives(H, limits, k, &flag)` (slot 288, 0x706f30) for the component k.
    /// The flag stays clear: only the numerical sets set it. O(k²).
    ///
    /// With g1 and g2 the g nodes of the first bond of the d node (+120) and of its pair, their numeric geometries,
    /// the curve data of the two help parameters (`pt_on_curve`), and three 7 × 7 blocks A (g1, g1), B (g2, g2), and
    /// C (g1, g2):
    ///
    /// - k = 0: [`dm_parametric_2nd_derivatives`] of g1 and g2.
    /// - k = 1: if the first help parameter is not fixed (status 1) and not locked, [`dm_parameter_2nd_derivatives`]
    ///   of g1 and g2 into A, B, and C. Else, if the second is not fixed and not locked, the same of g2 and g1 into B,
    ///   A, and Cᵀ, then C becomes the transpose. Else the function writes nothing.
    /// - k = 2: if the last row number is active, the second branch of k = 1 (with `true` as a10).
    /// - Each other k writes nothing.
    ///
    /// Then the set conversions do nothing (the ends are not in a numerical set), `write_2nd_derivative_terms`
    /// (0x703550) for (g1, g1, A), (g2, g2, B), and (g1, g2, C), and [`Self::write_1st_parameter_2nd_derivatives`]
    /// and [`Self::write_2nd_parameter_2nd_derivatives`]. The step limits of the numeric geometries are those of
    /// `zero_derivatives`, which the first derivatives of the row also give (`zero_parametric_derivatives`).
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 2192 and 10915 (a point and an ellipse with a
    /// COINCIDENT, the components 0 and 1): the blocks A, B, and C at the calls of
    /// `write_1st_parameter_2nd_derivatives` (0x704510) and `write_2nd_parameter_2nd_derivatives` (0x7046f0), and the
    /// step limits after the call, agree in bits with the port for the first 240 of 480 calls (2192) and the first
    /// 1200 of 1680 calls (10915). After them, the size S of a later subdiagram (`estimate_size`, 0xac2a30) is 1 ULP
    /// different in the port, thus the values of the geometries are different before the blocks.
    ///
    /// # Panics
    ///
    /// For an end in a numerical set (`convert_to_set_2nd_derivatives`, 0x704ce0), and for the panics of the two
    /// derivative functions and of [`Self::help_parameter_third_derivative`].
    pub fn parametric_write_2nd_derivatives(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        k: usize,
        h: &mut Matrix,
        limits: &mut [f64],
    ) {
        let p = row.parametric.as_deref().expect("a parametric row");
        let records = p.parameters.map(|q| s.record(q.record));
        for r in records {
            assert!(
                !(7..=10).contains(&self.geometry(r.node).kind.0) && self.numerical_set_record(s, r).is_none(),
                "convert_to_set_2nd_derivatives (0x704ce0) of DCM2_parametric_row::write_2nd_derivatives (0x706f30) \
                 comes with task N.3"
            );
        }
        let ends = records.map(|r| self.parametric_end(r));
        let curves = p.parameters.map(|q| self.pt_on_curve(&q));
        let second_end = |i: usize| SecondEnd {
            end: &ends[i],
            curve: &curves[i],
            locked: p.parameters[i].numeric.locked,
        };
        let third = |i: usize| move || self.help_parameter_third_derivative(records[i].node, curves[i].t);
        let zero = self.globals.resolutions.relative;
        let free = |i: usize| {
            let n = &p.parameters[i].numeric;
            n.fixed != super::parametric_row::PARAMETER_FIXED && !n.locked
        };
        // The derivative scale `*(*this + 8)` of the line branch.
        let scale = s.scales.scales[0];
        // The two derivative functions read slot 52 (`line_direction`) of a line end through its geometry, which a line
        // with no cache logs: `dm_parametric_2nd_derivatives` (0x3c5a70) once for a line at one of the two ends, and
        // `dm_parameter_2nd_derivatives(a1, a2)` (0x3cadc0) once for a line a2 (the decompiled line 742). Measured
        // with `gdb` in the feat session of the seed 4665: the reads 160 and 161 of the line app#2 in
        // `calc_2nd_deriv_matrix_wrt_null_space_variables` (0x97d290).
        let line_read = |i: usize| {
            let g = p.parameters[i].g;
            if self.geometry(g).kind == crate::model::kinds::GeometryKind::LINE {
                self.record_line_reads(g, &[crate::system::no_cache::LineRead::Direction]);
            }
        };
        // The branches of a point and of a line do not read a10 (`true` for k = 2).
        let swapped = || {
            line_read(0);
            let [b, a, c] = dm_parameter_2nd_derivatives(second_end(1), second_end(0), zero, scale, third(1));
            [a, b, c.transpose()]
        };
        let [a, b, c] = match k {
            0 => {
                let root = self.d_nodes[p.d].data.root(1);
                let third = |i: usize| self.help_parameter_third_derivative(records[i].node, curves[i].t);
                line_read(0);
                line_read(1);
                dm_parametric_2nd_derivatives(second_end(0), second_end(1), root, zero, third)
            }
            1 if free(0) => {
                line_read(1);
                dm_parameter_2nd_derivatives(second_end(0), second_end(1), zero, scale, third(0))
            }
            1 if free(1) => swapped(),
            2 if row.numbers[p.count - 1] >= 0 => swapped(),
            _ => return,
        };
        let [r1, r2] = records;
        let (l1, l2) = (self.record_step_limits(r1), self.record_step_limits(r2));
        self.write_2nd_derivative_terms((r1, &l1), (r1, &l1), true, &a, h, limits);
        self.write_2nd_derivative_terms((r2, &l2), (r2, &l2), true, &b, h, limits);
        self.write_2nd_derivative_terms((r1, &l1), (r2, &l2), false, &c, h, limits);
        self.write_1st_parameter_2nd_derivatives(p, [r1, r2], &a, &c, h);
        self.write_2nd_parameter_2nd_derivatives(p, [r1, r2], &b, &c, h);
    }

    /// The free components of a record: (the component, its column) for each component i < `n_freedoms` with the
    /// fixed type 0. O(k).
    fn free_columns(&self, r: &NumericG) -> Vec<(usize, usize)> {
        (0..self.n_freedoms(r.node))
            .filter(|&i| r.fixed[i] == 0)
            .map(|i| {
                let column = usize::try_from(r.columns[i]).expect("a free component has a column");
                (i, column)
            })
            .collect()
    }

    /// `DCM2_parametric_row::write_1st_parameter_2nd_derivatives(H, A, C)` (0x704510). O(k).
    ///
    /// If the first help parameter is not fixed (status 1) and not locked, with its column c, n₁ and n₂ the
    /// freedoms of the records of g1 and g2: for each free component i of g1 with the column cᵢ, H(c, cᵢ) = H(cᵢ, c)
    /// = A(i, n₁). H(c, c) = A(n₁, n₁). For each free component j of g2, H(c, cⱼ) = H(cⱼ, c) = C(n₁, j). The function
    /// does not test the columns against H and does not change the step limits.
    pub fn write_1st_parameter_2nd_derivatives(
        &self,
        p: &super::parametric_row::ParametricRow,
        [r1, r2]: [&NumericG; 2],
        a: &Matrix,
        c: &Matrix,
        h: &mut Matrix,
    ) {
        let n = &p.parameters[0].numeric;
        if n.fixed == super::parametric_row::PARAMETER_FIXED || n.locked {
            return;
        }
        let column = usize::try_from(n.column).expect("a free help parameter has a column");
        let n1 = self.n_freedoms(r1.node);
        for (i, ci) in self.free_columns(r1) {
            put_symmetric(h, column, ci, at(a, i, n1));
        }
        put(h, column, column, at(a, n1, n1));
        for (j, cj) in self.free_columns(r2) {
            put_symmetric(h, column, cj, at(c, n1, j));
        }
    }

    /// `DCM2_parametric_row::write_2nd_parameter_2nd_derivatives(H, B, C)` (0x7046f0). O(k).
    ///
    /// If the second help parameter is not fixed (status 1) and not locked, with its column c, n₁ and n₂ the
    /// freedoms of the records of g1 and g2: for each free component i of g2 with the column cᵢ, H(c, cᵢ) = H(cᵢ, c)
    /// = B(n₂, i). H(c, c) = B(n₂, n₂). For each free component j of g1, H(c, cⱼ) = H(cⱼ, c) = C(j, n₂). Then, if the
    /// first help parameter is not fixed and not locked, with its column c₁: H(c, c₁) = H(c₁, c) = C(n₁, n₂).
    pub fn write_2nd_parameter_2nd_derivatives(
        &self,
        p: &super::parametric_row::ParametricRow,
        [r1, r2]: [&NumericG; 2],
        b: &Matrix,
        c: &Matrix,
        h: &mut Matrix,
    ) {
        let free = |i: usize| {
            let n = &p.parameters[i].numeric;
            (n.fixed != super::parametric_row::PARAMETER_FIXED && !n.locked)
                .then(|| usize::try_from(n.column).expect("a free help parameter has a column"))
        };
        let Some(column) = free(1) else {
            return;
        };
        let (n1, n2) = (self.n_freedoms(r1.node), self.n_freedoms(r2.node));
        for (i, ci) in self.free_columns(r2) {
            put_symmetric(h, column, ci, at(b, n2, i));
        }
        put(h, column, column, at(b, n2, n2));
        for (j, cj) in self.free_columns(r1) {
            put_symmetric(h, column, cj, at(c, j, n2));
        }
        if let Some(first) = free(0) {
            put_symmetric(h, column, first, at(c, n1, n2));
        }
    }
}

/// `DCM2_limit_handler::BH_step_over_bound(t, h, globals)` (0x2b9a40) of a `DCM2_para_limits`, with a its
/// `BH_parameter_accuracy` (slot 187 of the geometry). O(1).
///
/// 2 if t > hi + a or lo − a > t. Else, with u = t + h: 1 if u > hi + a or lo − a > u, else 0. Each test is
/// `comisd` with `ja` (or `setnbe`), thus a NaN gives 0.
#[must_use]
pub fn step_over_bound(bounds: super::parameter_bounds::ParaLimits, t: f64, h: f64) -> i32 {
    let a = bounds.accuracy;
    if t > bounds.hi + a || bounds.lo - a > t {
        return 2;
    }
    let u = t + h;
    i32::from(u > bounds.hi + a || bounds.lo - a > u)
}

/// H(i, j) = H(j, i) = `value`. O(1).
fn put_symmetric(h: &mut Matrix, i: usize, j: usize, value: f64) {
    put(h, i, j, value);
    put(h, j, i, value);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The second derivatives of the unit vector agree with the closed forms: for v = (3, 4), l = 5, the derivative
    /// of v.x/l by p.x two times is 3·v.x·(v.x² − l²)/l⁵.
    #[test]
    fn the_second_derivatives_of_the_unit_vector_agree_with_the_closed_forms() {
        let v = norm_diff_2nd_d(0, 0, Vec2::new(3.0, 4.0), Vec2::ZERO, 1e-15);
        assert!((v.x - 3.0 * 3.0 * (9.0 - 25.0) / 3125.0).abs() < 1e-15);
        assert!((v.y - (27.0 / 25.0 - 1.0) * 4.0 / 125.0).abs() < 1e-15);
        assert_eq!(norm_diff_2nd_d(0, 1, Vec2::ZERO, Vec2::ZERO, 1e-15), Vec2::ZERO);
    }

    /// A short vector gives the vector itself four times.
    #[test]
    fn a_short_vector_gives_the_vector_four_times() {
        let v = Vec2::new(1e-20, 0.0);
        assert_eq!(norm_diff_derivatives(v, Vec2::ZERO, 1e-15), [v; 4]);
        let [a, b, c, d] = norm_diff_derivatives(Vec2::new(3.0, 4.0), Vec2::ZERO, 1e-15);
        assert_eq!((c, d), (-a, -b));
    }

    /// `BH_step_over_bound` of a spline with the limits [0, 1]: a parameter out of the limits gives 2, a step over a
    /// limit gives 1, and a step in the limits gives 0.
    #[test]
    fn a_step_over_a_bound_of_the_parameter_limits() {
        let bounds = super::super::parameter_bounds::ParaLimits {
            hi: 1.0,
            lo: 0.0,
            accuracy: 1e-12,
        };
        assert_eq!(step_over_bound(bounds, 1.5, 0.1), 2);
        assert_eq!(step_over_bound(bounds, 0.99, 0.1), 1);
        assert_eq!(step_over_bound(bounds, 0.01, -0.1), 1);
        assert_eq!(step_over_bound(bounds, 0.5, 0.1), 0);
        assert_eq!(step_over_bound(bounds, 0.5, f64::NAN), 0);
    }

    /// The paths of the pattern and the symmetry follow the alias, the component, and k.
    #[test]
    fn the_paths_follow_the_alias_the_component_and_the_row() {
        assert_eq!(pattern_path(0, 2, 0), PatternPath::Angle);
        assert_eq!(pattern_path(0, 3, 0), PatternPath::Offset);
        assert_eq!(pattern_path(0, 3, 1), PatternPath::Angle);
        assert_eq!(pattern_path(1, 3, 0), PatternPath::Lines);
        assert_eq!(pattern_path(1, 2, 0), PatternPath::Zero);
        assert_eq!(symmetry_path(0, 2, 0), SymmetryPath::Middle);
        assert_eq!(symmetry_path(1, 3, 1), SymmetryPath::Lines);
        assert_eq!(symmetry_path(1, 3, 0), SymmetryPath::Zero);
        assert_eq!(symmetry_path(1, 1, 0), SymmetryPath::Lines);
        assert_eq!(symmetry_path(3, 3, 2), SymmetryPath::Zero);
    }
}
