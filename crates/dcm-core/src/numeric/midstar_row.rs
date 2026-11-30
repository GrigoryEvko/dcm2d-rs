//! `DCM2_midstar_row` (vtable 0xdee000, constructor 0x6e0a70): the row of a midpoint star. `d_node_row` (0xab1720)
//! makes it for a star d node of the types 47 (`MIDSTAR_END`) and 48 (`MIDSTAR_CEN`), cases 0x2F and 0x30 (LABEL_34).
//!
//! The row is a `DCM2_dimension_row` with the d node at +72 and one row. Its constructor calls the base
//! `DCM2_matrix_row` (0x6da2b0) with the v record of the d node (slot 824) and k = 1, regenerates the two ends of the d
//! node (`regenerate_if_necessary`, 0x6df180), and sets the first flag of the row loop on the three star d nodes of
//! the star (slot 297 of the d node, +528, +536, and +544). Thus one star gets one row. The port gets the flag from
//! the rows (`System::pattern_row_flagged`), thus `reset_flag` has no port. The relocations of the vtable
//! 0xdee000 (read in the library) give the slots of the dimension row (0xde8f90), except these:
//!
//! | Slot | `DCM2_midstar_row` |
//! |---|---|
//! | 152, `reset_flag` | 0x6d5350: the flag of the three star d nodes |
//! | 280, `write_derivative` | 0x70f5b0 |
//! | 288, 296, the second derivatives | 0x708670, 0x704c20 |
//! | 304, `write_residual` | 0x71ceb0 |
//! | 384, `solved` | 0x6cf4d0 (`DCM2_parameter_row::solved`) |
//! | 416, `type` | 0x6cef80 (27) |
//! | 608, `mark_occ_vn` | 0x6d2b50: the three star d nodes |
//!
//! The row reads gact (the end of +528), goth (the end of +536), the centre (the end of +544), and the root 1 of
//! slot 301 of the d node (`DCM2_midstar_d_node::midstar_dimension_data`, the data of the MIDPOINT d node). The
//! equation is the distance of the centre from the axis of the two ends (`DCM2_make_midstar_axis`, 0x71fcc0, which
//! gives the same line as the clone 0x71f9d0 of [`make_midstar_axis`]).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::construct::midstar::make_midstar_axis;
use crate::measure::derivative::{GeometryDerivatives, NumericGeometry, zero_derivatives};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use crate::system::star::StarKind;

/// `D3U_vec2::operator!` (0xb5f1e0): (y, −x). O(1).
fn perp(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// `D3U_vec2::operator/(double)` (`divpd`): (x / f, y / f). O(1).
fn divide(v: Vec2, f: f64) -> Vec2 {
    Vec2::new(v.x / f, v.y / f)
}

/// The values of a line end of a midstar row: slot 51 (`line_base_point(true)`), slot 52 (`line_direction(true,
/// true)`), and the reference point (+8) of its numeric geometry.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MidstarLine {
    /// The base point q (slot 51)
    pub base: Vec2,
    /// The unit direction d (slot 52)
    pub direction: Vec2,
    /// The reference point r (+8)
    pub reference: Vec2,
}

/// `DCM2_midstar_axis_p_deriv(ng1, ng2, …)` (0x720040): the derivatives of the axis of two points p1 and p2 with
/// respect to p1.x, p1.y, p2.x, and p2.y. The result is the derivatives of the base point b, then of the direction d,
/// in this order of the components. `zero` is 10ε of the manager globals (+104). O(1).
///
/// The base point is the mean of the two points, thus its derivatives are (0.5, 0), (0, 0.5), (0.5, 0), and (0, 0.5).
/// With v = p2 − p1 and n = `D3U_normalise(v)`: a = !(n·n.x − (1, 0)) and b = !(n·n.y − (0, 1)), with `!` the turn
/// (y, −x). If |v| > `zero` (`comisd` with `ja`, thus a NaN does not divide), a and b are divided by |v|. The
/// derivatives of d are a, b, −a, and −b.
#[must_use]
pub fn midstar_axis_p_deriv(p1: Vec2, p2: Vec2, zero: f64) -> ([Vec2; 4], [Vec2; 4]) {
    let half_x = Vec2::new(0.5, 0.0);
    let half_y = Vec2::new(0.0, 0.5);
    let v = p2 - p1;
    let n = v.normalised();
    let mut a = perp(n * n.x - Vec2::new(1.0, 0.0));
    let mut b = perp(n * n.y - Vec2::new(0.0, 1.0));
    let length = v.length();
    if length > zero {
        a = divide(a, length);
        b = divide(b, length);
    }
    ([half_x, half_y, half_x, half_y], [a, b, -a, -b])
}

/// `DCM2_midstar_axis_l_deriv(ng1, ng2, root, …, A)` (0x720340): the derivatives of the axis of two lines with respect
/// to the offset o and the rotation θ of each line. The result is ∂b/∂o1, ∂b/∂θ1, ∂d/∂θ1, ∂b/∂o2, ∂b/∂θ2, and ∂d/∂θ2,
/// for the base point b and the direction d of the axis. O(1).
///
/// With the base points q1 and q2, the unit directions d1 and d2, the reference points r1 and r2, k = d1 × d2, c = d1 ·
/// d2, and w = q1 − q2:
///
/// - **Parallel lines** (`A > |k|`, `comisd` with `ja`, thus a NaN takes the other path): ∂d/∂θ1 = −!d1, ∂d/∂θ2 = 0,
///   ∂b/∂o1 = −0.5·!d1, ∂b/∂o2 = −0.5·!d2, ∂b/∂θ1 = −0.5·!(q1 − r1), and ∂b/∂θ2 = −0.5·!(q2 − r2).
/// - **Else**, with u = `D3U_normalise(d2 − d1)` for the root 1 and `D3U_normalise(d2 + d1)` for the other roots:
///   ∂d/∂θ1 = ∂d/∂θ2 = −0.5·!u, ∂b/∂o1 = d2 / k, ∂b/∂o2 = (−d1) / k, ∂b/∂θ1 = ((−k·(w · d1 + (−!(q1 − r1)) × d1) − (w
///   × d1)·c)·d2) / k², and ∂b/∂θ2 = ((((−!(q2 − r2)) × d2 − w · d2)·k − ((−w) × d2)·c)·d1) / k².
///
/// `!` is the turn (y, −x), `·` of two vectors is the dot product, and `×` the cross product.
#[must_use]
pub fn midstar_axis_l_deriv(l1: &MidstarLine, l2: &MidstarLine, root: i32, angular: f64) -> [Vec2; 6] {
    let (q1, d1) = (l1.base, l1.direction);
    let (q2, d2) = (l2.base, l2.direction);
    let k = d1.cross(d2);
    let c = d1.dot(d2);
    let from_reference_1 = q1 - l1.reference;
    let from_reference_2 = q2 - l2.reference;
    let w = q1 - q2;
    if angular > k.abs() {
        return [
            perp(d1) * -0.5,
            perp(from_reference_1) * -0.5,
            -perp(d1),
            perp(d2) * -0.5,
            perp(from_reference_2) * -0.5,
            Vec2::ZERO,
        ];
    }
    let u = if root == 1 { d2 - d1 } else { d2 + d1 }.normalised();
    let turn = perp(u) * -0.5;
    let kk = k * k;
    let first = {
        let across = (-perp(from_reference_1)).cross(d1);
        let along = -k * (w.dot(d1) + across);
        divide(d2 * (along - w.cross(d1) * c), kk)
    };
    let second = {
        let across = (-perp(from_reference_2)).cross(d2);
        let along = (across - w.dot(d2)) * k;
        divide(d1 * (along - (-w).cross(d2) * c), kk)
    };
    [divide(d2, k), first, turn, divide(-d1, k), second, turn]
}

/// The inputs of [`midstar_derivatives`]: the numeric geometries of gact, goth, and the centre, and the values of the
/// two ends and of the centre that the original reads with its slots.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MidstarInputs {
    /// The numeric geometries of gact, goth, and the centre (the type, +8, +40, and +120)
    pub records: [NumericGeometry; 3],
    /// The base point b of the axis (slot 51 of the new line)
    pub base: Vec2,
    /// The unit direction d of the axis (slot 52 of the new line)
    pub direction: Vec2,
    /// The value p of the centre (slot 169)
    pub centre: Vec2,
    /// The root 1 of the data of the MIDPOINT d node
    pub root: i32,
}

/// `DCM2_midstar_derivatives(ng1, ng2, ng3, root)` (0x721e40) after the axis: the derivatives of the residual
/// (p − b) × d of gact, goth, and the centre. `limits` are (L, A, 10ε) of the manager globals of gact (+88, +96, and
/// +104). O(1).
///
/// The three start with `zero_derivatives(L, A)`. The centre gets !d = (d.y, −d.x). With e = p − b:
///
/// - **Two points** (the numeric type of gact is 0): with the derivatives B and D of the base point and of the
///   direction of [`midstar_axis_p_deriv`], the component i gets (−Bᵢ) × d + e × Dᵢ.
/// - **Two lines**: with the six derivatives of [`midstar_axis_l_deriv`], the offset of each line gets (−∂b/∂o) × d
///   (the negative with its byte +120), and the rotation (−∂b/∂θ) × d + e × ∂d/∂θ, divided by its angle scale (+40).
#[must_use]
pub fn midstar_derivatives(x: &MidstarInputs, ends: [MidstarEnd; 2], limits: [f64; 3]) -> [GeometryDerivatives; 3] {
    let [linear, angular, zero] = limits;
    let mut out = x.records.map(|g| zero_derivatives(&g, linear, angular));
    let d = x.direction;
    out[2].values[0] = d.y;
    out[2].values[1] = -d.x;
    let e = x.centre - x.base;
    match ends {
        [MidstarEnd::Point(p1), MidstarEnd::Point(p2)] => {
            let (base, direction) = midstar_axis_p_deriv(p1, p2, zero);
            for (i, (b, t)) in base.iter().zip(&direction).enumerate() {
                out[i / 2].values[i % 2] = (-*b).cross(d) + e.cross(*t);
            }
        }
        [MidstarEnd::Line(l1), MidstarEnd::Line(l2)] => {
            let [b_o1, b_t1, d_t1, b_o2, b_t2, d_t2] = midstar_axis_l_deriv(&l1, &l2, x.root, angular);
            let rows = [(b_o1, b_t1, d_t1), (b_o2, b_t2, d_t2)];
            for (i, (b_o, b_t, d_t)) in rows.into_iter().enumerate() {
                let record = &x.records[i];
                let offset = (-b_o).cross(d);
                out[i].values[0] = if record.reversed { -offset } else { offset };
                out[i].values[1] = (-b_t).cross(d) + e.cross(d_t);
            }
            for (i, record) in x.records.iter().take(2).enumerate() {
                out[i].values[1] /= record.angle_scale;
            }
        }
        _ => panic!("DCM2_midstar_derivatives (0x721e40) of a point and a line is not in the slice"),
    }
    out
}

/// An end of a midstar row: a point (slot 169) or a line.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum MidstarEnd {
    /// The value of a point
    Point(Vec2),
    /// The values of a line
    Line(MidstarLine),
}

/// `DCM2_midstar_axis_p_2nd_deriv(ng1, ng2, …)` (0x720a50): the second derivatives of the direction d of the axis of
/// two points p1 and p2. The result is, in this order, ∂²d/∂x1², ∂²d/∂y1², ∂²d/∂x1∂y1, ∂²d/∂x2², ∂²d/∂y2², ∂²d/∂x2∂y2,
/// ∂²d/∂x1∂x2, ∂²d/∂y1∂y2, and ∂²d/∂x1∂y2. `zero` is 10ε of the manager globals (+104). O(1).
///
/// With v = p2 − p1, s = v · v, and l = √s (`sqrtsd`, not `D3U_vec2::length`): if `zero > l` (`comisd` with `ja`, thus
/// a NaN computes), the nine are (0, 0). Else, with `!` the turn (y, −x) and each operation of the original in its
/// order:
///
/// - A = !((−(2·v.x, v.y) + ((3·v)·v.x)·v.x / s) − (v.x, 0)) / (l·s)
/// - B = !((−(v.x, 2·v.y) + ((3·v)·v.y)·v.y / s) − (0, v.y)) / (l·s)
/// - C = !((−(0, v.x) + ((3·v)·v.x)·v.y / s) − (v.y, 0)) / (l·s)
///
/// The result is A, B, C, A, B, C, −A, −B, and −C.
#[must_use]
pub fn midstar_axis_p_2nd_deriv(p1: Vec2, p2: Vec2, zero: f64) -> [Vec2; 9] {
    let v = p2 - p1;
    let s = v.dot(v);
    let l = d3u::maths::sqrt(s);
    if zero > l {
        return [Vec2::ZERO; 9];
    }
    let ls = l * s;
    let block = |a: Vec2, b: Vec2, c: Vec2| divide(perp((a + b) - c), ls);
    let triple = v * 3.0;
    let a = block(
        -Vec2::new(v.x + v.x, v.y),
        divide((triple * v.x) * v.x, s),
        Vec2::new(v.x, 0.0),
    );
    let b = block(
        -Vec2::new(v.x, v.y + v.y),
        divide((triple * v.y) * v.y, s),
        Vec2::new(0.0, v.y),
    );
    let c = block(
        -Vec2::new(0.0, v.x),
        divide((triple * v.x) * v.y, s),
        Vec2::new(v.y, 0.0),
    );
    [a, b, c, a, b, c, -a, -b, -c]
}

/// `DCM2_midstar_axis_l_2nd_deriv(ng1, ng2, root, …, A)` (0x721190): the second derivatives of the axis of two lines.
/// The result is, in this order, ∂²b/∂θ1², ∂²d/∂θ1², ∂²b/∂o1∂θ1, ∂²b/∂θ2², ∂²d/∂θ2², ∂²b/∂o2∂θ2, ∂²b/∂θ1∂o2,
/// ∂²b/∂o1∂θ2, ∂²d/∂θ1∂θ2, and ∂²b/∂θ1∂θ2, for the base point b and the direction d of the axis. O(1).
///
/// The names are those of [`midstar_axis_l_deriv`], with f1 = q1 − r1 and f2 = q2 − r2. **Parallel lines** (`A > |k|`,
/// `comisd` with `ja`): −0.5·f1, −d1, −0.5·d1, −0.5·f2, 0, −0.5·d2, and four times 0. **Else**, with k² = k·k, k³ =
/// k·(k·k), and u as in [`midstar_axis_l_deriv`]: the derivatives of d are −0.25·u, the mixed derivatives of b with one
/// offset are (d2·c)/k², (d1·c)/k², (k·!d1 − d1·c)/k², and (−d1)/k², and the three others are the long forms of the
/// code. `!` is the turn (y, −x).
#[must_use]
pub fn midstar_axis_l_2nd_deriv(l1: &MidstarLine, l2: &MidstarLine, root: i32, angular: f64) -> [Vec2; 10] {
    let (q1, d1) = (l1.base, l1.direction);
    let (q2, d2) = (l2.base, l2.direction);
    let f1 = q1 - l1.reference;
    let f2 = q2 - l2.reference;
    let w = q1 - q2;
    let k = d1.cross(d2);
    if angular > k.abs() {
        return [
            f1 * -0.5,
            -d1,
            d1 * -0.5,
            f2 * -0.5,
            Vec2::ZERO,
            d2 * -0.5,
            Vec2::ZERO,
            Vec2::ZERO,
            Vec2::ZERO,
            Vec2::ZERO,
        ];
    }
    let k2 = k * k;
    let k3 = k * (k * k);
    let c = d1.dot(d2);
    let twice_c = c + c;
    let u = if root == 1 { d2 - d1 } else { d2 + d1 }.normalised();
    let turn = u * -0.25;
    let (p1, p2) = (perp(f1), perp(f2));
    let theta_1 = {
        let a = (p1 * -k).dot(d1);
        let b = (-p1).cross(d1);
        let e = k * (w.dot(d1) + b);
        let g = w.cross(d1) * c + e;
        divide(-d2 * (a * k + g * twice_c), k3)
    };
    let theta_2 = {
        let a = (p2 * k).dot(d2);
        let b = p2.cross(d2);
        let e = (b + w.dot(d2)) * k;
        let g = a * k - (e - w.cross(d2) * c) * twice_c;
        divide(-d1 * g, k3)
    };
    let mixed = {
        let a = p2.cross(d2) + w.dot(d2);
        let b = (a - p1.cross(d2)) * c;
        let e = (w.cross(d2) + p1.dot(d2)) * k;
        let g = k * ((-p2).cross(d2) - w.dot(d2));
        let h = w.cross(d2) * c + g;
        let side = divide(perp(d1) * h, k2);
        divide(d1 * (k * (b + e) + twice_c * h), k3) - side
    };
    [
        theta_1,
        turn,
        divide(d2 * c, k2),
        theta_2,
        turn,
        divide(d1 * c, k2),
        divide(perp(d1) * k - d1 * c, k2),
        divide(-d1, k2),
        turn,
        mixed,
    ]
}

/// The side of the blocks of `DCM2_midstar_row::write_2nd_derivatives` (0x708670): 7.
const BLOCK: usize = 7;

/// Write `value` at the row `i` and the column `j` of `m`. The original writes the index `i + j·n` of the data of the
/// matrix with the count n at +8. O(1).
fn put(m: &mut Matrix, i: usize, j: usize, value: f64) {
    *m.get_mut(i, j).expect("the entry is in the block") = value;
}

/// `DCM2_midstar_2nd_derivatives(ng1, ng2, ng3, root, B11, B22, B12, B13, B23)` (0x7225d0) after the axis: the five
/// blocks of 7 × 7 of the second derivatives of (p − b) × d, in this order. The axis and its first derivatives are
/// those of [`midstar_derivatives`], and `zero` and `angular` are 10ε and A of the manager globals. O(1).
///
/// With e = p − b, the first derivatives B and D of the base point and of the direction, and the second derivatives
/// of [`midstar_axis_p_2nd_deriv`] or [`midstar_axis_l_2nd_deriv`]:
///
/// - **Two points**: B11 and B22 get e × ∂²d + (−2·Bᵢ) × Dⱼ, B12 gets e × ∂²d, B13 gets D1x.y at (0, 0), −D1y.x at (1,
///   1), and D1y.y at (0, 1) and (1, 0). B23 is the negative of B13.
/// - **Two lines**: B11(1, 1) = (e × ∂²d/∂θ1² + ((−∂²b/∂θ1²) × d − (2·∂b/∂θ1) × ∂d/∂θ1)) / (L1·L1), B11(0, 1) = B11(1,
///   0) = ((−∂²b/∂o1∂θ1) × d − ∂b/∂o1 × ∂d/∂θ1) / L1, and the same for B22 with L2. B12(0, 1) = ((−∂²b/∂o1∂θ2) × d −
///   ∂b/∂o1 × ∂d/∂θ2) / L2, B12(1, 0) = ((−∂²b/∂θ1∂o2) × d − ∂b/∂o2 × ∂d/∂θ1) / L2 (also L2 in the original), and
///   B12(1, 1) = (e × ∂²d/∂θ1∂θ2 + (((−∂²b/∂θ1∂θ2) × d − ∂b/∂θ2 × ∂d/∂θ1) − ∂b/∂θ1 × ∂d/∂θ2)) / (L2·L1). B13(0, 1) =
///   (∂d/∂θ1).y / L1 and B13(1, 1) = −(∂d/∂θ1).x / L1. B23 gets the entries (1, 0) and (1, 1) of B13 before these
///   writes (0.0), then B23(0, 1) = (∂d/∂θ2).y / L2 and B23(1, 1) = −(∂d/∂θ2).x / L2.
///
/// The original writes these entries at the index `i + j·n` of the data, thus (0, 1) is the index n.
#[must_use]
pub fn midstar_2nd_derivatives(x: &MidstarInputs, ends: [MidstarEnd; 2], zero: f64, angular: f64) -> [Matrix; 5] {
    let mut m: [Matrix; 5] = core::array::from_fn(|_| Matrix::zeros(BLOCK, BLOCK));
    let d = x.direction;
    let e = x.centre - x.base;
    match ends {
        [MidstarEnd::Point(p1), MidstarEnd::Point(p2)] => {
            let ([b1x, b1y, b2x, b2y], [d1x, d1y, d2x, d2y]) = midstar_axis_p_deriv(p1, p2, zero);
            let s = midstar_axis_p_2nd_deriv(p1, p2, zero);
            let twice = |b: Vec2| b * -2.0;
            put(&mut m[0], 0, 0, e.cross(s[0]) + twice(b1x).cross(d1x));
            put(&mut m[0], 1, 1, e.cross(s[1]) + twice(b1y).cross(d1y));
            let mixed = e.cross(s[2]) + twice(b1x).cross(d1y);
            put(&mut m[0], 0, 1, mixed);
            put(&mut m[0], 1, 0, mixed);
            put(&mut m[1], 0, 0, e.cross(s[3]) + twice(b2x).cross(d2x));
            put(&mut m[1], 1, 1, e.cross(s[4]) + twice(b2y).cross(d2y));
            let mixed = e.cross(s[5]) + twice(b2x).cross(d2y);
            put(&mut m[1], 0, 1, mixed);
            put(&mut m[1], 1, 0, mixed);
            put(&mut m[2], 0, 0, e.cross(s[6]));
            put(&mut m[2], 1, 1, e.cross(s[7]));
            let mixed = e.cross(s[8]);
            put(&mut m[2], 0, 1, mixed);
            put(&mut m[2], 1, 0, mixed);
            let centre = [(0, 0, d1x.y), (1, 1, -d1y.x), (0, 1, d1y.y), (1, 0, d1y.y)];
            for (i, j, value) in centre {
                put(&mut m[3], i, j, value);
                put(&mut m[4], i, j, -value);
            }
        }
        [MidstarEnd::Line(l1), MidstarEnd::Line(l2)] => {
            let (a1, a2) = (x.records[0].angle_scale, x.records[1].angle_scale);
            let [b_o1, b_t1, d_t1, b_o2, b_t2, d_t2] = midstar_axis_l_deriv(&l1, &l2, x.root, angular);
            let [
                bb_t1,
                dd_t1,
                bb_o1t1,
                bb_t2,
                dd_t2,
                bb_o2t2,
                bb_t1o2,
                bb_o1t2,
                dd_t1t2,
                bb_t1t2,
            ] = midstar_axis_l_2nd_deriv(&l1, &l2, x.root, angular);
            let theta = (e.cross(dd_t1) + ((-bb_t1).cross(d) - (b_t1 * 2.0).cross(d_t1))) / (a1 * a1);
            put(&mut m[0], 1, 1, theta);
            let mixed = ((-bb_o1t1).cross(d) - b_o1.cross(d_t1)) / a1;
            put(&mut m[0], 0, 1, mixed);
            put(&mut m[0], 1, 0, mixed);
            let mixed = ((-bb_o2t2).cross(d) - b_o2.cross(d_t2)) / a2;
            put(&mut m[1], 0, 1, mixed);
            put(&mut m[1], 1, 0, mixed);
            let theta = (e.cross(dd_t2) + ((-bb_t2).cross(d) - (b_t2 * 2.0).cross(d_t2))) / (a2 * a2);
            put(&mut m[1], 1, 1, theta);
            put(&mut m[2], 0, 1, ((-bb_o1t2).cross(d) - b_o1.cross(d_t2)) / a2);
            put(&mut m[2], 1, 0, ((-bb_t1o2).cross(d) - b_o2.cross(d_t1)) / a2);
            let theta = (e.cross(dd_t1t2) + (((-bb_t1t2).cross(d) - b_t2.cross(d_t1)) - b_t1.cross(d_t2))) / (a2 * a1);
            put(&mut m[2], 1, 1, theta);
            put(&mut m[3], 0, 1, d_t1.y / a1);
            put(&mut m[3], 1, 1, -d_t1.x / a1);
            put(&mut m[4], 0, 1, d_t2.y / a2);
            put(&mut m[4], 1, 1, -d_t2.x / a2);
        }
        _ => panic!("DCM2_midstar_2nd_derivatives (0x7225d0) of a point and a line is not in the slice"),
    }
    m
}

/// The axis of a midstar row: `DCM2_make_midstar_axis(gact, goth, root, line)` (0x71fcc0), then slot 52
/// (`line_direction(true, true)`) and slot 51 (`line_base_point(true)`) of the new line, in this order. The result is
/// the direction and the base point. O(1).
fn midstar_axis(a1: &BondGeometry, a2: &BondGeometry, root: i32, view: &ViewContext) -> (Vec2, Vec2) {
    let axis = make_midstar_axis(a1, a2, root, view);
    let direction = axis.line_direction(view, true, true);
    (direction, axis.line_base_point(view))
}

impl<F: Application> System<F> {
    /// The star of a star d node of a midpoint (`DCM2_midpt_star`), or `None` for the other d nodes. O(1).
    #[must_use]
    pub fn midstar_star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let star = self.star_of_d(d)?;
        let data = self.g_nodes[star].star.as_ref()?;
        (data.kind == StarKind::Midpoint).then_some(star)
    }

    /// The d node of a midstar row (+72): the d node of its v record. O(1).
    fn midstar_row_d(row: &MatrixRow) -> Id<DNode> {
        row.d_node("DCM2_midstar_row (0xdee000)")
    }

    /// The ends of a midstar row: gact, goth, and the centre of the star. O(1).
    ///
    /// # Panics
    ///
    /// If the row is not a midstar row.
    #[must_use]
    pub fn midstar_row_geometries(&self, row: &MatrixRow) -> [Id<GNode>; 3] {
        let star = row.midstar.expect("a midstar row has its star");
        [self.gact_node(star), self.goth_node(star), self.star_third_node(star)]
    }

    /// `DCM2_midstar_row::write_residual(r)` (slot 304, 0x71ceb0): the first row number of the row gets (p − b) × d,
    /// with the value p of the centre (slot 169), and the base point b and the unit direction d of the axis of gact
    /// and goth (`midstar_axis`) with the root 1 of slot 301 of the d node. O(1).
    ///
    /// The original reads the geometries of the g nodes (+208), not of their records.
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 12997 and 38918 (the store at 0x71d013, with p, b,
    /// and d on the stack): each residual agrees in bits with the port while the geometries agree.
    ///
    /// # Panics
    ///
    /// For a row with no active row number, and for the panics of the axis.
    pub fn write_midstar_residual(&self, row: &MatrixRow, r: &mut [f64]) {
        let d = Self::midstar_row_d(row);
        let [gact, goth, centre] = self.midstar_row_geometries(row);
        let view = self.bond_globals().view;
        let root = self.midstar_dimension_data(d).root(1);
        let (direction, base) = midstar_axis(&self.bond_geometry(gact), &self.bond_geometry(goth), root, &view);
        let p = self.bond_geometry(centre).value(&view);
        let number = usize::try_from(row.numbers[0]).expect("the midstar row has an active row number");
        r[number] = (p - base).cross(direction);
    }

    /// The records and the values of a midstar row for its derivatives: the numeric geometries (`numeric_geom`) of
    /// gact, goth, and the centre, the axis of the geometries of the records with the root 1 of slot 301 of the d node,
    /// the value of the centre (slot 169), and the values of the two ends. The original reads the axis, then the value
    /// of the centre, then the ends: slot 169 of two points, or slot 51 of the two lines and then slot 52 of the two
    /// lines. O(n) in the records.
    ///
    /// # Panics
    ///
    /// For an end in a numerical set (`convert_to_set_derivatives` and `convert_to_set_2nd_derivatives`, the records
    /// of the types 7 to 10), for an end with no record, for ends that are not two points or two lines, and for the
    /// panics of the axis. `function` names the function of the original that reads the row.
    fn midstar_values<'a>(
        &self,
        s: &'a Subdiagram,
        row: &MatrixRow,
        function: &str,
    ) -> ([&'a NumericG; 3], MidstarInputs, [MidstarEnd; 2]) {
        let d = Self::midstar_row_d(row);
        let g = self.midstar_row_geometries(row);
        let records: [&NumericG; 3] =
            g.map(|x| Self::numeric_record(s, x).expect("each end of a midstar row has a record"));
        assert!(
            records
                .iter()
                .all(|r| !(7..=10).contains(&self.geometry(r.node).kind.0)),
            "the numerical sets of {function} come with task C.1eg"
        );
        let view = self.bond_globals().view;
        let root = self.midstar_dimension_data(d).root(1);
        let [b1, b2, b3] = g.map(|x| self.bond_geometry(x));
        let (direction, base) = midstar_axis(&b1, &b2, root, &view);
        let centre = b3.value(&view);
        let ends = match (b1.kind, b2.kind) {
            (GeometryKind::POINT, GeometryKind::POINT) => {
                [MidstarEnd::Point(b1.value(&view)), MidstarEnd::Point(b2.value(&view))]
            }
            (GeometryKind::LINE, GeometryKind::LINE) => {
                let bases = [b1.line_base_point(&view), b2.line_base_point(&view)];
                let directions = [
                    b1.line_direction(&view, true, true),
                    b2.line_direction(&view, true, true),
                ];
                [0, 1].map(|i| {
                    MidstarEnd::Line(MidstarLine {
                        base: bases[i],
                        direction: directions[i],
                        reference: records[i].reference,
                    })
                })
            }
            (k1, k2) => panic!("{function} of the types {} and {} is not in the slice", k1.0, k2.0),
        };
        let x = MidstarInputs {
            records: records.map(|r| self.numeric_geometry(r)),
            base,
            direction,
            centre,
            root,
        };
        (records, x, ends)
    }

    /// `DCM2_midstar_row::write_derivative(J, limits)` (slot 280, 0x70f5b0): [`midstar_derivatives`] of gact, goth,
    /// and the centre (`midstar_values`), then `write_derivative_terms` (0x708cb0) of the three, in this order,
    /// for the first row number. The original calls `zero_derivatives(L, A)` of the three numeric geometries two
    /// times: in this function and in `DCM2_midstar_derivatives`. O(n) in the records.
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 12997 and 38918 (the values of the three
    /// derivative vectors after the call 0x70f6cb): the values agree in bits with the port while the two geometries
    /// agree.
    ///
    /// # Panics
    ///
    /// For the panics of `midstar_values`: an end in a numerical set, an end with no record, and ends that are not two
    /// points or two lines.
    pub fn write_midstar_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let (records, x, ends) = self.midstar_values(s, row, "DCM2_midstar_row::write_derivative (0x70f5b0)");
        let res = &self.globals.resolutions;
        let derivatives = midstar_derivatives(&x, ends, [res.linear, res.angular, res.relative]);
        let number = usize::try_from(row.numbers[0]).expect("the midstar row has an active row number");
        for (record, derivative) in records.iter().zip(&derivatives) {
            self.write_derivative_terms(s, record, number, derivative, j, limits);
        }
    }

    /// `DCM2_midstar_row::write_2nd_derivatives(H, limits, k, &flag)` (slot 288, 0x708670): the five blocks of
    /// [`midstar_2nd_derivatives`] (B11, B22, B12, B13, and B23) of the values of `midstar_values`. The result
    /// is the six blocks of a star row: the block (g3, g3) has no rows, because the original writes no such block.
    /// O(n) in the records.
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 28987, 10399, 4044, 13685, 23714, and 23856 (the
    /// entries 0, 1, n, and n + 1 of the five blocks after the call 0x708832, 894 calls of two points): each entry
    /// agrees in bits. No measured model has a midpoint of two lines that reaches this function.
    ///
    /// # Panics
    ///
    /// For the panics of `midstar_values`: an end in a numerical set, an end with no record, and ends that are not two
    /// points or two lines.
    #[must_use]
    pub fn midstar_2nd_blocks(&self, s: &Subdiagram, row: &MatrixRow) -> [Matrix; 6] {
        let (_, x, ends) = self.midstar_values(s, row, "DCM2_midstar_row::write_2nd_derivatives (0x708670)");
        let res = &self.globals.resolutions;
        let [b11, b22, b12, b13, b23] = midstar_2nd_derivatives(&x, ends, res.relative, res.angular);
        [b11, b22, Matrix::zeros(0, 0), b12, b13, b23]
    }

    /// `DCM2_parameter_row::solved(r, tol1, tol2)` (slot 384 of a midstar row, 0x6cf4d0): `tol1 > |r|` for the first
    /// row number (`comisd` with `seta`, thus a NaN is not solved). O(1).
    #[must_use]
    pub fn midstar_row_solved(row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let number = usize::try_from(row.numbers[0]).expect("the midstar row has an active row number");
        tol1 > r[number].abs()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The axis of two points moves with the half of each point, and its direction turns against the change of the
    /// chord.
    #[test]
    fn the_axis_of_two_points_has_the_half_derivatives() {
        let (base, direction) = midstar_axis_p_deriv(Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), 1.0e-15);
        assert_eq!(base[0], Vec2::new(0.5, 0.0));
        assert_eq!(base[3], Vec2::new(0.0, 0.5));
        assert_eq!(direction[0], Vec2::ZERO);
        assert_eq!(direction[1], Vec2::new(-0.5, 0.0));
        assert_eq!(direction[3], Vec2::new(0.5, 0.0));
    }

    /// The second derivatives of the direction of the axis of two points agree with the differences of the first
    /// derivatives.
    #[test]
    fn the_second_derivatives_of_the_point_axis_are_the_differences_of_the_first() {
        let (p1, p2) = (Vec2::new(0.3, -0.2), Vec2::new(1.7, 0.9));
        let h = 1.0e-6;
        let s = midstar_axis_p_2nd_deriv(p1, p2, 1.0e-15);
        let direction = |p1: Vec2, p2: Vec2| midstar_axis_p_deriv(p1, p2, 1.0e-15).1;
        let close = |a: Vec2, b: Vec2| (a - b).length() < 1.0e-5;
        let dx = Vec2::new(h, 0.0);
        let dy = Vec2::new(0.0, h);
        let difference = |i: usize, plus: (Vec2, Vec2), minus: (Vec2, Vec2)| {
            divide(direction(plus.0, plus.1)[i] - direction(minus.0, minus.1)[i], 2.0 * h)
        };
        assert!(close(s[0], difference(0, (p1 + dx, p2), (p1 - dx, p2))));
        assert!(close(s[1], difference(1, (p1 + dy, p2), (p1 - dy, p2))));
        assert!(close(s[2], difference(0, (p1 + dy, p2), (p1 - dy, p2))));
        assert!(close(s[6], difference(0, (p1, p2 + dx), (p1, p2 - dx))));
    }

    /// The centre on the perpendicular bisector of two points has the residual 0, and its derivative is the normal of
    /// the axis.
    #[test]
    fn the_centre_derivative_is_the_turned_direction_of_the_axis() {
        let point = |x, y| NumericGeometry {
            value: crate::model::geometry::GeometryValue::Point {
                position: Vec2::new(x, y),
            },
            fixed_radius: false,
            reference: Vec2::ZERO,
            angle_scale: 1.0,
            reversed: false,
        };
        let x = MidstarInputs {
            records: [point(0.0, 0.0), point(2.0, 0.0), point(1.0, 3.0)],
            base: Vec2::new(1.0, 0.0),
            direction: Vec2::new(0.0, -1.0),
            centre: Vec2::new(1.0, 3.0),
            root: 1,
        };
        let ends = [MidstarEnd::Point(Vec2::ZERO), MidstarEnd::Point(Vec2::new(2.0, 0.0))];
        let out = midstar_derivatives(&x, ends, [1.0e-8, 1.0e-11, 1.0e-15]);
        assert_eq!(out[2].values[..2], [-1.0, 0.0]);
        assert_eq!(out[0].values[0], 0.5);
        assert_eq!(out[1].values[0], 0.5);
    }
}
