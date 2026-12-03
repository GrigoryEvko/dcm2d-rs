//! `DCM2_symmetry_row` (vtable 0xdea020, constructor 0x6da8a0): the star row of a symmetry star. `d_node_row`
//! (0xab1720) makes it for a star d node of the types 40 and 41 (refer to `System::make_star_row`).
//!
//! The row is a `DCM2_star_row` with the star at +72, as a `DCM2_pattern_row`. The relocations of the two vtables
//! (read in the library) give the same slots, except these:
//!
//! | Slot | `DCM2_symmetry_row` | `DCM2_pattern_row` |
//! |---|---|---|
//! | 280, `write_derivative` | 0x70abb0 | 0x70ae50 |
//! | 288, 296, the second derivatives | 0x705490, 0x7041e0 | 0x705a60, 0x704280 |
//! | 304, `write_residual` | 0x71a8c0 | 0x71aa20 |
//! | 384, `solved` | 0x6d4a00 | 0x6d1140 |
//! | 416, `type` | 0x6cee30 (7) | 0x6cee40 (8) |
//! | 568, `affected_by_regeneration` | 0x6cf2c0 (0) | 0x6d2010 |
//! | 592, `preferred_occ_row` | 0x6d4940 | 0x6cf240 (0) |
//!
//! The functions of this file read the ends gact (+528), goth (+536), and the axis (the end of the star d node
//! +544), the root of the dimension data of the SYMMETRIC d node (+560, slot 40 in `write_residual` and slot 170 in
//! `write_derivative`), and the star component (+552).
//!
//! # The measured rows (with `gdb`, the generated CAD models)
//!
//! The census of the stops of the types 40 and 41 (204 models) gives only points and lines with a line axis: two
//! points with the component 3 (148 models, the equations 0 and 1) or 2 (5), and two lines with the component 3
//! (20, the equations 2 and 3), 2 (26), or 1 (5).
//!
//! - Seed 17222 (two points, the component 3): the first residuals are 0xbf792be463913400 (the equation 0) and
//!   0xbf7b47d8d42f55be (the equation 1, normalised, because the constructor writes 1 into +369). The 304 residuals
//!   and derivative vectors of the run (each value and each step limit) agree in bits.
//! - Seed 14017 (two lines and two points): the first 541 values agree in bits, the equations 2 and 3 included. The
//!   residual 542 reads a line that the jiggle (`jiggle_and_restart`) moved to a different offset, with the same
//!   increments (an open item of the canonical modify or of the restore).

use core::f64::consts::{PI, TAU};

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::process::MatrixRow;
use super::singular_tangent_row::norm_diff_derivatives;
use super::subdiagram::Subdiagram;
use crate::branch::{jb, jbe};
use crate::measure::derivative::{COMPONENTS, GeometryDerivatives};
use crate::measure::dimension_points::gm_projected_point;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::options::keys::X2D_BEHAVIOUR;
use crate::system::System;
use crate::system::nodes::GNode;
use crate::system::star::StarKind;

/// `symmetry_equation(g, component, k)` (0x3d2840): the equation of the row k of a symmetry row, with the type
/// (+24) of gact and the star component (+552). The result −1 is no equation. O(1).
///
/// - A point or a circle (the types 0, 2, and 12): the component 2 gives 1, the component 3 gives k, the component
///   1 gives 0.
/// - A line (type 1): the component 2 gives 2, the component 3 gives k + 2, the component 1 gives 3.
/// - The types 3 to 6: the component 2 gives 4, the component 3 gives k (4 for k = 2), the component 1 gives k.
#[must_use]
pub const fn symmetry_equation(kind: i32, component: i32, k: i32) -> i32 {
    match kind {
        0 | 2 | 12 => match component {
            2 => 1,
            3 => k,
            1 => 0,
            _ => -1,
        },
        1 => match component {
            2 => 2,
            3 => k + 2,
            1 => 3,
            _ => -1,
        },
        3..=6 => match component {
            2 => 4,
            3 if k == 2 => 4,
            3 | 1 => k,
            _ => -1,
        },
        _ => -1,
    }
}

/// `DCM2_derivatives::dm_symmetry_angle(g, component, k, flag)` (0x3d6620): `true` if the row k of a symmetry row
/// is an angle, with the type (+24) of gact and the byte +369 of the subdiagram (`flag`). O(1).
///
/// LABEL_9 gives `true` for k = 2 and k = 4 (`((k − 2) & ~2) == 0`), `flag` for k = 1, and `false` for the other k.
/// A line adds 2 to k before LABEL_9.
#[must_use]
pub const fn dm_symmetry_angle(kind: i32, component: i32, k: i32, flag: bool) -> bool {
    const fn label_9(k: i32, flag: bool) -> bool {
        if k.wrapping_sub(2) & !2 == 0 {
            true
        } else {
            k == 1 && flag
        }
    }
    match kind {
        0 | 2 | 12 => match component {
            2 => flag,
            3 => label_9(k, flag),
            _ => false,
        },
        1 => match component {
            2 => true,
            3 => label_9(k + 2, flag),
            _ => false,
        },
        3..=6 => match component {
            2 => true,
            3 if k == 2 => true,
            3 | 1 => label_9(k, flag),
            _ => false,
        },
        _ => false,
    }
}

/// The values of one end of a symmetry row in the present view. A point and a circle give the value (slot 169,
/// `value(true)`). A line gives the base point (slot 51, `line_base_point(true)`) and the direction (slot 52,
/// `line_direction(true, true)`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SymmetryEnd {
    /// Slot 169 of a point or a circle, or the base point (slot 51) of a line
    pub point: Vec2,
    /// The direction (slot 52) of a line, or (0, 0)
    pub direction: Vec2,
}

/// The inputs of `dm_symmetry_residual` and `dm_symmetry_derivatives` that do not change with the row k.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SymmetryInputs {
    /// gact and goth
    pub ends: [SymmetryEnd; 2],
    /// The axis: a line
    pub axis: SymmetryEnd,
    /// `2·(root(1) ≠ 2) − 1` of the dimension data of the SYMMETRIC d node
    pub sign: i32,
    /// The angle scale S/(2π): `*(*derivatives + 8)`
    pub scale: f64,
}

/// `DCM2_derivatives::dm_symmetry_residual(g1, g2, axis, data, centre, component, k, flag)` (0x3d6040) for the
/// equations 0 to 3. `projected` is `DCM2_gm_projected_point(centre, axis)` of the centre of the box (+288), which
/// only the equation 3 reads. `accuracy` is the linear accuracy of the g2 globals of g1 (+88). O(1).
///
/// With the unit direction d of the axis, n = (d.y, −d.x), and the base point q of the axis:
///
/// - 0: `(p1 + p2) % n − (2·q) * d`.
/// - 1: with the flag, `(normalise(p1 − p2) % d) · S` if `|p1 − p2| ≥ accuracy` (`jnb`, thus 0.0 for a NaN), else
///   0.0. Without the flag, `(p1 − p2) % d`.
/// - 2: `a = atan2(d * e2, d % e2) + atan2(d * e1, d % e1)`. With the sign −1, π goes away from a (−π for
///   `jb a, 0`). Then a goes into (−π, π] with 2π (two `comisd` with `jbe`), and the result is a · S.
/// - 3: with the projected point m, `sign · ((m − q2) * e2) + (m − q1) * e1`.
/// - The other equations give 0.0.
///
/// `%` is the dot product and `*` is the cross product of `D3U_vec2`.
///
/// # Panics
///
/// For the equation 4 (the types 3 to 6, task B.4).
#[must_use]
pub fn dm_symmetry_residual(x: &SymmetryInputs, equation: i32, projected: Vec2, flag: bool, accuracy: f64) -> f64 {
    let d = x.axis.direction;
    let n = Vec2::new(d.y, -d.x);
    let [g1, g2] = x.ends;
    match equation {
        0 => {
            let sum = (g1.point + g2.point).dot(n);
            sum - (x.axis.point * 2.0).cross(d)
        }
        1 => {
            let v = g1.point - g2.point;
            if !flag {
                return v.dot(d);
            }
            if v.length() >= accuracy {
                v.normalised().dot(d) * x.scale
            } else {
                0.0
            }
        }
        2 => {
            let first = maths::atan2(d.cross(g1.direction), d.dot(g1.direction));
            let mut a = maths::atan2(d.cross(g2.direction), d.dot(g2.direction)) + first;
            if x.sign == -1 {
                a -= if jb(a, 0.0) { -PI } else { PI };
            }
            if !jbe(a, PI) {
                a -= TAU;
            }
            if !jbe(-PI, a) {
                a += TAU;
            }
            a * x.scale
        }
        3 => {
            let first = (projected - g1.point).cross(g1.direction);
            f64::from(x.sign) * (projected - g2.point).cross(g2.direction) + first
        }
        4 => panic!("the equation 4 of dm_symmetry_residual (0x3d6040, the types 3 to 6) comes with task B.4"),
        _ => 0.0,
    }
}

/// The fields of a numeric geometry that `dm_symmetry_derivatives` reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SymmetryRecord {
    /// The type of the geometry (+24), for `zero_derivatives`
    pub kind: i32,
    /// The reference point (+8)
    pub reference: Vec2,
    /// The angle scale L (+40)
    pub angle_scale: f64,
    /// The byte +120
    pub reversed: bool,
}

/// `DCM2_derivatives::dm_symmetry_derivatives(ng1, ng2, ng3, g1, g2, axis, data, component, k, flag)` (0x3d4590)
/// for the equations 0 to 3: the derivatives of gact, goth, and the axis, in this order. `records` are the numeric
/// geometries of the three. `limits` are (L, A, 10ε) of the manager globals of g1 (+88, +96, +104). O(1).
///
/// The function starts with `zero_derivatives(L, A)` of the three. With the unit direction d of the axis, n = (d.y,
/// −d.x), and the angle scales L1, L2, and L3:
///
/// - 0: g1 and g2 get n. The axis gets 2.0 (−2.0 with its byte +120) and `((p1 + p2) − 2·r3) % d` with its reference
///   point r3.
/// - 1: without the flag, g1 gets d, g2 gets −d, and the axis gets `(−(p1 − p2)) * d` for its angle. With the flag,
///   `norm_diff_derivatives(p1, p2, 10ε)` gives a, b, c, and e: g1 gets `(a % d · S, b % d · S)`, g2 gets `(c % d · S,
///   e % d · S)`, and the axis gets `(−normalise(p1 − p2)) % n · S`.
/// - 2: g1 gets S/L1 for its angle, g2 gets S/L2, and the axis gets −2.0·S. The step limit of each angle becomes
///   2π·L.
/// - 3: r is the reference point of the axis record (the last of the three), and m its projection onto the axis.
///   g1 gets 1.0 (−1.0 with its byte +120) and `((m − r) % e1) / L1`. g2 gets the sign (−sign with its byte +120) and
///   `((sign·(m − r)) % e2) / L2`. With w = e1 + sign·e2, the axis gets `(−w) % d` (the negative with its byte +120)
///   and `(w * d) · ((m − r) * d)`.
///
/// Last (LABEL_27), the angle derivative of the axis is divided by L3.
///
/// # Panics
///
/// For the equation 4 (the types 3 to 6, task B.4).
#[must_use]
pub fn dm_symmetry_derivatives(
    x: &SymmetryInputs,
    records: [SymmetryRecord; 3],
    equation: i32,
    projected: Vec2,
    flag: bool,
    limits: [f64; 3],
) -> [GeometryDerivatives; 3] {
    let [linear, angular, zero] = limits;
    let limit = linear / angular;
    let mut out = records.map(|r| {
        let mut step_limits = [limit; COMPONENTS];
        // `zero_derivatives` (0x74f260): the step limit of the rotation of a line (1) and of an ellipse (2) is π/8·L.
        match r.kind {
            1 => step_limits[1] = core::f64::consts::FRAC_PI_8 * r.angle_scale,
            3 => step_limits[2] = core::f64::consts::FRAC_PI_8 * r.angle_scale,
            _ => {}
        }
        GeometryDerivatives {
            values: [0.0; COMPONENTS],
            step_limits,
        }
    });
    let d = x.axis.direction;
    let n = Vec2::new(d.y, -d.x);
    let [g1, g2] = x.ends;
    let [l1, l2, l3] = records.map(|r| r.angle_scale);
    match equation {
        0 => {
            out[0].values[..2].copy_from_slice(&[n.x, n.y]);
            out[1].values[..2].copy_from_slice(&[n.x, n.y]);
            out[2].values[0] = 2.0;
            let twice = records[2].reference * 2.0;
            out[2].values[1] = ((g1.point + g2.point) - twice).dot(d);
            if records[2].reversed {
                out[2].values[0] = -2.0;
            }
        }
        1 => {
            let [a, b, c, e] = norm_diff_derivatives(g1.point, g2.point, zero);
            let v = g1.point - g2.point;
            if flag {
                out[0].values[0] = a.dot(d) * x.scale;
                out[0].values[1] = b.dot(d) * x.scale;
                out[1].values[0] = c.dot(d) * x.scale;
                out[1].values[1] = e.dot(d) * x.scale;
                out[2].values[1] = (-v.normalised()).dot(n) * x.scale;
            } else {
                out[0].values[..2].copy_from_slice(&[d.x, d.y]);
                out[1].values[..2].copy_from_slice(&[-d.x, -d.y]);
                out[2].values[1] = (-v).cross(d);
            }
        }
        2 => {
            out[0].values[1] = x.scale / l1;
            out[0].step_limits[1] = TAU * l1;
            out[1].values[1] = x.scale / l2;
            out[1].step_limits[1] = TAU * l2;
            out[2].values[1] = -2.0 * x.scale;
            out[2].step_limits[1] = TAU * l3;
        }
        3 => {
            let sign = f64::from(x.sign);
            let r = records[2].reference;
            let offset = projected - r;
            out[0].values[0] = 1.0;
            out[0].values[1] = offset.dot(g1.direction) / l1;
            if records[0].reversed {
                out[0].values[0] = -1.0;
            }
            out[1].values[0] = sign;
            out[1].values[1] = (offset * sign).dot(g2.direction) / l2;
            if records[1].reversed {
                out[1].values[0] = -sign;
            }
            out[2].values[0] = (-(g1.direction + g2.direction * sign)).dot(d);
            let across = offset.cross(d);
            out[2].values[1] = (g1.direction + g2.direction * sign).cross(d) * across;
            if records[2].reversed {
                out[2].values[0] = -out[2].values[0];
            }
        }
        4 => panic!("the equation 4 of dm_symmetry_derivatives (0x3d4590, the types 3 to 6) comes with task B.4"),
        _ => {}
    }
    out[2].values[1] /= l3;
    out
}

impl<F: Application> System<F> {
    /// `true` if `star` is a symmetry star (`DCM2_symmetry_star`). O(1).
    #[must_use]
    pub fn is_symmetry_star(&self, star: Id<GNode>) -> bool {
        self.g_nodes[star]
            .star
            .as_ref()
            .is_some_and(|data| data.kind == StarKind::Symmetry)
    }

    /// The values of a symmetry row in the present view, the type of gact, and the star component. O(1).
    ///
    /// # Panics
    ///
    /// For an axis that is not a line, and for ends that are not points, lines, or circles (the equation 4, task B.4).
    pub(super) fn symmetry_row_values(&self, star: Id<GNode>) -> (SymmetryInputs, [Id<GNode>; 3], i32, i32) {
        let g = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
        let view = self.bond_globals().view;
        assert!(
            self.geometry(g[2]).kind == GeometryKind::LINE,
            "a symmetry row (0xdea020) with an axis of the type {} comes with task B.4",
            self.geometry(g[2]).kind.0
        );
        let end = |x: Id<GNode>| {
            let geometry = self.bond_geometry(x);
            match geometry.kind {
                GeometryKind::LINE => SymmetryEnd {
                    point: geometry.line_base_point(&view),
                    direction: geometry.line_direction(&view, true, true),
                },
                GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => SymmetryEnd {
                    point: geometry.value(&view),
                    direction: Vec2::ZERO,
                },
                kind => panic!("a symmetry row (0xdea020) of the type {} comes with task B.4", kind.0),
            }
        };
        let origin = self.star_data_of(star).origin;
        let root = self.d_nodes[origin].data.root(1);
        let component = self.g_nodes[star]
            .rigid_star
            .expect("a symmetry star is a rigid star")
            .component;
        let inputs = SymmetryInputs {
            ends: [end(g[0]), end(g[1])],
            axis: end(g[2]),
            sign: 2 * i32::from(root != 2) - 1,
            scale: 0.0,
        };
        (inputs, g, self.geometry(g[0]).kind.0, component)
    }

    /// The nodes gact, goth, and the axis of a symmetry row, the type of gact, the star component, and the sign of
    /// [`SymmetryInputs`], with no read of a geometry. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::symmetry_row_values`].
    fn symmetry_row_header(&self, star: Id<GNode>) -> ([Id<GNode>; 3], i32, i32, i32) {
        let g = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
        assert!(
            self.geometry(g[2]).kind == GeometryKind::LINE,
            "a symmetry row (0xdea020) with an axis of the type {} comes with task B.4",
            self.geometry(g[2]).kind.0
        );
        for &x in &g[..2] {
            let kind = self.geometry(x).kind;
            assert!(
                matches!(
                    kind,
                    GeometryKind::LINE | GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
                ),
                "a symmetry row (0xdea020) of the type {} comes with task B.4",
                kind.0
            );
        }
        let origin = self.star_data_of(star).origin;
        let root = self.d_nodes[origin].data.root(1);
        let component = self.g_nodes[star]
            .rigid_star
            .expect("a symmetry star is a rigid star")
            .component;
        (g, self.geometry(g[0]).kind.0, component, 2 * i32::from(root != 2) - 1)
    }

    /// The reads of the geometries of one row of a symmetry row, in the sequence of the original, and the projected
    /// point of `centre` onto the axis (only for the equation 3). The fields that the equation does not read stay
    /// (0, 0). O(1).
    ///
    /// The sequence is important for a line with no cache, because each read calls the application. Each row first
    /// reads the direction of the axis (slot 52, `line_direction(true, true)`). Then:
    ///
    /// - `dm_symmetry_residual` (0x3d6040, `residual`): the base point of the axis (slot 51). The equation 0 reads the
    ///   values (slot 169) of goth and then of gact, the equation 1 of gact and then of goth, the equation 2 the
    ///   directions of gact and goth, and the equation 3 `DCM2_gm_projected_point(centre, axis)`, the directions of
    ///   gact and goth, and then their base points.
    /// - `dm_symmetry_derivatives` (0x3d4590): the equation 0 reads the values of goth and then of gact, the equation
    ///   1 of gact and then of goth, the equation 2 nothing, and the equation 3 `DCM2_gm_projected_point(centre,
    ///   axis)` and the directions of gact and goth.
    fn symmetry_row_reads(
        &self,
        g: [Id<GNode>; 3],
        sign: i32,
        equation: i32,
        residual: bool,
        centre: Vec2,
    ) -> (SymmetryInputs, Vec2) {
        let view = self.bond_globals().view;
        let value = |x: Id<GNode>| self.bond_geometry(x).value(&view);
        let direction = |x: Id<GNode>| self.bond_geometry(x).line_direction(&view, true, true);
        let base = |x: Id<GNode>| self.bond_geometry(x).line_base_point(&view);
        let zero = SymmetryEnd {
            point: Vec2::ZERO,
            direction: Vec2::ZERO,
        };
        let mut x = SymmetryInputs {
            ends: [zero; 2],
            axis: zero,
            sign,
            scale: 0.0,
        };
        x.axis.direction = direction(g[2]);
        if residual {
            x.axis.point = base(g[2]);
        }
        let mut projected = Vec2::ZERO;
        match equation {
            0 => {
                x.ends[1].point = value(g[1]);
                x.ends[0].point = value(g[0]);
            }
            1 => {
                x.ends[0].point = value(g[0]);
                x.ends[1].point = value(g[1]);
            }
            2 if residual => {
                x.ends[0].direction = direction(g[0]);
                x.ends[1].direction = direction(g[1]);
            }
            3 => {
                projected = self.symmetry_projected(g[2], centre);
                x.ends[0].direction = direction(g[0]);
                x.ends[1].direction = direction(g[1]);
                if residual {
                    x.ends[0].point = base(g[0]);
                    x.ends[1].point = base(g[1]);
                }
            }
            _ => {}
        }
        (x, projected)
    }

    /// The projected point of the centre `p` onto the axis of a symmetry row: `DCM2_gm_projected_point` (0x5c4bb0).
    pub(super) fn symmetry_projected(&self, axis: Id<GNode>, p: Vec2) -> Vec2 {
        let view = self.bond_globals().view;
        gm_projected_point(p, &self.bond_geometry(axis), &view).0
    }

    /// `DCM2_symmetry_row::write_residual(r)` (slot 304, 0x71a8c0): for each row k with a row number of 0 or more,
    /// [`dm_symmetry_residual`] of the equation [`symmetry_equation`], with the centre of the box (+288) and the byte
    /// +369 of the subdiagram. O(k) in the rows.
    ///
    /// # Panics
    ///
    /// For the panics of the values and of the residual.
    pub fn write_symmetry_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let star = row.pattern.expect("a star row has its star");
        let (g, kind, component, sign) = self.symmetry_row_header(star);
        let centre = s.size.expect("estimate_size runs before the residuals").centre;
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let equation = symmetry_equation(kind, component, i32::try_from(k).unwrap_or(i32::MAX));
            let (mut x, projected) = self.symmetry_row_reads(g, sign, equation, true, centre);
            x.scale = s.scales.scales[0];
            r[number] = dm_symmetry_residual(&x, equation, projected, s.flag_369, self.globals.linear_accuracy);
        }
    }

    /// `DCM2_symmetry_row::write_derivative(J, limits)` (slot 280, 0x70abb0): for each row k with a row number of 0
    /// or more, [`dm_symmetry_derivatives`], then `write_derivative_terms` (0x708cb0) of gact, goth, and the axis, in
    /// this order. O(k) in the rows.
    ///
    /// # Panics
    ///
    /// For an end in a numerical set (`convert_to_set_derivatives`, the records of the types 7 to 10), for an end
    /// with no record, and for the panics of the values and of the derivatives.
    pub fn write_symmetry_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let star = row.pattern.expect("a star row has its star");
        let (g, kind, component, sign) = self.symmetry_row_header(star);
        let records = g.map(|g| Self::numeric_record(s, g).expect("each end of a symmetry row has a record"));
        assert!(
            records
                .iter()
                .all(|r| !(7..=10).contains(&self.geometry(r.node).kind.0)),
            "convert_to_set_derivatives of DCM2_symmetry_row::write_derivative (0x70abb0) comes with task B.4"
        );
        let fields = records.map(|r| SymmetryRecord {
            kind: self.geometry(r.node).kind.0,
            reference: r.reference,
            angle_scale: r.angle_scale,
            reversed: r.reversed,
        });
        let res = &self.globals.resolutions;
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let equation = symmetry_equation(kind, component, i32::try_from(k).unwrap_or(i32::MAX));
            let (mut x, projected) = self.symmetry_row_reads(g, sign, equation, false, fields[2].reference);
            x.scale = s.scales.scales[0];
            let derivatives = dm_symmetry_derivatives(
                &x,
                fields,
                equation,
                projected,
                s.flag_369,
                [res.linear, res.angular, res.relative],
            );
            for (record, d) in records.iter().zip(&derivatives) {
                self.write_derivative_terms(s, record, number, d, j, limits);
            }
        }
    }

    /// `DCM2_symmetry_row::solved(r, tol1, tol2)` (slot 384, 0x6d4a00): each row k with a row number of 0 or more
    /// must have `|r| ≤ tol`, with `tol2` for an angle ([`dm_symmetry_angle`]) and `tol1` for the other rows. The
    /// compare is `comisd` with `ja`, thus a NaN is solved. O(k) in the rows.
    #[must_use]
    pub fn symmetry_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        let star = row.pattern.expect("a star row has its star");
        let component = self.g_nodes[star]
            .rigid_star
            .expect("a symmetry star is a rigid star")
            .component;
        let kind = self.geometry(self.gact_node(star)).kind.0;
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let angle = dm_symmetry_angle(kind, component, i32::try_from(k).unwrap_or(i32::MAX), s.flag_369);
            let tol = if angle { tol2 } else { tol1 };
            if r[number].abs() > tol {
                return false;
            }
        }
        true
    }

    /// `DCM2_symmetry_row::preferred_occ_row()` (slot 592, 0x6d4940): option 1038100 (`FX2D_BEHAVIOUR`), or slot 208
    /// of the object +3280 of the partition (none in the port), and gact is a point (type 0), and the star component
    /// is not 3. A pattern row gives `false` (0x6cf240). O(1).
    #[must_use]
    pub fn star_row_preferred_occ_row(&self, row: &MatrixRow) -> bool {
        let Some(star) = row.pattern.filter(|&star| self.is_symmetry_star(star)) else {
            return false;
        };
        let component = self.g_nodes[star]
            .rigid_star
            .expect("a symmetry star is a rigid star")
            .component;
        self.globals.options.flag(X2D_BEHAVIOUR)
            && self.geometry(self.gact_node(star)).kind == GeometryKind::POINT
            && component != 3
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The equations of the rows: a point gives k, and a line gives k + 2, for the component 3.
    #[test]
    fn the_equations_and_the_angles_follow_the_components() {
        assert_eq!([0, 1].map(|k| symmetry_equation(0, 3, k)), [0, 1]);
        assert_eq!([0, 1].map(|k| symmetry_equation(1, 3, k)), [2, 3]);
        assert_eq!(
            (
                symmetry_equation(0, 2, 0),
                symmetry_equation(1, 2, 0),
                symmetry_equation(1, 1, 0)
            ),
            (1, 2, 3)
        );
        assert_eq!([0, 1].map(|k| dm_symmetry_angle(0, 3, k, true)), [false, true]);
        assert_eq!([0, 1].map(|k| dm_symmetry_angle(0, 3, k, false)), [false, false]);
        assert_eq!([0, 1].map(|k| dm_symmetry_angle(1, 3, k, false)), [true, false]);
        assert!(dm_symmetry_angle(1, 2, 0, false) && !dm_symmetry_angle(1, 1, 0, true));
    }

    /// Two points symmetric about the x axis give the residuals 0 for the two equations.
    #[test]
    fn two_mirrored_points_give_no_residual() {
        let point = |x, y| SymmetryEnd {
            point: Vec2::new(x, y),
            direction: Vec2::ZERO,
        };
        let x = SymmetryInputs {
            ends: [point(1.0, 2.0), point(1.0, -2.0)],
            axis: SymmetryEnd {
                point: Vec2::new(5.0, 0.0),
                direction: Vec2::new(1.0, 0.0),
            },
            sign: 1,
            scale: 1.0,
        };
        assert_eq!(dm_symmetry_residual(&x, 0, Vec2::ZERO, false, 1e-8), 0.0);
        assert_eq!(dm_symmetry_residual(&x, 1, Vec2::ZERO, false, 1e-8), 0.0);
    }
}
