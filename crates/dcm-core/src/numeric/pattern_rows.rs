//! The numeric solve of a linear pattern (task B.4, part u, with task N.3): the records of a pattern node and of its
//! pattern star in a subdiagram, and the rows of a PATTERNED (16) d node and of its PATTERN_VALUE (27) r node.
//!
//! # The measured subdiagram of `p4_linear_pattern_numeric` (step 14, with `gdb`)
//!
//! The members are the pattern node (type 16, 2 freedoms), the pattern star (type 15, 0 freedoms), and the point 3.
//! The fixed neighbours are the point 2 and the line 1. The v records are, in this order: the first star d node
//! (type 42), the internal PARALLEL of the pattern node and the line 1 (type 4), the step r node (type 27), and the
//! two other star d nodes.
//!
//! | Pass | n, m | the pattern node: columns, owners, fixed types | rows (row numbers) |
//! |---|---|---|---|
//! | `process_for_resolve(0)` | 4, 4 | 0 1, itself and the line 1, 0 0 | pattern (0 1), PARALLEL (2), radius (3) |
//! | `process_for_compute` | 3, 3 | 0 −4, itself and the line 1, 0 1 | pattern (0 1), radius (2) |
//!
//! The pattern node gets the centre of the box as its reference point and the angle scale S/(2π) (for S = 3.25,
//! 0x3fe08d575933f2ea), as a line. The pattern star keeps the reference (0, 0) and the angle scale 1.0.
//!
//! The two solves of the scenario (steps 14 and 22) agree with the original in bits: the 17 increments at the entry
//! of `modify_geometries` (0x761600), the value +256 of each `process_for_compute`, and the full log of the oracle.

use core::f64::consts::{FRAC_PI_8, TAU};

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::process::MatrixRow;
use super::singular_tangent_row::norm_diff_derivatives;
use super::subdiagram::{NumericG, Subdiagram};
use crate::measure::derivative::{COMPONENTS, GeometryDerivatives};
use crate::measure::residual::{
    RowTarget, d_node_effective_value, dm_residual, effective_type, r_node_residual, row_residual,
};
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{DNode, GNode, RNode, VNode};

/// The values that the residual and the derivatives of a pattern row read.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) struct PatternRowValues {
    /// gact, goth, and the pattern node (the ends of the star d nodes +528, +536, and +544)
    pub(super) g: [Id<GNode>; 3],
    /// The positions of gact and goth (slot 169, `value(true)`)
    pub(super) p: [Vec2; 2],
    /// The unit direction of the pattern (slot 94, `pattern_direction(true, true)`)
    pub(super) direction: Vec2,
    /// The value of the pattern (slot 86, `pattern_value(true)`)
    value: f64,
    /// The multiplier of the dimension data of the PATTERNED d node (slot 23, `pattern_multiplier`)
    multiplier: i32,
    /// The star component (+552 of the star)
    pub(super) component: i32,
    /// The alias of gact (slot 3 of its geometry)
    pub(super) alias: i32,
}

/// The effective types from 40 that give 1 at once in path A of `component_constrained` (0xab5fc0): the mask
/// 0x20004108180 of the type minus 40, thus the types 47, 48, 54, 60, and 81.
const STAR_CONSTRAINING_FROM_40: u64 = 0x200_0410_8180;

/// The effective types from 40 that go to the test of the angular geometry in path A of `component_constrained`
/// (0xab5fc0): the mask 0x3000007 of the type minus 40, thus the types 40, 41, 42, 64, and 65.
const STAR_ANGULAR_FROM_40: u64 = 0x300_0007;

/// The type of the three star d nodes of a pattern star (`DCM2_pattern_d_node`).
const PATTERN_STAR_D: i32 = 42;

/// The type of the step r node of a pattern (`DCM_PATTERN_VALUE`).
const PATTERN_VALUE: i32 = 27;

/// `CSWTCH_789` (0xb8f9d8, measured with `gdb`): the four bytes of the table of `dm_lpattern_angle` (0x3d81c0).
const LPATTERN_ANGLE_TABLE: [bool; 4] = [true, false, true, true];

/// `lpattern_equation(g, component, k)` (0x3d24c0): the equation of the row k of a linear pattern row. `alias` is
/// slot 3 (`alias`) of the first end (gact), `component` is the star component (+552 of the star). The result −1
/// is no equation. O(1).
///
/// - A point or a circle (the aliases 0, 2, and 12): the component 2 gives 1, the component 3 gives k, the
///   component 1 gives 0.
/// - A line (alias 1): the component 2 gives 3, the component 3 gives k + 2, the component 1 gives 2.
/// - An ellipse or a curve (alias 3): the component 2 gives 4, the component 3 gives k (4 for k = 2), the
///   component 1 gives k.
#[must_use]
pub const fn lpattern_equation(alias: i32, component: i32, k: i32) -> i32 {
    match alias {
        0 | 2 | 12 => match component {
            2 => 1,
            3 => k,
            1 => 0,
            _ => -1,
        },
        1 => match component {
            2 => 3,
            3 => k + 2,
            1 => 2,
            _ => -1,
        },
        3 => match component {
            2 => 4,
            3 if k == 2 => 4,
            3 | 1 => k,
            _ => -1,
        },
        _ => -1,
    }
}

/// `DCM2_derivatives::dm_lpattern_angle(g, component, k)` (0x3d81c0): `true` if the row k of a linear pattern row is
/// an angle, with the alias of the first end (gact). An index i outside 0 to 3 (an unsigned compare) gives `false`.
/// O(1).
#[must_use]
pub const fn dm_lpattern_angle(alias: i32, component: i32, k: i32) -> bool {
    const fn entry(i: i32) -> bool {
        if i >= 0 && i <= 3 {
            LPATTERN_ANGLE_TABLE[i as usize]
        } else {
            false
        }
    }
    match alias {
        0 | 2 | 12 => match component {
            2 => LPATTERN_ANGLE_TABLE[0],
            3 => entry(k - 1),
            _ => false,
        },
        1 => match component {
            2 => LPATTERN_ANGLE_TABLE[2],
            3 => entry(k + 1),
            1 => LPATTERN_ANGLE_TABLE[1],
            _ => false,
        },
        3 => match component {
            2 => LPATTERN_ANGLE_TABLE[3],
            3 if k == 2 => LPATTERN_ANGLE_TABLE[3],
            3 | 1 => entry(k - 1),
            _ => false,
        },
        _ => false,
    }
}

/// The equations 0 and 1 of `DCM2_derivatives::dm_lpattern_residual(g1, g2, pattern, data, centre, component, k)`
/// (0x3d7e40) for two points: g1 at `p1` (gact) and g2 at `p2` (goth), the unit direction `d` of the pattern (slot
/// 94, `pattern_direction(true, true)`), the value v of the pattern (slot 86, `pattern_value(true)`), the multiplier m
/// of the dimension data (slot 23), and the angle scale S/(2π) (`*(*derivatives + 8)`). O(1).
///
/// - The equation 0: `((p2 − p1) % d) − (m · v)`, with m converted to a double.
/// - The equation 1: `(normalise(p1 − p2) * d) · S/(2π)`.
///
/// # Panics
///
/// For the equations 2 (two lines) and 4 (an ellipse or a curve), and for the other equations, which give 0.0 in
/// the original and have no row in the slice.
#[must_use]
pub fn lpattern_point_residual(
    p1: Vec2,
    p2: Vec2,
    d: Vec2,
    value: f64,
    multiplier: i32,
    equation: i32,
    scale: f64,
) -> f64 {
    match equation {
        0 => (p2 - p1).dot(d) - f64::from(multiplier) * value,
        1 => (p1 - p2).normalised().cross(d) * scale,
        other => panic!("the equation {other} of dm_lpattern_residual (0x3d7e40) comes with task B.4 (part u)"),
    }
}

/// The equations 0 and 1 of `DCM2_derivatives::dm_lpattern_derivatives(ng1, ng2, ng3, g1, g2, pattern, data,
/// component, k, flag)` (0x3d66a0) for two points with no parametric: the derivatives of g1 (gact), g2 (goth), and
/// the pattern, in this order. O(1).
///
/// The function starts with `zero_derivatives(L, A)` of each numeric geometry (0x74f260): each step limit is L/A, and
/// the angle component 1 of the pattern gets π/8 · L_p with the angle scale L_p of the pattern (+40). With the unit
/// direction d of the pattern and n = (d.y, −d.x):
///
/// - The equation 0: g1 gets (−d.x, −d.y), g2 gets (d.x, d.y). The pattern gets −m (the converted −m) for its value,
///   and `(p1 − p2) * d` for its angle.
/// - The equation 1: [`norm_diff_derivatives`] of p1 and p2 with the limit 10ε gives a, b, c, and e. g1 gets
///   `(a % n · S, b % n · S)` and g2 gets `(c % n · S, e % n · S)` with S/(2π) = S. The pattern gets
///   `(normalise(p1 − p2) % d) · S` for its angle.
///
/// Last, the angle derivative of the pattern is divided by L_p (LABEL_40).
///
/// # Panics
///
/// For the other equations (task B.4, part u).
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn lpattern_point_derivatives(
    p1: Vec2,
    p2: Vec2,
    d: Vec2,
    multiplier: i32,
    equation: i32,
    pattern_angle_scale: f64,
    linear: f64,
    angular: f64,
    relative: f64,
    scale: f64,
) -> [GeometryDerivatives; 3] {
    let limit = linear / angular;
    let zero = GeometryDerivatives {
        values: [0.0; COMPONENTS],
        step_limits: [limit; COMPONENTS],
    };
    let mut d1 = zero;
    let mut d2 = zero;
    let mut d3 = zero;
    d3.step_limits[1] = FRAC_PI_8 * pattern_angle_scale;
    match equation {
        0 => {
            d1.values[0] = -d.x;
            d1.values[1] = -d.y;
            d2.values[0] = d.x;
            d2.values[1] = d.y;
            d3.values[1] = (p1 - p2).cross(d);
            d3.values[0] = f64::from(-multiplier);
        }
        1 => {
            let n = Vec2::new(d.y, -d.x);
            let [a, b, c, e] = norm_diff_derivatives(p1, p2, relative);
            d1.values[0] = a.dot(n) * scale;
            d1.values[1] = b.dot(n) * scale;
            d2.values[0] = c.dot(n) * scale;
            d2.values[1] = e.dot(n) * scale;
            d3.values[1] = (p1 - p2).normalised().dot(d) * scale;
        }
        other => panic!("the equation {other} of dm_lpattern_derivatives (0x3d66a0) comes with task B.4 (part u)"),
    }
    d3.values[1] /= pattern_angle_scale;
    [d1, d2, d3]
}

/// Case 16 of `DCM2_derivatives::dm_derivatives` (0x3f48e0) for a linear pattern g1 and a line g2: refer to
/// [`System::write_pattern_parallel_derivative`]. `l1` and `l2` are the angle scales of the two numeric geometries,
/// and `scale` is S/(2π). The result has the derivatives of g1 and g2. O(1).
#[must_use]
pub fn pattern_parallel_derivatives(
    l1: f64,
    l2: f64,
    linear: f64,
    angular: f64,
    scale: f64,
) -> [GeometryDerivatives; 2] {
    let limit = linear / angular;
    let mut d = [GeometryDerivatives {
        values: [0.0; COMPONENTS],
        step_limits: [limit; COMPONENTS],
    }; 2];
    d[0].values[1] = -1.0;
    d[1].values[1] = 1.0;
    d[0].step_limits[1] = l1 * TAU;
    d[1].step_limits[1] = TAU * l2;
    d[1].values[1] /= l2;
    d[0].values[1] /= l1;
    for i in 0..COMPONENTS {
        for g in &mut d {
            g.values[i] *= scale;
        }
    }
    d
}

impl<F: Application> System<F> {
    /// A bond of path A of `DCM2_subdiagram::component_constrained(record, c, flag)` (0xab5fc0, decompiled lines 106
    /// to 147) with the d node `d` of an effective type (slot 155) of 16 or more. The result is `true` if the function
    /// returns 1, else the loop goes to the next bond. O(1).
    ///
    /// - The types 47, 48, 54, 60, and 81 give `true`.
    /// - For the types 40, 41, 42, 64, and 65: if `g` is not an angular geometry (`an_angular_geometry(false)`,
    ///   0x5913e0), each type of `g` gives `true`, except a circle (the types 2 and 12) with the component 2. Then
    ///   slot 304 of the d node (`DCM2_rigid_star_d_node::active_centre_component`, 0x9cb590) gives `true` if the
    ///   star (+552) has an active centre.
    /// - The other types give `false`.
    ///
    /// # Panics
    ///
    /// For a d node of the types 40, 41, 42, 64, or 65 with no rigid star (slot 304 of a different class).
    #[must_use]
    pub fn star_bond_component_constrained(&self, g: Id<GNode>, d: Id<DNode>, c: i32) -> bool {
        let Some(offset) = u32::try_from(effective_type(self.d_nodes[d].kind).0 - 40)
            .ok()
            .filter(|&k| k <= 41)
        else {
            return false;
        };
        if STAR_CONSTRAINING_FROM_40 & (1 << offset) != 0 {
            return true;
        }
        if STAR_ANGULAR_FROM_40 & (1 << offset) == 0 {
            return false;
        }
        if !self.an_angular_geometry(g) {
            let circle_radius = matches!(self.geometry(g).kind.0, 2 | 12) && c == 2;
            if !circle_radius {
                return true;
            }
        }
        let star = self
            .star_of_d(d)
            .and_then(|star| self.g_nodes[star].rigid_star)
            .unwrap_or_else(|| {
                panic!("slot 304 of the d node {d:?} with no rigid star (component_constrained, 0xab5fc0) comes with task N.3")
            });
        star.active_centre()
    }

    /// Path B of `DCM2_subdiagram::component_constrained(record, c, flag)` (0xab5fc0, decompiled lines 168 to 313) for
    /// a pattern node: the component `c` is `offset_1_component` (0xab44d0), which is 0 for a linear pattern (type
    /// 16) and 2 for a circular pattern (type 17). The result is `None` for each other node and component. O(b + r) in
    /// the bonds and the r nodes of the node.
    ///
    /// 1. A bond (from the head) with a star d node of a pattern (type 42), or with the bit 0 of +296, gives `true`.
    /// 2. With active r nodes (+176): an r node of the type 27 gives `true`. Else the loop goes to LABEL_91.
    /// 3. LABEL_91: the node has no active constraint frame (`n_active_cf`) in the port, thus the result is `false`.
    #[must_use]
    pub fn pattern_component_constrained(&self, g: Id<GNode>, c: i32) -> Option<bool> {
        let kind = self.geometry(g).kind.0;
        let offset_1 = match kind {
            16 => 0,
            17 => 2,
            _ => return None,
        };
        if c != offset_1 {
            return None;
        }
        let node = &self.g_nodes[g];
        // The loop reads only the active bonds (the count +16 of the list +168, decompiled line 247).
        let star_or_flag = self.active_bonds(g).into_iter().any(|h| {
            let d = &self.d_nodes[self.bonds[h].d_node];
            d.kind.0 == PATTERN_STAR_D || d.flags & 1 != 0
        });
        if star_or_flag {
            return Some(true);
        }
        if let Some(list) = node.radius_bonds {
            let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
            let step = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(active)
                .any(|h| self.r_nodes[self.radius_bonds[h].r_node].kind.0 == PATTERN_VALUE);
            if step {
                return Some(true);
            }
        }
        Some(false)
    }

    /// The flag test of the row loop of `process_for_resolve` (0xac7e40, decompiled line 382) and of
    /// `process_for_compute` (0xac8e20): the constructor of a star row (0x6da650) sets the first flag of the loop on
    /// the three star d nodes, and the loop skips a v record with the flag. The constructor of a `DCM2_midstar_row`
    /// (0x6e0a70) does the same. The result is `true` if the v record `j` is a star d node of a star (a pattern star, a
    /// symmetry star, or a midpoint star) with a row in `s`. O(m) in the rows.
    #[must_use]
    pub fn pattern_row_flagged(&self, s: &Subdiagram, j: usize) -> bool {
        let VNode::D(d) = s.v[j].node else {
            return false;
        };
        let Some(star) = self.star_of_d(d) else {
            return false;
        };
        s.rows
            .iter()
            .any(|row| row.pattern == Some(star) || row.midstar == Some(star))
    }

    /// Case 42 of `DCM2_subdiagram::d_node_row(d, first, flag, flag)` (0xab1720, decompiled lines 440 to 452): the
    /// row list is +304, thus the row is a `DCM2_pattern_row(first, pattern_star(d), list, flag)` (0x6da8c0) with the
    /// star of slot 291. The pattern row is a `DCM2_star_row` (0x6da650). O(v) in the v records.
    ///
    /// The star row has k = max(`n_constraints` of +536, `n_constraints` of +528) rows. The matrix row (0x6da2b0) gets
    /// the v record of the d node +528 (slot 103), calls `set_nrows(k)` on it, and numbers its rows with the status 2
    /// or 3 from `first`. Then the three star d nodes get the first flag of the loop
    /// ([`Self::pattern_row_flagged`]), and slot 824 (`set_matrix_row`) of their v records gets the row.
    ///
    /// Measured with `gdb` in `p4_linear_pattern_numeric` (step 14): the three star d nodes have 2 constraints, and
    /// the row has the numbers 0 and 1.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star, and for the panics of [`Self::make_star_row`].
    pub fn make_pattern_row(&self, s: &mut Subdiagram, d: Id<DNode>) -> MatrixRow {
        let star = self
            .pattern_star_of_d(d)
            .unwrap_or_else(|| panic!("d_node_row (0xab1720) of the type 42: the d node {d:?} has no pattern star"));
        self.make_star_row(s, star)
    }

    /// `DCM2_star_row::DCM2_star_row(first, star, list, flag)` (0x6da650) for the next row of `s`: the base of a
    /// `DCM2_pattern_row` and of a `DCM2_symmetry_row` (0x6da8a0). The field `pattern` of the row holds the star (+72),
    /// and the class of the star selects the slots of the class. Refer to [`Self::make_pattern_row`]. O(v) in the v
    /// records.
    ///
    /// If the d node +528 has no v record (slot 824 gives null, measured with `gdb` in `cad_30574_30`, step 73: only
    /// the d node +536 of a symmetry star has a record), the matrix row has no record: its k rows get the numbers
    /// `first` to `first + k − 1` ([`MatrixRow::without_record`]). The field `v` of the port then gives the first
    /// record of +536 and +544, which `set_matrix_row` attaches to the row.
    ///
    /// # Panics
    ///
    /// If no star d node has a v record.
    pub fn make_star_row(&self, s: &mut Subdiagram, star: Id<GNode>) -> MatrixRow {
        let ds = self.star_d_nodes(star);
        let k = usize::try_from(self.d_nodes[ds[1]].rows.max(self.d_nodes[ds[0]].rows)).unwrap_or(0);
        let records = ds.map(|d| s.v.iter().position(|v| v.node == VNode::D(d)));
        let mut row = if let Some(j) = records[0] {
            s.v[j].set_nrows(k);
            MatrixRow::of_record(j, &s.v[j], s.m)
        } else {
            let j = records[1..].iter().flatten().copied().next().unwrap_or_else(|| {
                panic!("DCM2_star_row (0x6da650) of the star {star:?}: no star d node has a v record")
            });
            MatrixRow::without_record(j, VNode::D(ds[0]), k, s.m)
        };
        row.pattern = Some(star);
        // `DCM2_numeric_v::set_matrix_row` (0x74e510) gives each record the k rows of the row, as `set_nrows`, and
        // the row at +8.
        row.star_records = records.into_iter().flatten().collect();
        for &i in &row.star_records {
            s.v[i].set_nrows(k);
        }
        row
    }

    /// The values of a pattern row that `write_residual` (0x71aa20), `write_derivative` (0x70ae50), and `solved`
    /// (0x6d1140) read, in the present view. O(1).
    ///
    /// The ends are `gact_node` (0x9cd040), `goth_node` (0x9cd070), and the end of the star d node +544. Slot 93 of
    /// the pattern geometry gives 0 (measured with `gdb` at 0x71aa81), not 2, thus no end goes to
    /// `find_first_identical`. The dimension data is the data of
    /// the PATTERNED d node (+560 of the star): slot 40 in `write_residual` and slot 170 in `write_derivative`. Its
    /// multiplier is the cached value (+144), because the flag +146 of the globals is clear.
    ///
    /// # Panics
    ///
    /// For a row that is not a pattern row, for a circular pattern (`dm_cpattern_residual`, 0x3dab10, of
    /// `write_residual`, and `dm_cpattern_derivatives`, 0x3d8280, of `write_derivative`: task B.4), and for ends that
    /// are not two points (the equations 2 and 4, task B.4, part u).
    pub(super) fn pattern_row_values(&self, row: &MatrixRow) -> PatternRowValues {
        let star = row.pattern.expect("a pattern row has its pattern star");
        let g = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
        assert!(
            self.geometry(g[2]).kind == GeometryKind::LINEAR_PATTERN,
            "dm_cpattern_residual (0x3dab10) and dm_cpattern_derivatives (0x3d8280) of a circular pattern row come \
             with task B.4"
        );
        assert!(
            g[..2].iter().all(|&x| self.geometry(x).kind == GeometryKind::POINT),
            "the pattern rows of the ends that are not two points (dm_lpattern_residual, 0x3d7e40) come with task B.4 \
             (part u)"
        );
        let origin = self.g_nodes[star].star.as_ref().expect("a star has its data").origin;
        let multiplier = self
            .patterned_d(origin)
            .expect("the origin of a pattern star is a PATTERNED d node")
            .multiplier;
        let view = self.bond_globals().view;
        let pattern = self.bond_geometry(g[2]);
        PatternRowValues {
            g,
            p: [g[0], g[1]].map(|x| self.bond_geometry(x).value(&view)),
            direction: pattern.pattern_direction(&view, true, true),
            value: pattern.pattern_value(&view),
            multiplier,
            component: self.g_nodes[star]
                .rigid_star
                .expect("a pattern star is a rigid star")
                .component,
            alias: self.geometry(g[0]).kind.class_alias().0,
        }
    }

    /// `DCM2_pattern_row::write_residual(r)` (slot 304, 0x71aa20) of a linear pattern: for each row k with a row
    /// number of 0 or more, [`lpattern_point_residual`] of the equation [`lpattern_equation`]. The centre of the box
    /// (+288) goes to the function, which does not read it for two points. O(k) in the rows.
    ///
    /// # Panics
    ///
    /// For the panics of the values and of the residual.
    pub fn write_pattern_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        if row.pattern.is_some_and(|star| self.is_symmetry_star(star)) {
            self.write_symmetry_residual(s, row, r);
            return;
        }
        let x = self.pattern_row_values(row);
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let equation = lpattern_equation(x.alias, x.component, i32::try_from(k).unwrap_or(i32::MAX));
            r[number] = lpattern_point_residual(
                x.p[0],
                x.p[1],
                x.direction,
                x.value,
                x.multiplier,
                equation,
                s.scales.scales[0],
            );
        }
    }

    /// `DCM2_pattern_row::write_derivative(J, limits)` (slot 280, 0x70ae50) of a linear pattern: for each row k with
    /// a row number of 0 or more, [`lpattern_point_derivatives`], then `write_derivative_terms` (0x708cb0) of gact,
    /// goth, and the pattern, in this order. The flag of `dm_lpattern_derivatives` is false, because gact is not an
    /// ellipse. O(k) in the rows.
    ///
    /// # Panics
    ///
    /// For an end in a numerical set (`convert_to_set_derivatives`, the records of the types 7 to 10), and for the
    /// panics of the values and of the derivatives.
    pub fn write_pattern_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        if row.pattern.is_some_and(|star| self.is_symmetry_star(star)) {
            self.write_symmetry_derivative(s, row, j, limits);
            return;
        }
        let x = self.pattern_row_values(row);
        let records =
            x.g.map(|g| Self::numeric_record(s, g).expect("each end of a pattern row has a record"));
        assert!(
            records
                .iter()
                .all(|r| !(7..=10).contains(&self.geometry(r.node).kind.0)),
            "convert_to_set_derivatives of DCM2_pattern_row::write_derivative (0x70ae50) comes with task B.4 (part u)"
        );
        let res = &self.globals.resolutions;
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let equation = lpattern_equation(x.alias, x.component, i32::try_from(k).unwrap_or(i32::MAX));
            let derivatives = lpattern_point_derivatives(
                x.p[0],
                x.p[1],
                x.direction,
                x.multiplier,
                equation,
                records[2].angle_scale,
                res.linear,
                res.angular,
                res.relative,
                s.scales.scales[0],
            );
            for (record, d) in records.iter().zip(&derivatives) {
                self.write_derivative_terms(s, record, number, d, j, limits);
            }
        }
    }

    /// `DCM2_pattern_row::solved(r, tol1, tol2)` (slot 384, 0x6d1140): each row k with a row number of 0 or more
    /// must have `|r| ≤ tol`, with `tol2` for an angle ([`dm_lpattern_angle`]) and `tol1` for the other rows. The
    /// compare is `comisd` with `ja`, thus a NaN is solved. O(k) in the rows.
    ///
    /// # Panics
    ///
    /// For a circular pattern (`dm_cpattern_angle`, task B.4).
    #[must_use]
    pub fn pattern_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        let star = row.pattern.expect("a pattern row has its pattern star");
        if self.is_symmetry_star(star) {
            return self.symmetry_row_solved(s, row, r, tol1, tol2);
        }
        assert!(
            self.geometry(self.star_third_node(star)).kind == GeometryKind::LINEAR_PATTERN,
            "dm_cpattern_angle of DCM2_pattern_row::solved (0x6d1140) comes with task B.4"
        );
        let component = self.g_nodes[star]
            .rigid_star
            .expect("a pattern star is a rigid star")
            .component;
        let alias = self.geometry(self.gact_node(star)).kind.class_alias().0;
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let angle = dm_lpattern_angle(alias, component, i32::try_from(k).unwrap_or(i32::MAX));
            let tol = if angle { tol2 } else { tol1 };
            if r[number].abs() > tol {
                return false;
            }
        }
        true
    }

    /// Case 16 of `DCM2_gm_canonical_modify(ng, increments, k)` (0x5c5d90): a linear pattern. O(1).
    ///
    /// 1. δ = (v + u0) − v, with the value v of slot 86 (`pattern_value(true)`) read two times.
    /// 2. `then_offset_1(δ)` (0xb18ac0) of the slot of the present state.
    /// 3. For k = 2: slot 94 (`pattern_direction(true, true)`), which changes nothing, then `sincos(−u1 / L)` with the
    ///    angle scale L (+40) and `then_rotate` around the reference point (+8) with the tolerances L, A, and E of the
    ///    manager globals, as for a line.
    pub fn pattern_canonical_modify(&mut self, r: &NumericG, increments: &[f64; COMPONENTS]) {
        let view = self.bond_globals().view;
        let sum = self.bond_geometry(r.node).pattern_value(&view) + increments[0];
        let delta = sum - self.bond_geometry(r.node).pattern_value(&view);
        self.then_offset_1(r.node, delta);
        if r.columns.len() != 2 {
            return;
        }
        let (sin, cos) = maths::sincos(-increments[1] / r.angle_scale);
        let res = self.globals.resolutions;
        let k = self.globals.apply_state.slot();
        self.geometry_mut(r.node).slots.slots[k].then_rotate_composed(
            r.reference,
            sin,
            cos,
            res.linear,
            res.angular,
            res.relative,
        );
    }

    /// `DCM2_radius_row::write_residual(r)` (0x71a620) of a step r node (type 27): case 0x1B of
    /// `DCM2_r_node::residual(subdiagram)` (0x93ff90). The measure is slot 86 (`pattern_value(true)`) of the g node
    /// of the bond of the r node, with no `use_gnode`. The target is slot 158 of the r node (`r_effective_value`:
    /// 0x93e070, or 0x93ec10 for a directed r node). The step of a circular pattern is an angle, thus its residual
    /// has the factor S/(2π). O(1).
    ///
    /// # Panics
    ///
    /// If `n` is not a step r node, or if the row has no active row number.
    pub fn write_step_residual(&self, s: &Subdiagram, row: &MatrixRow, n: Id<RNode>, r: &mut [f64]) {
        let node = &self.r_nodes[n];
        assert!(
            node.kind.0 == PATTERN_VALUE,
            "the r node {n:?} is not the step of a pattern"
        );
        let view = self.bond_globals().view;
        let value = self.bond_geometry(node.g_node).pattern_value(&view);
        let residual = r_node_residual(
            node.kind,
            Some(value),
            self.r_effective_value(n),
            self.r_an_angle(n),
            s.scales.scales[0],
        );
        let number = usize::try_from(row.numbers[0]).expect("the radius row has an active row number");
        r[number] = residual;
    }

    /// The two ends of a dimension row with a linear pattern end: the pattern and the line of the internal PARALLEL of
    /// a linear pattern node (`patterns/solve.rs`), or `None` if no end is a linear pattern. O(1).
    ///
    /// # Panics
    ///
    /// For a different pair of ends or a different type (cases 16 and 17 of `dm_residual`, 0x3d3320, and of
    /// `dm_derivatives`, 0x3f48e0, task B.4, part u).
    #[must_use]
    pub fn pattern_line_ends(&self, d: Id<DNode>) -> Option<[Id<GNode>; 2]> {
        let [g1, g2] = self.d_ends(d);
        let pattern = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINEAR_PATTERN;
        if !pattern(g1) && !pattern(g2) {
            return None;
        }
        assert!(
            pattern(g1)
                && self.geometry(g2).kind == GeometryKind::LINE
                && self.d_nodes[d].data.kind == ConstraintKind::PARALLEL,
            "the dimension row of the d node {d:?} with a linear pattern end (dm_residual 0x3d3320, dm_derivatives \
             0x3f48e0) comes with task B.4 (part u)"
        );
        Some([g1, g2])
    }

    /// `DCM2_dimension_row::write_residual(r)` (slot 304, 0x719da0) of the PARALLEL of a linear pattern g1 and a line
    /// g2. The result is `false` if no end is a linear pattern. O(k) in the components.
    ///
    /// Case 16 of `dm_residual(g1, g2, data, k)` (0x3d3320, LABEL_11) reads slot 172 (`direction(true, true)`) of the
    /// two ends: the direction of the pattern (slot 94) and of the line (slot 52). Then the angle is the angle of two
    /// lines (LABEL_13): `atan2(d1 * d2, d1 % d2)` in `[0, 2π)`, or 0.0 if the two products are less than 10ε. The
    /// target of a PARALLEL comes from the root only. Thus the port gives the two directions as two lines to
    /// [`dm_residual`] and [`d_node_effective_value`], and [`row_residual`] wraps the angle and multiplies it by
    /// S/(2π).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::pattern_line_ends`].
    pub fn write_pattern_parallel_residual(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        d: Id<DNode>,
        r: &mut [f64],
    ) -> bool {
        let Some(ends) = self.pattern_line_ends(d) else {
            return false;
        };
        let view = self.bond_globals().view;
        let [v1, v2] = ends.map(|g| GeometryValue::Line {
            point: Vec2::ZERO,
            direction: self.bond_geometry(g).direction(&view),
        });
        let node = &self.d_nodes[d];
        let root = CircleRoot(node.circle_roots[1]);
        let res = &self.globals.resolutions;
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            assert!(
                !self.loader_writes(d),
                "slot 156 of a renormalised d node or an internal equal distance in a pattern row comes with task B.5"
            );
            let target = d_node_effective_value(&node.data, root, &v1, &v2, res.linear);
            let k = i32::try_from(k).unwrap_or(i32::MAX);
            let measure = dm_residual(&v1, &v2, node.data.kind, node.data.roots[1], k, res.relative);
            r[number] = row_residual(measure, RowTarget::Effective(target), s.scales.scales[0]);
        }
        true
    }

    /// `DCM2_dimension_row::write_derivative(J, limits)` (slot 280, 0x709c50) of the PARALLEL of a linear pattern g1
    /// and a line g2. The result is `false` if no end is a linear pattern. O(k) in the components.
    ///
    /// Case 16 of `dm_derivatives(ng1, ng2, data, ...)` (0x3f48e0, decompiled lines 4236 and 4306 to 4373) with g2 a
    /// line, after `zero_derivatives(L, A)` of the two ends:
    ///
    /// 1. g1 gets −1.0 and g2 gets 1.0 for the angle component 1.
    /// 2. The step limit of the component 1 becomes L1 · 2π for g1 and 2π · L2 for g2, with the angle scales L1 and
    ///    L2 (+40) of the two numeric geometries.
    /// 3. The derivative of g2 is divided by L2 (LABEL_57), then the derivative of g1 by L1 (LABEL_59).
    /// 4. LABEL_30: each of the six derivatives of g1 and g2 gets the factor S/(2π).
    ///
    /// Then `write_derivative_terms` (0x708cb0) of g1 and g2.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::pattern_line_ends`].
    pub fn write_pattern_parallel_derivative(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        d: Id<DNode>,
        j: &mut Matrix,
        limits: &mut [f64],
    ) -> bool {
        let Some(ends) = self.pattern_line_ends(d) else {
            return false;
        };
        let records = ends.map(|g| Self::numeric_record(s, g).expect("each end of a row has a record"));
        let res = &self.globals.resolutions;
        let scale = s.scales.scales[0];
        for &number in &row.numbers {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let [d1, d2] = pattern_parallel_derivatives(
                records[0].angle_scale,
                records[1].angle_scale,
                res.linear,
                res.angular,
                scale,
            );
            self.write_derivative_terms(s, records[0], number, &d1, j, limits);
            self.write_derivative_terms(s, records[1], number, &d2, j, limits);
        }
        true
    }

    /// `DCM2_r_node::internal_freedom_component()` (0x940680): the component of the geometry that the row of an r node
    /// changes. O(1).
    ///
    /// The types 3 and 28 give 2, the types 10 (MAJOR_RADIUS), 29, and 61 give 3, the type 11 (MINOR_RADIUS) gives 4,
    /// and the types 57 and 59 give 1. A step r node (type 27) gives 2 on a circular pattern and 0 on a linear
    /// pattern. The type 34 gives 1 on a line and 2 on the other geometries. Each other type gives 0.
    #[must_use]
    pub fn internal_freedom_component(&self, n: Id<RNode>) -> usize {
        let node = &self.r_nodes[n];
        let kind = self.geometry(node.g_node).kind;
        match node.kind.0 {
            3 | 28 => 2,
            10 | 29 | 61 => 3,
            11 => 4,
            PATTERN_VALUE => 2 * usize::from(kind == GeometryKind::CIRCULAR_PATTERN),
            34 => usize::from(kind != GeometryKind::LINE) + 1,
            57 | 59 => 1,
            _ => 0,
        }
    }

    /// The first loop of the v records of `DCM2_subdiagram::resolve(resolved, unknown)` (0x75ea10) for a star d node
    /// and for an r node: slot 122 (`is_a_minimum`), slot 99 (`numerical_resolve`), and slot 100
    /// (`numerical_passify_all_active`). The result is `false` for each other record, which goes to the functions of
    /// `DCM2_d_node`. O(b) in the bonds of the star.
    ///
    /// Each star d node has these `DCM2_star_d_node` slots, also the d nodes of a symmetry star: `gdb` read the slots
    /// 99 thru 102 of the vtable of `DCM2_symmetry_d_node` in the API model of seed 3132. Thus the passive bonds of a
    /// symmetry star stop `solve_symmetry_with` (0xab4e40) in the next `process_for_compute`.
    ///
    /// - A star d node: slot 122 is the base. `DCM2_star_d_node::numerical_resolve(RESOLVED, s)` (0x9cb290) gives the
    ///   status to the d node of each bond of the star (+168, the active count +16), with slot 29. It does not set the
    ///   bit of +296 of `DCM2_d_node::numerical_resolve`. `numerical_passify_all_active` (0x9cb360) makes passive the
    ///   other bond (+64) of each bond of the star whose g node is not a member. With no variable and without
    ///   `use_t_nodes`, the head of the bond list of the star becomes passive while it is active.
    /// - An r node: slot 122 is the base `DCM2_v_node::is_a_minimum` (0x287540). `DCM2_r_node::numerical_resolve`
    ///   (0x942b30) is slot 29 with the status. For a renormalise r node, slot 99 is 0x942fb0
    ///   ([`Self::renormalise_numerical_resolve`]). `numerical_passify_all_active` (0x93e130, also of a renormalise r
    ///   node): if the g node G of the bond and its graph node (`graph_node`, the set of a member) are not members
    ///   (`contains(g, false, true)`), slot 56 of the r node (`make_readout`, [`Self::r_make_readout`]), and nothing
    ///   more. Else a variable of the r node (+128) that is not a member (`DCM2_subdiagram::contains`) makes the cf
    ///   node +128 passive.
    ///
    /// # Panics
    ///
    /// For a renormalise r node outside the subdiagram: its slot 58 in `make_readout` (task N.3).
    pub fn numerical_resolve_star_or_r(&mut self, s: &Subdiagram, v: VNode) -> bool {
        match v {
            VNode::D(d) => {
                let Some(star) = self.star_of_d(d) else {
                    return false;
                };
                assert!(
                    self.v_variable_g(v).is_none(),
                    "numerical_passify_all_active (0x9cb360) of a star d node with a variable comes with task N.3"
                );
                let list = self.g_nodes[star].bonds;
                let active = usize::try_from(self.g_nodes[star].bond_counts.0[0]).unwrap_or(0);
                let bonds: Vec<_> = nodes_of(&self.bonds, &self.bond_lists, list)
                    .into_iter()
                    .take(active)
                    .collect();
                for &h in &bonds {
                    self.set_d_status(self.bonds[h].d_node, crate::system::resolve::RESOLVED);
                }
                for &h in &bonds {
                    let pair = self.bonds[h].pair.expect("a bond of a star d node has a pair");
                    // `DCM2_h_node::graph_node` (0x61db60) of the other bond, and `contains(g, false, true)`
                    // (0xaafea0): a member, or the set of a member.
                    let g = self.graph_node(self.bonds[pair].g_node);
                    if !self.contains_member(s, g) {
                        self.passify_bond(pair);
                    }
                }
                // With `use_t_nodes` of the system of the d node, the loop does not run.
                if !self.use_t_nodes(self.partition_of_d(d)) {
                    while let Some(head) = self.bond_lists[list].head()
                        && !self.bonds[head].passive
                    {
                        self.passify_bond(head);
                    }
                }
                true
            }
            VNode::R(n) => {
                if self.r_renormalised(n) {
                    self.renormalise_numerical_resolve(n, crate::system::resolve::RESOLVED, s);
                } else {
                    let k = crate::system::edit::status_slot(self.globals.apply_state.0);
                    self.r_nodes[n].s_status[k] = crate::system::resolve::RESOLVED;
                }
                let owner = self.radius_bond_owner(n);
                if !self.contains_member(s, owner) && !self.contains_member(s, self.graph_node(owner)) {
                    // Slot 58 of a plain r node is `DCM2_r_node::prune` (read with `gdb` in the vtable of an r node
                    // of `wide_13324_30`). A renormalise r node can override it.
                    assert!(
                        !self.r_renormalised(n),
                        "DCM2_r_node::make_readout (0x9433b0) of a renormalise r node (slot 58) in \
                         numerical_passify_all_active (0x93e130) comes with task N.3"
                    );
                    self.r_make_readout(n);
                    return true;
                }
                // A variable (+128) that is not in the subdiagram: `DCM2_ap_node::passify` of the cf node +128.
                if let Some(variable) = self.r_nodes[n].variable
                    && !self.contains_member(s, variable)
                {
                    self.set_dimension_cf_passive(variable, true);
                }
                true
            }
        }
    }

    /// The second loop of the v records of `DCM2_subdiagram::resolve` (0x75ea10) for a star d node (of each star
    /// class) and for an r node: slot 101 (`numerical_move_dependent`) and slot 102 (`numerical_move_supports`). The result is
    /// `false` for each other record. O(b) in the bonds of the star.
    ///
    /// - A star d node: slot 101 is empty (0x6f05c0). Slot 102 (0x9cb130) has no variable, then
    ///   `DCM2_star_node::numerical_move_dependent(s, unknown)` (0x9cd1f0) of the star: the star is a member, thus no
    ///   `resolve_common`. Each bond of the star, from the head and with the passive bonds, gives the g node of its
    ///   other bond (+64) to slot 177 (`move_now_resolvable_to_unknown_list`) if that node is not a member.
    /// - An r node with no variable: slot 101 (0x93e8a0) calls slot 63 (`move_dependent`, 0x93dd50), which changes
    ///   nothing. With a variable, slot 101 does nothing. Slot 101 of a renormalise r node is its slot 63 (0x943610,
    ///   [`Self::r_move_dependent`]), measured
    ///   with `gdb` in the vtable 0xe0fff8. Slot 102 (0x93e920, of the two classes) gives the graph node of the g node
    ///   of the radius bond (the set of a member) to slot 177 (`move_now_resolvable_to_unknown_list`) if that graph
    ///   node is not a member.
    ///
    /// # Panics
    ///
    /// For a star that is not a member (`resolve_common`, task N.3).
    pub fn numerical_move_supports_star_or_r(
        &mut self,
        p: Id<crate::system::Partition>,
        s: &Subdiagram,
        v: VNode,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) -> bool {
        let member = |g: Id<GNode>| s.g.iter().any(|r| r.node == g);
        match v {
            VNode::D(d) => {
                let Some(star) = self.star_of_d(d) else {
                    return false;
                };
                assert!(
                    self.v_variable_g(v).is_none(),
                    "numerical_move_supports (0x9cb130) of a star d node with a variable comes with task N.3"
                );
                assert!(
                    member(star),
                    "resolve_common of DCM2_star_node::numerical_move_dependent (0x9cd1f0) comes with task N.3"
                );
                for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[star].bonds) {
                    let pair = self.bonds[h].pair.expect("a bond of a star d node has a pair");
                    // `DCM2_h_node::graph_node` (0x61db60) of the other bond: the set of a member.
                    let g = self.graph_node(self.bonds[pair].g_node);
                    if !self.contains_member(s, g) {
                        self.move_now_resolvable_to_unknown_list(p, g, unknown);
                    }
                }
                true
            }
            VNode::R(n) => {
                // Slot 101 of a renormalise r node is its `move_dependent` (0x943610). Slot 101 of the other r nodes
                // (0x93e8a0) calls slot 63 only with no variable (+128).
                if self.r_nodes[n].variable.is_none() {
                    self.r_move_dependent(p, n, unknown);
                }
                // `DCM2_r_node::numerical_move_supports` (0x93e920): the graph node of the g node of the radius bond
                // gets slot 177 (`move_now_resolvable_to_unknown_list`) if it is not a member (`contains(g, false,
                // true)`).
                let graph = self.graph_node(self.radius_bond_owner(n));
                if !self.contains_member(s, graph) {
                    self.move_now_resolvable_to_unknown_list(p, graph, unknown);
                }
                true
            }
        }
    }

    /// An r node record of the v loop of `DCM2_subdiagram::old_fix_scaling_freedom()` (0xaaea60, decompiled lines
    /// 127 to 179). `all_angles` is the flag v57 before the record. The result is `None` if the function returns 1
    /// (the scaling freedom is fixed), else the flag v57 after the record. O(1).
    ///
    /// 1. A record with no constraints (slot 64, [`Self::r_n_constraints`]) changes nothing.
    /// 2. Slot 7 (`an_r_node`) is true. In a subdiagram that is not a last chance (slot 14, `is_last_chance`), the
    ///    record goes to the tests only if slot 64 and slot 169 (`allocate_matrix_row`,
    ///    [`Self::r_allocate_matrix_row`]) of the r node give a value that is not 0. Slot 169 gives 1 for each r node
    ///    class but the renormalise r node (`DCM2_renormalise_r_node::allocate_matrix_row`, 0x940ed0), which gives
    ///    0 outside a single subdiagram. Measured with `gdb` in the `matrix` seed 491 (task C.1pl): the subdiagram of
    ///    nine members with the renormalise r nodes (vtable 0xE0FFF8) of the circles 13, 14, and 17 skips them, and
    ///    `old_fix_scaling_members` gives the radius of the circle 17 the fixed type 2 (`set_fixed` from 0xaaf1e0).
    /// 3. An r node with a variable (+128, `DCM_add_vr`) whose variable has no record (+296) or a record with an index
    ///    (+64) less than 0 (not a member) gives `None`. An r node that is not scale invariant (slot 108,
    ///    [`Self::r_scale_invariant`]) gives `None`.
    /// 4. Slot 3 (`a_d_node`) and slot 4 (`an_e_node`) are false. Thus, while v57 is 1, v57 becomes slot 105
    ///    ([`Self::r_an_angle`]).
    ///
    /// Measured with `gdb` in `p4_linear_pattern_numeric` (step 14): the step r node of the linear pattern (type 27)
    /// has `n_constraints` 1 and slot 169 gives 1. It is not scale invariant, thus the result is 1.
    #[must_use]
    pub fn r_node_scaling_record(&self, s: &Subdiagram, n: Id<RNode>, all_angles: bool) -> Option<bool> {
        if self.r_n_constraints(n) == 0 || (!s.last_chance && !self.r_allocate_matrix_row(n, s)) {
            return Some(all_angles);
        }
        if let Some(v) = self.r_nodes[n].variable
            && s.record_of(v).is_none_or(|record| s.record(record).index < 0)
        {
            return None;
        }
        if !self.r_scale_invariant(n) {
            return None;
        }
        Some(if all_angles { self.r_an_angle(n) } else { false })
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{
        dm_lpattern_angle, lpattern_equation, lpattern_point_derivatives, lpattern_point_residual,
        pattern_parallel_derivatives,
    };
    use crate::system::System;
    use crate::system::nodes::VNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The vector of two bit patterns.
    fn v(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    /// The angle scale S/(2π) of the first solve of `p4_linear_pattern_numeric` (S = 3.25), measured with `gdb`.
    const SCALE: u64 = 0x3fe0_8d57_5933_f2ea;

    /// The linear resolution L of the manager globals (+88) of `p4_linear_pattern_numeric`, measured with `gdb`.
    const LINEAR: f64 = 1.0e-8;

    /// The relative resolution 10ε of the manager globals (+104), measured with `gdb` (0x3ce4000000000000).
    const RELATIVE: f64 = 10.0 * f64::EPSILON;

    /// The angular resolution A of the manager globals (+96), measured with `gdb`: one unit in the last place more
    /// than 1e-11.
    fn angular() -> f64 {
        f64::from_bits(0x3da5_fd7f_e179_6496)
    }

    /// The inputs of the first two evaluations of the pattern row in `process_for_resolve` of
    /// `p4_linear_pattern_numeric` (step 14), measured with `gdb` at 0x3d7ea3, 0x3d7ed3, 0x3d817d, and 0x3d7f49: the
    /// point 2 (gact), the point 3 (goth), the direction, and the value of the pattern after the jiggle.
    fn first_evaluations() -> [(Vec2, Vec2, Vec2, f64); 2] {
        [
            (
                Vec2::new(0.0, 0.0),
                v(0x4009_e29c_bad4_5a68, 0x3fdf_7456_b5aa_8286),
                v(0x3fef_fdac_a95f_aef4, 0x3f98_65d7_e1be_716c),
                f64::from_bits(0x3ffa_1a9f_be76_c8b4),
            ),
            (
                Vec2::new(0.0, 0.0),
                v(0x4008_256c_af4f_ae05, 0xbfa5_eba4_1ebe_9f00),
                v(0x3ff0_0000_0000_0000, 0xbc8d_ffff_ffff_fffe),
                f64::from_bits(0x3ff8_0d5d_8ee8_5a79),
            ),
        ]
    }

    #[test]
    fn the_residuals_of_the_pattern_row_agree_with_the_original() {
        let scale = f64::from_bits(SCALE);
        // The residuals at 0x71ab3b of the first two evaluations: the rows 0 and 1.
        let expected = [
            [0xbf90_f49d_6ced_7880_u64, 0x3fb0_c2aa_3432_2b6f],
            [0x3f88_0f20_6753_8c00, 0xbf7e_0cbd_761a_92c3],
        ];
        for ((p1, p2, d, value), bits) in first_evaluations().into_iter().zip(expected) {
            for (k, b) in bits.into_iter().enumerate() {
                let equation = lpattern_equation(0, 3, i32::try_from(k).unwrap());
                let r = lpattern_point_residual(p1, p2, d, value, 2, equation, scale);
                assert_eq!(r.to_bits(), b, "{k}");
            }
        }
    }

    /// The derivatives of the first evaluation, measured with `gdb` at 0x70afe5 (the vectors +96 and +112 of the
    /// numeric geometries of the point 2, the point 3, and the pattern).
    #[test]
    fn the_derivatives_of_the_pattern_row_agree_with_the_original() {
        let scale = f64::from_bits(SCALE);
        let [(p1, p2, d, _), _] = first_evaluations();
        let bits = |k: i32| {
            let x = lpattern_point_derivatives(p1, p2, d, 2, k, scale, LINEAR, angular(), RELATIVE, scale);
            x.map(|g| [g.values[0].to_bits(), g.values[1].to_bits(), g.values[2].to_bits()])
        };
        assert_eq!(
            bits(0),
            [
                [0xbfef_fdac_a95f_aef4, 0xbf98_65d7_e1be_716c, 0],
                [0x3fef_fdac_a95f_aef4, 0x3f98_65d7_e1be_716c, 0],
                [0xc000_0000_0000_0000, 0x3fe9_a094_a469_1d18, 0],
            ]
        );
        assert_eq!(
            bits(1),
            [
                [0x3f98_1bc3_1357_4e6b, 0xbfc3_d701_70c4_ccb3, 0],
                [0xbf98_1bc3_1357_4e6b, 0x3fc3_d701_70c4_ccb3, 0],
                [0, 0xbfef_be1d_37dc_5486, 0],
            ]
        );
        let [g1, _, g3] = lpattern_point_derivatives(p1, p2, d, 2, 0, scale, LINEAR, angular(), RELATIVE, scale);
        assert_eq!(g1.step_limits[0].to_bits(), 0x408f_3fff_ffff_ffff);
        assert_eq!(g3.step_limits[1].to_bits(), 0x3fc9_ffff_ffff_ffff);
    }

    /// The derivatives of the internal PARALLEL of the pattern and the line 1, measured with `gdb` at 0x709d8a.
    #[test]
    fn the_derivatives_of_the_parallel_of_a_pattern_agree_with_the_original() {
        let l = f64::from_bits(SCALE);
        let [d1, d2] = pattern_parallel_derivatives(l, l, LINEAR, angular(), l);
        assert_eq!(d1.values.map(f64::to_bits), [0, 0xbff0_0000_0000_0000, 0, 0, 0, 0]);
        assert_eq!(d2.values.map(f64::to_bits), [0, 0x3ff0_0000_0000_0000, 0, 0, 0, 0]);
        for d in [d1, d2] {
            assert_eq!(d.step_limits[1].to_bits(), 0x4009_ffff_ffff_ffff);
            assert_eq!(d.step_limits[0].to_bits(), 0x408f_3fff_ffff_ffff);
        }
    }

    #[test]
    fn the_equations_and_the_angles_of_a_linear_pattern_follow_the_switches() {
        assert_eq!([0, 1].map(|k| lpattern_equation(0, 3, k)), [0, 1]);
        assert_eq!([0, 1].map(|k| lpattern_equation(1, 3, k)), [2, 3]);
        assert_eq!(
            [
                lpattern_equation(0, 2, 0),
                lpattern_equation(0, 1, 5),
                lpattern_equation(0, 0, 0)
            ],
            [1, 0, -1]
        );
        assert_eq!(
            [
                lpattern_equation(3, 3, 2),
                lpattern_equation(3, 1, 1),
                lpattern_equation(16, 3, 0)
            ],
            [4, 1, -1]
        );
        // Two points with the two components: the row 0 is a distance and the row 1 is an angle.
        assert_eq!([0, 1].map(|k| dm_lpattern_angle(0, 3, k)), [false, true]);
        assert_eq!([0, 1, 2].map(|k| dm_lpattern_angle(1, 3, k)), [false, true, true]);
        assert!(!dm_lpattern_angle(1, 1, 0) && dm_lpattern_angle(1, 2, 0) && dm_lpattern_angle(3, 3, 2));
    }

    /// The model of `p4_linear_pattern_numeric`: the line 1, the points 2 and 3, the linear pattern 10 of the line 1,
    /// the PATTERNED 20 with the multiplier 2, and the step 21 with the value 1.5. The result has the system, the g
    /// nodes (1, 2, 3, 10), the d node 20, and the r node 21.
    pub(crate) fn linear_pattern() -> (
        System<TestApp>,
        Vec<crate::model::arena::Id<crate::system::nodes::GNode>>,
        crate::model::arena::Id<crate::system::nodes::DNode>,
        crate::model::arena::Id<crate::system::nodes::RNode>,
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
        s.app.multipliers.insert(20, 2);
        let mut g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        g.push(pattern);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        let r = s.add_r(AppPtr::from_addr(21), pattern).expect("the step");
        (s, g, d, r)
    }

    #[test]
    fn the_step_of_a_linear_pattern_fixes_the_scaling_freedom() {
        let (s, g, _, r) = linear_pattern();
        let sub = crate::numeric::subdiagram::Subdiagram::new(g[0], false);
        // The measured result of `old_fix_scaling_freedom` (0xaaea60) for the record of the step: the function returns 1.
        assert_eq!(s.r_node_scaling_record(&sub, r, true), None);
        assert_eq!(s.r_node_scaling_record(&sub, r, false), None);
    }

    #[test]
    fn the_step_of_a_circular_pattern_is_an_angle_and_keeps_the_scaling_freedom() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.dimensions.insert(21, (DType::PatternValue, 0.5));
        let centre = s.add_g(AppPtr::from_addr(1)).expect("the centre");
        let pattern = s
            .add_pattern(AppPtr::from_addr(10), centre)
            .expect("a circular pattern");
        let r = s.add_r(AppPtr::from_addr(21), pattern).expect("the step");
        let sub = crate::numeric::subdiagram::Subdiagram::new(centre, false);
        assert_eq!(s.r_node_scaling_record(&sub, r, true), Some(true));
        assert_eq!(s.r_node_scaling_record(&sub, r, false), Some(false));
        assert_eq!(s.internal_freedom_component(r), 2);
    }

    /// The system of [`prepared`], its g nodes (1, 2, 3, 10, and the star), its three star d nodes, and its step r
    /// node.
    type Prepared = (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 5],
        [crate::model::arena::Id<crate::system::nodes::DNode>; 3],
        crate::model::arena::Id<crate::system::nodes::RNode>,
    );

    /// The model of [`linear_pattern`] after `prepare_for_resolve` of the PATTERNED d node.
    fn prepared() -> Prepared {
        let (mut s, g, d, r) = linear_pattern();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the PATTERNED d node has its star");
        let ds = s.star_d_nodes(star);
        (s, [g[0], g[1], g[2], g[3], star], ds, r)
    }

    #[test]
    fn the_components_of_a_pattern_and_of_a_point_of_a_star_are_constrained() {
        let (s, [_, p2, p3, pattern, _], ds, r) = prepared();
        assert_eq!(s.internal_freedom_component(r), 0);
        // Path B: the component 0 of the linear pattern has a bond with a star d node.
        assert_eq!(s.pattern_component_constrained(pattern, 0), Some(true));
        assert_eq!(s.pattern_component_constrained(pattern, 1), None);
        assert_eq!(s.pattern_component_constrained(p3, 0), None);
        // Path A: a point is not an angular geometry, and the star of the pattern has an active centre.
        let on = |g| {
            ds.into_iter()
                .find(|&d| s.d_ends(d)[0] == g)
                .expect("a star d node on the node")
        };
        assert!(s.star_bond_component_constrained(p2, on(p2), 0));
        assert!(s.star_bond_component_constrained(pattern, on(pattern), 0));
        assert!(s.pattern_line_ends(on(p3)).is_none());
    }

    /// A circular pattern row stops with the names and the addresses of the two functions of the original that the
    /// row calls: `dm_cpattern_residual` (0x3dab10) and `dm_cpattern_derivatives` (0x3d8280).
    #[test]
    #[should_panic(expected = "dm_cpattern_residual (0x3dab10) and dm_cpattern_derivatives (0x3d8280) of a circular")]
    fn a_circular_pattern_row_is_a_named_stop() {
        let (mut s, [_, _, _, pattern, _], ds, _) = prepared();
        let mut sub = super::Subdiagram::new(pattern, false);
        sub.v = [ds[2], ds[0], ds[1]]
            .map(|d| super::super::subdiagram::NumericV::new(VNode::D(d)))
            .to_vec();
        let row = s.make_pattern_row(&mut sub, ds[2]);
        s.geometry_mut(pattern).kind = crate::model::kinds::GeometryKind::CIRCULAR_PATTERN;
        s.write_pattern_residual(&sub, &row, &mut [0.0; 2]);
    }

    #[test]
    fn the_pattern_row_has_two_rows_on_the_first_star_d_node_and_writes_the_residuals() {
        let (mut s, [_, p2, p3, pattern, star], ds, r) = prepared();
        let mut sub = super::Subdiagram::new(pattern, false);
        sub.v = [ds[2], ds[0], ds[1]]
            .map(|d| super::super::subdiagram::NumericV::new(VNode::D(d)))
            .to_vec();
        sub.scales.scales[0] = f64::from_bits(SCALE);
        let row = s.make_pattern_row(&mut sub, ds[2]);
        assert_eq!((row.v, row.numbers.clone(), row.pattern), (1, vec![0, 1], Some(star)));
        assert!(sub.v.iter().all(|v| v.statuses == [3, 3]));
        sub.rows.push(row.clone());
        assert!((0..3).all(|j| s.pattern_row_flagged(&sub, j)));
        // `set_matrix_row` gives the row to the record of each star d node.
        assert!((0..3).all(|j| sub.row_of_record(j) == Some(0)));
        s.geometry_mut(pattern).pattern.as_mut().expect("a pattern").value = 1.5;
        let mut residuals = [0.0; 2];
        s.write_pattern_residual(&sub, &row, &mut residuals);
        let scale = f64::from_bits(SCALE);
        let x = |g| s.bond_geometry(g).value(&s.bond_globals().view);
        let d = Vec2::new(1.0, 0.0);
        assert_eq!(
            residuals,
            [0, 1].map(|k| lpattern_point_residual(x(p2), x(p3), d, 1.5, 2, k, scale))
        );
        assert_eq!(residuals[0], 0.25);
        assert!(s.pattern_row_solved(&sub, &row, &[0.0, 0.0], 0.0, 0.0));
        assert!(!s.pattern_row_solved(&sub, &row, &residuals, 0.1, 1.0));
        // The step: the residual is the value of the pattern minus the value of the r node.
        let step = crate::numeric::process::MatrixRow {
            numbers: vec![0],
            ..row
        };
        let mut r0 = [0.0];
        s.write_step_residual(&sub, &step, r, &mut r0);
        assert_eq!(r0, [0.0]);
    }

    /// The d node +528 has no v record (as in `cad_30574_30`, step 73): the matrix row (0x6da2b0) numbers each of
    /// its k rows from `first`, and the record of +536 gets the k rows.
    #[test]
    fn a_star_row_with_no_record_of_the_first_star_d_node_numbers_each_row() {
        let (s, [.., star], ds, _) = prepared();
        let mut sub = super::Subdiagram::new(star, false);
        sub.v = vec![super::super::subdiagram::NumericV::new(VNode::D(ds[1]))];
        sub.v[0].statuses = vec![1];
        sub.m = 3;
        let row = s.make_star_row(&mut sub, star);
        assert_eq!(
            (row.v, row.d, row.numbers.clone(), row.pattern),
            (0, VNode::D(ds[0]), vec![3, 4], Some(star))
        );
        assert_eq!(sub.v[0].statuses, [1, 3]);
        assert_eq!(row.star_records, [0]);
    }

    #[test]
    fn the_canonical_modify_of_a_linear_pattern_adds_to_its_value_and_turns_it() {
        let (mut s, g, ..) = linear_pattern();
        let pattern = g[3];
        s.globals.apply_state = crate::model::view::ApplyState(5);
        s.geometry_mut(pattern).pattern.as_mut().expect("a pattern").value = 1.625;
        let mut record = super::NumericG::new(pattern);
        record.columns = vec![0, 1];
        record.angle_scale = 1.0;
        let view = |s: &System<TestApp>| s.bond_globals().view;
        s.pattern_canonical_modify(&record, &[0.25, 0.0, 0.0, 0.0, 0.0, 0.0]);
        assert_eq!(s.bond_geometry(pattern).pattern_value(&view(&s)), 1.875);
        s.pattern_canonical_modify(&record, &[0.0, -core::f64::consts::FRAC_PI_2, 0.0, 0.0, 0.0, 0.0]);
        // The rotation of `then_rotate` with sin(π/2) turns the direction (1, 0) of the line 1 to (0, −1), as for a
        // line (the jiggle of `p4_linear_pattern_numeric` agrees with the original with this rotation).
        let d = s.bond_geometry(pattern).pattern_direction(&view(&s), true, true);
        assert!(d.x.abs() < 1.0e-15 && d.y == -1.0, "{d:?}");
    }

    /// The model of [`linear_pattern`] with the backdoor `all_numerical` and the fixed line 1 and point 2, after one
    /// solve. The result also has the subdiagram of the numeric g node after its last `process_for_compute`.
    fn computed() -> (
        System<TestApp>,
        Vec<crate::model::arena::Id<crate::system::nodes::GNode>>,
        crate::model::arena::Id<crate::system::nodes::RNode>,
        super::Subdiagram,
    ) {
        let (mut s, g, _, r) = linear_pattern();
        s.globals.all_numerical = true;
        s.fix(g[0]);
        s.fix(g[1]);
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let sub = s
            .g_nodes
            .iter()
            .find_map(|(_, node)| node.subdiagram.as_deref().cloned())
            .expect("the numeric g node keeps its subdiagram");
        (s, g, r, sub)
    }

    /// The values that `gdb` measures after each `process_for_compute` (0xac8e20) of `p4_linear_pattern_numeric`:
    /// n = 3 and m = 3. The angle component of the pattern gets the owner line 1, the column −4, and the fixed type 1
    /// (`find_dof`, 0xaa3b90). The offset component gets the unknown 0, and the point 3 gets the unknowns 1 and 2.
    #[test]
    fn the_angle_of_the_pattern_gets_the_column_of_its_line() {
        let (s, g, r, sub) = computed();
        assert_eq!((sub.n, sub.m, sub.side), (3, 3, 3));
        let record = |node| {
            sub.g
                .iter()
                .chain(&sub.fixed)
                .find(|x| x.node == node)
                .expect("a record of the node")
        };
        let (pattern, line) = (record(g[3]), record(g[0]));
        assert_eq!(
            (pattern.columns.as_slice(), pattern.fixed.as_slice()),
            (&[0, -4][..], &[0, 1][..])
        );
        assert_eq!(pattern.owners, [pattern.index, line.index]);
        assert_eq!(pattern.parallel_to, line.index);
        assert_eq!(line.columns[1], -4);
        assert_eq!(record(g[2]).columns, [1, 2]);
        assert_eq!(record(g[1]).columns, [-1, -2]);
        // The step r node has a v record, and its radius row adds one row to the two rows of the pattern row.
        assert!(sub.v.iter().any(|v| v.node == VNode::R(r)));
        // An r node record does not count for +256 (slot 24 of an r node is false), and the star d nodes have no value.
        assert_eq!(s.largest_dimension_value(&sub).to_bits(), 0);
    }

    /// `post_iteration_check` (0x75d8a0) without `skip`: a linear pattern and a pattern star have no bound, thus
    /// nothing changes. A set (type 7) has a bound, which is not in the slice.
    #[test]
    fn the_members_of_a_pattern_have_no_bound() {
        let (mut s, g, _, mut sub) = computed();
        assert!(!s.post_iteration_check(&mut sub, &[0.0; 3], false, false));
        s.geometry_mut(g[2]).kind = crate::model::kinds::GeometryKind(27);
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.post_iteration_check(&mut sub, &[0.0; 3], false, false)
        }));
        assert!(stop.is_err());
    }

    /// `restore_graph` (0x35e180) with the record of the step r node: the members and the node get 13, the step r
    /// node gets 13 through the radius bond of the pattern and then 11 through its v record, and each star d node
    /// gets 11.
    #[test]
    fn the_restore_of_the_pattern_node_gives_the_step_its_status() {
        let (mut s, g, r, sub) = computed();
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        s.r_nodes[r].s_status[k] = 2;
        for x in &sub.g {
            s.g_nodes[x.node].s_status[k] = 2;
        }
        for v in &sub.v {
            if let VNode::D(d) = v.node {
                s.d_nodes[d].s_status[k] = 2;
            }
        }
        s.numerical_restore_graph(g[0], &sub);
        assert_eq!(s.r_nodes[r].s_status[k], crate::system::resolve::RESOLVED);
        for x in &sub.g {
            assert_eq!(s.g_nodes[x.node].s_status[k], 13);
        }
        for v in &sub.v {
            if let VNode::D(d) = v.node {
                assert_eq!(s.d_nodes[d].s_status[k], crate::system::resolve::RESOLVED);
            }
        }
        assert_eq!(s.g_nodes[g[0]].s_status[k], 13);
    }

    /// `find_dof` (0xaa3b90) with an owner component −1 (`owner_component`): `comp` gives the component 0 of the
    /// owner, and `fixed_type` gives 0.
    #[test]
    fn find_dof_of_a_component_that_the_owner_does_not_have() {
        let (s, g, _, mut sub) = computed();
        let i = sub.g.iter().position(|x| x.node == g[3]).expect("the pattern");
        let j = sub.fixed.iter().position(|x| x.node == g[0]).expect("the line 1");
        // The offset component 0 of a linear pattern with a line owner: the line has no offset component.
        let owner = sub.fixed[j].index;
        sub.set_owner(super::super::children::Record::Member(i), 0, owner);
        s.find_dof(&mut sub, i, 0);
        assert_eq!((sub.g[i].columns[0], sub.g[i].fixed[0]), (sub.fixed[j].columns[0], 0));
    }

    #[test]
    fn the_resolve_of_a_step_and_of_a_star_d_node_gives_their_statuses() {
        let (mut s, [_, p2, p3, pattern, star], ds, r) = prepared();
        let mut sub = super::Subdiagram::new(pattern, false);
        sub.g = [pattern, star, p3].map(super::NumericG::new).to_vec();
        assert!(s.numerical_resolve_star_or_r(&sub, VNode::R(r)));
        assert!(s.numerical_resolve_star_or_r(&sub, VNode::D(ds[0])));
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.r_nodes[r].s_status[k], crate::system::resolve::RESOLVED);
        assert!(
            ds.iter()
                .all(|&d| s.d_nodes[d].s_status[k] == crate::system::resolve::RESOLVED)
        );
        // The bond of the point 2 on its star d node is passive, because the point is not a member.
        let on_p2 = s.d_nodes[ds.into_iter().find(|&d| s.d_ends(d)[0] == p2).unwrap()].bonds[0];
        assert!(s.bonds[on_p2].passive);
        assert_eq!(s.g_nodes[star].bond_counts.0[0], 0);
        assert!(s.numerical_move_supports_star_or_r(s.main, &sub, VNode::R(r), s.partitions[s.main].unknown));
    }
}
