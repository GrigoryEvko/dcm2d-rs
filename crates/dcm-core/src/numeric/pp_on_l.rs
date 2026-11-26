//! The search for the line of a distance between two points: `DCM2_subdiagram::pp_on_l_row(d, k, list)` (0x85e260)
//! and `find_common_coi_line(g1, g2)` (0x85df90).
//!
//! If the two points of a distance are coincident to one line of the subdiagram, the original makes a
//! `DCM2_pp_on_l_row` (constructor 0x6dab10) and not a `DCM2_dimension_row`. That row has three ends: the two points
//! and the line. It measures the distance along the line: `(p1 − p2) % d`. The port has its residual (0x71ae90) and
//! its derivatives (0x70b710). `set_overdefined` (0x6d3ea0) stops the port. The other overrides of the row
//! (`solve_constraints_row`, `variables_at_compute_success`) read the d node at +96 and do the same steps as the
//! dimension row in the slice.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::process::MatrixRow;
use super::subdiagram::Subdiagram;
use crate::measure::derivative::{GeometryDerivatives, NumericGeometry, zero_derivatives};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::view::{ViewModelMode, view_state};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The d node types of a symmetric star (40) and a pattern star (42), which `find_constraint_repeated` (0xaa40d0)
/// follows. The two calls of `DCM2_g_node::store_all_bonds(40, 42, stack, null)` collect the bonds of the types 40 to
/// 42.
const STAR_TYPES: core::ops::RangeInclusive<i32> = 40..=42;

impl<F: Application> System<F> {
    /// The other end of the bond `h`: the g node of the other bond (+64). O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no other bond.
    fn other_end(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        self.bonds[pair].g_node
    }

    /// `DCM2_subdiagram::find_repeated_constraint(g1, g2, type)` (0xaac540) for the slice: `true` if a d node of the
    /// type `kind` joins `g1` to a node of the identity class of `g2`. O(b) in the bonds of `g1`.
    ///
    /// The function calls the static `find_constraint_repeated(g1, g2, type, flag, false)` (0xaa40d0), then the same
    /// function with `true` to clear the flags. The first call:
    ///
    /// 1. `DCM2_g_node::store_all_bonds(type, stack, null)` (0x5ecc80) collects the bonds of `g1`.
    /// 2. From the top of the stack, a bond whose d node is not ignored, and that has an active bond or the bit 1 of
    ///    +296, gives `true` if the identity class (+144) of the original (slot 496) of its other end is more than 0
    ///    and is the class of the original of `g2`. In the slice, the original of a node is the node itself.
    /// 3. Else the walk sets the flag of `g1` and follows the symmetric stars and the pattern stars of `g1` and `g2`.
    ///
    /// The flags have no effect after the two calls.
    ///
    /// # Panics
    ///
    /// If step 3 finds a bond of the types 40 to 42 at `g1` or `g2`: the stars are not in the slice (task N.3).
    pub(crate) fn find_repeated_constraint_of_type(&self, g1: Id<GNode>, g2: Id<GNode>, kind: ConstraintKind) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g1, kind, None, &mut stack);
        let class = self.g_nodes[g2].identity_class;
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let passive = self.bonds[h].passive && self.bonds[pair].passive && self.d_nodes[d].flags & 2 == 0;
            if self.d_ignore(d) || passive {
                continue;
            }
            let other = self.g_nodes[self.bonds[pair].g_node].identity_class;
            if other > 0 && other == class {
                return true;
            }
        }
        for g in [g1, g2] {
            let star = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .any(|h| STAR_TYPES.contains(&self.d_nodes[self.bonds[h].d_node].kind.0));
            assert!(
                !star,
                "the stars of find_constraint_repeated (find_repeated_constraint, 0xaa40d0) are not in the slice"
            );
        }
        false
    }

    /// `DCM2_subdiagram::collect_coincidents_onto(g, stack)` (0xaac620): the coincident bonds of the records that are
    /// concentric with `g`. O(n·b) in the records and their bonds.
    ///
    /// The walk visits the fixed neighbours from the last to the first, then the members from the first to the last.
    /// For each record node `x` with `DCM2_g_node::concentric(x, g)` (0x48d0f0), each bond of `x` from the head of its
    /// list, with a d node of the type 6 (+236), goes onto the stack if `x` is a point, or if `x` is a circle (the
    /// types 2 and 12) and the bond goes to the centre (`DCM2_h_node::to_circle_centre`, 0x61dce0).
    ///
    /// The original pushes each bond at the top of the stack, thus the caller reads the result from its end.
    pub(crate) fn collect_coincidents_onto(&self, s: &Subdiagram, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        for r in s.fixed.iter().rev().chain(&s.g) {
            let x = r.node;
            if !self.concentric(x, g) {
                continue;
            }
            let kind = self.geometry(x).kind.0;
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                    continue;
                }
                if kind == 0 || (matches!(kind, 2 | 12) && self.to_circle_centre(h)) {
                    stack.push(h);
                }
            }
        }
        stack
    }

    /// `DCM2_subdiagram::find_common_coi_line(g1, g2)` (0x85df90): a line of the subdiagram that is coincident to the
    /// two points, or `None`. O(c1·(c2 + n + b)) in the coincident bonds c1 and c2 of the two points.
    ///
    /// 1. [`Self::collect_coincidents_onto`] gives the bonds of `g1` and of `g2`.
    /// 2. For each bond of `g1` from the top, with a line `l` at its other end: `find_identical(l)` (0xaac9d0) gives
    ///    `i`. Each bond of `g2` whose other end has the identity class (+144) of `i`, and the test
    ///    [`Self::find_repeated_constraint_of_type`] of `g2` and `i` with the type 6, make `i` the result if the
    ///    creation number of `i` (slot 22) is more than the creation number of the last result.
    /// 3. If step 2 gives no line: the first bond of `g2` from the top with a line `l` at its other end, for which
    ///    `find_identical(l)` gives `i` and the test of `g1` and `i` gives `true`, gives `i`.
    ///
    /// # Panics
    ///
    /// For the panics of `find_identical` and of [`Self::find_repeated_constraint_of_type`].
    pub(crate) fn find_common_coi_line(&self, s: &Subdiagram, g1: Id<GNode>, g2: Id<GNode>) -> Option<Id<GNode>> {
        let first = self.collect_coincidents_onto(s, g1);
        let second = self.collect_coincidents_onto(s, g2);
        let line = |h: Id<Bond>| {
            let l = self.other_end(h);
            (self.geometry(l).kind == GeometryKind::LINE).then_some(l)
        };
        let creation = |g: Id<GNode>| self.geometry(g).creation_number;
        let mut best: Option<Id<GNode>> = None;
        let mut rank = -1;
        for &h in first.iter().rev() {
            let Some(identical) = line(h).and_then(|l| self.find_identical(s, l)) else {
                continue;
            };
            let class = self.g_nodes[identical].identity_class;
            for &h2 in second.iter().rev() {
                let other = self.g_nodes[self.other_end(h2)].identity_class;
                if other > 0 && other == class && creation(identical) > rank {
                    rank = creation(identical);
                    best = Some(identical);
                }
            }
            if self.find_repeated_constraint_of_type(g2, identical, ConstraintKind::COINCIDENT)
                && creation(identical) > rank
            {
                rank = creation(identical);
                best = Some(identical);
            }
        }
        if best.is_some() {
            return best;
        }
        second.iter().rev().find_map(|&h| {
            let identical = line(h).and_then(|l| self.find_identical(s, l))?;
            self.find_repeated_constraint_of_type(g1, identical, ConstraintKind::COINCIDENT)
                .then_some(identical)
        })
    }

    /// The choice of `DCM2_subdiagram::pp_on_l_row(d, k, list)` (0x85e260): the line of a `DCM2_pp_on_l_row`, or
    /// `None` for a `DCM2_dimension_row`. O(the cost of [`Self::find_common_coi_line`]).
    ///
    /// `d_node_row` (0xab1720) calls it for a distance between two points with one constraint (+248) and no internal
    /// equal distance. The line is at +80 of the numeric v record of the d node (slot 824), which is null in a new
    /// subdiagram. A line there gives the row at once if `diagnostic_mode` (+177) is clear. Else
    /// [`Self::find_common_coi_line`] looks for a line of the two points, and only a line with a numeric record
    /// (+296) gives the row. Then [`PpOnLChoice::search`] is `true`: the caller writes the line into the record and
    /// sets the root ([`Self::pp_on_l_root`]).
    ///
    /// # Panics
    ///
    /// For the panics of the search.
    pub(crate) fn pp_on_l_choice(&self, s: &Subdiagram, d: Id<DNode>) -> Option<PpOnLChoice> {
        let cached =
            s.v.iter()
                .find(|r| r.node == crate::system::nodes::VNode::D(d))
                .and_then(|r| r.pp_line);
        if let Some(line) = cached
            && !s.diagnostic
        {
            return Some(PpOnLChoice { line, search: false });
        }
        let [g1, g2] = self.d_ends(d);
        let line = self.find_common_coi_line(s, g1, g2)?;
        s.record_of(line)?;
        Some(PpOnLChoice { line, search: true })
    }

    /// The root step of `DCM2_subdiagram::pp_on_l_row` (0x85e260) after a search that found `line`. O(1).
    ///
    /// In `DCM2_temp_view_model_mode(g2, globals, 0, true)` (0xb848b0, the state 11):
    ///
    /// 1. Slot 112 of a `DCM2_subdiagram` is the base `is_last_chance`, thus the row gets the root −1 and the byte 0
    ///    (+108 and +104). No step of the port reads them.
    /// 2. `DCM2_r_p_pl(g1, g2, line, data)` (0xb23bc0): with `m = (p1 − p2) % d` (slot 169 of the points, slot 52 of
    ///    the line), `set_root(1 + (−L > m), g2 +138, 0)`.
    /// 3. `set_root(root(1), g2 +138, 1)`.
    ///
    /// # Panics
    ///
    /// For a value that the port cannot read.
    pub(crate) fn pp_on_l_root(&mut self, s: &Subdiagram, d: Id<DNode>, line: Id<GNode>) {
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let [g1, g2] = self.d_ends(d);
        let m = self.pp_on_l_measure(s, [g1, g2, line]);
        let writes = self.globals.root_writes;
        let root = 1 + i32::from(-self.globals.resolutions.linear > m);
        let data = &mut self.d_nodes[d].data;
        data.set_root(root, writes, 0);
        let second = data.root(1);
        data.set_root(second, writes, 1);
        self.globals.apply_state = old;
    }

    /// `(p1 − p2) % d` for the two points and the line of a row: the measure of `DCM2_r_p_pl` (0xb23bc0) and of
    /// `dm_ppd_on_l_residual` (0x3e3c00). O(m) in the records, for the lookup.
    fn pp_on_l_measure(&self, s: &Subdiagram, [g1, g2, line]: [Id<GNode>; 3]) -> f64 {
        let [p1, p2] = [g1, g2].map(|g| match self.pp_on_l_value(s, g) {
            GeometryValue::Point { position } => position,
            _ => panic!("an end of DCM2_pp_on_l_row (0x6dab10) is a point"),
        });
        let GeometryValue::Line { direction, .. } = self.pp_on_l_value(s, line) else {
            panic!("the line of DCM2_pp_on_l_row (0x6dab10) is a line");
        };
        (p1 - p2).dot(direction)
    }

    /// The values of a geometry of a pp row in the present view: slot 169 and slot 52 (`line_direction(true,
    /// true)`). O(m) in the records.
    fn pp_on_l_value(&self, s: &Subdiagram, g: Id<GNode>) -> GeometryValue {
        let record =
            s.g.iter()
                .chain(&s.fixed)
                .find(|r| r.node == g)
                .expect("each geometry of DCM2_pp_on_l_row (0x6dab10) has a record");
        self.numeric_geometry(record).value
    }

    /// `DCM2_pp_on_l_row::write_residual(r)` (slot 304, 0x71ae90). O(m) in the records.
    ///
    /// The target is the value of the dimension data (`DCM2_dimension_data::value`), because the d node is not an
    /// internal equal distance and slot 656 (`directed`) is false. The measure is `dm_ppd_on_l_residual(g1, g2,
    /// line, data, root(1))` (0x3e3c00): `(p1 − p2) % d`, negated for the root 2, and negated again for the bit 0 of
    /// the data byte +122. The first row number of the row gets `measure − target`.
    ///
    /// # Panics
    ///
    /// For a d node with an internal equal distance or a directed type (task B.4).
    pub(crate) fn write_pp_on_l_residual(&self, s: &Subdiagram, row: &MatrixRow, line: Id<GNode>, r: &mut [f64]) {
        let d = row.d_node("DCM2_pp_on_l_row::write_residual (0x71ae90)");
        assert!(
            !self.an_internal_equal_distance(d) && self.d_nodes[d].kind.0 != 43,
            "DCM2_pp_on_l_row::write_residual (0x71ae90) of an equal or directed distance comes with task B.4"
        );
        let data = &self.d_nodes[d].data;
        let target = data.value();
        let [g1, g2] = self.d_ends(d);
        let measure = dm_ppd_on_l_residual(self.pp_on_l_measure(s, [g1, g2, line]), data);
        let number = usize::try_from(row.numbers[0]).expect("a pp row with a residual has a row number");
        r[number] = measure - target;
    }

    /// `DCM2_pp_on_l_row::write_derivative(J, limits)` (slot 280, 0x70b710). O(k) in the freedoms of the three ends.
    ///
    /// `dm_ppd_on_l_derivatives(ng1, ng2, ngl, data)` ([`ppd_on_l_derivatives`]) gives the derivatives. Then
    /// `write_derivative_terms` adds them for the point 1, the point 2, and the line, in this sequence, at the first
    /// row number. No end is in a numerical set. `write_variable_derivative` and
    /// `write_equal_dist_and_angle_derivative` do nothing for a d node with no variable and no internal equal
    /// dimension.
    pub(crate) fn write_pp_on_l_derivative(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        line: Id<GNode>,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let d = row.d_node("DCM2_pp_on_l_row::write_derivative (0x70b710)");
        let [g1, g2] = self.d_ends(d);
        let records = [g1, g2, line].map(|g| {
            s.g.iter()
                .chain(&s.fixed)
                .find(|r| r.node == g)
                .expect("each geometry of DCM2_pp_on_l_row (0x6dab10) has a record")
        });
        let ng = records.map(|r| self.numeric_geometry(r));
        let r = &self.globals.resolutions;
        let derivatives = ppd_on_l_derivatives(&ng, &self.d_nodes[d].data, r.linear, r.angular);
        let number = usize::try_from(row.numbers[0]).expect("a pp row with a derivative has a row number");
        for (record, derivative) in records.into_iter().zip(&derivatives) {
            self.write_derivative_terms(record, number, derivative, j, limits);
        }
    }
}

/// The bit 0 of the byte +122 of the dimension data: the bit 16 of the flag word (+120).
const DATA_BYTE_122_BIT_0: u32 = 1 << 16;

/// The result of [`System::pp_on_l_choice`]: the line of a `DCM2_pp_on_l_row`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PpOnLChoice {
    /// The line of the row (the row +88)
    pub line: Id<GNode>,
    /// `true` if the search of `pp_on_l_row` found the line. Then the caller writes it into the numeric v record
    /// (+80) and sets the root.
    pub search: bool,
}

/// The sign step of `DCM2_derivatives::dm_ppd_on_l_residual(g1, g2, line, data, root)` (0x3e3c00) for the measure
/// `m = (p1 − p2) % d`: `m` changes its sign for the root 2 (`root(1)` of the data) and again for the bit 0 of the
/// data byte +122. O(1).
#[must_use]
pub fn dm_ppd_on_l_residual(m: f64, data: &DimensionData) -> f64 {
    let mut measure = m;
    if data.root(1) == 2 {
        measure = -measure;
    }
    if data.flags & DATA_BYTE_122_BIT_0 != 0 {
        measure = -measure;
    }
    measure
}

/// `DCM2_derivatives::dm_ppd_on_l_derivatives(ng1, ng2, ngl, data)` (0x3e3770): the derivatives of the measure
/// `(p1 − p2) % d` of a pp row. O(1).
///
/// `zero_derivatives(L, A)` clears the three geometries. With `(s1, s2) = (1, −1)` for the root 1 of the data and
/// `(−1, 1)` for the other roots, interchanged if the bit 0 of the data byte +122 is set, and `d` the direction of
/// the line (slot 52):
///
/// - The point 1 gets `(d.x · s1, s1 · d.y)`.
/// - The point 2 gets `(d.x · s2, s2 · d.y)`.
/// - The line gets 0 for its offset and `((p1 − p2) · s2) % (d.y, −d.x) / L_g` for its rotation.
///
/// The positions are slot 169 of the two points.
///
/// # Panics
///
/// If the geometries are not two points and a line.
#[must_use]
pub fn ppd_on_l_derivatives(
    [g1, g2, gl]: &[NumericGeometry; 3],
    data: &DimensionData,
    linear: f64,
    angular: f64,
) -> [GeometryDerivatives; 3] {
    let mut out = [g1, g2, gl].map(|g| zero_derivatives(g, linear, angular));
    let (mut s1, mut s2) = if data.root(1) == 1 { (1, -1) } else { (-1, 1) };
    if data.flags & DATA_BYTE_122_BIT_0 != 0 {
        core::mem::swap(&mut s1, &mut s2);
    }
    let point = |g: &NumericGeometry| match g.value {
        GeometryValue::Point { position } => position,
        _ => panic!("an end of DCM2_pp_on_l_row (0x6dab10) is a point"),
    };
    let GeometryValue::Line { direction: d, .. } = gl.value else {
        panic!("the line of DCM2_pp_on_l_row (0x6dab10) is a line");
    };
    let (s1, s2) = (f64::from(s1), f64::from(s2));
    out[0].values[0] = d.x * s1;
    out[0].values[1] = s1 * d.y;
    out[1].values[0] = d.x * s2;
    out[1].values[1] = s2 * d.y;
    let w = point(g1) - point(g2);
    out[2].values[0] = 0.0;
    out[2].values[1] = (w * s2).dot(Vec2::new(d.y, -d.x)) / gl.angle_scale;
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::nodes::VNode;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The resolutions L and A of the first drag of `c8_polygon` (manager globals +88 and +96, measured with `gdb`).
    const L: u64 = 0x3e45_798e_e230_8c3a;
    const A: u64 = 0x3da5_fd7f_e179_6496;

    /// The point 1 and the point 2 of the row of the distance 10 in the first Newton step of the first drag of
    /// `c8_polygon`, and the direction and the angle scale of the line 5.
    fn c8_polygon_row() -> [NumericGeometry; 3] {
        let ng = |value| NumericGeometry {
            value,
            fixed_radius: false,
            reference: Vec2::ZERO,
            angle_scale: f64::from_bits(0x3fee_8ec8_a4ae_acc4),
            reversed: false,
        };
        let v = |x: u64, y: u64| Vec2::new(f64::from_bits(x), f64::from_bits(y));
        [
            ng(GeometryValue::Point { position: Vec2::ZERO }),
            ng(GeometryValue::Point {
                position: v(0x4018_0c49_ba5e_353f, 0x3f97_4ce7_cb67_0254),
            }),
            ng(GeometryValue::Line {
                point: Vec2::ZERO,
                direction: v(0x3fef_ffd9_b247_1926, 0x3f78_c17f_4d07_c55c),
            }),
        ]
    }

    fn data(root: i32) -> DimensionData {
        let mut data = DimensionData::new(ConstraintKind::DISTANCE, true, 6.0, 0, None, None);
        data.roots = [root, root];
        data
    }

    /// The derivatives of the row 2 (the distance 10 on the line 5) of `c8_polygon`, measured with `gdb` at
    /// `write_derivative_terms` (0x708cb0) in the first drag: the root 2 and the flag word 0x30000007.
    #[test]
    fn the_derivatives_of_the_pp_row_of_c8_polygon() {
        let [d1, d2, dl] = ppd_on_l_derivatives(&c8_polygon_row(), &data(2), f64::from_bits(L), f64::from_bits(A));
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&d1.values[..3]), [0xbfef_ffd9_b247_1926, 0xbf78_c17f_4d07_c55c, 0]);
        assert_eq!(bits(&d2.values[..3]), [0x3fef_ffd9_b247_1926, 0x3f78_c17f_4d07_c55c, 0]);
        assert_eq!(bits(&dl.values[..3]), [0, 0xbf8d_2103_9282_2984, 0]);
        assert_eq!(
            bits(&dl.step_limits[..2]),
            [0x408f_3fff_ffff_ffff, 0x3fd8_0000_0000_0000]
        );
        // The root 1 and the bit 0 of the byte +122 interchange the two signs.
        let mut swapped = data(1);
        swapped.flags |= DATA_BYTE_122_BIT_0;
        let [e1, ..] = ppd_on_l_derivatives(&c8_polygon_row(), &swapped, 1e-8, 1e-11);
        assert_eq!(e1.values[0].to_bits(), d1.values[0].to_bits());
    }

    /// The residual of the same row, measured with `gdb` at the store of `DCM2_pp_on_l_row::write_residual`
    /// (0x71af4d): the root 2 and the target `DCM2_dimension_data::value` with the bits 0x401806317f589b5a. The two
    /// points and the line are the inputs of the row in the port, which gives the same residual bits.
    #[test]
    fn the_residual_of_the_pp_row_of_c8_polygon() {
        let [p1, p2, line] = c8_polygon_row().map(|g| g.value);
        let (GeometryValue::Point { position: a }, GeometryValue::Point { position: b }) = (p1, p2) else {
            panic!("two points");
        };
        let GeometryValue::Line { direction, .. } = line else {
            panic!("a line");
        };
        let m = (a - b).dot(direction);
        assert_eq!(
            (dm_ppd_on_l_residual(m, &data(2)) - f64::from_bits(0x4018_0631_7f58_9b5a)).to_bits(),
            0x3f78_7dfc_a91b_1800
        );
        let mut flipped = data(2);
        flipped.flags |= DATA_BYTE_122_BIT_0;
        assert_eq!(dm_ppd_on_l_residual(m, &flipped).to_bits(), m.to_bits());
    }

    /// The model of two points 1 and 2 on the line 3, with the distance 10 between the two points and a free point 4
    /// with the distance 11 to the point 1, after the preparation with the backdoor `all_numerical`. The points 1
    /// and 4 are fixed.
    fn two_points_on_a_line() -> (System<TestApp>, [Id<GNode>; 4], Vec<Id<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 0.1])),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (4, Shape::Point([1.0, 2.0])),
        ]);
        let dims = [
            (10, DType::Distance, 4.0, 1, 2),
            (11, DType::Distance, 3.0, 4, 1),
            (12, DType::Coincident, 0.0, 1, 3),
            (13, DType::Coincident, 0.0, 2, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = dims
            .iter()
            .map(|&(a, _, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        s.globals.all_numerical = true;
        (s, [g[0], g[1], g[2], g[3]], d)
    }

    #[test]
    fn the_search_finds_the_common_line_of_two_points() {
        let (mut s, [p1, p2, l3, p4], d) = two_points_on_a_line();
        let mut sub = Subdiagram::new(p2, false);
        s.collect_members(&mut sub);
        // The concentric classes (+152) and the identity class (+144) of the line come from passes that the fixture
        // does not do.
        for (g, class) in [(p1, 7), (p2, 8), (p4, 9)] {
            s.g_nodes[g].classes[1] = class;
        }
        s.g_nodes[l3].identity_class = 5;
        assert!(sub.record_of(l3).is_some(), "the line 3 has a record");
        let first = s.collect_coincidents_onto(&sub, p1);
        let ends: Vec<Id<DNode>> = first.iter().map(|&h| s.bonds[h].d_node).collect();
        assert_eq!(ends, [d[2]], "the coincident 12 of the point 1");
        assert!(
            s.collect_coincidents_onto(&sub, p4).is_empty(),
            "the point 4 has no coincident"
        );
        assert!(s.find_repeated_constraint_of_type(p2, l3, ConstraintKind::COINCIDENT));
        assert!(!s.find_repeated_constraint_of_type(p4, l3, ConstraintKind::COINCIDENT));
        assert_eq!(s.find_common_coi_line(&sub, p1, p2), Some(l3));
        assert_eq!(s.find_common_coi_line(&sub, p1, p4), None, "no line of the point 4");
        assert_eq!(s.pp_on_l_choice(&sub, d[1]), None, "the distance 11 is not on a line");
        let choice = s.pp_on_l_choice(&sub, d[0]).expect("the distance 10 is on the line 3");
        assert_eq!((choice.line, choice.search), (l3, true));
        // The cached line of the v record gives the row without a search.
        for r in sub.v.iter_mut().filter(|r| r.node == VNode::D(d[0])) {
            r.pp_line = Some(l3);
        }
        assert_eq!(s.pp_on_l_choice(&sub, d[0]).map(|c| c.search), Some(false));
        // m = (p1 − p2) % d = −3 is less than −L, thus the root 2.
        s.pp_on_l_root(&sub, d[0], l3);
        assert_eq!(s.d_nodes[d[0]].data.roots, [2, 2]);
    }
}
