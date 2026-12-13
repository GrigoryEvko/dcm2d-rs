//! The Jacobian of a subdiagram and its rank: `DCM2_subdiagram::derivatives` (0xabd360) with
//! `DCM2_dimension_row::write_derivative` (0x709c50), `DCM2_subdiagram::matrix_rank` (0x765090), and
//! `relax_dimensions` (0x75f6a0).
//!
//! The Jacobian J has one row for each active row number and one column for each unknown. A matrix of the original
//! holds its values in column order, with the rows at +8 and the columns at +12. The step limits are a vector of n
//! values, one for each unknown.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, MatrixRank, matrix_rank, matrix_rank_with_dependence};

use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::PointTolerances;
use crate::measure::derivative::{
    CurveEnd, DerivativeContext, DerivativeRow, GeometryDerivatives, NumericGeometry, dm_derivatives_with_curve,
    zero_derivatives,
};
use crate::measure::dimension_points::{HelpVector, get_dimension_points_with_tolerances};
use crate::measure::parametric::radii_derivatives;
use crate::measure::residual::effective_type;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{DNode, GNode, RNode, VNode};

/// The geometry types of a circle: `write_derivative` clears dr of a circle end that goes to the centre.
const CIRCLE_TYPES: [i32; 2] = [2, 12];

/// The minimum of two values as the instruction `minsd a, b` gives it: `a` if `a < b`, else `b`.
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// The maximum of two values as the instruction `maxsd a, b` gives it: `a` if `a > b`, else `b`.
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// A row dependence: `DCM2_row_dependence` (constructor 0x948a10), or the `DCM2_subdiagram_row_dependence` of a
/// subdiagram (+200, constructor 0x948f10). Each field gives its offset.
#[derive(Clone, PartialEq, Debug)]
pub struct RowDependence {
    /// A, the angular resolution of the manager globals (+8, its +96)
    pub angular: f64,
    /// The value of each row (+24, the count at +16)
    pub values: Vec<f64>,
    /// The counter +20: `init` (0x948a30) writes the count, and `load` (0x948b80) decreases it for each value that
    /// is 1.0
    pub counter: i32,
    /// The marks of `DCM2_subdiagram_row_dependence::mark_dependent` (+32, a byte for each row). `None` is the null
    /// pointer of `re_init` (0x948950). A `DCM2_row_dependence` has no marks.
    pub marks: Option<Vec<bool>>,
}

impl RowDependence {
    /// A dependence with no rows and no marks: the constructors, or `re_init` (0x9488e0 and 0x948950).
    #[must_use]
    pub const fn empty(angular: f64) -> Self {
        Self {
            angular,
            values: Vec::new(),
            counter: 0,
            marks: None,
        }
    }

    /// The dependence after `init(n)` (0x948a30) and `load` (0x948b80) with the values of
    /// [`matrix_rank_with_dependence`]: the counter is n minus the number of values that are 1.0. O(n).
    #[must_use]
    pub fn of_values(angular: f64, values: Vec<f64>) -> Self {
        let ones = values.iter().filter(|&&x| x == 1.0).count();
        let n = i32::try_from(values.len()).unwrap_or(i32::MAX);
        Self {
            angular,
            counter: n - i32::try_from(ones).unwrap_or(i32::MAX),
            values,
            marks: None,
        }
    }

    /// `DCM2_row_dependence::independent(i)` (0x948800): `A > d_i`. O(1).
    #[must_use]
    pub fn base_independent(&self, i: usize) -> bool {
        self.angular > self.values[i]
    }

    /// `DCM2_subdiagram_row_dependence::independent(i)` (slot 3, 0x948820): a marked row is dependent. Else
    /// `A > d_i`. O(1).
    #[must_use]
    pub fn independent(&self, i: usize) -> bool {
        if self.marks.as_ref().is_some_and(|m| m[i]) {
            return false;
        }
        self.base_independent(i)
    }

    /// `DCM2_row_dependence::n_independent()` (0x948dc0) with slot 3 of the subdiagram dependence: the number of
    /// the independent rows. O(n).
    #[must_use]
    pub fn n_independent(&self) -> i32 {
        let count = (0..self.values.len()).filter(|&i| self.independent(i)).count();
        i32::try_from(count).unwrap_or(i32::MAX)
    }

    /// `DCM2_row_dependence::eliminate_weak_dependences()` (0x948e10) of a `DCM2_row_dependence`, whose slot 3 is
    /// [`Self::base_independent`]. O(n).
    ///
    /// Let S be the sum (`addsd` from 0.0) of the values of the k dependent rows with a value that is not 1.0. If k
    /// is not 0, each dependent row with `S / k · 0.001 > d_i` gets the value −1.0, thus it becomes independent.
    pub fn eliminate_weak_dependences(&mut self) {
        let (mut sum, mut k) = (0.0_f64, 0_i32);
        for i in 0..self.values.len() {
            if self.values[i] != 1.0 && !self.base_independent(i) {
                k += 1;
                sum += self.values[i];
            }
        }
        if k == 0 {
            return;
        }
        let limit = sum / f64::from(k) * 0.001;
        for i in 0..self.values.len() {
            if !self.base_independent(i) && limit > self.values[i] {
                self.values[i] = -1.0;
            }
        }
    }

    /// `DCM2_subdiagram_row_dependence::mark_dependent(i)` (0x948850): the first mark makes the byte array of the
    /// count (+16) with zeros. Then the byte i becomes 1. O(n) for the first mark, else O(1).
    ///
    /// # Panics
    ///
    /// For a row that is not in the dependence.
    pub fn mark_dependent(&mut self, i: usize) {
        let n = self.values.len();
        self.marks.get_or_insert_with(|| vec![false; n])[i] = true;
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::relax_dimensions()` (0x75f6a0). O(m), plus the relax of each parametric row.
    ///
    /// For each row of the list +304, from the head, with a d node (slot 82, `my_dnode`) for which
    /// `solve_constraints_row` (slot 79, [`Self::solve_constraints_row`]) is false, the function calls slot 45. For a
    /// `DCM2_dimension_row`, slot 45 is 0x6cf2e0 (`mov eax, 1` and `ret`). Only the `DCM2_parametric_row` has its own
    /// slot 45: `relax_variables` (0x6cf2f0, [`Self::parametric_relax_variables`]). The rows of the other classes
    /// with a d node get the base function, thus they do not change.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parametric_relax_variables`].
    pub fn relax_dimensions(&mut self, s: &mut Subdiagram) {
        for at in s.rows_from_head() {
            let super::solve::RowAt::Matrix(i) = at else {
                continue;
            };
            let row = &s.rows[i];
            if row.parametric.is_some() && matches!(row.d, VNode::D(_)) && !self.solve_constraints_row(row) {
                self.parametric_relax_variables(s, i);
            }
        }
    }

    /// The step limit of `DCM2_subdiagram::derivatives` (0xabd360): `minsd(2·S′, L/A)`. O(n) in the fixed
    /// neighbours.
    ///
    /// S′ starts as `maxsd(S_o, +256)`. The fixed neighbours go to `box_geometry_except_lines`. If one of them has
    /// none of the type bits 0xA703800, the box holds two geometries or more, and the box is set, the origin goes
    /// into the box, and S′ becomes `maxsd(max_side, S′)` (0xabd788). L/A is the model size of the manager globals.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of the box.
    #[must_use]
    pub fn derivative_step_limit(&self, s: &Subdiagram) -> f64 {
        let r = &self.globals.resolutions;
        let model_size = r.linear / r.angular;
        let size = s.size.expect("estimate_size runs before derivatives");
        let mut side = maxsd(size.size_origin, s.size_256);
        let mut bbox = crate::system::prepare::Box2::UNSET;
        let mut boxed = 0;
        let mut geometry = false;
        for f in &s.fixed {
            self.box_except_lines(s, f.node, &mut bbox, &mut boxed, None);
            if self.geometry(f.node).type_bit & 0x0A70_3800 == 0 {
                geometry = true;
            }
        }
        if geometry && boxed > 1 && bbox.set {
            bbox.add(d3u::geom::Vec2::ZERO);
            side = maxsd(bbox.max_side(), side);
        }
        minsd(side + side, model_size)
    }

    /// `DCM2_subdiagram::update_limits(limits, value)` (0xaacd70): each limit becomes `value`. O(n).
    ///
    /// Then each member for which slot 117 (`any_kind_of_anisotropically_scalable_set`) gives `true` (the types 8 and
    /// 9) gets the limits of its scale components. λ1 and λ2 are the absolute values of `scale_transform1` and
    /// `scale_transform2` (0x5b45f0) of the set geometry, with the angular resolution for the zero test.
    ///
    /// - A uni-scalable set, or a bi-scalable set with a fixed component 4: a free component 3 with the column j ≥ 0
    ///   gets `value / λ1` unless λ1 ≥ 1.0.
    /// - A bi-scalable set with a free component 4: a free component 3 with the column j ≥ 0 gets `value / λ1` if λ1
    ///   < 1.0. Then the component 4 with the column j ≥ 0 gets `value / λ2` unless λ2 ≥ 1.0.
    pub fn update_limits(&self, s: &Subdiagram, limits: &mut [f64], value: f64) {
        limits.fill(value);
        let state = self.globals.apply_state;
        let angular = self.globals.resolutions.angular;
        for r in &s.g {
            let kind = self.geometry(r.node).kind.0;
            if !matches!(kind, 8 | 9) || r.fixed.len() < 4 {
                continue;
            }
            let slots = &self.geometry(r.node).slots;
            let lambda1 = || slots.scale_transform1(state, angular).abs();
            let lambda2 = || slots.scale_transform2(state, angular).abs();
            let column = |c: usize| usize::try_from(r.columns[c]).ok();
            if kind != 9 || r.fixed[4] != 0 {
                if r.fixed[3] != 0 {
                    continue;
                }
                let Some(j) = column(3) else { continue };
                let lambda = lambda1();
                if crate::branch::jb(lambda, 1.0) {
                    limits[j] = value / lambda;
                }
                continue;
            }
            if r.fixed[3] == 0
                && let Some(j) = column(3)
            {
                let lambda = lambda1();
                if lambda < 1.0 {
                    limits[j] = value / lambda;
                }
            }
            let Some(j) = column(4) else { continue };
            let lambda = lambda2();
            if crate::branch::jb(lambda, 1.0) {
                limits[j] = value / lambda;
            }
        }
    }

    /// `DCM2_subdiagram::derivatives(J, limits)` (0xabd360): write the Jacobian and the step limits. O(m) rows, and
    /// O(n) for the limits.
    ///
    /// 1. J becomes zero (`matrix::zero`).
    /// 2. [`Self::update_limits`] with [`Self::derivative_step_limit`].
    /// 3. Each row from the head of the list +304 (the reverse of [`Subdiagram::rows`]) with an active row number
    ///    calls slot 280, [`Self::write_derivative`] (a singular tangent row:
    ///    [`Self::write_singular_derivative`], 0x70b440, a midstar row: [`Self::write_midstar_derivative`], 0x70f5b0,
    ///    a parametric row: [`Self::parametric_write_derivative`], 0x70bfe0, an equal direction row:
    ///    [`Self::equal_direction_write_derivative`], 0x710590, and a parameter row:
    ///    [`Self::parameter_write_derivative`], 0x70f440 and 0x70f470). An equation row writes its derivative at its
    ///    position in the list (`write_equation_derivative`): the callbacks of a non-linear row come after
    ///    those of the rows before it (measured with `gdb` in the api session 3567: the four line reads of the
    ///    dimension rows before the `DCM2_nl_equation_row` come before its `equation_derivative_value`).
    /// 4. The inequality rows (+328) with a count of rows of 0 or more ([`Self::write_inequality_derivative`]), then
    ///    the dependence rows (+344).
    ///
    /// The first loop of the original pushes the d node of each v record onto a flagged list. Only
    /// `box_geometry_except_lines` of the fixed neighbours reads the list, and the box has an effect only in the
    /// box step of [`Self::derivative_step_limit`].
    ///
    /// # Panics
    ///
    /// For linear inequalities, and for the panics of the steps.
    pub fn subdiagram_derivatives(&mut self, s: &Subdiagram, j: &mut Matrix, limits: &mut [f64]) {
        j.as_column_major_mut().fill(0.0);
        let limit = self.derivative_step_limit(s);
        self.update_limits(s, limits, limit);
        for at in s.rows_from_head() {
            let row = match at {
                super::solve::RowAt::Matrix(i) => &s.rows[i],
                super::solve::RowAt::Equation(index) => {
                    self.write_equation_derivative(s, index, j, limits);
                    continue;
                }
            };
            if row.n_active_rows() == 0 {
                continue;
            }
            if row.loop_row.is_some() {
                self.loop_write_derivative(s, row, j, limits);
                continue;
            }
            if let Some(scale) = &row.scale {
                match &scale.pp {
                    Some(pp) => self.write_pp_scale_derivative(s, row, pp, j, limits),
                    None => Self::write_scale_derivative(row, scale, j),
                }
                continue;
            }
            if row.singular.is_some() {
                self.write_singular_derivative(s, row, j, limits);
                continue;
            }
            if row.pattern.is_some() {
                self.write_pattern_derivative(s, row, j, limits);
                continue;
            }
            if row.midstar.is_some() {
                self.write_midstar_derivative(s, row, j, limits);
                continue;
            }
            if row.parametric.is_some() {
                self.parametric_write_derivative(s, row, j, limits);
                continue;
            }
            if row.curve_length.is_some() {
                self.curve_length_write_derivative(s, row, j, limits);
                continue;
            }
            if Self::is_equal_curvature_row(row) {
                self.equal_curvature_write_derivative(s, row, j, limits);
                continue;
            }
            if Self::is_equal_curvature_derivative_row(row) {
                self.equal_curvature_derivative_write_derivative(s, row, j, limits);
                continue;
            }
            if Self::is_equal_vector_row(row) {
                self.equal_vector_write_derivative(s, row, j, limits);
                continue;
            }
            if row.equal_derivative.is_some() {
                self.equal_direction_write_derivative(s, row, j, limits);
                continue;
            }
            if row.parameter.is_some() {
                self.parameter_write_derivative(s, row, j);
                continue;
            }
            match (row.d, &row.pp_on_l) {
                (VNode::D(_), Some(pp)) => self.pp_on_l_write_derivative(s, row, pp, j, limits),
                (VNode::D(_), None) => self.write_derivative(s, row, j, limits),
                (VNode::R(n), _) => self.write_radius_derivative(s, row, n, j),
            }
        }
        // The inequality rows of the list +328 come next, from the head, each with a count of rows (+64) of 0 or more
        // (decompiled lines 101 thru 117). The function does not read +372. With a head of the type 59, a row must
        // also have the byte +88. Slot 280 of a linear inequality row (0x70aba0) is
        // `DCM2_equation_row::write_derivative` (0x70a540).
        // An inequality row that a tracker moved into the list +304 writes its derivatives in the walk of that list.
        let head_linear = s.has_linear_inequality_rows();
        for row in s.inequality_rows.iter().rev() {
            let main = row.moved_into_main();
            if !main && (!row.in_inequality_list() || row.num_rows < 0 || (head_linear && !row.included)) {
                continue;
            }
            if row.linear {
                let number = usize::try_from(row.number).expect("an inequality row in the matrix has a row number");
                let mut entries = Vec::new();
                self.linear_row_derivatives(s, row.e, number, &mut entries, limits);
                for (r, column, factor, d) in entries {
                    *j.get_mut(r, column).expect("the row and the column are in J") += factor * d;
                }
            } else {
                self.write_inequality_derivative(s, row, j);
            }
        }
        // The dependence rows of the list +344 from its head: first `zero_derivatives_in_parallel_with_dependence`
        // (0x7142f0) of each row, then slot 280 of each row.
        for row in s.dependence_rows.iter().rev() {
            self.zero_derivatives_in_parallel_with_dependence(row);
        }
        for k in (0..s.dependence_rows.len()).rev() {
            self.dependence_write_derivative(s, k, j, limits);
        }
    }

    /// `DCM2_scale_row::write_derivative(J, limits)` (slot 280 of the vtable 0xdeca00, 0x70ecb0). O(1).
    ///
    /// With two scalable components (+70), the entry of the first column (+72) in the row of the row number gets
    /// `+ 1.0`, and the entry of the second column (+76) gets `+ 1.0`, or `+ (−1.0)` with the byte +71. The original
    /// adds the value to the entry (`addsd`) and writes no step limit.
    ///
    /// # Panics
    ///
    /// For a row number or a column out of J (the original writes outside the matrix).
    pub fn write_scale_derivative(row: &MatrixRow, scale: &super::scale_row::ScaleRow, j: &mut Matrix) {
        if !scale.found {
            return;
        }
        let number = usize::try_from(row.numbers[0]).expect("the scale row has an active row number");
        let index = |c: i32| usize::try_from(c).expect("a scalable component has a column");
        let second = if scale.symmetric { -1.0 } else { 1.0 };
        for (column, value) in [(index(scale.columns[0]), 1.0), (index(scale.columns[1]), second)] {
            let entry = j.get_mut(number, column).expect("the entry of the scale row is in J");
            *entry += value;
        }
    }

    /// `DCM2_pp_scale_row::write_derivative(J, limits)` (slot 35 of the vtable 0xdeccc0, 0x70ed20). O(1).
    ///
    /// u = P − Q of the values (slot 50, `value(true)`) of the two points, P read first. If |u| is more than E (the
    /// manager globals +104), u becomes u / |u| (`D3U_vec2::operator/=`). The derivatives (+88 of the numeric
    /// geometries) are u for P and −u for Q, for the components 0 and 1. Then `write_derivative_terms` (0x708cb0) of P
    /// and of Q at the row number. The row writes no step limit into the numeric geometries: the step limits of the
    /// two points stay L/A of the last `zero_derivatives` (a point has no angle component).
    ///
    /// # Panics
    ///
    /// For a point in a numerical set (`convert_to_set_derivatives`, the records of the types 7 to 10), and for a
    /// point with no record.
    pub fn write_pp_scale_derivative(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        pp: &super::scale_row::PpScaleRow,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let view = self.bond_globals().view;
        let p = self.bond_geometry(pp.nodes[0]).value(&view);
        let q = self.bond_geometry(pp.nodes[1]).value(&view);
        let records = pp
            .nodes
            .map(|g| Self::numeric_record(s, g).expect("each point of a pp scale row has a record"));
        assert!(
            records
                .iter()
                .all(|r| !(7..=10).contains(&self.geometry(r.node).kind.0)),
            "convert_to_set_derivatives of DCM2_pp_scale_row::write_derivative (0x70ed20) is not in the slice"
        );
        let res = &self.globals.resolutions;
        let mut u = p - q;
        let length = u.length();
        if length > res.relative {
            u = Vec2::new(u.x / length, u.y / length);
        }
        let limit = res.linear / res.angular;
        let derivatives = |x: f64, y: f64| {
            let mut d = GeometryDerivatives {
                values: [0.0; crate::measure::derivative::COMPONENTS],
                step_limits: [limit; crate::measure::derivative::COMPONENTS],
            };
            d.values[0] = x;
            d.values[1] = y;
            d
        };
        let number = usize::try_from(row.numbers[0]).expect("the pp scale row has an active row number");
        self.write_derivative_terms(s, records[0], number, &derivatives(u.x, u.y), j, limits);
        self.write_derivative_terms(s, records[1], number, &derivatives(-u.x, -u.y), j, limits);
    }

    /// `DCM2_radius_row::write_derivative(J, limits)` (slot 280 of the vtable 0xde9250, 0x70a290). O(1).
    ///
    /// The g node of the r node (its bond +120, then +8 and +24) gives the record (`use_numericg`, 0xab0670). For a
    /// node that is not in a numerical set (`in_numerical_set`: a record of the types 7 to 10), the component c is
    /// [`Self::internal_freedom_component`]. If the record has more than c components and c is free (fixed type 0),
    /// `J[row][column]` increases by 1.0. Then `write_variable_derivative` (0x7098d0, [`Self::write_variable_derivative`])
    /// with the variable of the r node (+128, `DCM_add_vr`) at the same row. The row writes no step limit.
    ///
    /// # Panics
    ///
    /// For an r node of a type other than 3, 27, or 28, and for a record of the types 7 to 10 (a numerical set).
    pub fn write_radius_derivative(&self, s: &Subdiagram, row: &MatrixRow, n: Id<RNode>, j: &mut Matrix) {
        let c = self.internal_freedom_component(n);
        // The g node of the radius bond (+120, then +8 and +24): a split child after `split_position`. Its record can
        // be the child of a different record after `remove_children`, and `use_numericg` gives that parent record.
        let record = s.record(self.use_numericg(s, self.radius_bond_owner(n)));
        assert!(
            !(7..=10).contains(&self.geometry(record.node).kind.0),
            "the numerical set of DCM2_radius_row::write_derivative (0x70a290) is not in the slice"
        );
        let number = || usize::try_from(row.numbers[0]).expect("the radius row has an active row number");
        if record.columns.len() > c && record.fixed[c] == 0 {
            let column = usize::try_from(record.columns[c]).expect("a free component has a column");
            *j.get_mut(number(), column).expect("the row and the column are in J") += 1.0;
        }
        if let Some(v) = self.r_nodes[n].variable {
            self.write_variable_derivative(s, Some(v), number(), j);
        }
    }

    /// The record of a g node in a subdiagram: `numeric_geom` (0xab3640) and `use_numericg` (0xab0670) read the
    /// record at +296 of the g node, which is the record of a set member at an end for a member
    /// ([`Subdiagram::set_members`]). A record with children (+60) is not in the slice. O(n).
    pub(crate) fn numeric_record(s: &Subdiagram, g: Id<GNode>) -> Option<&NumericG> {
        s.g.iter().chain(&s.fixed).chain(&s.set_members).find(|r| r.node == g)
    }

    /// The numeric geometry of a record (+136): the values of the geometry in the present view, and the fields of
    /// the record. O(1).
    ///
    /// The values are the values that `dm_derivatives` reads: `value(true)` (slot 169) for a point and a centre,
    /// `line_base_point(true)` (slot 51), `line_direction(true, true)` (slot 52), and `circle_radius(true)` (slot 54).
    ///
    /// # Panics
    ///
    /// If the geometry has no value (`System::read_value`), and for a type other than a point, a line, a circle, an
    /// ellipse, or a spline.
    pub fn numeric_geometry(&self, r: &NumericG) -> NumericGeometry {
        let bond = self.numeric_bond_geometry(r);
        NumericGeometry {
            value: self.present_value(&bond),
            fixed_radius: bond.kind == GeometryKind::FIXED_RADIUS_CIRCLE,
            reference: r.reference,
            angle_scale: r.angle_scale,
            reversed: r.reversed,
        }
    }

    /// The value of `copy_base()` (slot 121) of the geometry of the g node `g` in the present view. O(1).
    ///
    /// The geometry of a node with an original is a `DCM2_copy_geometry`: its `copy_base` (0x5d3c80) is the
    /// `copy_base` of its original (slot 177), which is the root geometry (`DCM2_geometry::copy_base`, 0x5d3c10, gives
    /// the geometry itself). The root has the raw value of the copy and its own transform slots. A geometry that is
    /// not a copy is its own base, thus the result is the value of [`Self::node_present_value`].
    ///
    /// `DCM2_ellipse_radii_derivatives` (0x440ac0) reads the direction and the radii of the base, and
    /// `copy_transform` (slot 125) of a `DCM2_copy_geometry` is the base function 0x5d3ce0, which gives 0. Thus the
    /// derivatives in a last chance use the ellipse of the base, not the ellipse of the copy that the Newton steps
    /// move. Measured with `gdb` in the CAD model of the seed 4008: the second iteration of the 8 × 8 solve gives
    /// dP/da = `(0x3F2A6CF4680C4168, 0xBFD9B1E0F0B4DD56)`, the direction of the base times cos t.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::numeric_geometry`].
    pub fn node_base_value(&self, g: Id<GNode>) -> GeometryValue {
        let mut bond = self.node_bond_geometry(g);
        if let Some(root) = self.geometry(g).original {
            bond.slots = self.geometries[root].slots;
            bond.copy = self.geometries[root].original.is_some();
        }
        self.present_value(&bond)
    }

    /// The values of a bond geometry in the present view that the numeric geometry keeps: refer to
    /// [`Self::numeric_geometry`]. O(1).
    ///
    /// # Panics
    ///
    /// For a type other than a point, a line, a circle, an ellipse, or a spline.
    fn present_value(&self, bond: &BondGeometry<'_>) -> GeometryValue {
        let view = self.bond_globals().view;
        match bond.kind {
            GeometryKind::POINT => GeometryValue::Point {
                position: bond.value(&view),
            },
            GeometryKind::LINE => GeometryValue::Line {
                point: bond.line_base_point(&view),
                direction: bond.line_direction(&view, true, true),
            },
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => GeometryValue::Circle {
                centre: bond.value(&view),
                radius: bond.radius(&view),
            },
            // The slots 55 thru 58 of `DCM2_ellipse` with `true`: the centre, the unit direction, and the radii in the
            // present view.
            GeometryKind::ELLIPSE => GeometryValue::Ellipse {
                centre: bond.ellipse_centre(&view, true),
                direction: bond.ellipse_direction(&view, true, true),
                major_radius: bond.ellipse_major_radius(&view, true),
                minor_radius: bond.ellipse_minor_radius(&view, true),
            },
            // The curve of a spline is in the spline data of the system: the measures read it there.
            GeometryKind::SPLINE => GeometryValue::Spline,
            kind => panic!("the numeric geometry of the type {kind} is not in the slice"),
        }
    }

    /// The geometry of a record (+136, the pointer at +0 of `DCM2_numeric_geometry`) with its value in the present
    /// view, which [`Self::numeric_geometry`] reads. O(1).
    ///
    /// The geometry of a node with an original is a `DCM2_copy_geometry`. Its `line_direction` (0x5bcd40) normalises
    /// the direction of the original, turns it, and normalises it again. `gdb` measured this in the last chance of
    /// the CAD session 3484: the derivatives of a point on the copy of a line are (d.y, −d.x) of the direction with
    /// two normalisations (…849 and …5a), not one (…848 and …59).
    ///
    /// # Panics
    ///
    /// If the geometry has no value (`System::read_value`).
    fn numeric_bond_geometry(&self, r: &NumericG) -> BondGeometry<'_> {
        self.node_bond_geometry(r.node)
    }

    /// The values of the geometry of the g node `g` in the present view, as [`Self::numeric_geometry`] gives them
    /// for a record of `g`. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::numeric_geometry`].
    pub fn node_present_value(&self, g: Id<GNode>) -> GeometryValue {
        self.present_value(&self.node_bond_geometry(g))
    }

    /// The bond geometry of [`Self::numeric_bond_geometry`] for the g node `g`. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry has no value (`System::read_value`).
    fn node_bond_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        let geometry = self.geometry(g);
        assert!(
            geometry.offset.is_none(),
            "the numeric geometry of an offset curve in the rank (DCM2_offset_ellipse) has no port (task C.1ew)"
        );
        BondGeometry {
            kind: geometry.kind,
            value: self.read_value(g).expect("a geometry of a subdiagram has a value"),
            slots: geometry.slots,
            copy: geometry.original.is_some(),
            frustum: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
            identity: Some(self.g_nodes[g].geometry.slot()),
        }
    }

    /// The step limits (+104) of the numeric geometry `g` of the record `r` for a derivative function that does not
    /// zero the derivatives (`dm_derivatives_special`, 0x3f4240, and `fa_derivative`, 0x4c0100): the step limits that
    /// the last derivative function of a row wrote ([`NumericG::last_step_limits`]). Before the first one, they are
    /// the limits of `init` (0x74f440) in the constructor (0x74dca0), with the angle scale 1.0 at +40. O(1).
    ///
    /// Measured with `gdb` in the `matrix` session of the seed 1343 (the first `solve_constraints` of a
    /// `seek_numerical`, the compare at 0x708e64): the line of two TANGENT rows with a specified alignment has the
    /// step limit π/8 (0.39269908169872414) for its angle component, with the angle scale 1.0642888637611128 at +40
    /// of its numeric geometry. Thus the scale of the step of that Newton iteration is 0.56346088988609788.
    ///
    /// Measured with `gdb` in the `matrix` seed 2644 (the second step of a subdiagram of 14 columns): the line 10 has
    /// the angle scale 0.71308995202306336. The ANGLE row of two lines (`dm_derivatives`) comes first and writes the
    /// step limit 4.4804763092487079 (2π·Lg) of its angle component. Then four calls of `fa_derivative` read that
    /// limit. π/8·Lg (0.28002976932804424) scaled the step of the port.
    #[must_use]
    pub fn stale_step_limits(
        &self,
        r: &NumericG,
        g: &NumericGeometry,
    ) -> [f64; crate::measure::derivative::COMPONENTS] {
        if let Some(limits) = r.last_step_limits.get() {
            return limits;
        }
        let res = &self.globals.resolutions;
        let init = NumericGeometry { angle_scale: 1.0, ..*g };
        zero_derivatives(&init, res.linear, res.angular).step_limits
    }

    /// `DCM2_derivatives::dm_derivatives_special(ng1, ng2, data, root)` (0x3f4240): the derivatives of a COINCIDENT
    /// of a point and a circle with the help point (refer to [`Self::use_hp_for_deriv_and_residual`]). `r` gives the
    /// records of the two ends. O(1).
    ///
    /// With (s1, s2, s3) the signs of the root (`DCM2_dm_circle_signs`) and L and 10ε the manager globals +88 and +104:
    ///
    /// 1. h1 and h2 are new help points of the two geometries (`DCM2_help_point(g, false)`), and
    ///    `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) gives the count k of the dimension
    ///    points.
    /// 2. u = p1 − p2 with p the value (slot 169, `value(true)`) of each geometry. If |u| > 10ε (`comisd` with
    ///    `jbe`), u becomes u / |u|. Then u = s3·u.
    /// 3. k = 0 gives v = u. For k = 1 or 2, w = h1 − h2 (`vector(true)`): L > |w| (`comisd` with `ja`) gives v = u,
    ///    else v = −s3·`D3U_normalise(w)`. For k = 3 the same, but with s3·`D3U_normalise(w)` (`comisd` with `jbe`).
    ///    Each other k gives v = (0, 0). A NaN length takes the path of `D3U_normalise` in the two cases.
    /// 4. The derivatives of g1 are (v.x, v.y), and of g2 (−v.x, −v.y) (`xorpd`). A g1 of the numeric type 2 (a
    ///    circle) gets s1 as its third derivative. Else a g2 of the type 2 gets −s2. A fixed-radius circle has the
    ///    type 12, thus it gets no third derivative.
    ///
    /// The original writes only these derivatives into the vectors (+88) of the two numeric geometries. The other
    /// derivatives keep the values of an earlier row, and the step limits (+104) those of the last `zero_derivatives`
    /// ([`Self::stale_step_limits`]). A point has two freedoms and a circle three, thus `write_derivative_terms`
    /// reads only the written derivatives.
    ///
    /// Measured with `gdb` in `x2_comsol_circles` (step 896): the first three `mark_resolved` calls (0x683c90) of
    /// `calculate_s_index` call this function one time each, with the root 79.
    ///
    /// # Panics
    ///
    /// For a geometry with no help vector (`DCM2_help_point` of a curve, task B.3), and for the panics of
    /// `get_dimension_points`.
    #[must_use]
    pub fn dm_derivatives_special(
        &self,
        r: [&NumericG; 2],
        ng: [&NumericGeometry; 2],
        data: &DimensionData,
        root: i32,
    ) -> [GeometryDerivatives; 2] {
        let res = &self.globals.resolutions;
        let globals = self.bond_globals();
        let view = globals.view;
        let [s1, s2, s3] = CircleRoot(root).signs();
        let [b1, b2] = r.map(|x| self.numeric_bond_geometry(x));
        let help = |b: &BondGeometry| {
            HelpVector::new(b.kind).unwrap_or_else(|| {
                panic!("the help parameter of dm_derivatives_special (0x3f4240) comes with task B.3")
            })
        };
        let (mut h1, mut h2) = (help(&b1), help(&b2));
        let tol = PointTolerances {
            linear: res.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let points = get_dimension_points_with_tolerances(&b1, &b2, data, root, &mut h1, &mut h2, &view, tol);
        let mut u = b1.value(&view) - b2.value(&view);
        let length = u.length();
        if length > res.relative {
            u = Vec2::new(u.x / length, u.y / length);
        }
        let u = u * f64::from(s3);
        let v = match points {
            0 => u,
            1..=3 => {
                let w = h1.vector(view.state, true) - h2.vector(view.state, true);
                if res.linear > w.length() {
                    u
                } else {
                    let sign = if points == 3 { s3 } else { s3.wrapping_neg() };
                    w.normalised() * f64::from(sign)
                }
            }
            _ => Vec2::ZERO,
        };
        let [g1, g2] = ng;
        let mut d1 = zero_derivatives(g1, res.linear, res.angular);
        let mut d2 = zero_derivatives(g2, res.linear, res.angular);
        d1.step_limits = self.stale_step_limits(r[0], g1);
        d2.step_limits = self.stale_step_limits(r[1], g2);
        (d1.values[0], d1.values[1]) = (v.x, v.y);
        (d2.values[0], d2.values[1]) = (-v.x, -v.y);
        if g1.kind() == 2 {
            d1.values[2] = f64::from(s1);
        } else if g2.kind() == 2 {
            d2.values[2] = f64::from(s2.wrapping_neg());
        }
        [d1, d2]
    }

    /// `DCM2_dimension_row::write_derivative(J, limits)` (slot 280, 0x709c50) for the slice. O(k) in the components.
    ///
    /// For each component k with a row number of 0 or more:
    ///
    /// 1. `dm_derivatives(ng1, ng2, data, circle_root(1), k, shared, concentric, equal)` gives the derivatives of
    ///    the two ends, with `shared` from `shared_line_angle_freedoms` (0xaba6c0). The byte +379 of the subdiagram
    ///    (`snap_special_case`) is clear. The row is not the minimum row. `use_hp_for_deriv_and_residual` (0x709b90)
    ///    is false for each type other than 6 (+236), before it reads slot 104 of the subdiagram
    ///    (`contains_pp_symmetry` or `local_subdiagram`). If it is true, [`Self::dm_derivatives_special`] gives the
    ///    derivatives. Else the reads of a part child in `dm_derivatives` go into the read log in the sequence of the
    ///    original (`System::dm_derivatives_reads`).
    /// 2. If the effective type of the data is not an angle (slot 1240, `effective_type`), a circle end (the types 2
    ///    and 12) whose bond goes to its centre (`DCM2_h_node::to_circle_centre`, 0x61dce0) gets dr = 0.
    /// 3. `write_derivative_terms` (0x708cb0) for g1 and for g2. Each end is not in a numerical set.
    /// 4. [`Self::write_variable_derivative`] (0x7098d0) for the variable of the d node. Then
    ///    [`Self::write_equal_dist_and_angle_derivative`] (0x7099b0).
    ///
    /// For an internal equal distance (+288), `dm_derivatives` gets `internal_equal_distance` and the result of
    /// `DCM2_g_node::concentric(g1, g2)` (0x48d0f0). A TANGENT (+236 is 7) whose data has a specified alignment (the
    /// bit 0x40 of +120) gets `fa_derivative` (0x4c0100) in place of `dm_derivatives`.
    ///
    /// The data of `dm_derivatives`, `fa_derivative`, and the alignment test is the data of slot 170 of the d node
    /// (the decompiled line 58): for a renormalised d node, the data of the active member of its ring
    /// ([`Self::dimension_data_owner`]).
    pub fn write_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let d_id = row.d_node("DCM2_dimension_row::write_derivative (0x709c50)");
        // Slot 170 of the d node (vtable +1360) before the loop: the reads of a renormalised d node.
        self.compute_dimension_data_reads(d_id);
        if self.write_pattern_parallel_derivative(s, row, d_id, j, limits) {
            return;
        }
        let d = &self.d_nodes[d_id];
        // The data of slot 170: the data of the active member of the ring of a renormalised d node.
        let data = &self.d_nodes[self.dimension_data_owner(d_id)].data;
        let [g1, g2] = self.d_ends(d_id);
        let r1 = Self::numeric_record(s, g1).expect("each end of a row has a record");
        let r2 = Self::numeric_record(s, g2).expect("each end of a row has a record");
        let ng1 = self.numeric_geometry(r1);
        let ng2 = self.numeric_geometry(r2);
        let fixed_alignment = d.kind == ConstraintKind::TANGENT && data.flags & flags::ALIGNMENT_SPECIFIED != 0;
        // 0x709ebd: the decompiled lines 96 thru 103 call `dm_derivatives_special` for each component.
        let special = self.use_hp_for_deriv_and_residual(s, d_id);
        // The decompiled lines 107 and 108: `an_internal_equal_distance` of the d node and
        // `DCM2_g_node::concentric(g1, g2)` (0x48d0f0) go to `dm_derivatives`.
        let internal = self.an_internal_equal_distance(d_id);
        let concentric = self.concentric_classes(g1, g2);
        // Slot 1240 (`effective_type`, 0x3ff0d0) of the d node: a row that is not an angle gives dr = 0 to each
        // circle end whose bond goes to the centre (`DCM2_h_node::to_circle_centre`, 0x61dce0).
        let first = d.bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        let not_angle = effective_type(d.data.kind) != ConstraintKind::ANGLE;
        let to_centre = [first, pair].map(|h| not_angle && self.to_circle_centre(h));
        let r = &self.globals.resolutions;
        let ctx = DerivativeContext {
            linear: r.linear,
            angular: r.angular,
            zero: r.relative,
            angle_scale: s.scales.scales[0],
            g2_byte_104: false,
        };
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let derivative_row = DerivativeRow {
                kind: data.kind,
                data_root: data.roots[1],
                circle_root: CircleRoot(d.circle_roots[1]),
                component: i32::try_from(k).unwrap_or(i32::MAX),
                shared_line_angle_freedoms: self.shared_line_angle_freedoms(s, d_id),
                concentric,
                internal_equal_distance: internal,
            };
            let [mut d1, mut d2] = if fixed_alignment {
                // `fa_derivative` (0x4c0100) does not zero the derivatives: the step limits stay.
                let [mut d1, mut d2] = self.fa_derivative([&ng1, &ng2], [g1, g2], data);
                d1.step_limits = self.stale_step_limits(r1, &ng1);
                d2.step_limits = self.stale_step_limits(r2, &ng2);
                [d1, d2]
            } else if special {
                self.dm_derivatives_special([r1, r2], [&ng1, &ng2], data, d.circle_roots[1])
            } else {
                let shared = derivative_row.shared_line_angle_freedoms;
                self.dm_derivatives_reads(data.kind, [g1, g2], shared, ctx.g2_byte_104);
                let curve = |first| self.curve_end(d_id, [r1, r2], first);
                dm_derivatives_with_curve(&ng1, &ng2, &derivative_row, &ctx, None, curve)
            };
            for (end, ng, centre) in [(&mut d1, &ng1, to_centre[0]), (&mut d2, &ng2, to_centre[1])] {
                if CIRCLE_TYPES.contains(&ng.kind()) && centre {
                    end.values[2] = 0.0;
                }
            }
            // `fa_derivative` and `dm_derivatives_special` do not zero the derivatives of the two numeric geometries.
            let zeroed = !fixed_alignment && !special;
            self.write_derivative_terms_of(s, r1, number, &d1, j, limits, zeroed);
            self.write_derivative_terms_of(s, r2, number, &d2, j, limits, zeroed);
            self.write_variable_derivative(s, self.v_variable_g(row.d), number, j);
            self.write_equal_dist_and_angle_derivative(s, d_id, number, j);
        }
    }

    /// `DCM2_derivatives::fa_derivative(ng1, ng2, data)` (0x4c00a0 is the residual, 0x4c0100 the derivative): the
    /// derivatives of the row of a TANGENT with a specified alignment. `ng` are the numeric geometries of the two
    /// ends and `g` their g nodes. A circle is the type 2 or 12, and s is −1.0 with the measured side (the bit 0x10
    /// of +120), else 1.0. O(1).
    ///
    /// - Two circles (`fa_circ_circ_derivative`, 0x4bfea0): u = `normalised(c1 − c2)` of the centres (slot 169).
    ///   The first circle gets (u.x, u.y), the second (−u.x, −u.y). Without the measured side, the two radius
    ///   components are −1.0. With it, the radius component of the first circle is 1.0 unless r2 < r1, and that of
    ///   the second is 1.0 unless r1 < r2 (`cmpnltsd` and `blendvpd`), else −1.0.
    /// - A line L and a circle C (`fa_line_circ_derivative`, 0x4bfbf0): with n the direction of L (slot 52,
    ///   `line_direction(true, true)`) and c the centre of C, C gets (s·n.y, s·(−n.x), −1.0). L gets s, negated if
    ///   the byte +120 of its numeric geometry is set, and ((c − p) · n)·s with p its reference point (+8). Then
    ///   `fa_derivative` divides the second component of L by its angle scale (+40).
    ///
    /// The line is the end that is not a circle, and g1 if neither is a circle.
    fn fa_derivative(
        &self,
        ng: [&NumericGeometry; 2],
        g: [Id<GNode>; 2],
        data: &DimensionData,
    ) -> [GeometryDerivatives; 2] {
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        let mut d = ng.map(|x| zero_derivatives(x, r.linear, r.angular));
        let circle = |x: &NumericGeometry| matches!(x.kind(), 2 | 12);
        let side = data.flags & flags::MEASURED_SIDE != 0;
        let s = if side { -1.0 } else { 1.0 };
        let (line, other) = match (circle(ng[0]), circle(ng[1])) {
            (true, true) => {
                let c2 = self.bond_geometry(g[1]).value(&view);
                let c1 = self.bond_geometry(g[0]).value(&view);
                let u = (c1 - c2).normalised();
                (d[0].values[0], d[0].values[1]) = (u.x, u.y);
                (d[1].values[0], d[1].values[1]) = (-u.x, -u.y);
                let r1 = self.bond_geometry(g[0]).radius(&view);
                let r2 = self.bond_geometry(g[1]).radius(&view);
                if side {
                    d[0].values[2] = if r2 < r1 { -1.0 } else { 1.0 };
                    d[1].values[2] = if r1 < r2 { -1.0 } else { 1.0 };
                } else {
                    d[0].values[2] = -1.0;
                    d[1].values[2] = -1.0;
                }
                return d;
            }
            (true, false) => (1, 0),
            _ => (0, 1),
        };
        let n = self.bond_geometry(g[line]).line_direction(&view, true, true);
        let perpendicular = Vec2::new(n.y, -n.x);
        let c = self.bond_geometry(g[other]).value(&view);
        d[other].values[0] = s * perpendicular.x;
        d[other].values[1] = s * perpendicular.y;
        d[line].values[0] = if ng[line].reversed { -s } else { s };
        d[line].values[1] = ((c - ng[line].reference).dot(n) * s) / ng[line].angle_scale;
        d[other].values[2] = -1.0;
        d
    }

    /// The help-parameter data of the ellipse end of the d node `d` for `dm_derivatives` (0x3f48e0). `r` gives the
    /// records of the two ends, and `first` selects g1 as the curve. O(k) in the iterations of the projection.
    ///
    /// P and P′ come from [`System::curve_end_point`]. Then `DCM2_numeric_geometry::radii_derivatives(t, …)` (0x74efc0)
    /// of the curve gives the radii components.
    ///
    /// # Panics
    ///
    /// For an offset geometry: `DCM2_numeric_geometry::offset_derivatives` (0x74efd0) gives a component of the offset
    /// (task N.3). Also for the panics of [`System::curve_end_point`] and of `radii_derivatives`.
    pub(super) fn curve_end(&self, d: Id<DNode>, r: [&NumericG; 2], first: bool) -> CurveEnd {
        let ends = r.map(|x| x.node);
        let at = self.curve_end_point(d, ends, first);
        let end = self.parametric_end(if first { r[0] } else { r[1] });
        assert!(
            !end.offset,
            "offset_derivatives (0x74efd0) of an offset geometry in dm_derivatives (0x3f48e0) comes with task N.3"
        );
        CurveEnd {
            at,
            radii: radii_derivatives(&end, at.parameter),
        }
    }

    /// `DCM2_matrix_row::write_equal_dist_and_angle_derivative(d, J, row)` (0x7099b0): the derivative of the row of an
    /// internal equal distance or angle for the size of its equal scalar. O(n) in the records of `s`.
    ///
    /// For a d node that is not an internal equal distance (+288) or angle, the function does nothing. Else slot 76
    /// gives the hes node, and the equal scalar of that hes node gives its record (g +296). With no record, or with
    /// a fixed component 0 (`fixed_type(0)` is not 0), the function does nothing. Else `J[row][column]` of the column
    /// of the component 0 gets −1.0. With the bit 0 of the byte +122 of the data
    /// ([`flags::NEGATE_POINT_DISTANCE`]) and no factorisable chirality, it gets +1.0.
    /// `DCM2_dm_factorisable_chirality(g1, g2)` (0x38d890) of the geometries of the first bond (+120) and of its pair
    /// is true unless the two are points (the type +24 is 0).
    ///
    /// Measured with `gdb` in `b4_equal_distance` (step 3) and in the step 9 of `b4e_comsol_equal_lengths`: the local
    /// subdiagram of a point has the internal distance as a v record, and the equal size is not a member or a fixed
    /// neighbour. Thus the function does nothing.
    pub fn write_equal_dist_and_angle_derivative(&self, s: &Subdiagram, d: Id<DNode>, row: usize, j: &mut Matrix) {
        let Some(EqualLink::Handler { size, .. }) = self.d_nodes[d].equal else {
            return;
        };
        let Some(r) = Self::numeric_record(s, size) else {
            return;
        };
        if super::scaling::fixed_type(r, 0) != 0 {
            return;
        }
        let column = usize::try_from(r.columns[0]).expect("a free component has a column");
        let points = self.d_ends(d).iter().all(|&g| self.geometry(g).kind.0 == 0);
        let negated = self.d_nodes[d].data.flags & flags::NEGATE_POINT_DISTANCE != 0 && points;
        let entry = j.get_mut(row, column).expect("the row and the column are in J");
        *entry = if negated { *entry + 1.0 } else { *entry - 1.0 };
    }

    /// `DCM2_dimension_row::use_hp_for_deriv_and_residual()` (0x709b90): `true` if the row of the d node `d` uses the
    /// help point for its derivatives (`dm_derivatives_special`) and its residual. O(1).
    ///
    /// 1. `DCM2_dm_is_min_dist_root(circle_root(1))` (0x2b5f50) is true if bit 6 of the root is clear. Then the result
    ///    is `false`.
    /// 2. The geometry of the first bond (+120) and of its pair (+64) must be a point (type 0) and a circle (type 2 or
    ///    12), in one of the two orders.
    /// 3. The type (+236) must be 6 (a COINCIDENT), and the byte +377 of the subdiagram ([`Subdiagram::flag_377`])
    ///    must be clear.
    /// 4. The result is slot 104 of the subdiagram: `contains_pp_symmetry` (0xaa34b0, 0) for a plain subdiagram, and
    ///    `local_subdiagram()` (0x683300, 1) for a local subdiagram.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130): the COINCIDENT row of the local subdiagram of the point 9
    /// gives 0.
    #[must_use]
    pub fn use_hp_for_deriv_and_residual(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if (node.circle_roots[1] >> 6) & 1 == 0 {
            return false;
        }
        let [t1, t2] = self.d_ends(d).map(|g| self.geometry(g).kind.0);
        let point_and_circle = match t1 {
            0 => matches!(t2, 2 | 12),
            2 | 12 => t2 == 0,
            _ => false,
        };
        point_and_circle && node.kind.0 == 6 && !s.flag_377 && s.local
    }

    /// `DCM2_matrix_row::write_variable_derivative(v, J, row)` (0x7098d0) with v = `DCM2_v_node::variable_g` of the
    /// node of the row ([`Self::v_variable_g`]). O(n) in the records.
    ///
    /// A null v, a v with no record (+296), or a component 0 that is not free (`fixed_type(0)`) gives no change. Else,
    /// with the column of the component 0, `J[row][column]` becomes J + 1.0 for a distance variable
    /// ([`Self::distance_variable`]) with the start sign 1, and J − 1.0 for each other variable.
    pub fn write_variable_derivative(&self, s: &Subdiagram, v: Option<Id<GNode>>, row: usize, j: &mut Matrix) {
        let Some(r) = v.and_then(|v| Self::numeric_record(s, v)) else {
            return;
        };
        if super::scaling::fixed_type(r, 0) != 0 {
            return;
        }
        let column = usize::try_from(r.columns[0]).expect("a free component has a column");
        let plus = self.distance_variable(r.node) && self.variable_start_sign(r.node) == 1;
        let entry = j.get_mut(row, column).expect("the row and the column are in J");
        *entry = if plus { *entry + 1.0 } else { *entry - 1.0 };
    }

    /// `DCM2_matrix_row::write_derivative_terms(J, limits, row, g, ng)` (0x708cb0): add the derivatives of one end to
    /// the row of J. O(k) in the freedoms.
    ///
    /// For each free component c (fixed type 0) with the column j: the derivative changes its sign for the angle
    /// component of a record with the byte +52. A value that is not 0.0 adds to `J[row][j]`. If the absolute value
    /// of the derivative is more than the angular resolution and the limit j is more than the step limit of c, the
    /// limit j becomes the step limit of c. The node has no offset base (slot 96), thus the derivative of c is at
    /// the index c. The angle component (`DCM2_subdiagram::angle_component` of the subdiagram `s` of the matrix) is
    /// read only for a record with the byte +52, as in the original.
    ///
    /// The record of a set member (`in_numerical_set`, [`Self::numerical_set_record`]) first changes its derivatives
    /// into the derivatives of its set (`convert_to_set_derivatives`, [`Self::convert_to_set_derivatives`]). Then the
    /// record of the set (`use_numericg` of the member) gives the components and the columns. Each row calls the
    /// conversion of an end immediately before the write of that end. A child record (+60 not 0) writes with the
    /// record of its parent, as `use_numericg` (0xab0670) gives it.
    ///
    /// Measured with `gdb` in the `matrix` seed 4899: in the third Newton step of a 33-column subdiagram,
    /// `post_iteration_check` gave the radius of the circle record 8 the fixed type 4, and its three child records kept
    /// the type 0. The J of the original has no entry in the radius column 9. The port wrote −1 in the rows 9 and 15
    /// from the child records, and the step differed by 2e-14.
    pub(crate) fn write_derivative_terms(
        &self,
        s: &Subdiagram,
        r: &NumericG,
        row: usize,
        derivatives: &GeometryDerivatives,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        self.write_derivative_terms_of(s, r, row, derivatives, j, limits, true);
    }

    /// [`Self::write_derivative_terms`] with `zeroed`: `true` if the derivative function of the row zeroed the
    /// derivatives of the numeric geometry of `r` (`zero_derivatives`, 0x74f260). Then the step limits of
    /// `derivatives` become [`NumericG::last_step_limits`]. `dm_derivatives_special` (0x3f4240) and `fa_derivative`
    /// (0x4c0100) give `false`: they read those limits and write no new ones. O(k) in the freedoms.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn write_derivative_terms_of(
        &self,
        s: &Subdiagram,
        r: &NumericG,
        row: usize,
        derivatives: &GeometryDerivatives,
        j: &mut Matrix,
        limits: &mut [f64],
        zeroed: bool,
    ) {
        if zeroed {
            r.last_step_limits.set(Some(derivatives.step_limits));
        }
        let converted;
        let (r, derivatives) = match self.numerical_set_record(s, r) {
            Some(set) => {
                converted = self.convert_to_set_derivatives(r, set, derivatives);
                (set, &converted)
            }
            None => (r, derivatives),
        };
        // `use_numericg(g)` (0xab0670) gives the parent record (+60) of a child record. The fixed types, the columns,
        // and the byte +52 come from that record: after `radius_bounds` fixes a radius of the parent (the type 4), the
        // children keep the type 0, and the original writes no derivative of that radius.
        let r = match r.children {
            0 => r,
            parent => s.record(super::children::index_record(parent)),
        };
        let angle = if r.angle_reversed {
            self.subdiagram_angle_component(s, r.node)
        } else {
            -1
        };
        for c in 0..self.subdiagram_n_freedoms(s, r.node) {
            if r.fixed.get(c).copied() != Some(0) {
                continue;
            }
            let column = usize::try_from(r.columns[c]).expect("a free component has a column");
            let mut value = derivatives.values[c];
            if r.angle_reversed && usize::try_from(angle).ok() == Some(c) {
                value = -value;
            }
            if value != 0.0 {
                // The original adds `value + J`. An addition of two values gives the same bits in the two orders.
                *j.get_mut(row, column).expect("the row and the column are in J") += value;
            }
            // `comisd |d|, A` with `ja` (0x708da8), then `comisd` with `jbe` on the two limits (0x708e64).
            let limit = derivatives.step_limits[c];
            if derivatives.values[c].abs() > self.globals.resolutions.angular && limits[column] > limit {
                limits[column] = limit;
            }
        }
    }

    /// `DCM2_subdiagram::matrix_rank(null, &estimate, &count, singular, strategy)` (0x765090). O(m·k) for the
    /// rows, and the cost of [`matrix_rank`].
    ///
    /// The function makes a zero matrix of s × s (+164) and a zero vector of n values, calls
    /// [`Self::subdiagram_derivatives`], and then `DCM2_matrix_rank(globals, g2, J, null, &estimate, &count,
    /// singular, false, strategy, null, null)` (0x6812f0). The maths frustum of the port has no LAPACK.
    ///
    /// With +372, the function first calls slot 416 of the first inequality row of the list +328. The port has no
    /// inequality row (no inequality e node), thus that step does nothing.
    ///
    /// # Panics
    ///
    /// For the panics of the derivatives.
    #[must_use]
    pub fn subdiagram_matrix_rank(&mut self, s: &Subdiagram, singular: bool, strategy: i32) -> MatrixRank {
        let side = usize::try_from(s.side).expect("the side is not negative");
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut j = Matrix::zeros(side, side);
        let mut limits = vec![0.0; n];
        self.subdiagram_derivatives(s, &mut j, &mut limits);
        self.maths_frustum_svd_line(&j);
        let r = &self.globals.resolutions;
        matrix_rank(&j, singular, strategy, r.angular, r.relative, None, None)
    }

    /// The journal line number of `DCM2_internal_maths_frustum::form_nr_svd` (0x55bac0), which `DCM2_matrix_rank`
    /// (0x6812f0) calls for `J`. O(s²) for the largest entry.
    ///
    /// `DCM2_matrix_rank` calls the frustum function only if 10ε (manager globals +104) is not more than
    /// `max |J_ij|` (`comisd` with `jbe`). The frustum function takes a line number with `D3U_journaller::next_line`
    /// (0xb6aff0) each time. It writes its two lines only with `DCM_JOU_OPT_MATHS_FRU_ON` and an external solution
    /// ([`Self::stop_at_maths_frustum_lines`]).
    ///
    /// Measured by the coordinator in `j7_comsol_variable_journal`: the two calls of `mark_resolved` (0x683c90)
    /// take the line numbers 58 and 59 and write no line.
    pub(super) fn maths_frustum_svd_line(&self, j: &Matrix) {
        if crate::branch::jbe(self.globals.resolutions.relative, j.max_absolute_value()) {
            // The reads of a part child with no cache before the call occur before its line number.
            self.app.send_frustum_reads();
            let _ = self.app.journaller().next_line();
            self.stop_at_maths_frustum_lines(j.rows(), j.cols());
        }
    }

    /// The row dependence of the trial path of `resolvable` (0xaca400): `re_init` of the
    /// `DCM2_subdiagram_row_dependence` at +200 (0x948950), `matrix_rank(+200, null, null, false, 0)` (0x765090), and
    /// `n_independent` (0x948dc0). The dependence goes into [`Subdiagram::dependence`]. The result is the number of
    /// independent rows: the rows i in 0..s with `A > d_i` (`DCM2_subdiagram_row_dependence::independent`, 0x948820,
    /// with no byte array after `re_init`). O(s²) and the cost of the decomposition.
    ///
    /// # Panics
    ///
    /// If `DCM2_matrix_rank` fails: `zero_matrix` (0x948ab0) of the dependence is not in the slice.
    pub fn subdiagram_n_independent(&mut self, s: &mut Subdiagram) -> i32 {
        let values = self.subdiagram_row_dependence(s);
        s.dependence = RowDependence::of_values(self.globals.resolutions.angular, values);
        s.dependence.n_independent()
    }

    /// The values (+24) of the row dependence after `matrix_rank(dependence, null, null, false, 0)` (0x765090): one
    /// value for each of the s rows of J. Refer to [`matrix_rank_with_dependence`]. O(s²) and the cost of the
    /// decomposition.
    ///
    /// # Panics
    ///
    /// If `DCM2_matrix_rank` fails: `zero_matrix` (0x948ab0) of the dependence is not in the slice.
    #[must_use]
    pub fn subdiagram_row_dependence(&mut self, s: &Subdiagram) -> Vec<f64> {
        // With +372, slot 416 of the first inequality row: the port has none (refer to `subdiagram_matrix_rank`).
        let side = usize::try_from(s.side).expect("the side is not negative");
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut j = Matrix::zeros(side, side);
        let mut limits = vec![0.0; n];
        self.subdiagram_derivatives(s, &mut j, &mut limits);
        self.maths_frustum_svd_line(&j);
        let r = &self.globals.resolutions;
        let (_, dependence) = matrix_rank_with_dependence(&j, false, 0, r.angular, r.relative, None, None);
        dependence.unwrap_or_else(|| zero_matrix_values(side, side))
    }
}

/// `DCM2_row_dependence::zero_matrix(k)` (0x948ab0): the values of a dependence with `count` rows after a failed
/// `DCM2_matrix_rank` (0x6812f0). The original calls it with k = max(rows, columns) of J (the decompiled line 114 of
/// 0x6812f0). The rows 0 to k − 1 get 0.5, and the other rows 1.0. Thus no row is independent. O(count).
#[must_use]
pub fn zero_matrix_values(k: usize, count: usize) -> Vec<f64> {
    (0..count).map(|i| if i < k { 0.5 } else { 1.0 }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// A point 1 at (2, 0) and a circle 2 at (0, 0) with the radius 1 and its cached value, and a COINCIDENT 10 of the
    /// two. The result gives the system, the records of the point and the circle, and the d node.
    fn point_off_circle() -> (System<crate::system::test_app::TestApp>, [NumericG; 2], Id<DNode>) {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let mut add = |app: usize, shape: Shape, value: GeometryValue| {
            s.app.shapes.insert(app, shape);
            let g = s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node");
            s.geometry_mut(g).cached = Some(value);
            g
        };
        let p = add(
            1,
            Shape::Point([2.0, 0.0]),
            GeometryValue::Point {
                position: Vec2::new(2.0, 0.0),
            },
        );
        let c = add(
            2,
            Shape::Circle([0.0, 0.0], 1.0),
            GeometryValue::Circle {
                centre: Vec2::ZERO,
                radius: 1.0,
            },
        );
        s.app.dimensions.insert(10, (DType::Coincident, 0.0));
        let d = s.add_d(AppPtr::from_addr(10), p, c).expect("add_d gives a node");
        (s, [NumericG::new(p), NumericG::new(c)], d)
    }

    /// The special derivatives of a point off its circle with the root 79 of `x2_comsol_circles` (the signs 1, 1, 1).
    ///
    /// - The point as g1: the help points are the point (2, 0) and its projection (1, 0). The minimum distance root
    ///   1 has m2 = 1, thus s2 + m2 ≠ 0 gives 3 dimension points and v = s3·(1, 0). The circle g2 gets −s2.
    /// - The circle as g1: the help points are (1, 0) and (2, 0), and m1 = −1 gives s1 + m1 = 0 and 2 dimension
    ///   points. Thus v = −s3·`D3U_normalise`(−1, 0) = (1, −0), and the circle g1 gets s1.
    #[test]
    fn the_special_derivatives_use_the_dimension_points() {
        let (s, [rp, rc], d) = point_off_circle();
        assert_eq!(CircleRoot(79).signs(), [1, 1, 1]);
        let (np, nc) = (s.numeric_geometry(&rp), s.numeric_geometry(&rc));
        let bits = |d: &GeometryDerivatives| d.values[..3].iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        let [d1, d2] = s.dm_derivatives_special([&rp, &rc], [&np, &nc], &s.d_nodes[d].data, 79);
        assert_eq!(bits(&d1), [1.0, 0.0, 0.0].map(f64::to_bits));
        assert_eq!(bits(&d2), [-1.0, -0.0, -1.0].map(f64::to_bits));
        let [d1, d2] = s.dm_derivatives_special([&rc, &rp], [&nc, &np], &s.d_nodes[d].data, 79);
        assert_eq!(bits(&d1), [1.0, -0.0, 1.0].map(f64::to_bits));
        assert_eq!(bits(&d2), [-1.0, 0.0, 0.0].map(f64::to_bits));
        // The step limits are the limits of `zero_derivatives`.
        let r = &s.globals.resolutions;
        assert_eq!(d1.step_limits, zero_derivatives(&nc, r.linear, r.angular).step_limits);
    }

    /// The maths frustum takes one journal line number for a matrix with an entry of 10ε or more, and none for a zero
    /// matrix, which `DCM2_matrix_rank` stops before the decomposition.
    #[test]
    fn the_decomposition_of_the_maths_frustum_takes_a_line_number() {
        let (s, ..) = crate::numeric::subdiagram::tests::circle_2_alone();
        let first = s.app.journaller().last_line();
        s.maths_frustum_svd_line(&Matrix::zeros(2, 2));
        assert_eq!(s.app.journaller().last_line(), first);
        let mut j = Matrix::zeros(2, 2);
        *j.get_mut(0, 1).expect("an entry of J") = s.globals.resolutions.relative;
        s.maths_frustum_svd_line(&j);
        assert_eq!(s.app.journaller().last_line(), first + 1);
    }

    /// The variable column gets −1.0, or +1.0 for a distance variable with the start sign 1. A variable with no record
    /// or with a fixed component 0 writes nothing.
    #[test]
    fn the_variable_derivative_writes_the_column_of_the_variable() {
        use dcm_types::AppPtr;
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        s.app.variables.borrow_mut().insert(99, 2.5);
        let v = s.add_free_variable(AppPtr::from_addr(99));
        let mut j = Matrix::zeros(2, 2);
        s.write_variable_derivative(&sub, Some(v), 1, &mut j);
        assert_eq!(j.get(1, 1), Some(0.0));
        let mut r = NumericG::new(v);
        r.columns = vec![1];
        r.fixed = vec![0];
        sub.g.push(r);
        s.write_variable_derivative(&sub, Some(v), 1, &mut j);
        assert_eq!(j.get(1, 1), Some(-1.0));
        sub.g.last_mut().expect("the record").fixed = vec![1];
        s.write_variable_derivative(&sub, Some(v), 1, &mut j);
        assert_eq!(j.get(1, 1), Some(-1.0));
        // A plain subdiagram does not use the help point.
        let d = sub.v[0].d_node("the test");
        assert!(!s.use_hp_for_deriv_and_residual(&sub, d));
    }

    #[test]
    fn a_zero_matrix_gives_no_independent_row() {
        let values = zero_matrix_values(2, 3);
        assert_eq!(values, [0.5, 0.5, 1.0]);
        assert_eq!(RowDependence::of_values(1.0e-8, values).n_independent(), 0);
    }

    /// The subdiagram of the line 2 after `process_for_resolve` and the jiggle of the trial path.
    fn jiggled() -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.diagnostic = true;
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
        (s, sub)
    }

    /// Each row of the free angle lines has a derivative. The angle row has only the rotation of the line 2, and the
    /// distance between the two points has only the two point columns.
    #[test]
    fn the_jacobian_of_the_free_angle_lines() {
        let (mut s, mut sub) = jiggled();
        let mut j = Matrix::zeros(4, 4);
        let mut limits = vec![0.0; 4];
        s.subdiagram_derivatives(&sub, &mut j, &mut limits);
        let nonzero = |row: usize| -> Vec<usize> { (0..4).filter(|&c| j.get(row, c) != Some(0.0)).collect() };
        let pattern: Vec<Vec<usize>> = (0..4).map(nonzero).collect();
        assert!(pattern.contains(&vec![3]), "{pattern:?}");
        assert!(pattern.contains(&vec![0, 1]), "{pattern:?}");
        assert!(limits.iter().all(|&l| l > 0.0 && l <= 2.0), "{limits:?}");
        s.relax_dimensions(&mut sub);
        let rank = s.subdiagram_matrix_rank(&sub, false, 1);
        assert_eq!((rank.rank, rank.count), (4, 0));
        assert!(rank.estimate > 0.0 && rank.estimate < 1.0);
    }

    /// A child record (+60) writes its derivatives with the fixed types of its parent, as `use_numericg` (0xab0670)
    /// gives it: a component that the parent has fixed (the type 4) gets no entry, although the child keeps the
    /// type 0 (the `matrix` seed 4899).
    #[test]
    fn a_child_record_writes_with_the_fixed_types_of_its_parent() {
        let (s, mut sub) = jiggled();
        let i = sub
            .g
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 0)
            .expect("a point member");
        let mut child = sub.g[i].clone();
        let derivatives = GeometryDerivatives {
            values: [1.0, -2.0, 0.0, 0.0, 0.0, 0.0],
            step_limits: [1.0e9; crate::measure::derivative::COMPONENTS],
        };
        let side = sub.g.iter().map(|r| r.columns.len()).sum::<usize>().max(4);
        let write = |sub: &Subdiagram, child: &NumericG| {
            let mut j = Matrix::zeros(side, side);
            let mut limits = vec![1.0e9; side];
            s.write_derivative_terms(sub, child, 0, &derivatives, &mut j, &mut limits);
            (0..side).filter(|&c| j.get(0, c) != Some(0.0)).collect::<Vec<_>>()
        };
        let columns: Vec<usize> = child
            .columns
            .iter()
            .map(|&c| usize::try_from(c).expect("a column"))
            .collect();
        assert_eq!(write(&sub, &child), columns);
        sub.g[i].fixed[1] = 4;
        child.children = i32::try_from(i + 1).expect("a small index");
        assert_eq!(write(&sub, &child), [columns[0]]);
    }

    /// The step limit is `2·S_o` for a small model, and the model size L/A for a large box.
    #[test]
    fn the_step_limit_is_twice_the_size_or_the_model_size() {
        let (s, mut sub) = jiggled();
        assert_eq!(s.derivative_step_limit(&sub), 2.0);
        sub.size_256 = 3.0;
        assert_eq!(s.derivative_step_limit(&sub), 6.0);
        sub.size_256 = 1.0e9;
        let r = &s.globals.resolutions;
        assert_eq!(s.derivative_step_limit(&sub), r.linear / r.angular);
    }

    /// Two fixed points give the box step (0xabd76b thru 0xabd78e): S′ becomes the side of their box with the
    /// origin, thus the point at (10, 1) gives the limit 2 · 10.
    #[test]
    fn two_fixed_points_give_the_box_step() {
        let (mut s, mut sub) = jiggled();
        let point = |records: &[crate::numeric::subdiagram::NumericG]| {
            records
                .iter()
                .map(|r| r.node)
                .find(|&g| s.geometry(g).kind.0 == 0)
                .expect("a point")
        };
        let (member, fixed) = (point(&sub.g), point(&sub.fixed));
        sub.fixed = vec![
            crate::numeric::subdiagram::NumericG::new(fixed),
            crate::numeric::subdiagram::NumericG::new(member),
        ];
        // The jiggle moved the member point a little out of (1, 1), thus its box side is a little more than S′ = 1.
        let limit = s.derivative_step_limit(&sub);
        assert!(limit > 2.0 && limit < 2.1, "{limit}");
        let mut moved = crate::model::transform::Transform2d::IDENTITY;
        moved.set_translation(d3u::geom::Vec2::new(9.0, 0.0));
        for t in &mut s.geometry_mut(member).slots.slots {
            *t = moved;
        }
        assert_eq!(s.derivative_step_limit(&sub), 20.0);
    }

    /// The subdiagram of the point 2 of `b4_equal_distance` with the fixed point 1, as `gdb` measures it in the step 3:
    /// the equal size has no record, thus the size column does not change. A fixed record of the equal size also
    /// gives no change.
    #[test]
    fn the_size_column_needs_an_equal_size_record_that_is_not_fixed() {
        let (s, size, internal, _) = crate::system::equal_size::tests::prepared();
        let [g1, g2] = s.d_ends(internal[0]);
        let mut sub = Subdiagram::new(g2, false);
        sub.g = vec![NumericG::new(g2)];
        sub.fixed = vec![NumericG::new(g1)];
        let mut j = Matrix::zeros(1, 1);
        s.write_equal_dist_and_angle_derivative(&sub, internal[0], 0, &mut j);
        let mut fixed = NumericG::new(size);
        fixed.fixed = vec![1];
        sub.fixed.push(fixed);
        s.write_equal_dist_and_angle_derivative(&sub, internal[0], 0, &mut j);
        assert_eq!(j, Matrix::zeros(1, 1));
    }

    /// An equal size member with an unknown component 0 gets −1.0 in its column: the internal distance of two points
    /// has no bit 0 of the data byte +122.
    #[test]
    fn the_size_column_of_an_equal_size_member_gets_minus_one() {
        let (s, size, internal, _) = crate::system::equal_size::tests::prepared();
        let mut member = NumericG::new(size);
        member.fixed = vec![0];
        member.columns = vec![1];
        let mut sub = Subdiagram::new(size, false);
        sub.g = vec![member];
        let mut j = Matrix::zeros(2, 2);
        s.write_equal_dist_and_angle_derivative(&sub, internal[0], 1, &mut j);
        assert_eq!(j.get(1, 1), Some(-1.0));
        assert_eq!(j.get(0, 1), Some(0.0));
    }
}
