//! `DCM2_singular_tangent_row` (0xB0 bytes, constructor 0x6e2e90, vtable 0xdea860, task N.3, part r): the row of a
//! point at which a line and a circle touch, and `DCM2_subdiagram::make_singular_tangent_row` (0x976c60).
//!
//! The row has one equation: the scalar product of the unit vector from the centre to the point with the direction
//! of the line, times the angle scale S/(2π). The equation is zero when the line is tangent to the circle at the
//! point. `gdb` on `c8_fillet` (step 56) measured the rows of the calls 3 and 4 of `process_for_resolve`: the
//! residual of the first iteration is 0.0033094357207607448, and the Newton loop of `solve_constraints` (0x765850)
//! converges in four iterations.
//!
//! The slots of the vtable 0xdea860 that are not the slots of a `DCM2_dimension_row` (0xde8f90) are in this file, or
//! give a named panic in their consumer. Slot 632 (0x6cf2e0) gives 1, slot 656 (`my_dnode`, 0x4566e0) gives null, and
//! the slots 368 and 392 are empty.
//!
//! The vtable offsets 440 (`omit_from_solve_overconstrained`, 0 from 0x6cf9d0) and 448
//! (`DCM2_sing_tang_para_row::omit_from_solve_constraints`, 0x6cfc40) have no function here. Their consumers are
//! `solve_constraints` (0x765850) with the mode 1, which stops with a named panic (task N.4), and
//! `solve_overconstrained` (0x7644d0) of the inequality path, which the port does not have. The iq of
//! [`System::store_singular_iq`] (+64 of the v record) has readers only in the occurrence functions (`occ_row`,
//! 0x6d3070, and `mark_occ_row`, 0x6d6800). `numerical_occs_solved` stops at a row with an occurrence (task N.4).

use core::cell::Cell;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::process::MatrixRow;
pub use super::sing_tang_para_row::SingularClass;
use super::singular_tangent::SingTangData;
use super::subdiagram::Subdiagram;
use crate::branch;
use crate::measure::derivative::{GeometryDerivatives, NumericGeometry, zero_derivatives};
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, VNode};

/// The type bits of a set (0x4000380), which `make_singular_tangent_row` (0x976c60) tests on the solve g nodes
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The factor of the error of `DCM2_vec_2d::normalised_with_error` (0xb7ffd0): the double at 0xb883f0.
const ERROR_FACTOR: f64 = 0.1;

/// The factor of the radius in `pre_iteration_check` (0x6d3570).
const HALF: f64 = 0.5;

/// The limit of the scalar product of the safe test of `pre_iteration_check` (0x6d3570).
const SAFE_PRODUCT_LIMIT: f64 = 0.9;

/// The limit of the scalar product of the end of the safe equations (0x6d3570).
const UNSAFE_PRODUCT_LIMIT: f64 = 0.01;

/// The type of a singular tangent row (slot 52, `DCM2_singular_tangent_row::type`, 0x6cee60).
pub const SINGULAR_TANGENT_ROW_TYPE: i32 = 9;

/// The fields of a `DCM2_singular_tangent_row` after the fields of `DCM2_matrix_row`. The three mutable fields are
/// cells, because the residual (slot 304) writes the error through a shared row.
#[derive(Clone, PartialEq, Debug)]
pub struct SingularTangentRow {
    /// The sing tang data (+72 thru +143)
    pub data: SingTangData,
    /// The point, the first curve, and the second curve (+152, +160, +168)
    pub g: [Id<GNode>; 3],
    /// The bits of the error of the normalisation (+144), which slot 304 writes and slot 384 reads
    pub error: Cell<u64>,
    /// The byte +70: the row uses the safe equation (the equation of its COINCIDENT)
    pub safe: Cell<bool>,
    /// The byte +71: `currently_in_singular_tangent_configuration` (0x6e2970)
    pub in_configuration: Cell<bool>,
    /// The class of the row (the vtable), with the fields of a subclass
    pub class: SingularClass,
}

/// The class of row that `make_singular_tangent_row` (0x976c60) makes for a sing tang data.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SingularPlanKind {
    /// A `DCM2_singular_tangent_row` (0x6e2e90)
    Tangent,
    /// A `DCM2_sing_tang_para_row` (0x6db000)
    TangPara,
    /// A `DCM2_singular_parametric_row` (0x6db1f0)
    Parametric,
}

/// The decision of `make_singular_tangent_row` (0x976c60) for a sing tang data: the class, the data of the row (the
/// data, or its copy with the two curves exchanged), and the flags that the function sets.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SingularPlan {
    /// The class of the row
    pub kind: SingularPlanKind,
    /// The data of the row
    pub data: SingTangData,
    /// LABEL_31: the second flag (a4) goes onto the d nodes of +8 and +16 of the data
    pub second_flag: bool,
}

impl SingularTangentRow {
    /// The double +144. O(1).
    #[must_use]
    pub fn error(&self) -> f64 {
        f64::from_bits(self.error.get())
    }
}

/// The state of one `make_rows` call for the singular tangent rows: the second flag (a4) of `process_for_resolve`
/// (0xac7e40), which `make_singular_tangent_row` sets on the two COINCIDENTs of a row, and the row that the last
/// `check_singular_tangent_row` made.
#[derive(Clone, Default, Debug)]
pub struct SingularRowState {
    /// The d nodes with the second flag
    pub flagged: Vec<Id<DNode>>,
    /// The row of the last d node, if `check_singular_tangent_row` (0x97a920) made one
    pub made: Option<SingularTangentRow>,
    /// The constructor of a `DCM2_sing_tang_para_row` (0x6db000) sets the byte +178 of the subdiagram: `make_rows`
    /// writes it
    pub modified: bool,
    /// The last d node, if `d_node_overdef_row` (0xac5090) makes a `DCM2_parametric_row` for it. `make_rows` calls
    /// the constructor, because its base `DCM2_dimension_row` part regenerates the ends first.
    pub parametric: Option<Id<DNode>>,
    /// The row of the last d node, if `d_node_row` (0xab1720) made a `DCM2_dependence_row`
    pub dependence: Option<super::dependence_row::DependenceRow>,
    /// The star of the last d node, if `d_node_row` (0xab1720) made a `DCM2_symmetry_row` for it (the types 40 and
    /// 41). `make_rows` calls the constructor of the star row.
    pub symmetry: Option<Id<GNode>>,
    /// The star of the last d node, if `d_node_row` (0xab1720) made a `DCM2_midstar_row` for it (the types 47 and
    /// 48). `make_rows` calls the constructor, because its base `DCM2_dimension_row` part regenerates the ends first.
    pub midstar: Option<Id<GNode>>,
    /// The last d node, if `d_node_row` (0xab1720) made a `DCM2_equal_direction_row` for it (the type 49).
    /// `make_rows` calls the constructor, because its base `DCM2_dimension_row` part regenerates the ends first.
    pub equal_derivative: Option<Id<DNode>>,
    /// The last d node and the class of its row, if `d_node_row` (0xab1720) made a `DCM2_fixed_parameter_row` or a
    /// `DCM2_equal_parameter_row` for it (the type 46). `make_rows` calls the constructor, because its base
    /// `DCM2_dimension_row` part regenerates the ends first.
    pub parameter: Option<(Id<DNode>, super::parameter_row::ParameterRowKind)>,
    /// The last d node, if `d_node_row` (0xab1720) made a `DCM2_curve_length_row` for it (the type 25). `make_rows`
    /// calls the constructor, because its base `DCM2_dimension_row` part regenerates the ends first.
    pub curve_length: Option<Id<DNode>>,
}

/// `DCM2_vec_2d::normalised_with_error(globals, &error)` (0xb7ffd0): the unit vector of `v` and its error. The
/// error is 1.0 for a zero length (`ucomisd` with `jp` and `jnz`), else `(E · 0.1) / |v|` with 10ε = E (manager
/// globals +104). The unit vector is `D3U_vec2::normalised` (0xb5f7f0), which agrees with [`Vec2::normalised`] for
/// each length that is not a NaN. O(1).
#[must_use]
pub fn normalised_with_error(v: Vec2, relative: f64) -> (Vec2, f64) {
    let length = v.length();
    let error = if length == 0.0 {
        1.0
    } else {
        relative * ERROR_FACTOR / v.length()
    };
    (v.normalised(), error)
}

/// The vector `v / f` of `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divide(v: Vec2, f: f64) -> Vec2 {
    Vec2::new(v.x / f, v.y / f)
}

/// `norm_diff_derivatives(p, q, &a, &b, &c, &d, limit)` (the copy 0x3d2590): the derivatives of the unit vector of
/// v = p − q with respect to p.x, p.y, q.x, and q.y. O(1).
///
/// With l = |v|: if l is more than `limit` (`comisd` with `ja`), n = v / l. Else l = 1.0 and n = v. Then
/// a = ((1, 0) − (n · v.x) / l) / l, b = ((0, 1) − (n · v.y) / l) / l, c = −a, and d = −b.
#[must_use]
pub fn norm_diff_derivatives(p: Vec2, q: Vec2, limit: f64) -> [Vec2; 4] {
    let v = p - q;
    let mut length = v.length();
    let mut n = v;
    if !branch::jbe(length, limit) {
        n = divide(n, length);
    } else {
        length = 1.0;
    }
    let a = divide(Vec2::new(1.0, 0.0) - divide(n * v.x, length), length);
    let b = divide(Vec2::new(0.0, 1.0) - divide(n * v.y, length), length);
    [a, b, -a, -b]
}

/// The line-and-circle case of `DCM2_derivatives::dm_singular_tangent_residual(g1, g2, g3, e2, e3, &error)`
/// (0x3dffc0): `(normalise(p − c) % d) · scale` and the error of the normalisation, for the point p, the centre c,
/// and the unit direction d of the line. The two orders of the line and the circle give the same equation. `scale`
/// is the angle scale S/(2π) (`*(*derivatives + 8)`). O(1).
#[must_use]
pub fn singular_tangent_residual(p: Vec2, centre: Vec2, direction: Vec2, relative: f64, scale: f64) -> (f64, f64) {
    let (n, error) = normalised_with_error(p - centre, relative);
    (n.dot(direction) * scale, error)
}

/// The line-and-circle case of `DCM2_derivatives::dm_singular_tangent_derivatives(ng1, ng2, ng3, g1, g2, g3, e2,
/// e3)` (0x3dd350, decompiled lines 612 to 711 and 787 to 880): the derivatives of the point, the line, and the
/// circle, in this order. O(1).
///
/// The function starts with `zero_derivatives(L, A)` of each numeric geometry. [`norm_diff_derivatives`] of the
/// point p and the centre c (with the limit 10ε) gives the vectors a, b, c′, and d′. Then, with the unit direction d
/// of the line:
///
/// - The point: dx = a % d, dy = b % d.
/// - The line: the rotation is `(−normalise(p − c)) × d`, divided by the angle scale L_g of the line (+40).
/// - The circle: dx = c′ % d, dy = d′ % d.
///
/// Last, each of the six values of the three geometries, in the order of the index, gets the factor S/(2π).
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn singular_tangent_derivatives(
    p: Vec2,
    centre: Vec2,
    direction: Vec2,
    geometries: [&NumericGeometry; 3],
    linear: f64,
    angular: f64,
    relative: f64,
    scale: f64,
) -> [GeometryDerivatives; 3] {
    let [point, line, circle] = geometries;
    let mut d = [point, line, circle].map(|g| zero_derivatives(g, linear, angular));
    let [a, b, c, e] = norm_diff_derivatives(p, centre, relative);
    d[0].values[0] = a.dot(direction);
    d[0].values[1] = b.dot(direction);
    d[1].values[1] = (-(p - centre).normalised()).cross(direction);
    d[1].values[1] /= line.angle_scale;
    d[2].values[0] = c.dot(direction);
    d[2].values[1] = e.dot(direction);
    for i in 0..d[0].values.len() {
        for g in &mut d {
            g.values[i] *= scale;
        }
    }
    d
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::make_singular_tangent_row(first, data, flag, flag)` (0x976c60): the row of
    /// [`Self::singular_row_plan`]. With the second flag of the plan, the d nodes of +8 and +16 of the data get the
    /// second flag first. A `DCM2_singular_tangent_row` comes from [`Self::new_singular_tangent_row`], and a
    /// `DCM2_sing_tang_para_row` from [`Self::new_sing_tang_para_row`], which can set the byte +178 of the subdiagram
    /// (`state.modified`). `zero_radius_circle` of g2 and g3 before a `DCM2_singular_tangent_row` gives a result that
    /// the function does not read. O(v) in the v records.
    ///
    /// # Panics
    ///
    /// If the plan gives no row (`find_singular_tangent_row` gives only data with a row), for a
    /// `DCM2_singular_parametric_row` (0x6db1f0, task N.3, part s), and for the panics of the constructors.
    pub fn make_singular_tangent_row(
        &self,
        s: &Subdiagram,
        data: &SingTangData,
        state: &mut SingularRowState,
    ) -> SingularTangentRow {
        let plan = self
            .singular_row_plan(s, data)
            .expect("find_singular_tangent_row gives only a sing tang data with a row");
        if plan.second_flag {
            for h in [data.hcoi1, data.hcoi2] {
                let d = self.bonds[h.expect("the data of a row has the two COINCIDENTs")].d_node;
                state.flagged.push(d);
            }
        }
        match plan.kind {
            SingularPlanKind::Tangent => self.new_singular_tangent_row(s, &plan.data),
            SingularPlanKind::TangPara => {
                let (row, modified) = self.new_sing_tang_para_row(s, &plan.data);
                state.modified |= modified;
                row
            }
            SingularPlanKind::Parametric => panic!(
                "the DCM2_singular_parametric_row (0x6db1f0) of make_singular_tangent_row (0x976c60) comes with task \
                 N.3 (part s)"
            ),
        }
    }

    /// The decision of `make_singular_tangent_row` (0x976c60) for the data `data`, or `None` for no row (null). O(n)
    /// in the records.
    ///
    /// With h48, h56, and h64 the COINCIDENT, the other COINCIDENT, and the TANGENT of the data, and "same(a, b)" for
    /// an identity class (+144) of `a` more than 0 that is the class of `b`:
    ///
    /// 1. v9 is the far node of h48 if same(far(h48), g2), else g2. v12 is the far node of h56 if same(far(h56), g3),
    ///    else g3. If same(node(h64), v9), v9 becomes node(h64) and v19 is clear, else v19 = (v9 ≠ node(h64)). If
    ///    same(far(h64), v12), v12 becomes far(h64).
    /// 2. If v19, or g3 is not far(h64): with an alias parametric g2 or g3 no row, else a `DCM2_singular_tangent_row`.
    /// 3. No alias parametric: a `DCM2_singular_tangent_row`.
    /// 4. An alias g2 only: g2 must be far(h48). If the graph node of v9 is in the subdiagram (`contains(g, true,
    ///    true)`: a member, its set, or a fixed neighbour), or v9 itself is in the subdiagram and fixed (+140 is 0), a
    ///    `DCM2_sing_tang_para_row` of the data. Else no row.
    /// 5. An alias g3 only: g3 must be far(h56). The same tests on v12 give a `DCM2_sing_tang_para_row` of the
    ///    swapped data ([`Self::swapped_sing_tang_data`]).
    /// 6. Two alias curves: g2 must be far(h48) and g3 far(h56), and the solve g nodes of g2 and g3 must not both be
    ///    sets (the type bits 0x4000380). v9 and then v12 must pass the tests of step 4. Then, with c48 and c16 the v
    ///    records of the d nodes of h48 and of +16: with the two, a `DCM2_singular_parametric_row` (and the first
    ///    flag on the d node of +16). With c48 only, a `DCM2_sing_tang_para_row` of the data, and with c16 only, of
    ///    the swapped data. These two rows get no second flag. With none, no row.
    ///
    /// The steps 2 to 5 set the second flag (LABEL_31).
    #[must_use]
    pub fn singular_row_plan(&self, s: &Subdiagram, data: &SingTangData) -> Option<SingularPlan> {
        let [_, g2, g3] = data.g.map(|g| g.expect("the data of a row has three g nodes"));
        let h48 = data.coincident.expect("the data of a row has the COINCIDENT (+48)");
        let h56 = data.other.expect("the data of a row has the other COINCIDENT (+56)");
        let h64 = data.tangent.expect("the data of a row has the TANGENT (+64)");
        let h16 = data.hcoi2.expect("the data of a row has the COINCIDENT +16");
        let (alias2, alias3) = (self.an_alias_parametric(g2), self.an_alias_parametric(g3));
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |a: Id<GNode>, b: Id<GNode>| class(a) > 0 && class(a) == class(b);
        let far48 = self.far_end(h48);
        let mut v9 = if same(far48, g2) { far48 } else { g2 };
        let far56 = self.far_end(h56);
        let mut v12 = if same(far56, g3) { far56 } else { g3 };
        let (node64, far64) = (self.bonds[h64].g_node, self.far_end(h64));
        let v19 = if same(node64, v9) {
            v9 = node64;
            false
        } else {
            v9 != node64
        };
        if same(far64, v12) {
            v12 = far64;
        }
        let plan = |kind: SingularPlanKind, data: SingTangData, second_flag: bool| SingularPlan {
            kind,
            data,
            second_flag,
        };
        let plain = plan(SingularPlanKind::Tangent, *data, true);
        if v19 || g3 != far64 {
            return (!alias2 && !alias3).then_some(plain);
        }
        let contains = |g: Id<GNode>| self.contains_member(s, g) || s.fixed.iter().any(|r| r.node == g);
        // The tests of the steps 4 to 6: the graph node in the subdiagram, else the node in the subdiagram and fixed.
        let accepted =
            |g: Id<GNode>| contains(self.graph_node(g)) || (contains(g) && self.g_nodes[g].fixed == FixedState::FIXED);
        match (alias2, alias3) {
            (false, false) => Some(plain),
            (true, false) => (g2 == far48 && accepted(v9)).then(|| plan(SingularPlanKind::TangPara, *data, true)),
            (false, true) => (g3 == far56 && accepted(v12))
                .then(|| plan(SingularPlanKind::TangPara, self.swapped_sing_tang_data(data), true)),
            (true, true) => {
                if g2 != far48 || g3 != far56 {
                    return None;
                }
                let set = |g: Id<GNode>| {
                    let node = s.record(self.use_numericg(s, g)).node;
                    self.geometry(node).type_bit & SET_TYPE_BITS != 0
                };
                if set(g2) && set(g3) {
                    return None;
                }
                if !accepted(v9) || !accepted(v12) {
                    return None;
                }
                let has_v = |h: Id<Bond>| {
                    let d = self.bonds[h].d_node;
                    s.v.iter().any(|v| v.node == VNode::D(d))
                };
                match (has_v(h48), has_v(h16)) {
                    (true, true) => Some(plan(SingularPlanKind::Parametric, *data, true)),
                    (true, false) => Some(plan(SingularPlanKind::TangPara, *data, false)),
                    (false, true) => Some(plan(
                        SingularPlanKind::TangPara,
                        self.swapped_sing_tang_data(data),
                        false,
                    )),
                    (false, false) => None,
                }
            }
        }
    }

    /// `DCM2_singular_tangent_row::DCM2_singular_tangent_row(first, data, list, 1)` (0x6e2e90): the row of `data`.
    /// O(1).
    ///
    /// The row copies the data to +72 thru +143 and the three g nodes to +152, +160, and +168. The double +144 and
    /// the byte +70 are 0. The byte +71 is `currently_in_singular_tangent_configuration` (0x6e2970): slot 52 gives
    /// 9, and with "use best code" (manager globals +19) clear the result is 1. The row numbers and the v record of
    /// the row are in [`Self::singular_matrix_row`], and the iq of the diagnostic mode is in
    /// [`Self::store_singular_iq`].
    ///
    /// # Panics
    ///
    /// With "use best code": the help points of `currently_in_singular_tangent_configuration` (task N.3, part s).
    #[must_use]
    pub fn new_singular_tangent_row(&self, s: &Subdiagram, data: &SingTangData) -> SingularTangentRow {
        let _ = s;
        let row = SingularTangentRow {
            data: *data,
            g: data.g.map(|g| g.expect("the data of a row has three g nodes")),
            error: Cell::new(0.0_f64.to_bits()),
            safe: Cell::new(false),
            in_configuration: Cell::new(false),
            class: SingularClass::Tangent,
        };
        row.in_configuration
            .set(self.currently_in_singular_tangent_configuration());
        row
    }

    /// `DCM2_singular_tangent_row::currently_in_singular_tangent_configuration()` (0x6e2970) of a row of the type 9:
    /// `true` if "use best code" is clear. O(1).
    ///
    /// # Panics
    ///
    /// With "use best code": the help points and `DCM2_derivatives::in_singular_tangent_configuration` (0x3f3e10)
    /// come with task N.3 (part s).
    #[must_use]
    pub fn currently_in_singular_tangent_configuration(&self) -> bool {
        assert!(
            !self.globals.use_best_code,
            "currently_in_singular_tangent_configuration (0x6e2970) with \"use best code\" comes with task N.3 (part s)"
        );
        true
    }

    /// The matrix row of a new singular tangent row with the first row number `first`: one row with the number
    /// `first`. The constructor (0x6e2e90) does not test the statuses and does not call `set_nrows`. It attaches the
    /// row to the v record of the d node of +48 (slot 824, `set_matrix_row`), else to the v record of the d node of
    /// +16. O(v) in the v records.
    ///
    /// # Panics
    ///
    /// If the two d nodes have no v record.
    ///
    /// The base constructor of the two parametric subclasses (0x6da900) takes the d node of +56 in place of +16.
    #[must_use]
    pub fn singular_matrix_row(&self, s: &Subdiagram, row: SingularTangentRow, first: i32) -> MatrixRow {
        let record = |h: Option<Id<Bond>>| {
            let d = self.bonds[h.expect("the data of a row has the two COINCIDENTs")].d_node;
            s.v.iter().position(|v| v.node == VNode::D(d)).map(|i| (i, d))
        };
        let second = match row.class {
            SingularClass::Tangent => row.data.hcoi2,
            SingularClass::TangPara(_) | SingularClass::Parametric => row.data.other,
        };
        let (v, d) = record(row.data.coincident)
            .or_else(|| record(second))
            .expect("a singular tangent row (0x6e2e90) with no v record of its two COINCIDENTs is not in the slice");
        let numbers = match row.class {
            SingularClass::Parametric => vec![first, first + 1],
            _ => vec![first],
        };
        MatrixRow {
            v,
            d: VNode::D(d),
            numbers,
            pp_on_l: None,
            singular: Some(row),
            pattern: None,
            star_records: Vec::new(),
            parametric: None,
            midstar: None,
            equal_derivative: None,
            parameter: None,
            scale: None,
            loop_row: None,
            curve_length: None,
            occ: false,
        }
    }

    /// The end of the constructor (0x6e2e90) in the diagnostic mode (`DCM2_subdiagram::diagnostic_mode`, the byte
    /// +177): `DCM2_singular_tangent_iq::store_iq` (0x977510). The iq holds the d nodes of +8, +16, and +64. The
    /// first of these d nodes with a v record (slot 824) gets the iq at +64 of the record. With no v record, nothing
    /// changes. O(v) in the v records.
    pub fn store_singular_iq(&self, s: &mut Subdiagram, row: &SingularTangentRow) {
        if !s.diagnostic {
            return;
        }
        let data = &row.data;
        let iq = [data.hcoi1, data.hcoi2, data.tangent]
            .map(|h| self.bonds[h.expect("the data of a row has its three bonds")].d_node);
        for d in iq {
            if let Some(v) = s.v.iter_mut().find(|v| v.node == VNode::D(d)) {
                v.singular_iq = Some(iq);
                return;
            }
        }
    }

    /// The values that the residual and the derivatives of a singular tangent row read: the point (slot 50), the
    /// centre of the circle (slot 53), and the unit direction of the line (slot 52), all in the present view, with
    /// the numeric geometries of the point, the line, and the circle. O(n) in the records.
    ///
    /// # Panics
    ///
    /// If a node has no record, and for a pair of curves that is not a line and a circle (task N.3, part s).
    fn singular_tangent_values(
        &self,
        s: &Subdiagram,
        row: &SingularTangentRow,
    ) -> (Vec2, Vec2, Vec2, [NumericGeometry; 3]) {
        let ng = row.g.map(|g| {
            let record =
                s.g.iter()
                    .chain(&s.fixed)
                    .find(|r| r.node == g)
                    .expect("each node of a singular tangent row has a record");
            self.numeric_geometry(record)
        });
        let [point, g2, g3] = ng;
        let (line, circle) = match (g2.kind(), g3.kind()) {
            (1, 2 | 12) => (g2, g3),
            (2 | 12, 1) => (g3, g2),
            (k2, k3) => panic!(
                "dm_singular_tangent_residual (0x3dffc0) of the types {k2} and {k3} comes with task N.3 (part s)"
            ),
        };
        let GeometryValue::Point { position } = point.value else {
            panic!(
                "dm_singular_tangent_residual (0x3dffc0) of a first node that is not a point comes with task N.3 (part s)"
            )
        };
        let GeometryValue::Line { direction, .. } = line.value else {
            unreachable!("the kind 1 is a line")
        };
        let GeometryValue::Circle { centre, .. } = circle.value else {
            unreachable!("the kinds 2 and 12 are circles")
        };
        (position, centre, direction, [point, line, circle])
    }

    /// `DCM2_singular_tangent_row::write_residual(r)` (slot 304, 0x71ad40). O(n) in the records.
    ///
    /// The function first calls slot 170 (`compute_dimension_data`, vtable +1360) of the d node of the COINCIDENT
    /// of the search (the bond +120, the data +48). With the byte +71 set and `use_safe_equation` (0x6de850, the byte
    /// +373 of the subdiagram and the byte +70) clear, `r[first]` gets [`singular_tangent_residual`], and the double
    /// +144 gets the error. Else the safe equation (`write_safe_residual`).
    ///
    /// # Panics
    ///
    /// For the panics of the values.
    pub fn write_singular_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let st = row.singular.as_ref().expect("a singular tangent row");
        match st.class {
            SingularClass::Tangent => {}
            SingularClass::TangPara(_) => return self.write_sing_tang_para_residual(s, row, r),
            SingularClass::Parametric => {
                panic!("DCM2_singular_parametric_row::write_residual (0x71bd90) comes with task N.3 (part s)")
            }
        }
        let d = self.singular_coincident(st);
        self.compute_dimension_data_reads(d);
        if self.use_safe_equation(s, st) || !st.in_configuration.get() {
            self.write_safe_residual(s, row, d, r);
            return;
        }
        let (p, centre, direction, _) = self.singular_tangent_values(s, st);
        let (value, error) = singular_tangent_residual(
            p,
            centre,
            direction,
            self.globals.resolutions.relative,
            s.scales.scales[0],
        );
        st.error.set(error.to_bits());
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        r[number] = value;
    }

    /// The d node of the COINCIDENT of the search of a singular tangent row (the bond +120, the data +48, then the
    /// d node +56 of the bond). O(1).
    fn singular_coincident(&self, row: &SingularTangentRow) -> Id<DNode> {
        let h = row.data.coincident.expect("the data of a row has a COINCIDENT (+48)");
        self.bonds[h].d_node
    }

    /// The safe equation of `DCM2_singular_tangent_row::write_residual(r)` (0x71ad40, the decompiled lines 39 to
    /// 53): the equation of the COINCIDENT `d` of the search. O(1).
    ///
    /// `effective_value(&type, &t, null, null)` (slot 156 of `d`, 0x403810) gives the target t from the two ends of
    /// `d`. Then `DCM2_derivatives::dm_residual(g1, g2, data, 0)` (0x3d3320) of the point (+152) and the first curve
    /// (+160), with the data of slot 170 of `d`, gives the measure m. `r[first]` gets m − t, with no wrap of an angle.
    /// The reads of a part child in `dm_residual` go into the read log.
    ///
    /// Measured with `gdb` in the `pgm` seed 303: the original takes this path more than 2000 times, with the slot
    /// 1248 function 0x403810 and the component 0.
    fn write_safe_residual(&self, s: &Subdiagram, row: &MatrixRow, d: Id<DNode>, r: &mut [f64]) {
        let st = row.singular.as_ref().expect("a singular tangent row");
        let [e1, e2] = self.d_ends(d);
        let value = |g: Id<GNode>| {
            let record = Self::numeric_record(s, g).expect("each end of the COINCIDENT has a record");
            self.numeric_geometry(record).value
        };
        let target = self.row_effective_value(d, &value(e1), &value(e2));
        let [g1, g2, _] = st.g;
        let (v1, v2) = (value(g1), value(g2));
        let data = &self.d_nodes[self.dimension_data_owner(d)].data;
        self.dm_residual_reads(data.kind, g1, g2);
        let curve = |first| self.curve_end_point(d, [g1, g2], first);
        let measure = crate::measure::residual::dm_residual_with_curve(
            &v1,
            &v2,
            data.kind,
            data.roots[1],
            0,
            self.globals.resolutions.relative,
            curve,
        );
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        r[number] = measure - target.value;
    }

    /// `DCM2_singular_tangent_row::use_safe_equation()` (0x6de850): the byte +373 of the subdiagram and the byte +70.
    /// O(1).
    #[must_use]
    pub fn use_safe_equation(&self, s: &Subdiagram, row: &SingularTangentRow) -> bool {
        s.flag_373 && row.safe.get()
    }

    /// `DCM2_singular_tangent_row::write_derivative(J, limits)` (slot 280, 0x70b440). With the byte +71 set and
    /// `use_safe_equation` clear: [`singular_tangent_derivatives`]. Else the safe equation
    /// (`safe_derivatives`). Then `write_derivative_terms` (0x708cb0) of the point, the first curve, and the
    /// second curve, in this order. O(n) in the records.
    ///
    /// # Panics
    ///
    /// For a node in a numerical set (the records of the types 7 to 10, `convert_to_set_derivatives`, task N.3,
    /// part s).
    pub fn write_singular_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let st = row.singular.as_ref().expect("a singular tangent row");
        match st.class {
            SingularClass::Tangent => {}
            SingularClass::TangPara(_) => return self.write_sing_tang_para_derivative(s, row, j, limits),
            SingularClass::Parametric => {
                panic!("DCM2_singular_parametric_row::write_derivative (0x70da60) comes with task N.3 (part s)")
            }
        }
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        if self.use_safe_equation(s, st) || !st.in_configuration.get() {
            let derivatives = self.safe_derivatives(s, st);
            self.write_singular_terms(s, st, number, &derivatives, j, limits);
            return;
        }
        let (p, centre, direction, [point, line, circle]) = self.singular_tangent_values(s, st);
        let r = &self.globals.resolutions;
        let [dp, dl, dc] = singular_tangent_derivatives(
            p,
            centre,
            direction,
            [&point, &line, &circle],
            r.linear,
            r.angular,
            r.relative,
            s.scales.scales[0],
        );
        let line_second = self.geometry(st.g[1]).kind != GeometryKind::LINE;
        let (d2, d3) = if line_second { (dc, dl) } else { (dl, dc) };
        self.write_singular_terms(s, st, number, &[dp, d2, d3], j, limits);
    }

    /// The end of `DCM2_singular_tangent_row::write_derivative` (0x70b440): `write_derivative_terms` (0x708cb0) of
    /// the point, the first curve, and the second curve with the derivatives `d`, in this order, in the row `number`.
    /// O(n) in the records.
    ///
    /// # Panics
    ///
    /// For a node in a numerical set (`convert_to_set_derivatives`, task N.3, part s).
    fn write_singular_terms(
        &self,
        s: &Subdiagram,
        st: &SingularTangentRow,
        number: usize,
        d: &[GeometryDerivatives; 3],
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        for (g, d) in st.g.iter().zip(d) {
            let record = Self::numeric_record(s, *g).expect("each node of a singular tangent row has a record");
            assert!(
                !(7..=10).contains(&self.geometry(record.node).kind.0),
                "convert_to_set_derivatives of DCM2_singular_tangent_row::write_derivative (0x70b440) comes with task \
                 N.3 (part s)"
            );
            self.write_derivative_terms(s, record, number, d, j, limits);
        }
    }

    /// The safe equation of `DCM2_singular_tangent_row::write_derivative` (0x70b440, the decompiled lines 70 to 81):
    /// the derivatives of the point, the first curve, and the second curve. O(1).
    ///
    /// The second curve (+168) gets `zero_derivatives(L, A)`. Then slot 170 of the d node of the COINCIDENT of the
    /// search, `shared_line_angle_freedoms` of that d node, `DCM2_g_node::concentric` of the point and the first
    /// curve, and `dm_derivatives(ng1, ng2, data, circle_root(1), 0, shared, concentric, false)` (0x3f48e0) of the
    /// point and the first curve. The reads of a part child in `dm_derivatives` go into the read log.
    fn safe_derivatives(&self, s: &Subdiagram, st: &SingularTangentRow) -> [GeometryDerivatives; 3] {
        use crate::measure::derivative::{DerivativeContext, DerivativeRow, dm_derivatives_with_curve};
        let records =
            st.g.map(|g| Self::numeric_record(s, g).expect("each node of a singular tangent row has a record"));
        let ng = records.map(|r| self.numeric_geometry(r));
        let res = &self.globals.resolutions;
        let zero = zero_derivatives(&ng[2], res.linear, res.angular);
        let d = self.singular_coincident(st);
        self.compute_dimension_data_reads(d);
        let data = &self.d_nodes[self.dimension_data_owner(d)].data;
        let [g1, g2, _] = st.g;
        let shared = self.shared_line_angle_freedoms(s, d);
        let row = DerivativeRow {
            kind: data.kind,
            data_root: data.roots[1],
            circle_root: CircleRoot(self.d_nodes[d].circle_roots[1]),
            component: 0,
            shared_line_angle_freedoms: shared,
            concentric: self.concentric_classes(g1, g2),
            internal_equal_distance: false,
        };
        let ctx = DerivativeContext {
            linear: res.linear,
            angular: res.angular,
            zero: res.relative,
            angle_scale: s.scales.scales[0],
            g2_byte_104: false,
        };
        self.dm_derivatives_reads(data.kind, [g1, g2], shared, ctx.g2_byte_104);
        let curve = |first| self.curve_end(d, [records[0], records[1]], first);
        let [d1, d2] = dm_derivatives_with_curve(&ng[0], &ng[1], &row, &ctx, None, curve);
        [d1, d2, zero]
    }

    /// `DCM2_singular_tangent_row::solved(r, tol1, tol2)` (slot 384, 0x6cf540): with the byte +71 clear, or with
    /// `use_safe_equation`, `tol1 > |r|`. Else `maxsd(e, tol2) > |r|` with the error e (+144). Each compare is
    /// `comisd` with `setnbe`. O(1).
    #[must_use]
    pub fn singular_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        let st = row.singular.as_ref().expect("a singular tangent row");
        match st.class {
            SingularClass::Tangent => {}
            SingularClass::TangPara(_) => return self.sing_tang_para_solved(row, r, tol1, tol2),
            SingularClass::Parametric => {
                panic!("DCM2_singular_parametric_row::solved (0x6cf720) comes with task N.3 (part s)")
            }
        }
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        let size = r[number].abs();
        if !st.in_configuration.get() || self.use_safe_equation(s, st) {
            return tol1 > size;
        }
        let e = st.error();
        let limit = if e > tol2 { e } else { tol2 };
        limit > size
    }

    /// `DCM2_singular_tangent_row::pre_iteration_check()` (slot 320, 0x6d3570): `true` if the row changes to the
    /// safe equation, thus the residuals need a new evaluation. O(n) in the records.
    ///
    /// With the byte +373 of the subdiagram clear, the result is `false`. Else `safe_equations_possible` (slot 464,
    /// 0x6d3a90) must give 1: g1 is a point, the curves are a line and a circle, and the circle root of the d node of
    /// +48 (`circle_root(1)`) is a minimum distance root. With the point p, the centre c, the base point b and the
    /// unit direction d of the line, and the radius r:
    ///
    /// - v17 = (p − b) × d, v20 = (c − b) × d, and v13 = normalise(p − c) % d.
    /// - With the byte +70 clear: if v17 > 0 and v20 > 0 and v17 > v20 + r/2, or v17 < 0 and v20 < 0 and
    ///   v20 − r/2 > v17, or |v13| > 0.9, the row changes to the safe equation (LABEL_6): the byte +70 and the byte
    ///   +383 of the subdiagram ([`Subdiagram::flag_383`]) become 1, and the result is `true`. Else `false`.
    /// - With the byte +70 set: if |v20|·0.5 > |v17| and |v13| < 0.01, the byte +70 becomes 0 and the result is
    ///   `true`. Else `false`.
    ///
    /// # Panics
    ///
    /// For the two circles of `safe_equations_possible` (the result 2): task N.3 (part s).
    #[must_use]
    pub fn singular_pre_iteration_check(&self, s: &Subdiagram, row: &MatrixRow) -> bool {
        let st = row.singular.as_ref().expect("a singular tangent row");
        if !s.flag_373 {
            return false;
        }
        match self.safe_equations_possible(st) {
            0 => return false,
            1 => {}
            _ => panic!("pre_iteration_check (0x6d3570) of two circles comes with task N.3 (part s)"),
        }
        let view = self.bond_globals().view;
        let [g0, g1, g2] = st.g;
        let (circle, line) = if self.geometry(g1).kind == GeometryKind::LINE {
            (g2, g1)
        } else {
            (g1, g2)
        };
        let p = self.bond_geometry(g0).value(&view);
        let c = self.bond_geometry(circle).value(&view);
        let lg = self.bond_geometry(line);
        let base = lg.line_base_point(&view);
        let d = lg.line_direction(&view, true, true);
        let v17 = (p - base).cross(d);
        let v20 = (c - base).cross(d);
        let v13 = (p - c).normalised().dot(d);
        if st.safe.get() {
            if v20.abs() * HALF > v17.abs() && v13.abs() < UNSAFE_PRODUCT_LIMIT {
                st.safe.set(false);
                return true;
            }
            return false;
        }
        let v14 = self.bond_geometry(circle).radius(&view) * HALF;
        let outside = (v17 > 0.0 && v20 > 0.0 && v17 > v20 + v14) || (v17 < 0.0 && v20 < 0.0 && v20 - v14 > v17);
        if outside || v13.abs() > SAFE_PRODUCT_LIMIT {
            // LABEL_6: the byte +70 and the byte +383 of the subdiagram become 1.
            st.safe.set(true);
            s.flag_383.set(true);
            return true;
        }
        false
    }

    /// `DCM2_singular_tangent_row::safe_equations_possible()` (slot 464, 0x6d3a90): 0 if g1 is not a point. For a
    /// line and a circle, 1 if `circle_root(1)` of the d node of +48 is a minimum distance root (`DCM2_dm_is_min_dist_root`),
    /// else 0. For two circles, 2 if `circle_root(1)` of the TANGENT (+64) is a root outside
    /// (`DCM2_dm_circle_root_tangent_outside`). The other pairs give 0. O(1).
    ///
    /// # Panics
    ///
    /// For two circles (task N.3, part s).
    #[must_use]
    pub fn safe_equations_possible(&self, row: &SingularTangentRow) -> i32 {
        let [g0, g1, g2] = row.g;
        if self.geometry(g0).kind != GeometryKind::POINT {
            return 0;
        }
        let circle = |k: i32| matches!(k, 2 | 12);
        let (k1, k2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        if (k1 == 1 && circle(k2)) || (k2 == 1 && circle(k1)) {
            let h = row.data.coincident.expect("the data of a row has a COINCIDENT (+48)");
            let d = self.bonds[h].d_node;
            return i32::from(CircleRoot(self.d_nodes[d].circle_roots[1]).is_minimum_distance());
        }
        assert!(
            !(circle(k1) && circle(k2)),
            "DCM2_dm_circle_root_tangent_outside of safe_equations_possible (0x6d3a90) comes with task N.3 (part s)"
        );
        0
    }

    /// `DCM2_singular_tangent_row::post_iteration_check(δ, flag)` (slot 328, 0x6e30a0): with
    /// [`Self::currently_in_singular_tangent_configuration`], the byte +71 becomes 1. The result is `true` only if
    /// the byte was 0. O(1).
    #[must_use]
    ///
    /// `currently_in_singular_tangent_configuration` of a row of a type other than 9 (the two parametric subclasses)
    /// gives 1 with no test.
    pub fn singular_post_iteration_check(&self, row: &MatrixRow) -> bool {
        let st = row.singular.as_ref().expect("a singular tangent row");
        let current = st.class != SingularClass::Tangent || self.currently_in_singular_tangent_configuration();
        if !current || st.in_configuration.get() {
            return false;
        }
        st.in_configuration.set(true);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The values of the first iteration of the call 3 of `c8_fillet` (step 56), measured with `gdb` at 0x3e015b,
    /// 0x3e0087, and 0x71ae6c: the point 4, the centre of the circle 3, and the direction of the line 1.
    fn call_3() -> (Vec2, Vec2, Vec2) {
        let v = |x: u64, y: u64| Vec2::new(f64::from_bits(x), f64::from_bits(y));
        (
            v(0x4009_a027_5254_60ab, 0x3f78_da90_d8f6_68f2),
            v(0x4009_8b21_d611_e59e, 0x3fe9_7738_ca41_9a39),
            Vec2::new(1.0, 0.0),
        )
    }

    #[test]
    fn the_residual_of_the_call_3_agrees_with_the_record() {
        let (p, c, d) = call_3();
        let relative = 10.0 * f64::EPSILON;
        let scale = f64::from_bits(0x3fd0_4c26_be3b_06cf);
        let (dot, _) = singular_tangent_residual(p, c, d, relative, 1.0);
        assert_eq!(dot.to_bits(), 0x3f8a_9db6_319b_f264);
        let (r, e) = singular_tangent_residual(p, c, d, relative, scale);
        // The residual 0.0033094357207607448 and the error 2.8113946462605983e-16 of the record.
        assert_eq!(r.to_bits(), 0.003_309_435_720_760_745_f64.to_bits());
        assert_eq!(e.to_bits(), 2.811_394_646_260_598_3e-16_f64.to_bits());
        let (n, zero) = normalised_with_error(Vec2::new(0.0, 0.0), relative);
        assert_eq!((n, zero), (Vec2::new(1.0, 0.0), 1.0));
    }

    /// The derivatives of the first iteration of the call 3, measured with `gdb` at 0x70b707 (the vectors +96 of
    /// the three numeric geometries). The line is the line 1, which is second, with the angle scale S/(2π).
    #[test]
    fn the_derivatives_of_the_call_3_agree_with_the_record() {
        let (p, c, d) = call_3();
        let scale = f64::from_bits(0x3fd0_4c26_be3b_06cf);
        let geometry = |value| NumericGeometry {
            value,
            fixed_radius: false,
            reference: Vec2::new(0.0, 0.0),
            angle_scale: scale,
            reversed: false,
        };
        let point = geometry(GeometryValue::Point { position: p });
        let line = geometry(GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: d,
        });
        let circle = geometry(GeometryValue::Circle { centre: c, radius: 0.8 });
        let relative = 10.0 * f64::EPSILON;
        let [dp, dl, dc] =
            singular_tangent_derivatives(p, c, d, [&point, &line, &circle], 1.0e-8, 1.0e-11, relative, scale);
        let bits = |g: &GeometryDerivatives| [0, 1, 2].map(|i| g.values[i].to_bits());
        assert_eq!(bits(&dp), [0x3fd4_a1a2_3e6a_ac9d, 0x3f71_2961_4a24_be4a, 0]);
        assert_eq!(bits(&dl), [0, 0xbfef_ff4e_e38b_1b00, 0]);
        assert_eq!(bits(&dc), [0xbfd4_a1a2_3e6a_ac9d, 0xbf71_2961_4a24_be4a, 0]);
        assert_eq!(dl.step_limits[1].to_bits(), 0x3fb9_9999_9999_9999);
    }

    #[test]
    fn norm_diff_derivatives_gives_the_derivatives_of_the_unit_vector() {
        let [a, b, c, d] = norm_diff_derivatives(Vec2::new(3.0, 4.0), Vec2::new(0.0, 0.0), 1.0e-15);
        // n = (0.6, 0.8), l = 5: a = ((1, 0) − n·3/5)/5, b = ((0, 1) − n·4/5)/5.
        assert_eq!(
            a,
            divide(Vec2::new(1.0, 0.0) - divide(Vec2::new(0.6, 0.8) * 3.0, 5.0), 5.0)
        );
        assert_eq!(
            b,
            divide(Vec2::new(0.0, 1.0) - divide(Vec2::new(0.6, 0.8) * 4.0, 5.0), 5.0)
        );
        assert_eq!((c, d), (-a, -b));
        // A length that is not more than the limit keeps v and the length 1.
        let [short, ..] = norm_diff_derivatives(Vec2::new(1.0e-20, 0.0), Vec2::new(0.0, 0.0), 1.0e-15);
        assert_eq!(short, Vec2::new(1.0 - 1.0e-40, 0.0));
    }

    #[test]
    fn the_derivatives_of_a_point_on_a_horizontal_line_and_a_circle() {
        let (p, c, d) = call_3();
        let geometry = |value| NumericGeometry {
            value,
            fixed_radius: false,
            reference: Vec2::new(0.0, 0.0),
            angle_scale: 0.25,
            reversed: false,
        };
        let point = geometry(GeometryValue::Point { position: p });
        let line = geometry(GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: d,
        });
        let circle = geometry(GeometryValue::Circle { centre: c, radius: 0.8 });
        let scale = 0.5;
        let [dp, dl, dc] =
            singular_tangent_derivatives(p, c, d, [&point, &line, &circle], 1.0e-8, 1.0e-11, 1.0e-15, scale);
        let [a, b, ca, cb] = norm_diff_derivatives(p, c, 1.0e-15);
        assert_eq!(dp.values[..2], [a.dot(d) * scale, b.dot(d) * scale]);
        assert_eq!(dc.values[..3], [ca.dot(d) * scale, cb.dot(d) * scale, 0.0]);
        let n = (p - c).normalised();
        assert_eq!(dl.values[..2], [0.0, (-n).cross(d) / 0.25 * scale]);
        assert_eq!(dl.step_limits[1], core::f64::consts::FRAC_PI_8 * 0.25);
        assert_eq!(dp.step_limits[0], 1.0e-8 / 1.0e-11);
    }
}
