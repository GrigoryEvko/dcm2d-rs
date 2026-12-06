//! The parametric singular tangent rows of `DCM2_subdiagram::make_singular_tangent_row` (0x976c60, task N.3, part
//! s): the `DCM2_sing_tang_para_row` (0xC8 bytes, vtable 0xdeb380, constructor 0x6db000) of a point at which a
//! parametric curve touches a line, a circle, or a second parametric curve, and the
//! `DCM2_singular_parametric_row` (vtable 0xdeb640, constructor 0x6db1f0) of two parametric curves.
//!
//! The two classes are subclasses of the `DCM2_singular_tangent_row`, with the base constructor 0x6da900. That
//! constructor copies the data and the three g nodes as 0x6e2e90 does, but it writes the row numbers `first`,
//! `first + 1`, … with no test of the statuses, the byte +70 = 0 and the byte +71 = 1 (in the configuration), and no
//! error (+144). The row attaches to the v record of the d node of the COINCIDENT of +48, else to the v record of the
//! d node of the other COINCIDENT (+56). The slots of the vtable 0xdeb380 that differ from the slots of the base:
//!
//! | Slot | `DCM2_sing_tang_para_row` | `DCM2_singular_parametric_row` |
//! |---|---|---|
//! | 232, `parameter_with_base` | 0x6d4ee0: the numeric parameter of +176 for g2 | 0x6d4f40: +176 for g2, +184 for g3 |
//! | 256, `pre_verify_row_numbers` | 0x6d5fa0: a flag on the TANGENT for an alias g3 | the base 0x6cf0f0 |
//! | 280, `write_derivative` | 0x70d860 | 0x70da60 |
//! | 288, 296, the second derivatives | 0x707a70, 0x704950 | 0x7081b0, 0x7049d0 |
//! | 304, `write_residual` | 0x71bd00 | 0x71bd90 |
//! | 384, `solved` | 0x6cf690 | 0x6cf720: the two rows with tol1 |
//! | 392, `variables_at_compute_success` | 0x6d1bf0 | 0x6d1b50 |
//! | 416, `type` | 0x6ceeb0: 14 | 0x6ceec0: 15 |
//! | 432, `get_parameters` | 0x6d3d70 | 0x6d3a20 |
//! | 584, `possible_occ_row` | 0x6cfce0: 0 | the same |
//! | 648, `set_allow_move_off_dcon` | 0x6d3060 | 0x6d0000 |
//!
//! The slots 208, 216, and 224 (`numeric_parameter`, `n_numeric_parameters`) and 272 (`allocate_variables`) are the
//! base functions: the rows own no unknown. The help parameter of a `DCM2_sing_tang_para_row` (+176) is the help
//! parameter of the parametric row of its TANGENT if that row is in the subdiagram (`get_parameters`), else a fixed
//! parameter of the row (+192 is set).
//!
//! # The measured path (`gdb` in the `wide` session 18051)
//!
//! A point concentric to an ellipse, and a NORMAL of a line and the ellipse: each `make_singular_tangent_row` gets
//! the ellipse as g2 and the line as g3, and makes a `DCM2_sing_tang_para_row`. Then `pre_verify_row_numbers`,
//! `get_parameters` (with +176 null: the TANGENT is in the subdiagram), and `write_derivative` run.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::parametric_row::{NumericParameter, SubdiagramParameter};
use super::process::{MatrixRow, required};
use super::singular_tangent::SingTangData;
use super::singular_tangent_row::{SingularTangentRow, norm_diff_derivatives};
use super::solve::RowAt;
use super::subdiagram::Subdiagram;
use crate::measure::derivative::normalise;
use crate::measure::parametric::{
    CurveData, ParametricContext, ParametricDerivatives, ParametricEnd, radii_derivatives, zero_parametric_derivatives,
};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode, VNode};

/// The type of a `DCM2_sing_tang_para_row`: slot 52 (`type`, 0x6ceeb0) gives 14.
pub const SING_TANG_PARA_ROW_TYPE: i32 = 14;

/// The type of a `DCM2_singular_parametric_row`: slot 52 (`type`, 0x6ceec0) gives 15.
pub const SINGULAR_PARAMETRIC_ROW_TYPE: i32 = 15;

/// The bit 1 of the flags +296 of a d node, which the constructor 0x6db000 tests on the TANGENT
const D_FLAG_2: u32 = 2;

/// The class of a singular tangent row.
#[derive(Clone, PartialEq, Debug)]
pub enum SingularClass {
    /// A `DCM2_singular_tangent_row` (vtable 0xdea860, type 9)
    Tangent,
    /// A `DCM2_sing_tang_para_row` (vtable 0xdeb380, type 14)
    TangPara(TangPara),
    /// A `DCM2_singular_parametric_row` (vtable 0xdeb640, type 15)
    Parametric,
}

/// The fields of a `DCM2_sing_tang_para_row` after the fields of the `DCM2_singular_tangent_row`.
#[derive(Clone, PartialEq, Debug)]
pub struct TangPara {
    /// The help parameter +176 that the row owns (the byte +192 is set): a fixed parameter of the TANGENT bond (+184)
    /// on g2, from the constructor
    pub own: Option<SubdiagramParameter>,
    /// `get_parameters` (slot 432, 0x6d3d70) found the help parameter of the TANGENT bond (+184) in a parametric row
    /// of the subdiagram (`subdiagram_parameter_for`, slot 240, 0x6ceca0), which +176 then holds
    pub shared: bool,
}

/// A point or the centre of a circle: slot 169 (`value(true)`) of a numeric geometry, slot 50 of a point geometry.
///
/// # Panics
///
/// For a geometry that is not a point or a circle.
fn position(value: &GeometryValue, reader: &str) -> Vec2 {
    match *value {
        GeometryValue::Point { position } => position,
        GeometryValue::Circle { centre, .. } => centre,
        other => panic!("{reader} reads a point or the centre of a circle, not {other:?}"),
    }
}

/// The direction of a line (slot 52 with `true`, `true`).
///
/// # Panics
///
/// For a geometry that is not a line.
fn line_direction(value: &GeometryValue, reader: &str) -> Vec2 {
    match *value {
        GeometryValue::Line { direction, .. } => direction,
        other => panic!("{reader} reads the direction of a line, not {other:?}"),
    }
}

/// `D3U_vec2::operator/(double)` (`divpd`).
fn div(v: Vec2, s: f64) -> Vec2 {
    Vec2::new(v.x / s, v.y / s)
}

/// The vector (v.y, −v.x): the constructor `D3U_vec2(v.y, −v.x)` of the original.
const fn perp(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// The class of the type of g3 in the switch of `dm_sing_tang_para_residual` and `dm_sing_tang_para_derivatives`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Third {
    /// The type 1
    Line,
    /// The types 2 and 12
    Circle,
    /// The types 3 to 6 and 18 to 21
    Parametric,
    /// Each other type
    Other,
}

/// The class of the type `kind` of g3. O(1).
const fn third(kind: i32) -> Third {
    match kind {
        1 => Third::Line,
        2 | 12 => Third::Circle,
        3..=6 | 18..=21 => Third::Parametric,
        _ => Third::Other,
    }
}

/// `DCM2_derivatives::dm_sing_tang_para_residual(g1, g2, g3, curve)` (0x3e2280): the residual of a point p (slot 50 of
/// g1) at the point P(t) of the curve data of g2, for the type of g3. O(1).
///
/// - A line g3: (p − P) % d, with d the direction of the line.
/// - A circle g3: T = P′, divided by |P′| if |P′| > 10ε (`operator/=`). The result is `D3U_normalise(p − c) % T`
///   times the angle scale S/(2π), with c the centre.
/// - A parametric g3: |p − P|.
/// - Each other type: (L / A) · S/(2π), with L and A the linear and the angular resolutions of g1.
///
/// The values L, A, and 10ε are the manager globals +88, +96, and +104 of g1. `scale` is S/(2π) of the derivative
/// scales (`*(*this + 8)`).
#[must_use]
pub fn dm_sing_tang_para_residual(
    p: Vec2,
    g3: &GeometryValue,
    kind3: i32,
    curve: &CurveData,
    resolutions: (f64, f64, f64),
    scale: f64,
) -> f64 {
    let (linear, angular, zero) = resolutions;
    let reader = "dm_sing_tang_para_residual (0x3e2280)";
    match third(kind3) {
        Third::Line => (p - curve.point).dot(line_direction(g3, reader)),
        Third::Circle => {
            let length = curve.first.length();
            let mut t = curve.first;
            if length > zero {
                t = div(t, length);
            }
            let centre = position(g3, reader);
            normalise(p - centre).dot(t) * scale
        }
        Third::Parametric => (p - curve.point).length(),
        Third::Other => linear / angular * scale,
    }
}

/// `DCM2_derivatives::dm_sing_tang_para_derivatives(ng1, ng2, ng3, curve)` (0x3e06d0): the derivatives of the point
/// g1, the parametric curve g2 (with +24 of its numeric geometry, the derivative for the help parameter), and g3, in
/// this order. O(1).
///
/// The three numeric geometries start with `zero_derivatives(L, A)` ([`zero_parametric_derivatives`]). The
/// geometry of g2 must have no offset (`offset_derivatives` gives 0). With p the point (slot 169 of g1), the curve
/// data P, P′ of g2, `ref` the reference point (+8) of g2, and the radii derivatives (dPa, dTa, dPb, dTb) of an
/// ellipse g2 ([`radii_derivatives`]):
///
/// - A line g3, with d its direction: g1 gets d, g2 gets −d, its angle (P − ref) × d, (−dPa) % d, and (−dPb) % d,
///   and +24 = (−P′) % d. g3 gets the rotation (−(p − P)) % (d.y, −d.x), divided by the angle scale of g3 (+40).
/// - A circle g3, with c its centre: if 10ε > |p − c|, the function returns. Else n = (p − c) / |p − c|, and
///   `norm_diff_derivatives(p, c, 10ε)` gives a, b, a′, and b′. With (T, T′) of
///   `DCM2_parametric_derivatives` ([`CurveData::tangents`]): g1 gets (a % T, b % T), g2 its angle n % (T.y, −T.x),
///   n % dTa, and n % dTb, and +24 = n % T′. g3 gets (a′ % T, b′ % T).
/// - A parametric g3: if 10ε > |p − P|, the function returns. Else, with m = `D3U_normalise(p − P)`: g1 gets m, g2
///   gets −m, its angle ((P − ref) × (p − ref)) / |p − P|, (−dPa) % m, and (−dPb) % m, and +24 = (−P′) % m.
/// - Each other type: no derivative.
///
/// Then the angle component 2 of g2 divides by the angle scale of g2. For a circle and the other types, each of the
/// six components of g1, g2, and g3 (in the order of the index, then of the geometry) and +24 of g2 get the factor
/// S/(2π) (`ctx.angle_scale`).
///
/// # Panics
///
/// For a g2 with an offset type bit (`offset_derivatives`, task N.3), and for the panics of [`radii_derivatives`].
#[must_use]
pub fn dm_sing_tang_para_derivatives(
    ends: [&ParametricEnd; 3],
    curve: &CurveData,
    ctx: &ParametricContext,
) -> [ParametricDerivatives; 3] {
    let reader = "dm_sing_tang_para_derivatives (0x3e06d0)";
    let [e1, e2, e3] = ends;
    let p = position(&e1.value, reader);
    let mut d = ends.map(|e| zero_parametric_derivatives(e, ctx.linear, ctx.angular));
    assert!(
        !e2.offset,
        "offset_derivatives (0x74efd0) of an offset geometry in {reader} comes with task N.3"
    );
    let t = curve.t;
    let q = curve.point;
    let scaled = match third(e3.kind) {
        Third::Line => {
            let dir = line_direction(&e3.value, reader);
            d[0].end.values[0] = dir.x;
            d[0].end.values[1] = dir.y;
            d[1].end.values[0] = -dir.x;
            d[1].end.values[1] = -dir.y;
            d[1].end.values[2] = (q - e2.reference).cross(dir);
            if let Some(r) = radii_derivatives(e2, t) {
                d[1].end.values[3] = (-r.point_major).dot(dir);
                d[1].end.values[4] = (-r.point_minor).dot(dir);
            }
            d[1].parameter = (-curve.first).dot(dir);
            d[2].end.values[1] = (-(p - q)).dot(perp(dir));
            d[2].end.values[1] /= e3.angle_scale;
            false
        }
        Third::Circle => {
            let centre = position(&e3.value, reader);
            let w = p - centre;
            let length = w.length();
            if ctx.zero > length {
                return d;
            }
            let n = div(w, length);
            let [a, b, a2, b2] = norm_diff_derivatives(p, centre, ctx.zero);
            let (tangent, turn) = curve.tangents(ctx.zero);
            d[0].end.values[0] = a.dot(tangent);
            d[0].end.values[1] = b.dot(tangent);
            d[1].end.values[2] = n.dot(perp(tangent));
            if let Some(r) = radii_derivatives(e2, t) {
                d[1].end.values[3] = n.dot(r.tangent_major);
                d[1].end.values[4] = n.dot(r.tangent_minor);
            }
            d[1].parameter = n.dot(turn);
            d[2].end.values[0] = a2.dot(tangent);
            d[2].end.values[1] = b2.dot(tangent);
            true
        }
        Third::Parametric => {
            let w = p - q;
            let length = w.length();
            if ctx.zero > length {
                return d;
            }
            let m = normalise(w);
            d[0].end.values[0] = m.x;
            d[0].end.values[1] = m.y;
            d[1].end.values[0] = -m.x;
            d[1].end.values[1] = -m.y;
            d[1].end.values[2] = (q - e2.reference).cross(p - e2.reference) / length;
            d[1].parameter = (-curve.first).dot(m);
            if let Some(r) = radii_derivatives(e2, t) {
                d[1].end.values[3] = (-r.point_major).dot(m);
                d[1].end.values[4] = (-r.point_minor).dot(m);
            }
            false
        }
        Third::Other => true,
    };
    d[1].end.values[2] /= e2.angle_scale;
    if scaled {
        for i in 0..d[0].end.values.len() {
            for g in &mut d {
                g.end.values[i] *= ctx.angle_scale;
            }
        }
        d[1].parameter *= ctx.angle_scale;
    }
    d
}

impl<F: Application> System<F> {
    /// The base constructor `DCM2_singular_tangent_row(data, first, list, k)` (0x6da900) of the two parametric rows,
    /// with the class `class`: the byte +71 is set, and the error +144 is 0. O(1).
    #[must_use]
    pub fn new_singular_subclass_row(data: &SingTangData, class: SingularClass) -> SingularTangentRow {
        SingularTangentRow {
            data: *data,
            g: data.g.map(|g| g.expect("the data of a row has three g nodes")),
            error: core::cell::Cell::new(0.0_f64.to_bits()),
            safe: core::cell::Cell::new(false),
            in_configuration: core::cell::Cell::new(true),
            class,
        }
    }

    /// `DCM2_sing_tang_para_row::DCM2_sing_tang_para_row(first, data, list)` (0x6db000): the row of `data`, with the
    /// alias parametric g2. O(v) in the v records.
    ///
    /// 1. The base constructor 0x6da900 ([`Self::new_singular_subclass_row`]), +176 null, and the byte +192 clear.
    ///    +184 gets the TANGENT bond (+64 of the data).
    /// 2. If the d node D of the TANGENT has the bit 1 of +296, or D has no v record in the subdiagram, or its record
    ///    is not `required(false)`: +176 gets a new `DCM2_subdiagram_parameter(h, numeric_geom(g2), subdiagram)`
    ///    (0xacf1e0) of the TANGENT bond h, and +192 is set ([`Self::fixed_subdiagram_parameter`]).
    /// 3. `enquire_help_point` (slot 16 of the dimension data, slot 1360 of the d node) of D and of the d node of the
    ///    other COINCIDENT (+56) for the geometry of g3: if the two give a help parameter (not a vector,
    ///    `am_i_a_vector`), and |t1 − t2| is more than the parametric accuracy of g3 (slot 187), the byte +178 of the
    ///    subdiagram becomes 1 ([`Self::sing_tang_para_help_parameters_differ`]). The second result is this test, and
    ///    the caller writes the byte.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::fixed_subdiagram_parameter`] and
    /// [`Self::sing_tang_para_help_parameters_differ`].
    #[must_use]
    pub fn new_sing_tang_para_row(&self, s: &Subdiagram, data: &SingTangData) -> (SingularTangentRow, bool) {
        let h = data.tangent.expect("the data of a row has the TANGENT (+64)");
        let d = self.bonds[h].d_node;
        let record = s.v.iter().find(|v| v.node == VNode::D(d));
        let own = (self.d_nodes[d].flags & D_FLAG_2 != 0 || !record.is_some_and(required))
            .then(|| self.fixed_subdiagram_parameter(s, h));
        let modified = self.sing_tang_para_help_parameters_differ(data);
        let row = Self::new_singular_subclass_row(data, SingularClass::TangPara(TangPara { own, shared: false }));
        (row, modified)
    }

    /// `DCM2_subdiagram_parameter(h, ng, subdiagram)` (0xacf1e0) of the bond `h` with the numeric geometry of its g
    /// node: a fixed help parameter. O(1).
    ///
    /// The byte +72 is set, and the byte +73 is clear. The numeric parameter is `DCM2_numeric_parameter(g, true,
    /// false, unmapped, side)` with the data of the d node of `h`, and with no t node (+48) its value comes from
    /// `dm_parametric_dimension_point` of the end of `h` ([`Self::initialise_parameter_value`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::initialise_parameter_value`].
    #[must_use]
    pub fn fixed_subdiagram_parameter(&self, s: &Subdiagram, h: Id<Bond>) -> SubdiagramParameter {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        let data = &self.d_nodes[d].data;
        let help = data.parameters[end];
        let unmapped = help.is_some_and(|e| e.help.unmapped);
        let side = help.map_or(super::parametric_row::NO_DISCON_SIDE, |e| {
            super::parametric_row::end_discon_side(e.mask)
        });
        let mut p = SubdiagramParameter {
            bond: h,
            g,
            record: self.numeric_geom_record(s, g),
            end,
            alias: true,
            temporary_t: false,
            numeric: NumericParameter::new(true, false, unmapped, side),
        };
        self.initialise_parameter_value(d, &mut p);
        p
    }

    /// The help parameter of the end of the d node `d` whose geometry is the geometry of `g`: `enquire_help_point`
    /// (slot 16 of the dimension data, 0x382d00) with `am_i_a_vector` (slot 9 of the help object). `None` for a type
    /// that is not in the mask 0x3C107C, for no end, and for a help vector. O(1).
    fn enquired_help_parameter(&self, d: Id<DNode>, g: Id<GNode>) -> Option<f64> {
        let kind = self.geometry(g).kind.0;
        let in_mask = u32::try_from(kind)
            .ok()
            .filter(|&k| k <= 21)
            .is_some_and(|k| 0x3C_107C >> k & 1 != 0);
        if !in_mask {
            return None;
        }
        let geometry = self.g_nodes[g].geometry;
        let end = self.d_nodes[d]
            .bonds
            .iter()
            .position(|&b| self.matches_fp(self.g_nodes[self.bonds[b].g_node].geometry, geometry))?;
        let data = &self.d_nodes[d].data;
        if data.vectors[end].is_some() {
            return None;
        }
        data.parameters[end].map(|e| e.help.parameter(self.globals.apply_state, true))
    }

    /// Step 3 of the constructor 0x6db000: `true` if the TANGENT and the other COINCIDENT (+56) of `data` have help
    /// parameters on g3 that differ by more than the parametric accuracy of g3 (slot 187). O(1).
    ///
    /// # Panics
    ///
    /// For two help parameters on a g3 that is not an ellipse or a spline (slot 187, task N.3).
    #[must_use]
    pub fn sing_tang_para_help_parameters_differ(&self, data: &SingTangData) -> bool {
        let g3 = data.g[2].expect("the data of a row has three g nodes");
        let tangent = self.bonds[data.tangent.expect("the data of a row has the TANGENT (+64)")].d_node;
        let other = self.bonds[data.other.expect("the data of a row has the other COINCIDENT (+56)")].d_node;
        let Some(t1) = self.enquired_help_parameter(tangent, g3) else {
            return false;
        };
        let Some(t2) = self.enquired_help_parameter(other, g3) else {
            return false;
        };
        let accuracy = match self.geometry(g3).kind {
            crate::model::kinds::GeometryKind::SPLINE => {
                self.spline(g3).limits.accuracy(self.globals.resolutions.relative)
            }
            other => panic!(
                "slot 187 (the parametric accuracy) of the geometry type {} in the constructor of \
                 DCM2_sing_tang_para_row (0x6db000) comes with task N.3",
                other.0
            ),
        };
        (t1 - t2).abs() > accuracy
    }

    /// The help parameter (+176) of the `DCM2_sing_tang_para_row` `st` of `s`: the parameter that the row owns, else
    /// the parameter of the TANGENT bond (+184) in its parametric row. O(m) in the rows.
    ///
    /// # Panics
    ///
    /// For a row of a different class, and for a row with no parameter before `get_parameters`.
    #[must_use]
    pub fn sing_tang_para_parameter<'a>(
        &self,
        s: &'a Subdiagram,
        st: &'a SingularTangentRow,
    ) -> &'a SubdiagramParameter {
        let SingularClass::TangPara(fields) = &st.class else {
            panic!("the help parameter +176 of a singular tangent row that is not a DCM2_sing_tang_para_row")
        };
        if let Some(own) = &fields.own {
            return own;
        }
        assert!(
            fields.shared,
            "the help parameter +176 of a DCM2_sing_tang_para_row before get_parameters (0x6d3d70)"
        );
        let h = st.data.tangent.expect("the data of a row has the TANGENT (+64)");
        s.rows
            .iter()
            .find_map(|row| subdiagram_parameter_for(row, h))
            .expect("the parametric row of the TANGENT of a DCM2_sing_tang_para_row is in the subdiagram")
    }

    /// `DCM2_sing_tang_para_row::get_parameters()` (slot 432, 0x6d3d70) of the row `index` of `s`. O(m) in the rows.
    ///
    /// A row with +176 gives 1. Else slot 240 (`subdiagram_parameter_for(h)`) of each row from the head of the list
    /// +304, with h the TANGENT bond (+184), gives the first help parameter: `DCM2_parametric_row::subdiagram_parameter_for`
    /// (0x6ceca0) gives its help parameter +80 or +88 whose bond (+32) is h, and the base function (0x4566a0) of
    /// each other class gives null. Then, for an alias parametric g3, `find_numeric_parameter` of the TANGENT d node
    /// and g3 gets a new value from `dm_parametric_dimension_point` of the end of the pair of the other COINCIDENT.
    ///
    /// # Panics
    ///
    /// If no row has the help parameter (the original then reads +176 as null), and for an alias parametric g3 (the
    /// value of the numeric parameter of a different row, task N.3, part s).
    pub fn sing_tang_para_get_parameters(&self, s: &mut Subdiagram, index: usize) {
        let st = s.rows[index].singular.as_ref().expect("a singular tangent row");
        let SingularClass::TangPara(fields) = &st.class else {
            return;
        };
        if fields.own.is_some() || fields.shared {
            return;
        }
        let h = st.data.tangent.expect("the data of a row has the TANGENT (+64)");
        let g3 = st.g[2];
        let found = s.rows.iter().any(|row| subdiagram_parameter_for(row, h).is_some());
        assert!(
            found,
            "get_parameters (0x6d3d70) of a DCM2_sing_tang_para_row whose TANGENT has no parametric row in the \
             subdiagram (the original reads +176 as null)"
        );
        assert!(
            !self.an_alias_parametric(g3),
            "get_parameters (0x6d3d70) of a DCM2_sing_tang_para_row with an alias parametric g3 (the value of \
             find_numeric_parameter) comes with task N.3 (part s)"
        );
        if let Some(SingularClass::TangPara(fields)) = s.rows[index].singular.as_mut().map(|st| &mut st.class) {
            fields.shared = true;
        }
    }

    /// `get_parameters` (slot 432) of each singular tangent row of `s` from the head of the list +304: only a
    /// `DCM2_sing_tang_para_row` acts ([`Self::sing_tang_para_get_parameters`]). O(m²) in the rows.
    ///
    /// # Panics
    ///
    /// For a `DCM2_singular_parametric_row` (0x6d3a20, task N.3, part s), and for the panics of
    /// [`Self::sing_tang_para_get_parameters`].
    pub fn singular_get_parameters(&self, s: &mut Subdiagram) {
        for at in s.rows_from_head() {
            let RowAt::Matrix(i) = at else {
                continue;
            };
            let Some(st) = &s.rows[i].singular else {
                continue;
            };
            assert!(
                st.class != SingularClass::Parametric,
                "DCM2_singular_parametric_row::get_parameters (0x6d3a20) comes with task N.3 (part s)"
            );
            self.sing_tang_para_get_parameters(s, i);
        }
    }

    /// The inputs of the measures of a `DCM2_sing_tang_para_row`: the numeric geometries of g1, g2, and g3
    /// (`numeric_geom`), and the curve data of the help parameter (`pt_on_curve`). O(n) in the records.
    fn sing_tang_para_inputs(&self, s: &Subdiagram, st: &SingularTangentRow) -> ([ParametricEnd; 3], CurveData) {
        let ends =
            st.g.map(|g| self.parametric_end(s.record(self.numeric_geom_record(s, g))));
        let curve = self.pt_on_curve(self.sing_tang_para_parameter(s, st));
        (ends, curve)
    }

    /// `DCM2_sing_tang_para_row::write_residual(r)` (slot 304, 0x71bd00): `r[first]` gets
    /// [`dm_sing_tang_para_residual`] of the geometries of g1, g2, and g3 (+208 of the g nodes) and the curve data of
    /// the help parameter (+176). O(m) in the rows.
    pub fn write_sing_tang_para_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let st = row.singular.as_ref().expect("a singular tangent row");
        let curve = self.pt_on_curve(self.sing_tang_para_parameter(s, st));
        let reader = "DCM2_sing_tang_para_row::write_residual (0x71bd00)";
        let p = position(&self.node_present_value(st.g[0]), reader);
        let g3 = self.node_present_value(st.g[2]);
        let res = &self.globals.resolutions;
        let value = dm_sing_tang_para_residual(
            p,
            &g3,
            self.geometry(st.g[2]).kind.0,
            &curve,
            (res.linear, res.angular, res.relative),
            s.scales.scales[0],
        );
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        r[number] = value;
    }

    /// `DCM2_sing_tang_para_row::write_derivative(J, limits)` (slot 280, 0x70d860): [`dm_sing_tang_para_derivatives`],
    /// then `write_derivative_terms` (0x708cb0) of g1, g2, and g3 (each after `convert_to_set_derivatives` for a node
    /// in a numerical set), and `write_parameter_derivative(row, J, limits, true, false)` (0xad0600) of the help
    /// parameter (+176). O(n) in the records.
    ///
    /// `write_parameter_derivative` reads +24 and +32 of the numeric geometry of the help parameter (+24), which is the
    /// numeric geometry of g2 that the derivatives wrote.
    ///
    /// # Panics
    ///
    /// If the record of the help parameter is not the record of g2 (the original then reads +24 of a numeric geometry
    /// that the derivatives did not write), and for the panics of the derivatives.
    pub fn write_sing_tang_para_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let st = row.singular.as_ref().expect("a singular tangent row");
        let (ends, curve) = self.sing_tang_para_inputs(s, st);
        let ctx = self.parametric_context(s);
        let derivatives = dm_sing_tang_para_derivatives([&ends[0], &ends[1], &ends[2]], &curve, &ctx);
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        for (g, d) in st.g.iter().zip(&derivatives) {
            let record = s.record(self.numeric_geom_record(s, *g));
            self.write_derivative_terms(s, record, number, &d.end, j, limits);
        }
        let parameter = self.sing_tang_para_parameter(s, st);
        assert!(
            parameter.record == self.numeric_geom_record(s, st.g[1]),
            "write_parameter_derivative (0xad0600) of a DCM2_sing_tang_para_row whose help parameter has a different \
             numeric geometry than g2 comes with task N.3 (part s)"
        );
        Self::write_parameter_derivative(s, parameter, &derivatives[1], number, j, limits, true, false);
    }

    /// `DCM2_sing_tang_para_row::solved(r, tol1, tol2)` (slot 384, 0x6cf690): with the tolerance tol1 if g2 or g3 is
    /// a line (the type +24 of the geometry is 1), else tol2, the row is solved if tol > |r| (`comisd` with
    /// `seta`, thus a NaN residual is not solved). O(1).
    #[must_use]
    pub fn sing_tang_para_solved(&self, row: &MatrixRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        let st = row.singular.as_ref().expect("a singular tangent row");
        let line = |g: Id<GNode>| self.geometry(g).kind.0 == 1;
        let tol = if line(st.g[1]) || line(st.g[2]) { tol1 } else { tol2 };
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        tol > r[number].abs()
    }

    /// `DCM2_sing_tang_para_row::variables_at_compute_success()` (slot 392, 0x6d1bf0). O(m) in the rows.
    ///
    /// 1. t is the value of the help parameter (+176). `DCM2_dm_set_help_parameter(g2, data, t)` (0x38c9b0) with the
    ///    data of the TANGENT d node ([`Self::dm_set_help_parameter`]).
    /// 2. If the g node of the COINCIDENT bond (+48) has an identity class more than 0 that is the class of the g
    ///    node of the other COINCIDENT bond (+56): the same with the data of the d node of the COINCIDENT (+48).
    /// 3. For an alias parametric g3, `find_numeric_parameter` of the TANGENT d node and g3 gives the value for
    ///    g3.
    ///
    /// # Panics
    ///
    /// For an alias parametric g3 (task N.3, part s).
    pub fn sing_tang_para_variables_at_compute_success(&mut self, s: &Subdiagram, row: &MatrixRow) {
        let st = row.singular.as_ref().expect("a singular tangent row");
        let t = self.sing_tang_para_parameter(s, st).numeric.value;
        let [_, g2, g3] = st.g;
        let tangent = self.bonds[st.data.tangent.expect("the data of a row has the TANGENT (+64)")].d_node;
        let h48 = st.data.coincident.expect("the data of a row has the COINCIDENT (+48)");
        let h56 = st.data.other.expect("the data of a row has the other COINCIDENT (+56)");
        self.dm_set_help_parameter(tangent, g2, t);
        let class = |h: Id<Bond>| self.g_nodes[self.bonds[h].g_node].identity_class;
        let (c48, c56) = (class(h48), class(h56));
        if c48 > 0 && c48 == c56 {
            self.dm_set_help_parameter(self.bonds[h48].d_node, g2, t);
        }
        assert!(
            !self.an_alias_parametric(g3),
            "the alias parametric g3 of DCM2_sing_tang_para_row::variables_at_compute_success (0x6d1bf0) comes with \
             task N.3 (part s)"
        );
    }

    /// `DCM2_dm_set_help_parameter(g, data, t, null)` (0x38c9b0) with the data of the d node `d`: if
    /// `help_point_available(g)` finds the end of the data with the geometry of `g` (slot 16, `enquire_help_point`),
    /// `DCM2_dimension_data::set_help_parameter` of that end ([`Self::dim_end_set_help_parameter`]). O(1).
    pub fn dm_set_help_parameter(&mut self, d: Id<DNode>, g: Id<GNode>, t: f64) {
        let kind = self.geometry(g).kind.0;
        let in_mask = u32::try_from(kind)
            .ok()
            .filter(|&k| k <= 21)
            .is_some_and(|k| 0x3C_107C >> k & 1 != 0);
        if !in_mask {
            return;
        }
        let geometry = self.g_nodes[g].geometry;
        let Some(end) = self.d_nodes[d]
            .bonds
            .iter()
            .position(|&b| self.matches_fp(self.g_nodes[self.bonds[b].g_node].geometry, geometry))
        else {
            return;
        };
        if self.d_nodes[d].data.help_points[end] {
            self.dim_end_set_help_parameter(d, end, t);
        }
    }

    /// Slot 232 (`parameter_with_base(g)`) of a singular tangent row: a `DCM2_sing_tang_para_row` (0x6d4ee0) gives
    /// the numeric parameter of +176 if `g` is the offset base of g2 (the node itself, slot 13 of the node data).
    /// The base function (0x6cfae0) of a `DCM2_singular_tangent_row` gives null. O(m) in the rows.
    ///
    /// # Panics
    ///
    /// For a `DCM2_singular_parametric_row` (0x6d4f40, task N.3, part s).
    #[must_use]
    pub fn singular_parameter_with_base<'a>(
        &self,
        s: &'a Subdiagram,
        st: &'a SingularTangentRow,
        g: Id<GNode>,
    ) -> Option<&'a SubdiagramParameter> {
        match &st.class {
            SingularClass::Tangent => None,
            SingularClass::TangPara(_) => (st.g[1] == g).then(|| self.sing_tang_para_parameter(s, st)),
            SingularClass::Parametric => {
                panic!("DCM2_singular_parametric_row::parameter_with_base (0x6d4f40) comes with task N.3 (part s)")
            }
        }
    }

    /// Slot 256 (`pre_verify_row_numbers(flag)`) of the rows of `s`: `DCM2_sing_tang_para_row::pre_verify_row_numbers`
    /// (0x6d5fa0) acts only for an alias parametric g3 whose TANGENT d node has a v record. Each other class of the
    /// port has the empty base function (0x6cf0f0). O(m·v).
    ///
    /// # Panics
    ///
    /// For an alias parametric g3 with the TANGENT in the subdiagram: the flag of the TANGENT d node and of g3 changes
    /// `verify_row_numbers` of the parametric row (task N.3, part s).
    pub fn singular_pre_verify_row_numbers(&self, s: &Subdiagram) {
        for row in &s.rows {
            let Some(st) = &row.singular else {
                continue;
            };
            if !matches!(st.class, SingularClass::TangPara(_)) || !self.an_alias_parametric(st.g[2]) {
                continue;
            }
            let d = self.bonds[st.data.tangent.expect("the data of a row has the TANGENT (+64)")].d_node;
            assert!(
                !s.v.iter().any(|v| v.node == VNode::D(d)),
                "the flag of DCM2_sing_tang_para_row::pre_verify_row_numbers (0x6d5fa0) on the TANGENT and g3 comes \
                 with task N.3 (part s)"
            );
        }
    }
}

/// Slot 240 (`subdiagram_parameter_for(h)`) of the row `row`: the help parameter of a parametric row whose bond
/// (+32) is `h` (`DCM2_parametric_row::subdiagram_parameter_for`, 0x6ceca0), else `None` (the base function 0x4566a0).
/// O(1).
fn subdiagram_parameter_for(row: &MatrixRow, h: Id<Bond>) -> Option<&SubdiagramParameter> {
    row.parametric.as_deref()?.parameters.iter().find(|p| p.bond == h)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::derivative::COMPONENTS;

    fn end(kind: i32, value: GeometryValue, angle_scale: f64) -> ParametricEnd {
        ParametricEnd {
            kind,
            value,
            base: value,
            reference: Vec2::new(0.5, -0.25),
            angle_scale,
            parameter_scale: 1.0,
            accuracy: 1.0e-8,
            offset: false,
            reversed: false,
            range: 1.0,
        }
    }

    fn ctx() -> ParametricContext {
        ParametricContext {
            linear: 1.0e-8,
            angular: 1.0e-11,
            zero: 10.0 * f64::EPSILON,
            angle_scale: 0.25,
        }
    }

    fn curve() -> CurveData {
        CurveData {
            t: 0.3,
            point: Vec2::new(1.0, 2.0),
            first: Vec2::new(0.0, 2.0),
            second: Vec2::new(-1.0, 0.0),
        }
    }

    #[test]
    fn the_residual_of_a_line_is_the_offset_along_its_direction() {
        let line = GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: Vec2::new(0.6, 0.8),
        };
        let r = dm_sing_tang_para_residual(Vec2::new(4.0, 6.0), &line, 1, &curve(), (1.0e-8, 1.0e-11, 1.0e-15), 0.5);
        assert_eq!(r, Vec2::new(3.0, 4.0).dot(Vec2::new(0.6, 0.8)));
        let circle = GeometryValue::Circle {
            centre: Vec2::new(4.0, 2.0),
            radius: 1.0,
        };
        let r = dm_sing_tang_para_residual(
            Vec2::new(4.0, 6.0),
            &circle,
            2,
            &curve(),
            (1.0e-8, 1.0e-11, 1.0e-15),
            0.5,
        );
        assert_eq!(r, 0.5);
        let r = dm_sing_tang_para_residual(
            Vec2::new(4.0, 6.0),
            &circle,
            3,
            &curve(),
            (1.0e-8, 1.0e-11, 1.0e-15),
            0.5,
        );
        assert_eq!(r, 5.0);
        let r = dm_sing_tang_para_residual(
            Vec2::new(4.0, 6.0),
            &circle,
            0,
            &curve(),
            (1.0e-8, 1.0e-11, 1.0e-15),
            0.5,
        );
        assert_eq!(r, 1.0e-8 / 1.0e-11 * 0.5);
    }

    #[test]
    fn the_derivatives_of_a_line_are_not_scaled() {
        let point = end(
            0,
            GeometryValue::Point {
                position: Vec2::new(4.0, 6.0),
            },
            1.0,
        );
        let spline = end(
            5,
            GeometryValue::Point {
                position: Vec2::new(0.0, 0.0),
            },
            0.5,
        );
        let line = end(
            1,
            GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction: Vec2::new(0.6, 0.8),
            },
            2.0,
        );
        let [d1, d2, d3] = dm_sing_tang_para_derivatives([&point, &spline, &line], &curve(), &ctx());
        assert_eq!(d1.end.values[..2], [0.6, 0.8]);
        assert_eq!(d2.end.values[..2], [-0.6, -0.8]);
        let q = curve().point - spline.reference;
        assert_eq!(d2.end.values[2], q.cross(Vec2::new(0.6, 0.8)) / 0.5);
        assert_eq!(d2.parameter, (-curve().first).dot(Vec2::new(0.6, 0.8)));
        let w = Vec2::new(4.0, 6.0) - curve().point;
        assert_eq!(d3.end.values[1], (-w).dot(Vec2::new(0.8, -0.6)) / 2.0);
        assert_eq!(d3.end.values[0], 0.0);
        assert_eq!(d1.end.values.len(), COMPONENTS);
    }

    /// The first `write_derivative` of the `wide` session 18051 (a point, an ellipse, and a line), measured with `gdb`
    /// at `dm_sing_tang_para_derivatives` (0x3e06d0, the curve data) and at the next `write_parameter_derivative`
    /// (0xad0600, the vectors +96 and +24 of the three numeric geometries).
    #[test]
    fn the_derivatives_of_the_session_18051_agree_with_the_record() {
        let v = |x: u64, y: u64| Vec2::new(f64::from_bits(x), f64::from_bits(y));
        let centre = Vec2::new(3.112_510_906_842_607, -0.349_956_963_900_202_6);
        let p = Vec2::new(2.742_122_190_809_518_6, -0.544_312_505_664_855_8);
        let ellipse = GeometryValue::Ellipse {
            centre,
            direction: Vec2::new(0.701_329_514_214_892_5, 0.712_837_227_206_255_6),
            major_radius: 0.502_105_055_939_752,
            minor_radius: 0.223_660_831_489_473_38,
        };
        let line = GeometryValue::Line {
            point: p,
            direction: Vec2::new(-0.237_829_298_688_115_36, -0.971_306_967_279_407_2),
        };
        let accuracy = 4.008_833_575_867_327e-14;
        let make = |kind: i32, value: GeometryValue, reference: Vec2, angle_scale: f64| ParametricEnd {
            kind,
            value,
            base: value,
            reference,
            angle_scale,
            parameter_scale: 1.0,
            accuracy,
            offset: false,
            reversed: false,
            range: 1.0,
        };
        let point = make(0, GeometryValue::Point { position: p }, Vec2::ZERO, 1.0);
        let curve_end = make(3, ellipse, centre, f64::from_bits(0x3fc4_4db8_e0d1_c450));
        let line_end = make(1, line, centre, f64::from_bits(0x3fc4_4db8_e0d1_c453));
        let curve = CurveData {
            t: f64::from_bits(0x4003_ccc8_1ae0_0164),
            point: v(0x4005_e5ba_c83d_5707, 0xbfe1_18b5_1e60_59ec),
            first: v(0xbfb7_a9a0_35a7_7c72, 0xbfd6_0dbd_8e39_8d6b),
            second: v(0x3fd8_058a_b06a_8c31, 0x3fc7_9770_b006_acfe),
        };
        let c = ParametricContext {
            linear: 1.0e-8,
            angular: 1.0e-11,
            zero: 10.0 * f64::EPSILON,
            angle_scale: f64::from_bits(0x3fc4_4db8_e0d1_c453),
        };
        let [d1, d2, d3] = dm_sing_tang_para_derivatives([&point, &curve_end, &line_end], &curve, &c);
        let bits =
            |d: &ParametricDerivatives, n: usize| d.end.values[..n].iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&d1, 2), [0xbfce_7130_c1f2_b276, 0xbfef_14f2_595a_f1a2]);
        assert_eq!(
            bits(&d2, 5),
            [
                0x3fce_7130_c1f2_b276,
                0x3fef_14f2_595a_f1a2,
                0x4000_2d11_e8ea_5764,
                0xbfe5_9bad_55ae_cf6c,
                0x3fd4_3f84_538b_cd92
            ]
        );
        assert_eq!(d2.parameter.to_bits(), 0xbfd6_d3ea_d19d_6205);
        assert_eq!(bits(&d3, 2), [0, 0x3fa7_3ae1_8c25_eff4]);
    }

    #[test]
    fn the_derivatives_of_a_circle_are_scaled() {
        let point = end(
            0,
            GeometryValue::Point {
                position: Vec2::new(4.0, 6.0),
            },
            1.0,
        );
        let spline = end(
            5,
            GeometryValue::Point {
                position: Vec2::new(0.0, 0.0),
            },
            0.5,
        );
        let circle = end(
            2,
            GeometryValue::Circle {
                centre: Vec2::new(1.0, 2.0),
                radius: 1.0,
            },
            2.0,
        );
        let c = ctx();
        let [d1, d2, d3] = dm_sing_tang_para_derivatives([&point, &spline, &circle], &curve(), &c);
        let [a, b, a2, b2] = norm_diff_derivatives(Vec2::new(4.0, 6.0), Vec2::new(1.0, 2.0), c.zero);
        let (tangent, turn) = curve().tangents(c.zero);
        assert_eq!(d1.end.values[..2], [a.dot(tangent) * 0.25, b.dot(tangent) * 0.25]);
        assert_eq!(d3.end.values[..2], [a2.dot(tangent) * 0.25, b2.dot(tangent) * 0.25]);
        let n = Vec2::new(0.6, 0.8);
        assert_eq!(d2.end.values[2], n.dot(perp(tangent)) / 0.5 * 0.25);
        assert_eq!(d2.parameter, n.dot(turn) * 0.25);
        // A point at the centre gives no derivative.
        let near = end(
            0,
            GeometryValue::Point {
                position: Vec2::new(1.0, 2.0),
            },
            1.0,
        );
        let [z1, ..] = dm_sing_tang_para_derivatives([&near, &spline, &circle], &curve(), &c);
        assert_eq!(z1.end.values, [0.0; COMPONENTS]);
    }

    #[test]
    fn the_derivatives_of_two_curves_use_the_unit_vector_of_the_distance() {
        let point = end(
            0,
            GeometryValue::Point {
                position: Vec2::new(4.0, 6.0),
            },
            1.0,
        );
        let spline = end(
            5,
            GeometryValue::Point {
                position: Vec2::new(0.0, 0.0),
            },
            0.5,
        );
        let other = end(
            5,
            GeometryValue::Point {
                position: Vec2::new(0.0, 0.0),
            },
            2.0,
        );
        let [d1, d2, _] = dm_sing_tang_para_derivatives([&point, &spline, &other], &curve(), &ctx());
        assert_eq!(d1.end.values[..2], [0.6, 0.8]);
        assert_eq!(d2.end.values[..2], [-0.6, -0.8]);
        let (p, q, r) = (Vec2::new(4.0, 6.0), curve().point, spline.reference);
        assert_eq!(d2.end.values[2], (q - r).cross(p - r) / 5.0 / 0.5);
    }
}
